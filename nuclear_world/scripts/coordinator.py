#!/usr/bin/env python3
"""coordinator: ciclo automatico della cella nucleare.

Per ogni giro (n_rounds, di default 4):
  1. il fra2mo va a un punto di partenza scelto a caso (Nav2, NavigateToPose);
  2. la "stazione di carico" (simulata) fa comparire un disco sul vassoio: un disco
     LLW o ILW in ordine casuale, con un tag ArUco sopra. Subito dopo manda lo sgancio
     della ventosa del KUKA, perche' in Gazebo Fortress il DetachableJoint aggancia il
     disco appena compare;
  3. il fra2mo porta il disco davanti al KUKA (Nav2);
  4. chiede al KUKA il pick and place con classe "auto": il KUKA legge il tag con la
     camera (cercandolo se serve), prende il disco e lo mette nel fusto della sua classe;
  5. conta i dischi di ogni fusto: quando un fusto ne ha drum_capacity, lo fa partire
     lungo il suo nastro (VelocityControl) fino alla zona di arrivo.

Coordinate: le pose sono scritte nel frame del MONDO di Gazebo (quello del file .sdf)
e convertite nel frame della mappa SLAM, che ha l'origine nel punto di partenza del
fra2mo (7, 0) ruotata di 180 gradi:  x_map = 7 - x,  y_map = -y,  yaw_map = yaw - pi.

Usa:
  /navigate_to_pose (nav2_msgs/action/NavigateToPose)
  /kuka/pick_place/request, /kuka/pick_place/status (std_msgs/String)
  /kuka/gripper/detach_N (std_msgs/Empty)
  /model/drum_<classe>/cmd_vel (geometry_msgs/Twist)
  servizio Gazebo /world/<mondo>/create (con il comando "ign service")
"""
import math
import random
import subprocess
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty, String


class Coordinator(Node):
    def __init__(self):
        super().__init__('coordinator')
        self.declare_parameter('n_rounds', 4)
        self.declare_parameter('drum_capacity', 2)
        self.declare_parameter('world_name', 'nuclear_cell')
        # punti di partenza nel MONDO: x, y, yaw (a coppie di 3); il fra2mo guarda verso la cella
        self.declare_parameter('start_points', [7.0, 0.0, math.pi,
                                                6.5, 2.8, math.pi,
                                                6.5, -2.8, math.pi,
                                                4.8, 3.0, math.pi])
        self.declare_parameter('kuka_stop', [0.55, 0.0, math.pi])   # davanti al KUKA, nel mondo
        self.declare_parameter('map_origin_in_world', [7.0, 0.0, math.pi])
        self.declare_parameter('tray_top_z', 0.264)
        self.declare_parameter('disk_height', 0.12)
        self.declare_parameter('drum_speed', 0.2)        # m/s lungo il nastro
        self.declare_parameter('drum_travel', 3.35)      # m, solo per il timeout di sicurezza
        self.declare_parameter('drum_stop_x', -2.6)      # x del mondo dove si ferma il fusto (fine del nastro)
        self.declare_parameter('seed', -1)               # -1 = casuale ogni volta

        p = lambda n: self.get_parameter(n).value
        self.n_rounds = int(p('n_rounds'))
        self.capacity = int(p('drum_capacity'))
        self.world = p('world_name')
        sp = list(p('start_points'))
        self.start_points = [sp[i:i + 3] for i in range(0, len(sp) - 2, 3)]
        self.kuka_stop = list(p('kuka_stop'))
        self.map_origin = list(p('map_origin_in_world'))
        self.tray_top_z = p('tray_top_z')
        self.disk_h = p('disk_height')
        self.drum_speed = p('drum_speed')
        self.drum_travel = p('drum_travel')
        self.drum_stop_x = p('drum_stop_x')
        if p('seed') >= 0:
            random.seed(int(p('seed')))

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.req_pub = self.create_publisher(String, '/kuka/pick_place/request', 10)
        self.create_subscription(String, '/kuka/pick_place/status', self.status_cb, 10)
        self.detach_pub = {n: self.create_publisher(Empty, f'/kuka/gripper/detach_{n}', 10)
                           for n in range(1, 5)}
        self.drum_pub = {c: self.create_publisher(Twist, f'/model/drum_{c}/cmd_vel', 10)
                         for c in ('llw', 'ilw')}
        self.pp_status = 'idle'
        self.status_event = threading.Event()
        self.count = {'llw': 0, 'ilw': 0}

    # ------------------------------------------------------------ utilita'
    def status_cb(self, msg):
        self.pp_status = msg.data
        if msg.data.startswith('done') or msg.data == 'error':
            self.status_event.set()

    def sleep_sim(self, seconds):
        """Attende 'seconds' di tempo simulato (si adatta al real time factor)."""
        t0 = self.get_clock().now()
        while rclpy.ok() and (self.get_clock().now() - t0).nanoseconds * 1e-9 < seconds:
            time.sleep(0.05)

    def world_to_map(self, x, y, yaw):
        ox, oy, oyaw = self.map_origin
        dx, dy = x - ox, y - oy
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        return c * dx - s * dy, s * dx + c * dy, yaw - oyaw

    def navigate(self, x, y, yaw, label):
        """Manda il fra2mo in (x, y, yaw) del MONDO con Nav2; True se arriva."""
        mx, my, myaw = self.world_to_map(x, y, yaw)
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = mx, my
        goal.pose.pose.orientation.z = math.sin(myaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(myaw / 2.0)
        self.get_logger().info(f'Nav2 -> {label}: mondo ({x:.2f}, {y:.2f}), mappa ({mx:.2f}, {my:.2f})')
        for attempt in range(2):                      # un nuovo tentativo se Nav2 fallisce
            send = self.nav.send_goal_async(goal)
            while rclpy.ok() and not send.done():
                time.sleep(0.1)
            handle = send.result()
            if not handle.accepted:
                self.get_logger().warn('Obiettivo rifiutato da Nav2')
                continue
            res = handle.get_result_async()
            while rclpy.ok() and not res.done():
                time.sleep(0.2)
            if res.result().status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(f'Arrivato: {label}')
                return True
            self.get_logger().warn(f'Nav2 non e\' arrivato ({label}), tentativo {attempt + 1}')
        return False

    def model_world_xy(self, name):
        """Posizione vera (x, y) di un modello da Gazebo; None se non si riesce a leggerla."""
        try:
            out = subprocess.run(['ign', 'topic', '-e', '-n', '1', '-t', f'/world/{self.world}/pose/info'],
                                 capture_output=True, text=True, timeout=20).stdout
            i = out.find(f'name: "{name}"')
            block = out[i:i + 400]
            x = float(block.split('x:')[1].split()[0])
            y = float(block.split('y:')[1].split()[0])
            return x, y
        except (subprocess.TimeoutExpired, IndexError, ValueError):
            return None

    def fra2mo_world_xy(self):
        """Posizione vera del fra2mo da Gazebo (la usa la stazione di carico simulata)."""
        return self.model_world_xy('fra2mo')

    def spawn_disk(self, n, cls):
        """Fa comparire disk_n (LLW o ILW) sul vassoio e sgancia subito la ventosa."""
        x, y = self.fra2mo_world_xy()
        z = self.tray_top_z + self.disk_h / 2.0 + 0.005
        req = (f'sdf_filename: "model://waste_disk_{cls}", name: "disk_{n}", '
               f'pose: {{position: {{x: {x}, y: {y}, z: {z}}}}}')
        subprocess.run(['ign', 'service', '-s', f'/world/{self.world}/create',
                        '--reqtype', 'ignition.msgs.EntityFactory', '--reptype', 'ignition.msgs.Boolean',
                        '--timeout', '5000', '--req', req], capture_output=True, timeout=20)
        for _ in range(10):                           # sgancio della ventosa (aggancio automatico)
            self.detach_pub[n].publish(Empty())
            time.sleep(0.05)
        self.get_logger().info(f'disk_{n} comparso sul vassoio in ({x:.2f}, {y:.2f})')

    def pick_place(self, n):
        """Chiede al KUKA il pick and place di disk_n; ritorna la classe o None."""
        self.status_event.clear()
        self.req_pub.publish(String(data=f'disk_{n} auto'))
        while rclpy.ok() and not self.status_event.wait(0.5):
            pass
        if self.pp_status.startswith('done'):
            return self.pp_status.split()[1]
        return None

    def send_drum(self, cls):
        """Fa partire il fusto pieno lungo il nastro e lo ferma quando arriva a drum_stop_x.

        La posizione del fusto si legge da Gazebo: fermarlo a tempo non basta, perche' sul
        nastro il fusto va piu' piano della velocita' comandata.
        """
        self.get_logger().info(f'Fusto {cls.upper()} pieno: parte sul nastro')
        move = Twist()
        move.linear.x = -self.drum_speed              # il nastro va verso x negativa
        name = f'drum_{cls}'
        timeout = 3.0 * self.drum_travel / self.drum_speed   # sicurezza se il fusto si blocca
        t0 = self.get_clock().now()
        x = None
        while rclpy.ok() and (self.get_clock().now() - t0).nanoseconds * 1e-9 < timeout:
            self.drum_pub[cls].publish(move)
            pos = self.model_world_xy(name)
            if pos is not None:
                x = pos[0]
                if x <= self.drum_stop_x:
                    break
        for _ in range(5):
            self.drum_pub[cls].publish(Twist())       # stop
            time.sleep(0.05)
        if x is not None and x <= self.drum_stop_x:
            self.get_logger().info(f'Fusto {cls.upper()} arrivato nella zona di stoccaggio (x = {x:.2f})')
        else:
            self.get_logger().warn(f'Fusto {cls.upper()} fermato per timeout (x = {x})')

    # ------------------------------------------------------------ missione
    def run(self):
        self.get_logger().info('In attesa di Nav2...')
        self.nav.wait_for_server()
        self.sleep_sim(2.0)

        # classi dei dischi: meta' LLW e meta' ILW in ordine casuale, cosi' ogni fusto si riempie
        classes = (['llw', 'ilw'] * self.n_rounds)[:self.n_rounds]
        random.shuffle(classes)
        self.get_logger().info(f'=== Missione: {self.n_rounds} dischi ===')

        for n in range(1, self.n_rounds + 1):
            self.get_logger().info(f'--- Giro {n}/{self.n_rounds} ---')
            start = random.choice(self.start_points)
            if n > 1 or math.hypot(start[0] - 7.0, start[1]) > 0.1:
                if not self.navigate(*start, label='punto di partenza'):
                    self.get_logger().error('Punto di partenza non raggiunto: missione interrotta')
                    return
            self.spawn_disk(n, classes[n - 1])
            self.sleep_sim(1.0)
            if not self.navigate(*self.kuka_stop, label='KUKA'):
                self.get_logger().error('KUKA non raggiunto: missione interrotta')
                return
            self.sleep_sim(1.0)
            cls = self.pick_place(n)
            if cls is None:
                self.get_logger().error(f'Pick and place di disk_{n} fallito: missione interrotta')
                return
            self.count[cls] += 1
            self.get_logger().info(f'disk_{n} nel fusto {cls.upper()} '
                                   f'(LLW {self.count["llw"]}/{self.capacity}, ILW {self.count["ilw"]}/{self.capacity})')
            if self.count[cls] == self.capacity:
                threading.Thread(target=self.send_drum, args=(cls,), daemon=True).start()

        self.navigate(*self.start_points[0], label='punto di partenza (fine)')
        self.get_logger().info('=== Missione completata ===')


def main():
    rclpy.init()
    node = Coordinator()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        node.run()
        while rclpy.ok():
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
