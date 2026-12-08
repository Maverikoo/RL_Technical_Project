#!/usr/bin/env python3
"""aruco_detector: legge il tag ArUco dei dischi con la camera al polso del KUKA.

Sottoscrive:
  /kuka/camera/image        (sensor_msgs/Image)
  /kuka/camera/camera_info  (sensor_msgs/CameraInfo)
Pubblica:
  /kuka/aruco/detection     (std_msgs/String)            "<id> <classe>", es. "1 llw"
  /kuka/aruco/pose          (geometry_msgs/PoseStamped)  posa del tag nel frame ottico della camera
  /kuka/aruco/image         (sensor_msgs/Image)          immagine con il tag evidenziato (per RViz e video)

Usa OpenCV (modulo aruco), gia' presente nell'immagine del corso: non serve aruco_ros.
Tag: dizionario ARUCO_ORIGINAL, lato 9 cm (vedi config/aruco.yaml).
"""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


class ArucoDetector(Node):
    def __init__(self):
        super().__init__('aruco_detector')
        self.declare_parameter('marker_size', 0.09)          # lato del tag [m]
        self.declare_parameter('dictionary', 'DICT_ARUCO_ORIGINAL')
        self.declare_parameter('llw_ids', [1])               # tag -> classe
        self.declare_parameter('ilw_ids', [2])

        self.marker_size = self.get_parameter('marker_size').value
        dict_name = self.get_parameter('dictionary').value
        self.classes = {}
        for tag in self.get_parameter('llw_ids').value:
            self.classes[int(tag)] = 'llw'
        for tag in self.get_parameter('ilw_ids').value:
            self.classes[int(tag)] = 'ilw'

        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
        self.params = cv2.aruco.DetectorParameters_create()
        self.bridge = CvBridge()
        self.K = None
        self.D = None

        self.create_subscription(CameraInfo, '/kuka/camera/camera_info', self.info_cb, qos_profile_sensor_data)
        self.create_subscription(Image, '/kuka/camera/image', self.image_cb, qos_profile_sensor_data)
        self.det_pub = self.create_publisher(String, '/kuka/aruco/detection', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/kuka/aruco/pose', 10)
        self.img_pub = self.create_publisher(Image, '/kuka/aruco/image', 10)
        self.get_logger().info(f'Tag -> classe: {self.classes}')

    def info_cb(self, msg):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.D = np.array(msg.d, dtype=np.float64) if len(msg.d) else np.zeros(5)

    def image_cb(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.params)

        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            for c, tag in zip(corners, ids.flatten()):
                tag = int(tag)
                cls = self.classes.get(tag, 'unknown')
                self.det_pub.publish(String(data=f'{tag} {cls}'))

                if self.K is not None:
                    rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                        [c], self.marker_size, self.K, self.D)
                    rvec, tvec = rvecs[0][0], tvecs[0][0]
                    cv2.drawFrameAxes(frame, self.K, self.D, rvec, tvec, self.marker_size / 2)
                    self.pose_pub.publish(self.to_pose(msg.header, rvec, tvec))

                x, y = c[0][0]
                cv2.putText(frame, f'id {tag}: {cls.upper()}', (int(x), int(y) - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

        out = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        out.header = msg.header
        self.img_pub.publish(out)

    @staticmethod
    def to_pose(header, rvec, tvec):
        R, _ = cv2.Rodrigues(rvec)
        qw = np.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
        qx = np.copysign(np.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) / 2.0, R[2, 1] - R[1, 2])
        qy = np.copysign(np.sqrt(max(0.0, 1.0 - R[0, 0] + R[1, 1] - R[2, 2])) / 2.0, R[0, 2] - R[2, 0])
        qz = np.copysign(np.sqrt(max(0.0, 1.0 - R[0, 0] - R[1, 1] + R[2, 2])) / 2.0, R[1, 0] - R[0, 1])
        p = PoseStamped()
        p.header = header
        p.pose.position.x, p.pose.position.y, p.pose.position.z = (float(v) for v in tvec)
        p.pose.orientation.x, p.pose.orientation.y = float(qx), float(qy)
        p.pose.orientation.z, p.pose.orientation.w = float(qz), float(qw)
        return p


def main():
    rclpy.init()
    node = ArucoDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
