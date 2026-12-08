import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Percorsi dei file del pacchetto installato (install/nuclear_world/share/nuclear_world)
    pkg = get_package_share_directory('nuclear_world')
    models_path = os.path.join(pkg, 'models')
    world_file = os.path.join(pkg, 'worlds', 'nuclear_cell.sdf')

    # ------------------------------------------------------------------ MONDO

    # 1) Dove Gazebo cerca i modelli "model://...": la nostra cartella models
    #    piu' quello che c'era gia' nella variabile
    set_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=models_path + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
    )

    # Argomenti passati a Gazebo: file del mondo e -r (parte subito, non in pausa).
    # Si puo' cambiare da terminale, es.: gz_args:="-s -r <mondo>" per avviarlo senza grafica
    gz_args_arg = DeclareLaunchArgument(
        'gz_args',
        default_value=[world_file, ' -r'],
        description='Argomenti per Gazebo (file del mondo e opzioni)',
    )

    # 2) Gazebo, avviato con il launch di ros_gz_sim
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
        ),
        launch_arguments={'gz_args': LaunchConfiguration('gz_args')}.items(),
    )

    # 3) Bridge Gazebo -> ROS per il tempo simulato ("[" = solo da Gazebo a ROS)
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
        output='screen',
    )

    # ----------------------------------------------------------------- FRA2MO
    # Stessi nodi di ros2_fra2mo/launch/gazebo_fra2mo.launch.py, senza il suo Gazebo

    # Modello del robot: copia dello xacro del professore con il vassoio
    # (nuclear_world/urdf/fra2mo.urdf.xacro), trasformata in URDF
    fra2mo_xacro = os.path.join(pkg, 'urdf', 'fra2mo.urdf.xacro')
    fra2mo_description = {
        'robot_description': ParameterValue(Command(['xacro ', fra2mo_xacro]), value_type=str)
    }

    # Pubblica le TF fisse del robot (base_link, lidar, ruote...) leggendo l'URDF
    fra2mo_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[fra2mo_description, {'use_sim_time': True}],
    )

    # Pubblica la posizione dei giunti delle ruote, che servono a robot_state_publisher
    fra2mo_joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        parameters=[{'use_sim_time': True}],
    )

    # Fa comparire il fra2mo in Gazebo nel punto di partenza (7, 0), girato verso la cella (yaw = pi).
    # Il nome deve restare "fra2mo": l'odometria esce su /model/fra2mo/odometry
    fra2mo_spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description',
                   '-name', 'fra2mo',
                   '-x', '7.0', '-y', '0.0', '-z', '0.1',
                   '-Y', '3.14159'],
    )

    fra2mo_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='fra2mo_bridge',
        arguments=['/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
                   '/model/fra2mo/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                   '/lidar@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan'],
        output='screen',
    )

    fra2mo_odom_tf = Node(
        package='ros2_fra2mo',
        executable='dynamic_tf_publisher',
        name='odom_tf',
        parameters=[{'use_sim_time': True}],
    )

    kuka_xacro = os.path.join(pkg, 'urdf', 'kuka.urdf.xacro')
    kuka_description = {
        'robot_description': ParameterValue(Command(['xacro ', kuka_xacro]), value_type=str)
    }

    kuka_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='kuka',
        parameters=[kuka_description, {'use_sim_time': True}],
        output='screen',
    )

    kuka_spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', '/kuka/robot_description', '-name', 'iiwa'],
    )

    kuka_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/kuka/controller_manager'],
    )
    kuka_arm_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['iiwa_arm_controller', '--controller-manager', '/kuka/controller_manager'],
    )

    kuka_start_broadcaster = RegisterEventHandler(
        OnProcessExit(target_action=kuka_spawn, on_exit=[kuka_joint_state_broadcaster])
    )
    kuka_start_controller = RegisterEventHandler(
        OnProcessExit(target_action=kuka_joint_state_broadcaster, on_exit=[kuka_arm_controller])
    )

    kuka_camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='kuka_camera_bridge',
        arguments=['/kuka/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
                   '/kuka/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo'],
        output='screen',
    )

    # Bridge ROS -> Gazebo per agganciare e sganciare i dischi alla ventosa (disk_1 ... disk_4)
    attach_topics = []
    for i in range(1, 5):
        attach_topics += [
            f'/kuka/gripper/attach_{i}@std_msgs/msg/Empty]ignition.msgs.Empty',
            f'/kuka/gripper/detach_{i}@std_msgs/msg/Empty]ignition.msgs.Empty',
        ]
    # Velocita' dei fusti (plugin VelocityControl): il coordinatore li fa partire sul nastro
    attach_topics += [
        '/model/drum_llw/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
        '/model/drum_ilw/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
    ]
    attach_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='attach_bridge',
        arguments=attach_topics,
        output='screen',
    )
    
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='false',
        description='Avvia RViz con nuclear.rviz (true/false); la mappa Nav2 la apre gia\' mission.launch.py'
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg, 'rviz', 'nuclear.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([
        set_resource_path,  # per primo: Gazebo deve gia' trovare i modelli
        gz_args_arg,
        rviz_arg,
        rviz_node,
        gazebo,
        clock_bridge,
        fra2mo_state_publisher,
        fra2mo_joint_state_publisher,
        fra2mo_spawn,
        fra2mo_bridge,
        fra2mo_odom_tf,
        kuka_state_publisher,
        kuka_spawn,
        kuka_start_broadcaster,
        kuka_start_controller,
        kuka_camera_bridge,
        attach_bridge,
    ])
