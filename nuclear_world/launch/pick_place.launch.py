import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('nuclear_world')
    params = os.path.join(pkg, 'config', 'pick_place.yaml')
    aruco_params = os.path.join(pkg, 'config', 'aruco.yaml')
    return LaunchDescription([
        Node(
            package='nuclear_world',
            executable='kuka_pick_place',
            name='kuka_pick_place',
            parameters=[params],
            output='screen',
        ),
        # Rilevamento del tag ArUco con la camera al polso del KUKA
        Node(
            package='nuclear_world',
            executable='aruco_detector.py',
            name='aruco_detector',
            parameters=[aruco_params],
            output='screen',
        ),
    ])
