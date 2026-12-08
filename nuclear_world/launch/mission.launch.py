import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    """Missione completa: Nav2 + pick and place (KUKA + ArUco) + coordinatore.

    Da avviare DOPO progetto_launch.py (la simulazione).
    Apre anche la finestra con il feed della camera del KUKA (tag ArUco disegnato sopra).
    """
    pkg = get_package_share_directory('nuclear_world')

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'navigation.launch.py')))
    pick_place = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'pick_place.launch.py')))

    # il coordinatore parte dopo qualche secondo, quando Nav2 e il KUKA sono pronti
    coordinator = TimerAction(period=15.0, actions=[Node(
        package='nuclear_world',
        executable='coordinator.py',
        name='coordinator',
        parameters=[os.path.join(pkg, 'config', 'mission.yaml')],
        output='screen',
    )])

    # feed della camera del KUKA: immagine con il tag riconosciuto (pubblicata da aruco_detector).
    # Dal menu a tendina della finestra si puo' passare all'immagine grezza /kuka/camera/image
    camera_view = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        name='kuka_camera_view',
        arguments=['/kuka/aruco/image'],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([navigation, pick_place, camera_view, coordinator])
