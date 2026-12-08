import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Nav2 + AMCL per il fra2mo nella cella, con la mappa fatta con SLAM.

    Da avviare DOPO progetto_launch.py.
    Usa il launch Nav2 del professore (ros2_fra2mo/launch/fra2mo_navigation.launch.py) con la nostra mappa
    e config/navigation.yaml (copia di quella del professore con l'inflation piu' grande).

    La mappa ha l'origine nel punto di partenza del fra2mo, girato di 180 gradi:
      x_map = 7 - x_mondo,  y_map = -y_mondo,  yaw_map = yaw_mondo - pi
    Per questo AMCL parte da (0, 0, 0), come nel file del professore, e il punto
    davanti al KUKA, (0.55, 0) nel mondo, nella mappa e' (6.45, 0) con yaw 0.
    """
    pkg = get_package_share_directory('nuclear_world')
    fra2mo_pkg = get_package_share_directory('ros2_fra2mo')

    map_arg = DeclareLaunchArgument(
        'map', default_value=os.path.join(pkg, 'maps', 'nuclear_cell_map.yaml'),
        description='Mappa per Nav2 (fatta con SLAM)')
    params_arg = DeclareLaunchArgument(
        'params_file', default_value=os.path.join(pkg, 'config', 'navigation.yaml'),
        description='Parametri di Nav2 e AMCL')

    # Nav2 + AMCL + map_server + RViz con il launch del professore
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(fra2mo_pkg, 'launch', 'fra2mo_navigation.launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': LaunchConfiguration('params_file'),
            'use_sim_time': 'true',
        }.items(),
    )

    # TF fissa map -> world: il frame "world" del KUKA (= mondo di Gazebo) visto dalla mappa.
    # L'origine del mondo e' in (7, 0) nella mappa, ruotata di 180 gradi.
    # Serve per vedere KUKA e fra2mo insieme in RViz.
    map_to_world = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_world',
        arguments=['--x', '7.0', '--y', '0.0', '--z', '0.0', '--yaw', '3.14159',
                   '--frame-id', 'map', '--child-frame-id', 'world'],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([map_arg, params_arg, nav2, map_to_world])
