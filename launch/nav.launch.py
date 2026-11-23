"""Simulacao + Nav2 com localizacao AMCL no mapa salvo (sem SLAM).

Uso: ros2 launch forklift_bot nav.launch.py [gui:=false] [map:=<caminho>/market.yaml]
O robo nasce na base (-5.0, 5.5), que e a origem do mapa; o AMCL ja comeca nessa pose.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory('forklift_bot')
    nav2_pkg = get_package_share_directory('nav2_bringup')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={'world': 'market.world', 'gui': LaunchConfiguration('gui')}.items(),
    )
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_pkg, 'launch', 'bringup_launch.py')),
        launch_arguments={'map': LaunchConfiguration('map'), 'use_sim_time': 'true', 'autostart': 'true',
                          'params_file': os.path.join(pkg, 'config', 'nav2_params.yaml')}.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'market.yaml')),
        sim, nav2,
    ])
