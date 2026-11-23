"""Simulacao (sim.launch.py) + slam_toolbox online async, para construir o mapa.

Uso: ros2 launch forklift_bot slam.launch.py [world:=market.world] [gui:=false]
Salvar o mapa depois: ros2 run nav2_map_server map_saver_cli -f <caminho/nome> --ros-args -p use_sim_time:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory('forklift_bot')
    slam_pkg = get_package_share_directory('slam_toolbox')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={'world': LaunchConfiguration('world'), 'gui': LaunchConfiguration('gui')}.items(),
    )
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_pkg, 'launch', 'online_async_launch.py')),
        launch_arguments={'use_sim_time': 'true',
                          'slam_params_file': os.path.join(pkg, 'config', 'slam_params.yaml')}.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='market.world'),
        DeclareLaunchArgument('gui', default_value='true'),
        sim, slam,
    ])
