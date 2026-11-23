"""Atalho: armazem pequeno (8 x 6 m) = sim.launch.py world:=warehouse.world com a pose inicial dele.

Uso: ros2 launch forklift_bot warehouse.launch.py [gui:=false] [x:=-2.6 y:=0.0 yaw:=0.0]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim = os.path.join(get_package_share_directory('forklift_bot'), 'launch', 'sim.launch.py')
    args = {'world': 'warehouse.world', 'gui': LaunchConfiguration('gui'), 'x': LaunchConfiguration('x'),
            'y': LaunchConfiguration('y'), 'yaw': LaunchConfiguration('yaw')}
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('x', default_value='-2.6'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(sim), launch_arguments=args.items()),
    ])
