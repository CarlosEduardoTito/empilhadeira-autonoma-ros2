"""Armazem + empilhadeira (Gazebo) + robot_state_publisher + controladores do garfo.

Uso: ros2 launch forklift_bot warehouse.launch.py [gui:=false] [x:=-2.6 y:=0.0 yaw:=0.0]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('forklift_bot')
    gazebo_ros = get_package_share_directory('gazebo_ros')

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(pkg, 'urdf', 'forklift.urdf.xacro')]), value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gazebo.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui'),
                          'world': os.path.join(pkg, 'worlds', 'warehouse.world')}.items(),
    )

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    spawn = Node(
        package='gazebo_ros', executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'forklift', '-timeout', '120',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'), '-z', '0.01',
                   '-Y', LaunchConfiguration('yaw')],
        output='screen',
    )

    spawners = [
        Node(package='controller_manager', executable='spawner',
             arguments=[name, '--controller-manager', '/controller_manager',
                        '--controller-manager-timeout', '60'],
             output='screen')
        for name in ('joint_state_broadcaster', 'fork_controller')
    ]

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('x', default_value='-2.6'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        gazebo, rsp, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=spawners)),
    ])
