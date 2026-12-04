"""Mundo + empilhadeira (Gazebo) + robot_state_publisher + controladores do garfo + detector ArUco.

Uso: ros2 launch forklift_bot sim.launch.py [world:=market.world] [gui:=false] [x:= y:= yaw:=] [dataset:=true]
O padrao e o atacarejo (market.world) com o robo na base (-10.5, 13.0) = gen_market.HOME.
"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('forklift_bot')
    gazebo_ros = get_package_share_directory('gazebo_ros')

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(pkg, 'urdf', 'forklift.urdf.xacro'),
                 ' dataset:=', LaunchConfiguration('dataset')]), value_type=str)

    # texturas ArUco: model://forklift_markers (gerado por scripts/gen_aruco.py)
    model_path = AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.join(pkg, 'models'))
    # malhas do robo: package://forklift_bot/meshes/... e resolvido pelo Gazebo como <share>/forklift_bot/meshes
    share_path = AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.dirname(pkg))
    # libpeople_bodies.so (pessoas animadas visiveis aos lidars, mundos gerados com --pessoas)
    plugin_path = AppendEnvironmentVariable('GAZEBO_PLUGIN_PATH', os.path.join(get_package_prefix('forklift_bot'), 'lib'))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gazebo.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui'),
                          'world': PathJoinSubstitution([pkg, 'worlds', LaunchConfiguration('world')])}.items(),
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

    aruco = Node(package='forklift_bot', executable='aruco_detector.py', output='log',
                 parameters=[{'use_sim_time': True}])

    # camada de seguranca: TODO comando (/cmd_vel: Nav2, encaixe, scripts) passa por ela -> /cmd_vel_safe
    safety = Node(package='forklift_bot', executable='safety_monitor.py', output='screen',
                  parameters=[{'use_sim_time': True}])

    spawners = [
        Node(package='controller_manager', executable='spawner',
             arguments=[name, '--controller-manager', '/controller_manager',
                        '--controller-manager-timeout', '60'],
             output='screen')
        for name in ('joint_state_broadcaster', 'fork_controller')
    ]

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='market.world'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('dataset', default_value='false'),   # camera de profundidade p/ o dataset
        DeclareLaunchArgument('x', default_value='-10.5'),
        DeclareLaunchArgument('y', default_value='13.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        model_path, share_path, plugin_path, gazebo, rsp, spawn, aruco, safety,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=spawners)),
    ])
