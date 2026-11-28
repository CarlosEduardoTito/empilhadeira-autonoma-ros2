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
                          'world': os.path.join(pkg, 'worlds', 'lift_test.world')}.items(),
    )

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    spawn = Node(
        package='gazebo_ros', executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'forklift', '-timeout', '120',
                   '-x', '0.0', '-y', '0.0', '-z', '0.01'],
        output='screen',
    )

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
        DeclareLaunchArgument('gui', default_value='true'),
        gazebo, rsp, spawn, safety,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=spawners)),
    ])
