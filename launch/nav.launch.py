"""Simulacao + Nav2 com localizacao AMCL no mapa salvo (sem SLAM).

Uso: ros2 launch forklift_bot nav.launch.py [gui:=false] [rviz:=false] [map:=<caminho>/market.yaml]
O robo nasce na base (-5.0, 5.5), que e a origem do mapa; o AMCL ja comeca nessa pose.
No RViz, o botao "Nav2 Goal" manda a empilhadeira para o ponto clicado (clique e arraste = rumo final).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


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
    # mascara de exclusao (vaos de estante e docas) lida pelos costmaps como camada estatica -- ver gen_keepout.py
    keepout = [
        Node(package='nav2_map_server', executable='map_server', name='keepout_mask_server', output='log',
             parameters=[{'use_sim_time': True, 'yaml_filename': os.path.join(pkg, 'maps', 'keepout.yaml'),
                          'topic_name': '/keepout_mask', 'frame_id': 'map'}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_keepout',
             output='log', parameters=[{'use_sim_time': True, 'autostart': True,
                                        'node_names': ['keepout_mask_server']}]),
    ]
    rviz = Node(
        package='rviz2', executable='rviz2', output='log',
        arguments=['-d', os.path.join(nav2_pkg, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'market.yaml')),
        sim, nav2, *keepout, rviz,
    ])
