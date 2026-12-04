"""Simulacao + Nav2 com localizacao AMCL no mapa salvo (sem SLAM).

Uso: ros2 launch forklift_bot nav.launch.py [gui:=false] [rviz:=false] [map:=<caminho>/market.yaml]
     [world:=market_ml.world] [ml:=true] [ml_python:=~/ml_venv/bin/python]
ml:=true sobe o detector de palete por ML (pallet_detector.py -> /pallet_faces) no venv com PyTorch/GPU;
com world:=market_ml.world os paletes nao tem ArUco e a missao pega pelo ML (mission.py --ml).
O robo nasce na base (-5.0, 5.5), que e a origem do mapa; o AMCL ja comeca nessa pose.
No RViz, o botao "Nav2 Goal" manda a empilhadeira para o ponto clicado (clique e arraste = rumo final).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from ament_index_python.packages import get_package_prefix
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('forklift_bot')
    nav2_pkg = get_package_share_directory('nav2_bringup')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={'world': LaunchConfiguration('world'), 'gui': LaunchConfiguration('gui')}.items(),
    )
    params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    tf_remap = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    # leitores de /tf BEST_EFFORT no container e no AMCL (ver config/tf_best_effort.yaml)
    tf_be = ['--ros-args', '--params-file', os.path.join(pkg, 'config', 'tf_best_effort.yaml')]
    # navegacao do Nav2 no container (como no bringup_launch.py do nav2_bringup)
    container = Node(package='rclcpp_components', executable='component_container_isolated', name='nav2_container',
                     arguments=tf_be, parameters=[params, {'autostart': True}], remappings=tf_remap, output='screen')
    nav2 = [
        container,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_pkg, 'launch', 'navigation_launch.py')),
            launch_arguments={'use_sim_time': 'true', 'autostart': 'true', 'params_file': params,
                              'use_composition': 'True', 'container_name': 'nav2_container'}.items(),
        ),
    ]
    # localizacao FORA do container: map_server com o gerenciador de ciclo de vida; o AMCL num processo proprio
    # (respawn), subido e vigiado pelo localization_watchdog.py, que o mata e relanca se ele parar de publicar
    # map->odom (o RESET pelo gerenciador podia travar o AMCL e o gerenciador junto)
    localization = [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[params, {'yaml_filename': LaunchConfiguration('map')}], remappings=tf_remap),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization',
             output='screen', parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['map_server']}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen', respawn=True, respawn_delay=1.0,
             arguments=tf_be,
             parameters=[params], remappings=tf_remap),
    ]
    # mascara de exclusao (vaos de estante e docas) lida pelos costmaps como camada estatica -- ver gen_keepout.py
    keepout = [
        Node(package='nav2_map_server', executable='map_server', name='keepout_mask_server', output='log',
             parameters=[{'use_sim_time': True, 'yaml_filename': os.path.join(pkg, 'maps', 'keepout.yaml'),
                          'topic_name': '/keepout_mask', 'frame_id': 'map'}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_keepout',
             output='log', parameters=[{'use_sim_time': True, 'autostart': True,
                                        'node_names': ['keepout_mask_server']}]),
    ]
    # detector de palete por ML: roda no python do venv (PyTorch nao esta no python do sistema)
    detector = ExecuteProcess(
        cmd=[LaunchConfiguration('ml_python'),
             os.path.join(get_package_prefix('forklift_bot'), 'lib', 'forklift_bot', 'pallet_detector.py'),
             '--weights', os.path.join(pkg, 'ml', 'pallet_pose.pt')],
        output='screen', condition=IfCondition(LaunchConfiguration('ml')),
    )
    # vigia da localizacao: sobe o AMCL e o relanca se ele parar de publicar map->odom (ver localization_watchdog.py)
    watchdog = Node(package='forklift_bot', executable='localization_watchdog.py', output='screen',
                    parameters=[{'use_sim_time': True}])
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
        DeclareLaunchArgument('world', default_value='market.world'),
        DeclareLaunchArgument('ml', default_value='false'),
        DeclareLaunchArgument('ml_python', default_value=os.path.expanduser('~/ml_venv/bin/python')),
        sim, *nav2, *localization, *keepout, detector, watchdog, rviz,
    ])
