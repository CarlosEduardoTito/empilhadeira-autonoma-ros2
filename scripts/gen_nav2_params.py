#!/usr/bin/env python3
"""Gera config/nav2_params.yaml = padrao do Nav2 Humble (nav2_bringup) + ajustes da empilhadeira.

Uso: python3 gen_nav2_params.py [saida.yaml]
Edite os ajustes abaixo (nao o .yaml gerado). Cada ajuste tem o motivo ao lado.
"""
import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory

# Contorno: traseira do chassi (-0.31) ate a ponta dos garfos (+0.48); largura das rodas (+-0.18).
# Um palete carregado (30x30 cm, centro a ~0.32 m) cabe dentro deste retangulo.
FOOTPRINT = '[[0.48, 0.18], [0.48, -0.18], [-0.31, -0.18], [-0.31, 0.18]]'
BASE = 'base_footprint'          # o URDF nao tem base_link no chao; o padrao do Nav2 usa base_link
V_MAX, W_MAX = 0.22, 0.6


def costmap_scan(max_range):
    return {'topic': '/scan', 'max_obstacle_height': 2.0, 'clearing': True, 'marking': True,
            'data_type': 'LaserScan', 'raytrace_max_range': max_range + 1.0, 'raytrace_min_range': 0.0,
            'obstacle_max_range': max_range, 'obstacle_min_range': 0.0}


def patch(p):
    amcl = p['amcl']['ros__parameters']
    amcl.update({
        'laser_max_range': 8.0, 'laser_min_range': 0.12,   # = lidar
        'alpha1': 0.1, 'alpha2': 0.1, 'alpha3': 0.1, 'alpha4': 0.1,  # odometria boa (-0.5% medido)
        'update_min_d': 0.1, 'update_min_a': 0.1,            # atualiza mais (robo lento)
        'set_initial_pose': True,                            # nasce na base = origem do mapa
        'initial_pose': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0},
    })

    p['bt_navigator']['ros__parameters']['robot_base_frame'] = BASE

    cs = p['controller_server']['ros__parameters']
    cs['progress_checker'].update({'required_movement_radius': 0.3, 'movement_time_allowance': 15.0})
    cs['general_goal_checker'].update({'xy_goal_tolerance': 0.10, 'yaw_goal_tolerance': 0.15})  # pre-encaixe
    # RPP no lugar do DWB: gira no lugar quando o rumo esta errado e segue o caminho suave nos corredores
    cs['FollowPath'] = {
        'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
        'desired_linear_vel': 0.20,
        'lookahead_dist': 0.5, 'min_lookahead_dist': 0.3, 'max_lookahead_dist': 0.9, 'lookahead_time': 1.5,
        'use_velocity_scaled_lookahead_dist': False,
        'rotate_to_heading_angular_vel': 0.5, 'use_rotate_to_heading': True, 'rotate_to_heading_min_angle': 0.785,
        'max_angular_accel': 1.5,
        'transform_tolerance': 0.2,
        'min_approach_linear_velocity': 0.05, 'approach_velocity_scaling_dist': 0.6,
        'use_collision_detection': True, 'max_allowed_time_to_collision_up_to_carrot': 1.0,
        'use_regulated_linear_velocity_scaling': True, 'use_cost_regulated_linear_velocity_scaling': False,
        'regulated_linear_scaling_min_radius': 0.9, 'regulated_linear_scaling_min_speed': 0.10,
        'allow_reversing': False,                             # re so na manobra de encaixe (dias 4-6)
        'max_robot_pose_search_dist': 10.0,
    }

    for name, rng in (('local_costmap', 4.0), ('global_costmap', 6.0)):
        c = p[name][name]['ros__parameters']
        c.pop('robot_radius', None)
        c.update({'robot_base_frame': BASE, 'footprint': FOOTPRINT, 'footprint_padding': 0.02})
        c['inflation_layer'].update({'inflation_radius': 0.6, 'cost_scaling_factor': 4.0})  # prefere o meio do corredor
        c['obstacle_layer'] = {'plugin': 'nav2_costmap_2d::ObstacleLayer', 'enabled': True,
                               'observation_sources': 'scan', 'scan': costmap_scan(rng)}
        c.pop('voxel_layer', None)
    lc = p['local_costmap']['local_costmap']['ros__parameters']
    lc.update({'width': 4, 'height': 4, 'plugins': ['obstacle_layer', 'inflation_layer']})  # lidar 2D: sem voxel

    p['planner_server']['ros__parameters']['GridBased'].update({'tolerance': 0.3})

    bs = p['behavior_server']['ros__parameters']
    bs.update({'robot_base_frame': BASE, 'max_rotational_vel': W_MAX, 'min_rotational_vel': 0.3,
               'rotational_acc_lim': 1.5})

    vs = p['velocity_smoother']['ros__parameters']
    vs.update({'max_velocity': [V_MAX, 0.0, W_MAX], 'min_velocity': [-V_MAX, 0.0, -W_MAX],
               'max_accel': [1.0, 0.0, 1.5], 'max_decel': [-1.0, 0.0, -1.5]})
    return p


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'nav2_params.yaml'
    src = os.path.join(get_package_share_directory('nav2_bringup'), 'params', 'nav2_params.yaml')
    p = patch(yaml.safe_load(open(src)))
    with open(out, 'w') as f:
        f.write('# GERADO por scripts/gen_nav2_params.py (padrao do nav2_bringup + ajustes) -- edite o script\n')
        yaml.safe_dump(p, f, sort_keys=False, default_flow_style=None)
    print(f'parametros salvos em {out}')


if __name__ == '__main__':
    main()
