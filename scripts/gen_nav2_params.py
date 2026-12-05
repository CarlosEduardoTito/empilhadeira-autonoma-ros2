#!/usr/bin/env python3
"""Gera config/nav2_params.yaml = padrao do Nav2 Humble (nav2_bringup) + ajustes da empilhadeira real.

Uso: python3 gen_nav2_params.py [saida.yaml]
Edite os ajustes abaixo (nao o .yaml gerado). Cada ajuste tem o motivo ao lado.
"""
import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory

# Contorno (frame base_footprint = eixo dianteiro): traseira do chassi -1.30; frente = palete PBR carregado
# (+1.60; vazio, a ponta dos garfos fica em +1.46); largura das rodas +-0.505. Um contorno so, o do pior caso.
FOOTPRINT = '[[1.60, 0.505], [1.60, -0.505], [-1.30, -0.505], [-1.30, 0.505]]'
BASE = 'base_footprint'          # o padrao do Nav2 usa base_link (no URDF ele fica na altura do eixo)
V_MAX, W_MAX = 0.6, 0.4          # m/s, rad/s: empilhadeira dentro de loja (ponta do palete a 0.7 m/s girando)
ACC_V, ACC_W = 0.4, 0.8          # abaixo do limite das rodas (3 rad/s2 = 0.54 m/s2; 1.26 rad/s2 de giro)
LIDAR_MIN, LIDAR_MAX = 0.15, 15.0
# Raio circunscrito do contorno = 1.68 m. Inflacao maior que isso faz o planejador (que trata o robo como
# ponto) preferir o meio dos corredores de 4.5 m, onde o robo consegue girar no lugar.
INFLATION = 2.0


def costmap_scan(max_range):
    return {'topic': '/scan', 'max_obstacle_height': 3.0, 'clearing': True, 'marking': True,
            'data_type': 'LaserScan', 'raytrace_max_range': max_range + 1.0, 'raytrace_min_range': 0.0,
            'obstacle_max_range': max_range, 'obstacle_min_range': 0.0}


def patch(p):
    amcl = p['amcl']['ros__parameters']
    amcl.update({
        'laser_max_range': LIDAR_MAX, 'laser_min_range': LIDAR_MIN,   # = lidar
        'alpha1': 0.1, 'alpha2': 0.1, 'alpha3': 0.1, 'alpha4': 0.1,  # odometria medida: reta 0.9%, giro < 0.5 grau
        'update_min_d': 0.2, 'update_min_a': 0.1,
        'set_initial_pose': True,                            # nasce na base = origem do mapa
        'initial_pose': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0},
    })

    p['bt_navigator']['ros__parameters']['robot_base_frame'] = BASE

    cs = p['controller_server']['ros__parameters']
    cs['progress_checker'].update({'required_movement_radius': 0.3, 'movement_time_allowance': 20.0})
    cs['general_goal_checker'].update({'xy_goal_tolerance': 0.10, 'yaw_goal_tolerance': 0.10})  # pre-encaixe
    # RPP no lugar do DWB: gira no lugar quando o rumo esta errado e segue o caminho suave nos corredores
    cs['FollowPath'] = {
        'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
        'desired_linear_vel': V_MAX,
        'lookahead_dist': 1.0, 'min_lookahead_dist': 0.6, 'max_lookahead_dist': 1.8, 'lookahead_time': 1.5,
        'use_velocity_scaled_lookahead_dist': True,
        'rotate_to_heading_angular_vel': W_MAX, 'use_rotate_to_heading': True, 'rotate_to_heading_min_angle': 0.6,
        'max_angular_accel': ACC_W,
        'transform_tolerance': 0.3,
        'min_approach_linear_velocity': 0.15, 'approach_velocity_scaling_dist': 0.6,   # era 0.05 / 1.2: rastejava o ultimo 1.2 m
        'use_collision_detection': True, 'max_allowed_time_to_collision_up_to_carrot': 1.5,
        'use_regulated_linear_velocity_scaling': True, 'use_cost_regulated_linear_velocity_scaling': False,
        'regulated_linear_scaling_min_radius': 2.0, 'regulated_linear_scaling_min_speed': 0.15,
        'allow_reversing': False,                             # re so na manobra de encaixe
        'max_robot_pose_search_dist': 10.0,
    }

    for name, rng in (('local_costmap', 8.0), ('global_costmap', LIDAR_MAX)):
        c = p[name][name]['ros__parameters']
        c.pop('robot_radius', None)
        c.update({'robot_base_frame': BASE, 'footprint': FOOTPRINT, 'footprint_padding': 0.05})
        c['inflation_layer'].update({'inflation_radius': INFLATION, 'cost_scaling_factor': 2.5})
        c['obstacle_layer'] = {'plugin': 'nav2_costmap_2d::ObstacleLayer', 'enabled': True,
                               'observation_sources': 'scan', 'scan': costmap_scan(rng)}
        c.pop('voxel_layer', None)
        # vaos de estante e docas proibidos (o lidar nao ve as longarinas): ver gen_keepout.py. Camada estatica
        # ANTES da inflacao, para ser inflada como parede (o KeepoutFilter do Humble roda depois e nao e inflado:
        # o planejador colava o caminho na borda e o corpo do robo invadia a area)
        c['keepout_layer'] = {'plugin': 'nav2_costmap_2d::StaticLayer', 'enabled': True,
                              'map_topic': '/keepout_mask', 'map_subscribe_transient_local': True}
        # use_maximum (nivel do COSTMAP no Humble; dentro da camada e ignorado): as camadas estaticas so SOMAM custo.
        # Sem isso a mascara (quase toda livre) sobrescrevia as paredes do mapa e o robo foi planejado contra a divisoria.
        c['use_maximum'] = True
    lc = p['local_costmap']['local_costmap']['ros__parameters']
    lc.update({'width': 8, 'height': 8,
               'plugins': ['keepout_layer', 'obstacle_layer', 'inflation_layer']})  # lidar 2D: sem voxel
    gc = p['global_costmap']['global_costmap']['ros__parameters']
    gc['plugins'] = ['static_layer', 'keepout_layer', 'obstacle_layer', 'inflation_layer']

    p['planner_server']['ros__parameters']['GridBased'].update({'tolerance': 0.3})

    bs = p['behavior_server']['ros__parameters']
    bs.update({'robot_base_frame': BASE, 'max_rotational_vel': W_MAX, 'min_rotational_vel': 0.15,
               'rotational_acc_lim': ACC_W})

    vs = p['velocity_smoother']['ros__parameters']
    vs.update({'max_velocity': [V_MAX, 0.0, W_MAX], 'min_velocity': [-V_MAX, 0.0, -W_MAX],
               'max_accel': [ACC_V, 0.0, ACC_W], 'max_decel': [-ACC_V, 0.0, -ACC_W]})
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
