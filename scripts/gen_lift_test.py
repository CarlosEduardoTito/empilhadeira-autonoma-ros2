#!/usr/bin/env python3
"""Gera worlds/lift_test.world: chao vazio, um palete PBR com carga na frente da empilhadeira.

Uso: python3 gen_lift_test.py [saida.world] [massa_da_carga_kg]
O robo nasce na origem olhando para +x; a ponta dos garfos fica em x=1.46 m.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pallet_models as pm  # noqa: E402

FORK_TIP_X = 1.46   # ponta dos garfos com o robo na origem (ver URDF)
GAP = 0.15          # distancia entre a ponta dos garfos e a face do palete no inicio
PALLET_CX = FORK_TIP_X + GAP + pm.PALLET_X / 2


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'lift_test.world'
    mass = float(sys.argv[2]) if len(sys.argv) > 2 else 500.0
    body = pm.pallet('pallet', PALLET_CX, 0.0, 0.0) + pm.load('load', PALLET_CX, 0.0, 0.0, 'Gazebo/Blue', mass)
    world = f"""<?xml version="1.0"?>
<!-- GERADO por scripts/gen_lift_test.py -- edite o script, nao este arquivo -->
<sdf version="1.6">
  <world name="lift_test">
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_update_rate>1000</real_time_update_rate>
      <ode><solver><iters>100</iters></solver></ode>
    </physics>
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>
    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros><namespace>/gazebo</namespace></ros>
      <update_rate>20</update_rate>
    </plugin>
    <gui><camera name="user_camera"><pose>1.2 -6.5 2.6 0 0.3 1.5708</pose></camera></gui>{body}
  </world>
</sdf>
"""
    with open(out, 'w') as f:
        f.write(world)
    print(f'mundo salvo em {out}: palete PBR em x={PALLET_CX:.2f}, carga {mass:.0f} kg')


if __name__ == '__main__':
    main()
