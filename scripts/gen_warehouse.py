#!/usr/bin/env python3
"""Gera worlds/warehouse.world: armazem 8x6 m com 3 estantes, 2 docas e 3 paletes com carga.

Uso: python3 gen_warehouse.py [saida.world]
Edite as listas abaixo (nao o .world). Coordenadas em metros, origem no centro do armazem.

Decisoes:
- Paredes/estantes com 1.0 m de altura: o lidar fica a ~0.59 m (topo do mastro) e as enxerga.
- Paletes+carga tem ~0.25 m de altura: o lidar NAO os ve. Bom para o mapa (objetos moveis nao
  entram no mapa estatico), ruim para desvio de obstaculos (o Nav2 nao ve palete no chao).
- Corredores >= 1.35 m: a empilhadeira girando no lugar com palete varre um circulo de ~0.5 m de raio.
- Todo palete/carga tem allow_auto_disable=false (sem isso o ODE congela o corpo parado).
"""
import math
import sys

H = 1.0   # altura de paredes e estantes
T = 0.1   # espessura das paredes
XMAX, YMAX = 4.0, 3.0

WALLS = [  # (nome, x1, y1, x2, y2)
    ('wall_s', -XMAX, -YMAX, XMAX, -YMAX),
    ('wall_n', -XMAX, YMAX, XMAX, YMAX),
    ('wall_w', -XMAX, -YMAX, -XMAX, YMAX),
    ('wall_e', XMAX, -YMAX, XMAX, YMAX),
]

RACKS = [  # (nome, cx, cy, sx, sy) -- estantes como blocos solidos
    ('rack_1', 0.8, 1.6, 3.6, 0.4),
    ('rack_2', 0.8, -0.6, 3.6, 0.4),
    ('rack_3', 0.8, -2.75, 3.6, 0.4),
]

COLUMNS = [  # (nome, x, y) -- pilares 0.2x0.2: quebram a simetria para o AMCL
    ('column_1', -2.0, 2.0),
    ('column_2', -2.0, -2.0),
]

DOCKS = [  # (nome, x, y, material) -- marcas no chao, so visuais (sem colisao)
    ('dock_A', -3.4, 1.2, 'Gazebo/Green'),
    ('dock_B', -3.4, -1.2, 'Gazebo/Blue'),
]

# (palete, carga, x, y, yaw, cor da carga) -- yaw pi/2: garfos entram na direcao y (de frente p/ estante)
PALLETS = [
    ('pallet_1', 'load_1', 0.0, 1.23, math.pi / 2, 'Gazebo/Red'),      # face sul da rack_1
    ('pallet_2', 'load_2', 1.6, -0.23, math.pi / 2, 'Gazebo/Purple'),  # face norte da rack_2
    ('pallet_3', 'load_3', 0.4, -2.38, math.pi / 2, 'Gazebo/Orange'),  # face norte da rack_3
]

MAT = '<material><script><uri>file://media/materials/scripts/gazebo.material</uri><name>{}</name></script></material>'
CONTACT = ('<contact><ode><kp>1000000</kp><kd>100</kd><min_depth>0.001</min_depth>'
           '<max_vel>0.1</max_vel></ode></contact>')


def static_box(name, x, y, sx, sy, sz, material, collision=True, z=None):
    z = sz / 2 if z is None else z
    col = f'<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>' if collision else ''
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {z} 0 0 0</pose>
      <link name="link">
        {col}
        <visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>{MAT.format(material)}</visual>
      </link>
    </model>"""


def wall(name, x1, y1, x2, y2):
    sx = abs(x2 - x1) + T if x1 != x2 else T
    sy = abs(y2 - y1) + T if y1 != y2 else T
    return static_box(name, (x1 + x2) / 2, (y1 + y2) / 2, sx, sy, H, 'Gazebo/Grey')


def pallet(name, x, y, yaw):
    """Palete 30x30 cm identico ao do teste de fisica (lift_test.world)."""
    wood = MAT.format('Gazebo/Wood')
    parts = [('deck', 0, 0.06, '0.30 0.30 0.02')] + [
        (f'runner_{k}', dy, 0.025, '0.30 0.04 0.05') for k, dy in (('l', 0.13), ('c', 0.0), ('r', -0.13))]
    geo = ''
    for pname, dy, z, size in parts:
        surf = (f'<surface><friction><ode><mu>0.5</mu><mu2>0.5</mu2></ode></friction>{CONTACT}</surface>'
                if pname == 'deck' else '')
        geo += (f'\n        <collision name="{pname}"><pose>0 {dy} {z} 0 0 0</pose>'
                f'<geometry><box><size>{size}</size></box></geometry>{surf}</collision>'
                f'\n        <visual name="{pname}"><pose>0 {dy} {z} 0 0 0</pose>'
                f'<geometry><box><size>{size}</size></box></geometry>{wood}</visual>')
    return f"""
    <model name="{name}">
      <allow_auto_disable>false</allow_auto_disable>
      <pose>{x} {y} 0 0 0 {yaw:.6f}</pose>
      <link name="link">
        <inertial>
          <pose>0 0 0.04 0 0 0</pose>
          <mass>0.5</mass>
          <inertia><ixx>0.0040</ixx><iyy>0.0040</iyy><izz>0.0075</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>{geo}
      </link>
    </model>"""


def load(name, x, y, yaw, material):
    return f"""
    <model name="{name}">
      <allow_auto_disable>false</allow_auto_disable>
      <pose>{x} {y} 0.16 0 0 {yaw:.6f}</pose>
      <link name="link">
        <inertial>
          <mass>1.5</mass>
          <inertia><ixx>0.0113</ixx><iyy>0.0113</iyy><izz>0.0144</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <collision name="c"><geometry><box><size>0.24 0.24 0.18</size></box></geometry>
          <surface><friction><ode><mu>0.6</mu><mu2>0.6</mu2></ode></friction>{CONTACT}</surface>
        </collision>
        <visual name="v"><geometry><box><size>0.24 0.24 0.18</size></box></geometry>{MAT.format(material)}</visual>
      </link>
    </model>"""


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'warehouse.world'
    body = ''.join(wall(*w) for w in WALLS)
    body += ''.join(static_box(n, x, y, sx, sy, H, 'Gazebo/DarkGrey') for n, x, y, sx, sy in RACKS)
    body += ''.join(static_box(n, x, y, 0.2, 0.2, H, 'Gazebo/Grey') for n, x, y in COLUMNS)
    body += ''.join(static_box(n, x, y, 0.6, 0.6, 0.002, m, collision=False, z=0.001) for n, x, y, m in DOCKS)
    for pn, ln, x, y, yaw, mat in PALLETS:
        body += pallet(pn, x, y, yaw) + load(ln, x, y, yaw, mat)
    world = f"""<?xml version="1.0"?>
<!-- GERADO por scripts/gen_warehouse.py -- edite o script, nao este arquivo -->
<sdf version="1.6">
  <world name="warehouse">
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
    <gui><camera name="user_camera"><pose>0 -8 9 0 0.85 1.5708</pose></camera></gui>{body}
  </world>
</sdf>
"""
    with open(out, 'w') as f:
        f.write(world)
    print(f'mundo salvo em {out}: {len(RACKS)} estantes, {len(DOCKS)} docas, {len(PALLETS)} paletes')


if __name__ == '__main__':
    main()
