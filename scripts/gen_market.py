#!/usr/bin/env python3
"""Gera worlds/market.world: atacarejo 20 x 15 m (recebimento, estoque, salao de vendas).

Uso: python3 gen_market.py [saida.world] [--png planta.png]
Edite as listas abaixo (nao o .world). Metros, origem no centro; x para leste, y para norte.

Escala: a empilhadeira (~0.78 m) e ~1:3.5 de uma real, entao os corredores sao "largos" (>= 1.5 m):
girando no lugar com palete ela varre um circulo de ~0.5 m de raio.

Regra do lidar (a 0.59 m do chao): todo obstaculo FIXO tem >= 0.8 m, senao fica invisivel
para o mapa e para o Nav2. Por isso os caixas tem altura exagerada (0.8 m) para a escala.
Paletes/cargas (~0.25 m) continuam invisiveis de proposito: nao entram no mapa estatico.
"""
import sys

from gen_warehouse import MAT, load, pallet, static_box

XMAX, YMAX = 10.0, 7.5
H = 1.5    # paredes, gondolas e estantes
T = 0.15   # espessura das paredes
PART_X = -2.5  # parede entre estoque/recebimento (oeste) e salao de vendas (leste)

WALLS = [  # (nome, x1, y1, x2, y2)
    ('wall_s', -XMAX, -YMAX, XMAX, -YMAX),
    ('wall_n', -XMAX, YMAX, XMAX, YMAX),
    ('wall_w', -XMAX, -YMAX, -XMAX, YMAX),
    ('wall_e', XMAX, -YMAX, XMAX, YMAX),
    # divisoria com 2 passagens: y [-2, 0] (estoque) e y [3, 5] (recebimento)
    ('part_1', PART_X, -YMAX, PART_X, -2.0),
    ('part_2', PART_X, 0.0, PART_X, 3.0),
    ('part_3', PART_X, 5.0, PART_X, YMAX),
    # batentes entre as docas (saem da parede oeste)
    ('dock_stub_1', -XMAX, 4.95, -9.4, 4.95),
    ('dock_stub_2', -XMAX, 2.65, -9.4, 2.65),
]

# (nome, cx, cy, sx, sy, altura, material, zona)
BLOCKS = [
    # estoque: estantes porta-palete ao longo de x
    ('rack_A', -6.3, -0.8, 4.2, 0.5, H, 'Gazebo/DarkGrey', 'estoque'),
    ('rack_B', -6.3, -3.0, 4.2, 0.5, H, 'Gazebo/DarkGrey', 'estoque'),
    ('rack_C', -6.3, -5.2, 4.2, 0.5, H, 'Gazebo/DarkGrey', 'estoque'),
    ('rack_D', -6.3, -7.2, 4.2, 0.5, H, 'Gazebo/DarkGrey', 'estoque'),
    # salao: gondolas ao longo de y, com cortes em alturas diferentes (quebra a repeticao p/ o SLAM)
    ('gondola_1', 0.0, 0.5, 0.6, 8.0, H, 'Gazebo/White', 'salao'),
    ('gondola_2a', 2.2, -1.6, 0.6, 3.8, H, 'Gazebo/White', 'salao'),
    ('gondola_2b', 2.2, 3.1, 0.6, 2.8, H, 'Gazebo/White', 'salao'),
    ('gondola_3a', 4.4, -2.6, 0.6, 1.8, H, 'Gazebo/White', 'salao'),
    ('gondola_3b', 4.4, 2.1, 0.6, 4.8, H, 'Gazebo/White', 'salao'),
    ('gondola_4', 6.6, 1.0, 0.6, 7.0, H, 'Gazebo/White', 'salao'),
    # estante porta-palete na parede leste e camara fria no canto SE
    ('rack_east', 9.6, 1.0, 0.6, 10.0, H, 'Gazebo/DarkGrey', 'salao'),
    ('cold_room', 8.6, -6.2, 2.6, 2.4, H, 'Gazebo/Grey', 'salao'),
    # caixas (altura exagerada para o lidar ver)
    ('checkout_1', 0.8, -5.8, 0.3, 1.2, 0.8, 'Gazebo/Black', 'salao'),
    ('checkout_2', 2.3, -5.8, 0.3, 1.2, 0.8, 'Gazebo/Black', 'salao'),
    ('checkout_3', 3.8, -5.8, 0.3, 1.2, 0.8, 'Gazebo/Black', 'salao'),
    ('checkout_4', 5.3, -5.8, 0.3, 1.2, 0.8, 'Gazebo/Black', 'salao'),
    # pilares
    ('column_1', -6.0, 1.3, 0.3, 0.3, H, 'Gazebo/Grey', 'recebimento'),
    ('column_2', 1.1, 6.0, 0.3, 0.3, H, 'Gazebo/Grey', 'salao'),
    ('column_3', 5.5, 6.0, 0.3, 0.3, H, 'Gazebo/Grey', 'salao'),
]

# Marcas no chao (so visuais): (nome, x, y, sx, sy, material)
MARKS = [
    ('dock_1', -9.4, 6.1, 0.8, 0.8, 'Gazebo/Green'),
    ('dock_2', -9.4, 3.8, 0.8, 0.8, 'Gazebo/Green'),
    ('drop_1', 0.0, -3.9, 0.6, 0.6, 'Gazebo/Blue'),   # pontas de gondola (entrega no salao)
    ('drop_2', 2.2, -3.9, 0.6, 0.6, 'Gazebo/Blue'),
    ('drop_3', 4.4, -3.9, 0.6, 0.6, 'Gazebo/Blue'),
    ('home', -5.0, 5.5, 0.9, 0.5, 'Gazebo/Yellow'),   # base da empilhadeira
]

# (palete, carga, x, y, yaw, cor) -- yaw 0: garfos entram na direcao x; 1.5708: direcao y
PALLETS = [
    ('pallet_1', 'load_1', -9.4, 6.1, 0.0, 'Gazebo/Red'),        # doca 1
    ('pallet_2', 'load_2', -9.4, 3.8, 0.0, 'Gazebo/Purple'),     # doca 2
    ('pallet_3', 'load_3', -7.0, -2.58, 1.5708, 'Gazebo/Orange'),  # estoque, face norte rack_B
    ('pallet_4', 'load_4', -5.5, -4.78, 1.5708, 'Gazebo/Turquoise'),  # estoque, face norte rack_C
    ('pallet_5', 'load_5', 9.13, 3.0, 0.0, 'Gazebo/Blue'),       # salao, frente da rack_east
]

HOME = (-5.0, 5.5, 0.0)  # pose inicial padrao (x, y, yaw)


def wall(name, x1, y1, x2, y2):
    sx = abs(x2 - x1) + T if x1 != x2 else T
    sy = abs(y2 - y1) + T if y1 != y2 else T
    return static_box(name, (x1 + x2) / 2, (y1 + y2) / 2, sx, sy, H, 'Gazebo/Grey')


def wall_rect(x1, y1, x2, y2):
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    sx = abs(x2 - x1) + T if x1 != x2 else T
    sy = abs(y2 - y1) + T if y1 != y2 else T
    return cx - sx / 2, cy - sy / 2, sx, sy


def write_world(out):
    body = ''.join(wall(*w) for w in WALLS)
    body += ''.join(static_box(n, x, y, sx, sy, h, m) for n, x, y, sx, sy, h, m, _ in BLOCKS)
    body += ''.join(static_box(n, x, y, sx, sy, 0.002, m, collision=False, z=0.001)
                    for n, x, y, sx, sy, m in MARKS)
    for pn, ln, x, y, yaw, mat in PALLETS:
        body += pallet(pn, x, y, yaw) + load(ln, x, y, yaw, mat)
    world = f"""<?xml version="1.0"?>
<!-- GERADO por scripts/gen_market.py -- edite o script, nao este arquivo -->
<sdf version="1.6">
  <world name="market">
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
    <gui><camera name="user_camera"><pose>0 -17 17 0 0.8 1.5708</pose></camera></gui>{body}
  </world>
</sdf>
"""
    with open(out, 'w') as f:
        f.write(world)
    print(f'mundo salvo em {out}: {len(BLOCKS)} blocos, {len(MARKS)} marcas, {len(PALLETS)} paletes')


def write_png(out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    fig, ax = plt.subplots(figsize=(12, 9.6), dpi=110)
    ax.add_patch(Rectangle((-XMAX, -YMAX), 2 * XMAX, 2 * YMAX, color='#f4f1ea', zorder=0))
    ax.add_patch(Rectangle((-XMAX, -YMAX), PART_X + XMAX, 2 * YMAX, color='#e8eef4', zorder=0))
    for w in WALLS:
        x, y, sx, sy = wall_rect(*w[1:])
        ax.add_patch(Rectangle((x, y), sx, sy, color='#555555', zorder=3))
    colors = {'Gazebo/DarkGrey': '#6b6b6b', 'Gazebo/White': '#c9d6e3', 'Gazebo/Grey': '#9a9a9a',
              'Gazebo/Black': '#222222'}
    for n, x, y, sx, sy, h, m, _ in BLOCKS:
        ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, color=colors[m], ec='#333', lw=0.6, zorder=2))
    mark_c = {'Gazebo/Green': '#4caf50', 'Gazebo/Blue': '#42a5f5', 'Gazebo/Yellow': '#fdd835'}
    for n, x, y, sx, sy, m in MARKS:
        ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, color=mark_c[m], alpha=0.45, zorder=1))
        ax.text(x, y - sy / 2 - 0.25, n, ha='center', va='top', fontsize=7, zorder=5)
    load_c = {'Gazebo/Red': '#e53935', 'Gazebo/Purple': '#8e24aa', 'Gazebo/Orange': '#fb8c00',
              'Gazebo/Turquoise': '#26a69a', 'Gazebo/Blue': '#1e88e5'}
    for pn, ln, x, y, yaw, m in PALLETS:
        ax.add_patch(Rectangle((x - 0.15, y - 0.15), 0.3, 0.3, color='#a1887f', zorder=4))
        ax.add_patch(Rectangle((x - 0.12, y - 0.12), 0.24, 0.24, color=load_c[m], zorder=4))
        ax.text(x, y + 0.25, pn.replace('pallet_', 'P'), ha='center', fontsize=8, weight='bold', zorder=5)
    hx, hy, _ = HOME
    ax.add_patch(Rectangle((hx - 0.30, hy - 0.17), 0.78, 0.34, color='#ff9800', ec='k', zorder=4))
    for txt, x, y in (('RECEBIMENTO', -6.2, 7.0), ('ESTOQUE', -6.3, -1.6), ('SALAO DE VENDAS', 3.3, 7.0),
                      ('caixas', 3.0, -6.8), ('camara\nfria', 8.6, -6.2), ('estante\nporta-palete', 8.4, 6.6)):
        ax.text(x, y, txt, ha='center', va='center', fontsize=10, weight='bold', color='#333', zorder=6)
    ax.annotate('', xy=(-1.5, 4.0), xytext=(-3.5, 4.0), arrowprops=dict(arrowstyle='<->', color='#333'))
    ax.annotate('', xy=(-1.5, -1.0), xytext=(-3.5, -1.0), arrowprops=dict(arrowstyle='<->', color='#333'))
    ax.set_xlim(-XMAX - 0.5, XMAX + 0.5)
    ax.set_ylim(-YMAX - 0.5, YMAX + 0.5)
    ax.set_aspect('equal')
    ax.set_xticks(range(-10, 11, 2))
    ax.set_yticks(range(-7, 8, 1))
    ax.grid(True, alpha=0.25, zorder=0)
    ax.set_title('Atacarejo 20 x 15 m (planta) - empilhadeira em laranja na base; P1..P5 = paletes com carga')
    fig.tight_layout()
    fig.savefig(out)
    print(f'planta salva em {out}')


def main():
    args = sys.argv[1:]
    png = None
    if '--png' in args:
        i = args.index('--png')
        png = args[i + 1]
        del args[i:i + 2]
    write_world(args[0] if args else 'market.world')
    if png:
        write_png(png)


if __name__ == '__main__':
    main()
