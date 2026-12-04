#!/usr/bin/env python3
"""Pessoas andando no atacarejo: actors animados do Gazebo (walk.dae) + um corpo invisivel com colisao por pessoa.

Os lidars sao do tipo "ray" (por colisao) e nao enxergam actors; o plugin libpeople_bodies.so (src/people_bodies.cpp)
move <nome>_corpo (2 pernas + tronco) para a pose do actor a cada passo. O corpo usa collide_without_contact: os
lidars o veem, mas ele nao empurra o robo nem os paletes (as pessoas seguem um roteiro fixo e nao desviam).

As rotas foram escolhidas sobre o caminho da missao (P3 -> drop_2, P1 -> drop_1, P6 -> drop_3, volta a base):
travessias dos corredores que o robo usa, uma pessoa andando ao lado do caminho e uma que para no corredor.
Usado por gen_market.py --pessoas. Verificacao: python3 gen_people.py --check (rotas longe de paredes e estantes).
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

WALK_V = 1.1     # m/s (passo normal)
TURN_S = 0.8     # s para virar no lugar
R_BODY = 0.20    # raio usado na verificacao das rotas

# (nome, [(x, y, pausa em s ao chegar), ...]) -- vai pelos pontos e volta pelo mesmo caminho, em laco
ROUTES = [
    ('pessoa_1', [(-12.5, 2.0, 4), (-7.0, 2.0, 4)]),          # cruza o corredor oeste (recebimento <-> estoque)
    ('pessoa_2', [(-14.0, -9.6, 6), (-14.0, -12.9, 6)]),      # cruza o corredor do estoque (caminho ate o pallet_3)
    ('pessoa_3', [(2.2, -6.0, 5), (5.7, -6.0, 5)]),           # cruza o corredor 1 do salao
    ('pessoa_4', [(5.6, 0.5, 3), (5.6, 9.5, 3)]),             # anda ao lado do caminho no corredor 1 (~1 m do robo)
    ('pessoa_5', [(7.4, 0.2, 4), (7.4, 3.5, 4)]),             # cruza a passagem entre row2s e row2n
    ('pessoa_6', [(12.8, -6.0, 5), (10.9, 1.0, 25)]),         # vai ate o meio do corredor 2 e fica parada 25 s
]


def trajectory(pts):
    """Waypoints (t, x, y, yaw) de ida e volta, com pausa e giro no lugar em cada ponta/canto."""
    path = pts + pts[-2:0:-1] if len(pts) > 2 else pts
    n = len(path)
    out, t = [], 0.0
    yaw = math.atan2(path[1][1] - path[0][1], path[1][0] - path[0][0])
    out.append((t, path[0][0], path[0][1], yaw))
    for i in range(n):
        a, b = path[i], path[(i + 1) % n]
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        if i > 0 or out[-1][3] != yaw:
            t += TURN_S
            out.append((t, a[0], a[1], yaw))
        t += math.hypot(b[0] - a[0], b[1] - a[1]) / WALK_V
        out.append((t, b[0], b[1], yaw))
        if b[2]:
            t += b[2]
            out.append((t, b[0], b[1], yaw))
    nxt = math.atan2(path[1][1] - path[0][1], path[1][0] - path[0][0])
    t += TURN_S
    out.append((t, path[0][0], path[0][1], nxt))   # fecha o laco olhando para o 1o trecho
    return out


def actor(name, pts):
    wps = ''.join(f'\n          <waypoint><time>{t:.2f}</time><pose>{x:.3f} {y:.3f} 0 0 0 {yaw:.4f}</pose></waypoint>'
                  for t, x, y, yaw in trajectory(pts))
    return f"""
    <actor name="{name}">
      <skin><filename>walk.dae</filename><scale>1.0</scale></skin>
      <animation name="walking"><filename>walk.dae</filename><scale>1.0</scale><interpolate_x>true</interpolate_x></animation>
      <script><loop>true</loop><auto_start>true</auto_start>
        <trajectory id="0" type="walking" tension="1">{wps}
        </trajectory>
      </script>
    </actor>"""


def body(name, x, y):
    nc = '<surface><contact><collide_without_contact>true</collide_without_contact></contact></surface>'
    legs = ''.join(f'<collision name="perna_{s}"><pose>0 {dy} 0.45 0 0 0</pose><geometry><cylinder><radius>0.07</radius>'
                   f'<length>0.9</length></cylinder></geometry>{nc}</collision>' for s, dy in (('e', 0.1), ('d', -0.1)))
    return f"""
    <model name="{name}_corpo"><static>true</static><pose>{x} {y} 0 0 0 0</pose><link name="l">{legs}
      <collision name="tronco"><pose>0 0 1.25 0 0 0</pose><geometry><box><size>0.25 0.42 0.7</size></box></geometry>{nc}</collision>
    </link></model>"""


def sdf():
    out = '\n    <plugin name="people_bodies" filename="libpeople_bodies.so"/>'
    for name, pts in ROUTES:
        out += body(name, pts[0][0], pts[0][1]) + actor(name, pts)
    return out


def check():
    import gen_market as gm
    rects = gm.obstacle_rects()
    ok = True
    for name, pts in ROUTES:
        worst = (99.0, '')
        for a, b in zip(pts, pts[1:]):
            k = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.05))
            for i in range(k + 1):
                x, y = a[0] + (b[0] - a[0]) * i / k, a[1] + (b[1] - a[1]) * i / k
                worst = min(worst, gm.circle_clear(x, y, R_BODY, rects))
        per = trajectory(pts)[-1][0]
        good = worst[0] >= 0.15
        ok &= good
        print(f'{name}: folga minima {worst[0]:.2f} m ({worst[1]}), ciclo {per:.0f} s {"OK" if good else "PERTO DEMAIS"}')
    return ok


if __name__ == '__main__':
    if '--check' in sys.argv:
        sys.exit(0 if check() else 1)
    print(sdf())
