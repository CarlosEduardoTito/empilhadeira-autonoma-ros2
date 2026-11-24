#!/usr/bin/env python3
"""Verifica o atacarejo: compara TODOS os raios do lidar com um ray casting 2D da planta (gen_market.py)
em varias poses, checa estabilidade dos paletes e mede o fator de tempo real pelo /clock.

O robo e reposicionado com /gazebo/set_entity_state SO para esta verificacao (nao e usado na operacao).
Uso: com sim.launch.py rodando -> python3 check_market.py
"""
import math
import os
import sys
import time

import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import GetEntityState, SetEntityState
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_market as gm  # noqa: E402

LIDAR_X = 0.27   # lidar no topo do mastro, 0.27 m a frente do eixo dianteiro (ver URDF)
PI = math.pi
POSES = [  # (nome, x, y, yaw) -- uma por zona
    ('base (recebimento)', *gm.HOME),
    ('corredor 1 do estoque', -14.0, -11.3, 0.0),
    ('cruzamento do estoque', -8.6, -3.5, PI / 2),
    ('salao, corredor 1-2', 4.0, 1.0, PI / 2),
    ('salao, corredor leste', 17.8, -4.0, PI / 2),
    ('salao, frente dos caixas', 7.0, -10.0, 0.0),
]


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def boxes():
    """Retangulos (xmin, ymin, xmax, ymax) que o lidar deve enxergar (mais altos que ele)."""
    out = []
    for w in gm.WALLS:
        x, y, sx, sy = gm.wall_rect(*w[1:])
        out.append((x, y, x + sx, y + sy))
    for n, x, y, sx, sy, h, m, _ in gm.BLOCKS:
        if h > gm.LIDAR_Z:
            out.append((x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2))
    return out


def cast(ox, oy, ang, rects):
    dx, dy = math.cos(ang), math.sin(ang)
    best = math.inf
    for x0, y0, x1, y1 in rects:
        tmin, tmax = -math.inf, math.inf
        for o, d, lo, hi in ((ox, dx, x0, x1), (oy, dy, y0, y1)):
            if abs(d) < 1e-12:
                if not lo <= o <= hi:
                    break
            else:
                t0, t1 = sorted(((lo - o) / d, (hi - o) / d))
                tmin, tmax = max(tmin, t0), min(tmax, t1)
        else:
            if tmax >= max(tmin, 0.0) and tmin > 0:
                best = min(best, tmin)
    return best


def compare(g, s, rects):
    yaw = yaw_of(g.orientation)
    ox, oy = g.position.x + LIDAR_X * math.cos(yaw), g.position.y + LIDAR_X * math.sin(yaw)
    errs, missing, phantom = [], 0, 0
    for i, r in enumerate(s.ranges):
        exp = cast(ox, oy, yaw + s.angle_min + i * s.angle_increment, rects)
        exp_ok = exp < s.range_max - 0.1
        got_ok = s.range_min < r < s.range_max
        if exp_ok and got_ok:
            errs.append(abs(r - exp))
        elif exp_ok and not got_ok:
            missing += 1
        elif got_ok and not exp_ok and r < s.range_max - 0.1:
            phantom += 1
    return errs, missing, phantom


def main():
    rclpy.init()
    n = rclpy.create_node('check_market', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    st = {'gt': None, 'scan': None, 'clock': []}
    n.create_subscription(Odometry, '/ground_truth', lambda m: st.__setitem__('gt', m.pose.pose), 10)
    n.create_subscription(LaserScan, '/scan', lambda m: st.__setitem__('scan', m), 10)
    n.create_subscription(Clock, '/clock', lambda m: st['clock'].append(
        (time.time(), m.clock.sec + m.clock.nanosec * 1e-9)), qos_profile_sensor_data)
    get = n.create_client(GetEntityState, '/gazebo/get_entity_state')
    put = n.create_client(SetEntityState, '/gazebo/set_entity_state')

    def call(cli, req):
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(n, fut, timeout_sec=5)
        return fut.result()

    def entity(name):
        return call(get, GetEntityState.Request(name=name, reference_frame='world')).state.pose.position

    def wait_sim(secs):
        t0 = n.get_clock().now()
        while (n.get_clock().now() - t0).nanoseconds < secs * 1e9:
            rclpy.spin_once(n, timeout_sec=0.05)

    t0 = time.time()
    while st['gt'] is None or st['scan'] is None or not get.service_is_ready() or not put.service_is_ready():
        rclpy.spin_once(n, timeout_sec=0.2)
        if time.time() - t0 > 120:
            raise SystemExit('nao ficou pronto')

    names = [p for row in gm.PALLETS for p in row[:2]]
    p0 = {p: entity(p) for p in names}
    st['clock'].clear()
    w0 = time.time()
    while time.time() - w0 < 8.0:
        rclpy.spin_once(n, timeout_sec=0.05)
    (wa, ca), (wb, cb) = st['clock'][0], st['clock'][-1]
    rtf = (cb - ca) / (wb - wa)
    moved = max(math.dist((p0[p].x, p0[p].y, p0[p].z), (q.x, q.y, q.z)) for p, q in ((p, entity(p)) for p in names))

    rects = boxes()
    all_errs, tot_miss, tot_ph = [], 0, 0
    print('===== RAIOS DO LIDAR x PLANTA =====')
    for name, x, y, yaw in POSES:
        es = EntityState(name='forklift', reference_frame='world')
        es.pose.position.x, es.pose.position.y, es.pose.position.z = x, y, 0.02
        es.pose.orientation = Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2))
        call(put, SetEntityState.Request(state=es))
        wait_sim(2.0)
        st['scan'] = None
        while st['scan'] is None:
            rclpy.spin_once(n, timeout_sec=0.05)
        errs, miss, ph = compare(st['gt'], st['scan'], rects)
        errs.sort()
        within = sum(e < 0.05 for e in errs)
        all_errs += errs
        tot_miss += miss
        tot_ph += ph
        print(f'[{name}] {len(errs)} raios | dentro de 5 cm: {100 * within / max(1, len(errs)):.0f}% | '
              f'mediana {errs[len(errs) // 2] * 100:.1f} cm | pior {errs[-1] * 100:.1f} cm | '
              f'sem retorno: {miss} | fantasmas: {ph}', flush=True)
    all_errs.sort()
    within = sum(e < 0.05 for e in all_errs)
    print('===== RESUMO =====')
    print(f'raios comparados: {len(all_errs)} | dentro de 5 cm: {100 * within / len(all_errs):.1f}% | '
          f'pior {all_errs[-1] * 100:.1f} cm | sem retorno: {tot_miss} | fantasmas: {tot_ph}')
    print(f'maior deslocamento de palete/carga parados (antes de mover o robo): {moved * 1000:.1f} mm')
    print(f'fator de tempo real (/clock): {rtf:.2f}')


if __name__ == '__main__':
    main()
