#!/usr/bin/env python3
"""Verifica o atacarejo: compara TODOS os raios do lidar com um ray casting 2D da planta (gen_market.py),
checa estabilidade dos paletes e mede o fator de tempo real pelo /clock.

Uso: com sim.launch.py rodando -> python3 check_market.py
"""
import math
import os
import sys
import time

import rclpy
from gazebo_msgs.srv import GetEntityState
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_market as gm  # noqa: E402

LIDAR_X, LIDAR_Z = 0.12, 0.59


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def boxes():
    """Retangulos (xmin, ymin, xmax, ymax) que o lidar deve enxergar (mais altos que ele)."""
    out = []
    for w in gm.WALLS:
        x, y, sx, sy = gm.wall_rect(*w[1:])
        out.append((x, y, x + sx, y + sy))
    for n, x, y, sx, sy, h, m, _ in gm.BLOCKS:
        if h > LIDAR_Z:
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


def main():
    rclpy.init()
    n = rclpy.create_node('check_market', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    st = {'gt': None, 'scan': None, 'clock': []}
    n.create_subscription(Odometry, '/ground_truth', lambda m: st.__setitem__('gt', m.pose.pose), 10)
    n.create_subscription(LaserScan, '/scan', lambda m: st.__setitem__('scan', m), 10)
    n.create_subscription(Clock, '/clock', lambda m: st['clock'].append(
        (time.time(), m.clock.sec + m.clock.nanosec * 1e-9)), qos_profile_sensor_data)
    cli = n.create_client(GetEntityState, '/gazebo/get_entity_state')

    def entity(name):
        fut = cli.call_async(GetEntityState.Request(name=name, reference_frame='world'))
        rclpy.spin_until_future_complete(n, fut, timeout_sec=5)
        return fut.result().state.pose.position

    t0 = time.time()
    while st['gt'] is None or st['scan'] is None or not cli.service_is_ready():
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

    g, s = st['gt'], st['scan']
    yaw = yaw_of(g.orientation)
    ox, oy = g.position.x + LIDAR_X * math.cos(yaw), g.position.y + LIDAR_X * math.sin(yaw)
    rects = boxes()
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
    errs.sort()
    within = sum(e < 0.05 for e in errs)
    print('===== RESUMO =====')
    print(f'robo em x={g.position.x:.2f} y={g.position.y:.2f} yaw={math.degrees(yaw):.1f} graus')
    print(f'raios comparados: {len(errs)} | dentro de 5 cm: {within} ({100 * within / max(1, len(errs)):.0f}%) | '
          f'mediana {errs[len(errs) // 2] * 100:.1f} cm | pior {errs[-1] * 100:.1f} cm')
    print(f'raios sem retorno onde a planta tem obstaculo: {missing} | retornos onde a planta nao tem nada: {phantom}')
    print(f'maior deslocamento de palete/carga parados: {moved * 1000:.1f} mm')
    print(f'fator de tempo real (/clock): {rtf:.2f}')


if __name__ == '__main__':
    main()
