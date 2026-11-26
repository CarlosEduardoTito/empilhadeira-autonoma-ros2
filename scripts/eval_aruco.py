#!/usr/bin/env python3
"""Precisao do detector ArUco: poe o robo em poses de aproximacao e compara a pose medida pela camera
(TF base_footprint -> aruco_<id>) com a pose real do marcador (planta + /gazebo/get_entity_state).

O robo e reposicionado com /gazebo/set_entity_state SO para este teste.
Uso: com sim.launch.py rodando (detector incluso) -> python3 eval_aruco.py
"""
import json
import math
import os
import sys
import time

import rclpy
import tf2_ros
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import GetEntityState, SetEntityState
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_market as gm  # noqa: E402
import pallet_models as pm  # noqa: E402

PI = math.pi
TARGETS = ['pallet_1', 'pallet_3', 'pallet_6', 'drop_2', 'drop_3']
# (recuo m, deslocamento lateral m, erro de rumo graus) em relacao a pose de pre-encaixe
OFFSETS = [(0.0, 0.0, 0), (1.0, 0.0, 0), (2.0, 0.0, 0), (1.0, 0.3, 0), (1.0, -0.3, 10), (0.0, 0.0, -10)]
VALID_IDS = set(gm.MARKER_ID.values())


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + PI) % (2 * PI) - PI


def main():
    rclpy.init()
    n = rclpy.create_node('eval_aruco', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    st = {'gt': None, 'det': None}
    n.create_subscription(Odometry, '/ground_truth', lambda m: st.__setitem__('gt', m.pose.pose), 10)
    n.create_subscription(String, '/aruco/detections', lambda m: st.__setitem__('det', json.loads(m.data)), 10)
    get = n.create_client(GetEntityState, '/gazebo/get_entity_state')
    put = n.create_client(SetEntityState, '/gazebo/set_entity_state')
    buf = tf2_ros.Buffer()
    tfl = tf2_ros.TransformListener(buf, n)  # noqa: F841

    def call(cli, req):
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(n, fut, timeout_sec=5)
        return fut.result()

    def now():
        return n.get_clock().now().nanoseconds * 1e-9

    def wait_sim(secs):
        t0 = now()
        while now() - t0 < secs:
            rclpy.spin_once(n, timeout_sec=0.05)

    t0 = time.time()
    while st['gt'] is None or not get.service_is_ready() or not put.service_is_ready():
        rclpy.spin_once(n, timeout_sec=0.2)
        if time.time() - t0 > 120:
            raise SystemExit('nao ficou pronto')
    wait_sim(3.0)

    def truth(target, rx, ry):
        """(x, y, z, yaw da normal) do marcador no MUNDO, a face voltada para o robo."""
        if target in gm.DROPS:
            sn = gm.DROPS[target]
            return (*gm.LABELS[sn], gm.MARKER_ID[sn])
        ln = 'load_' + target.split('_')[1]
        s = call(get, GetEntityState.Request(name=ln, reference_frame='world')).state.pose
        lyaw = yaw_of(s.orientation)
        best = None
        for a in (0.0, PI):
            ny = lyaw + a
            px = s.position.x + math.cos(ny) * (pm.LOAD_X / 2 + 0.0015)
            py = s.position.y + math.sin(ny) * (pm.LOAD_X / 2 + 0.0015)
            facing = math.cos(ny) * (rx - px) + math.sin(ny) * (ry - py)
            if best is None or facing > best[0]:
                best = (facing, px, py, s.position.z + pm.MARKER_Z, ny)
        return (*best[1:], gm.MARKER_ID[target])

    rows, false_ids = [], set()
    for target in TARGETS:
        if target in gm.DROPS:
            x, y, yaw = gm.SLOTS[gm.DROPS[target]]
        else:
            x, y, yaw = next(p[2:5] for p in gm.PALLETS if p[0] == target)
        px, py, ay = gm.pre_pick(x, y, yaw)
        for back, lat, dyaw in OFFSETS:
            rx = px - back * math.cos(ay) - lat * math.sin(ay)
            ry = py - back * math.sin(ay) + lat * math.cos(ay)
            ryaw = ay + math.radians(dyaw)
            es = EntityState(name='forklift', reference_frame='world')
            es.pose.position.x, es.pose.position.y, es.pose.position.z = rx, ry, 0.02
            es.pose.orientation = Quaternion(z=math.sin(ryaw / 2), w=math.cos(ryaw / 2))
            call(put, SetEntityState.Request(state=es))
            t_set = now()
            wait_sim(2.5)
            g = st['gt']
            gx, gy, gyaw = g.position.x, g.position.y, yaw_of(g.orientation)
            tx, ty, tz, tyaw, mid = truth(target, gx, gy)
            c, s = math.cos(gyaw), math.sin(gyaw)
            ex, ey = c * (tx - gx) + s * (ty - gy), -s * (tx - gx) + c * (ty - gy)   # verdade no frame do robo
            eyaw = wrap(tyaw - gyaw)
            dist = math.hypot(ex, ey)
            seen = [d['id'] for d in (st['det'] or [])]
            false_ids |= {i for i in seen if i not in VALID_IDS}
            label = f'{target:8s} recuo {back:.1f} lat {lat:+.1f} rumo {dyaw:+3d}'
            try:
                tr = buf.lookup_transform('base_footprint', f'aruco_{mid}', rclpy.time.Time())
                stamp = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
                if stamp < t_set + 0.5:
                    raise tf2_ros.TransformException('deteccao antiga')
            except tf2_ros.TransformException:
                rows.append((target, None))
                print(f'[{label}] marcador {mid} a {dist:.2f} m: NAO DETECTADO (vistos: {seen})', flush=True)
                continue
            t, q = tr.transform.translation, tr.transform.rotation
            # normal do marcador = eixo z do frame aruco, no frame do robo
            nx = 2 * (q.x * q.z + q.w * q.y)
            ny = 2 * (q.y * q.z - q.w * q.x)
            myaw = math.atan2(ny, nx)
            e_pos = math.dist((t.x, t.y, t.z), (ex, ey, tz))
            e_lat = abs(-math.sin(eyaw) * (t.x - ex) + math.cos(eyaw) * (t.y - ey))
            e_yaw = math.degrees(wrap(myaw - eyaw))
            rows.append((target, (e_pos, e_lat, e_yaw, dist)))
            print(f'[{label}] id {mid} a {dist:.2f} m: erro {e_pos * 100:4.1f} cm (lateral {e_lat * 100:4.1f} cm), '
                  f'rumo {e_yaw:+5.1f} graus | vistos {sorted(seen)}', flush=True)

    ok = [r for _, r in rows if r]
    print('\n===== RESUMO =====')
    print(f'detectados: {len(ok)}/{len(rows)} poses | ids invalidos (falsos positivos): {sorted(false_ids) or "nenhum"}')
    if ok:
        for lo, hi in ((0, 2.5), (2.5, 9)):
            sub = [r for r in ok if lo <= r[3] < hi]
            if sub:
                print(f'distancia {lo}-{hi} m ({len(sub)}): erro de posicao medio {sum(r[0] for r in sub) / len(sub) * 100:.1f} cm '
                      f'(pior {max(r[0] for r in sub) * 100:.1f}), lateral pior {max(r[1] for r in sub) * 100:.1f} cm, '
                      f'rumo medio |{sum(abs(r[2]) for r in sub) / len(sub):.1f}| graus (pior {max(abs(r[2]) for r in sub):.1f})')


if __name__ == '__main__':
    main()
