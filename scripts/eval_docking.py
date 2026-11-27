#!/usr/bin/env python3
"""Teste do encaixe: pegar um palete pelo marcador e guarda-lo no vao vizinho pela etiqueta de endereco.

Por cenario: robo posto (set_entity_state, SO no teste) na pose de aproximacao com erro proposital
(lateral, rumo); docking.py faz o resto usando so camera + odometria. A posicao real mede:
  pegar  : palete empurrado antes de levantar, quanto subiu, desalinhamento palete x garfos
  guardar: erro do palete em relacao ao centro do vao (lateral, profundidade, rumo), se ficou no chao
Uso: com sim.launch.py rodando -> python3 eval_docking.py
  DOCK_SCENARIOS=pallet_6,pallet_3  roda so esses paletes (para dividir o teste em simulacoes paralelas)
  DOCK_JSON=saida.json              grava os resultados (juntar as partes: dock_merge.py a.json b.json ...)
  PICK_SOURCE=ml                    pega pelo detector de ML em vez do ArUco da carga
"""
import json
import math
import os
import sys
import time

import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import GetEntityState, SetEntityState
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import docking as dk  # noqa: E402
import gen_market as gm  # noqa: E402
import pallet_models as pm  # noqa: E402

APPROACH_BACK = 1.0      # pose de aproximacao = pre-encaixe recuado 1 m (onde o Nav2 deixaria o robo)
BACK_OUT = 2.2           # re apos pegar/guardar: eixo volta a ~2.6 m da face (da para girar carregado)
SCENARIOS = [('pallet_6', 'row3_f0_b2_s1'), ('pallet_3', 'rackS_f0_b0_s1'), ('pallet_4', 'rackM_f1_b1_s0')]
if os.environ.get('DOCK_SCENARIOS'):
    SCENARIOS = [s for s in SCENARIOS if s[0] in os.environ['DOCK_SCENARIOS'].split(',')]
ERRORS = [(0.0, 0.0), (0.15, 5.0), (-0.15, -5.0)]   # (lateral m, rumo graus[, lateral extra antes de guardar m])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    rclpy.init()
    n = rclpy.create_node('eval_docking', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    st = {'gt': None}
    n.create_subscription(Odometry, '/ground_truth', lambda m: st.__setitem__('gt', m.pose.pose), 10)
    get = n.create_client(GetEntityState, '/gazebo/get_entity_state')
    put = n.create_client(SetEntityState, '/gazebo/set_entity_state')
    d = dk.Docker(n, pick_source=os.environ.get('PICK_SOURCE', 'aruco'))   # ml: pegar pelo detector de ML

    def call(cli, req):
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(n, fut, timeout_sec=5)
        return fut.result()

    def pose(name):
        p = call(get, GetEntityState.Request(name=name, reference_frame='world')).state.pose
        return p.position.x, p.position.y, p.position.z, yaw_of(p.orientation)

    def place_entity(name, x, y, z, yaw):
        es = EntityState(name=name, reference_frame='world')
        es.pose.position.x, es.pose.position.y, es.pose.position.z = x, y, z
        es.pose.orientation = Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2))
        call(put, SetEntityState.Request(state=es))

    def robot_frame(px, py):
        g = st['gt']
        gx, gy, gyaw = g.position.x, g.position.y, yaw_of(g.orientation)
        c, s = math.cos(gyaw), math.sin(gyaw)
        return c * (px - gx) + s * (py - gy), -s * (px - gx) + c * (py - gy), gyaw

    t0 = time.time()
    while st['gt'] is None or not get.service_is_ready() or not put.service_is_ready():
        rclpy.spin_once(n, timeout_sec=0.2)
        if time.time() - t0 > 120:
            raise SystemExit('nao ficou pronto')
    d.wait_ready()

    results = []
    for pallet, dest in SCENARIOS:
        k = pallet.split('_')[1]
        home = next(p for p in gm.PALLETS if p[0] == pallet)
        hx, hy, hyaw = home[2:5]
        for err in ERRORS:
            lat, dyaw = err[:2]
            plat = err[2] if len(err) > 2 else 0.0
            name = f'{pallet} -> {dest} (erro {lat * 100:+.0f} cm, {dyaw:+.0f} graus)'
            d.fork_to(0.0)
            place_entity(pallet, hx, hy, 0.0, hyaw)
            px, py, ay = gm.pre_pick(hx, hy, hyaw)
            ax, ay_ = px - APPROACH_BACK * math.cos(ay), py - APPROACH_BACK * math.sin(ay)
            rx, ry = ax - lat * math.sin(ay), ay_ + lat * math.cos(ay)
            place_entity('forklift', rx, ry, 0.02, ay + math.radians(dyaw))
            d.spin(2.0)
            p0 = pose(pallet)
            row = {'name': name}
            try:
                # ---- pegar
                r = d.follow(gm.MARKER_ID[pallet], 'pick')
                p1 = pose(pallet)
                row['empurrado_cm'] = math.dist(p0[:2], p1[:2]) * 100
                d.fork_to(dk.LIFT_H)
                p2 = pose(pallet)
                fx, fy, gyaw = robot_frame(p2[0], p2[1])
                row['subiu_cm'] = (p2[2] - p0[2]) * 100
                row['palete_lat_cm'] = fy * 100                       # centro do palete x eixo dos garfos
                row['palete_x'] = fx
                row['palete_rumo'] = math.degrees(dk.wrap(p2[3] - gyaw)) % 180
                row['palete_rumo'] = min(row['palete_rumo'], 180 - row['palete_rumo'])
                row['pick_ctrl'] = r
                d.drive_straight(-BACK_OUT, dk.V_DOCK)
                # ---- andar ate o vao vizinho (no teste; na missao isso e o Nav2)
                dx, dy, _ = gm.SLOTS[dest]
                _, side, _ = robot_frame(st['gt'].position.x + (dx - hx), st['gt'].position.y + (dy - hy))
                d.turn(math.copysign(math.pi / 2, side))
                d.drive_straight(abs(side) + plat, dk.V_DOCK)   # plat: erro lateral proposital antes de guardar
                d.turn(-math.copysign(math.pi / 2, side))
                # ---- guardar
                r = d.follow(gm.MARKER_ID[dest], 'place')
                d.fork_to(0.0)
                d.drive_straight(-BACK_OUT, dk.V_DOCK)
                p3 = pose(pallet)
                yaw_slot = gm.SLOTS[dest][2]
                c, s = math.cos(yaw_slot), math.sin(yaw_slot)
                ex, ey = p3[0] - dx, p3[1] - dy
                row['prof_cm'] = (c * ex + s * ey) * 100       # ao longo da entrada dos garfos
                row['lat_cm'] = (-s * ex + c * ey) * 100       # ao longo da face da estante
                row['rumo_vao'] = math.degrees(dk.wrap(p3[3] - yaw_slot))
                row['rumo_vao'] = min(abs(row['rumo_vao']), 180 - abs(row['rumo_vao']))
                row['no_chao'] = abs(p3[2]) < 0.01
                row['place_ctrl'] = r
                row['ok'] = True
            except dk.DockError as e:
                d.stop()
                row['ok'] = False
                row['erro'] = str(e)
            results.append(row)
            if row['ok']:
                print(f"[{name}] PEGAR: empurrado {row['empurrado_cm']:.1f} cm, subiu {row['subiu_cm']:.1f} cm, "
                      f"palete desalinhado {row['palete_lat_cm']:+.1f} cm / {row['palete_rumo']:.1f} graus | "
                      f"GUARDAR: lateral {row['lat_cm']:+.1f} cm, profundidade {row['prof_cm']:+.1f} cm, "
                      f"rumo {row['rumo_vao']:.1f} graus, no chao {'SIM' if row['no_chao'] else 'NAO'}", flush=True)
            else:
                print(f"[{name}] FALHOU: {row['erro']}", flush=True)

    if os.environ.get('DOCK_JSON'):
        with open(os.environ['DOCK_JSON'], 'w') as fh:
            json.dump(results, fh)
    summarize(results)


def summarize(results):
    ok = [r for r in results if r['ok']]
    print('\n===== RESUMO =====')
    print(f'ciclos completos (pegar + guardar): {len(ok)}/{len(results)}')
    if ok:
        print(f"pegar: palete empurrado ate {max(r['empurrado_cm'] for r in ok):.1f} cm; desalinhamento palete x garfos "
              f"ate {max(abs(r['palete_lat_cm']) for r in ok):.1f} cm e {max(r['palete_rumo'] for r in ok):.1f} graus")
        print(f"guardar: erro lateral ate {max(abs(r['lat_cm']) for r in ok):.1f} cm (folga 15 cm), profundidade ate "
              f"{max(abs(r['prof_cm']) for r in ok):.1f} cm, rumo ate {max(r['rumo_vao'] for r in ok):.1f} graus; "
              f"palete no chao {sum(r['no_chao'] for r in ok)}/{len(ok)}")
        print('controle no fim do encaixe (odometria): ' + ', '.join(
            f"{r['pick_ctrl']['e_lat'] * 100:+.1f}/{r['place_ctrl']['e_lat'] * 100:+.1f} cm" for r in ok))


if __name__ == '__main__':
    main()
