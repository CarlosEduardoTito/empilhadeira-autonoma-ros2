#!/usr/bin/env python3
"""Teste do Nav2 + AMCL no atacarejo: 5 destinos da operacao, medidos contra a posicao real.

Por destino: status, tempo, percurso, erro de chegada (real vs destino), erro do AMCL na chegada.
Na rota toda: maior erro do AMCL, menor folga real entre o contorno do robo e a planta, paletes empurrados.
A posicao real (/ground_truth) e usada SO para medir.

Uso: com nav.launch.py rodando -> python3 eval_nav.py
"""
import math
import os
import sys
import time

import rclpy
import tf2_ros
from gazebo_msgs.srv import GetEntityState
from geometry_msgs.msg import Quaternion
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_market as gm  # noqa: E402

PI = math.pi
# (nome, x, y, yaw) no MUNDO. Poses de "pre-encaixe": robo parado de frente para o palete, garfos a ~15 cm.
GOALS = [
    ('doca 1, frente do P1', -8.40, 6.10, PI),
    ('estoque, frente do P3', -7.00, -1.80, -PI / 2),
    ('ponta da gondola 2 (drop_2)', 2.20, -4.40, PI / 2),
    ('estante leste, frente do P5', 8.35, 3.00, 0.0),
    ('volta para a base', -5.00, 5.50, 0.0),
]
TIMEOUT = 300.0  # s simulados por destino
FOOT = [(0.48, 0.18), (0.48, -0.18), (-0.31, -0.18), (-0.31, 0.18), (0.48, 0.0), (-0.31, 0.0),
        (0.08, 0.18), (0.08, -0.18)]  # cantos + meios do contorno (frame do robo)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + PI) % (2 * PI) - PI


def rects():
    out = []
    for w in gm.WALLS:
        x, y, sx, sy = gm.wall_rect(*w[1:])
        out.append((w[0], x, y, x + sx, y + sy))
    for n, x, y, sx, sy, h, m, _ in gm.BLOCKS:
        out.append((n, x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2))
    for p in gm.PALLETS:  # paletes tambem contam (o lidar nao os ve, mas o robo pode bater)
        out.append((p[0], p[2] - 0.15, p[3] - 0.15, p[2] + 0.15, p[3] + 0.15))
    return out


R = rects()


def clearance(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    best = (math.inf, '')
    for fx, fy in FOOT:
        px, py = x + c * fx - s * fy, y + s * fx + c * fy
        for name, x0, y0, x1, y1 in R:
            d = math.hypot(max(x0 - px, 0, px - x1), max(y0 - py, 0, py - y1))
            if d < best[0]:
                best = (d, name)
    return best


def main():
    rclpy.init()
    n = rclpy.create_node('eval_nav', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    st = {'gt': None, 'len': 0.0, 'last': None, 'clear': (math.inf, '', None)}

    def on_gt(m):
        p = m.pose.pose.position
        if st['last']:
            st['len'] += math.hypot(p.x - st['last'][0], p.y - st['last'][1])
        st['last'] = (p.x, p.y)
        st['gt'] = m.pose.pose
        d, who = clearance(p.x, p.y, yaw_of(m.pose.pose.orientation))
        if d < st['clear'][0]:
            st['clear'] = (d, who, (round(p.x, 2), round(p.y, 2)))

    n.create_subscription(Odometry, '/ground_truth', on_gt, 10)
    buf = tf2_ros.Buffer()
    tfl = tf2_ros.TransformListener(buf, n)  # noqa: F841
    ac = ActionClient(n, NavigateToPose, 'navigate_to_pose')
    cli = n.create_client(GetEntityState, '/gazebo/get_entity_state')
    hx, hy, hyaw = gm.HOME
    ch, sh = math.cos(hyaw), math.sin(hyaw)

    def now():
        return n.get_clock().now().nanoseconds * 1e-9

    def amcl_error():
        try:
            tr = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
        except tf2_ros.TransformException:
            return None
        ex = hx + ch * tr.translation.x - sh * tr.translation.y
        ey = hy + sh * tr.translation.x + ch * tr.translation.y
        g = st['gt']
        return (math.hypot(ex - g.position.x, ey - g.position.y),
                math.degrees(wrap(yaw_of(tr.rotation) + hyaw - yaw_of(g.orientation))))

    def entity(name):
        fut = cli.call_async(GetEntityState.Request(name=name, reference_frame='world'))
        rclpy.spin_until_future_complete(n, fut, timeout_sec=5)
        return fut.result().state.pose.position

    t0 = time.time()
    while st['gt'] is None or amcl_error() is None or not ac.server_is_ready() or not cli.service_is_ready():
        rclpy.spin_once(n, timeout_sec=0.2)
        if time.time() - t0 > 180:
            raise SystemExit(f'nao ficou pronto: gt={st["gt"] is not None} amcl={amcl_error() is not None} '
                             f'nav={ac.server_is_ready()} state={cli.service_is_ready()}')
    pallets = [p[0] for p in gm.PALLETS]
    p0 = {p: entity(p) for p in pallets}
    e0 = amcl_error()
    print(f'pronto. erro inicial do AMCL: {e0[0] * 100:.1f} cm / {e0[1]:+.1f} graus', flush=True)

    results, worst_amcl = [], (0.0, '')
    for name, wx, wy, wyaw in GOALS:
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        dx, dy = wx - hx, wy - hy
        g.pose.pose.position.x, g.pose.pose.position.y = ch * dx + sh * dy, -sh * dx + ch * dy
        myaw = wrap(wyaw - hyaw)
        g.pose.pose.orientation = Quaternion(z=math.sin(myaw / 2), w=math.cos(myaw / 2))
        st['len'], ts = 0.0, now()
        fut = ac.send_goal_async(g)
        rclpy.spin_until_future_complete(n, fut, timeout_sec=10)
        h = fut.result()
        if h is None or not h.accepted:
            print(f'[{name}] REJEITADO', flush=True)
            results.append((name, False))
            continue
        rf = h.get_result_async()
        while not rf.done() and now() - ts < TIMEOUT:
            rclpy.spin_once(n, timeout_sec=0.05)
            e = amcl_error()
            if e and e[0] > worst_amcl[0]:
                worst_amcl = (e[0], name)
        if not rf.done():
            h.cancel_goal_async()
            status = 'TIMEOUT'
        else:
            status = {4: 'SUCESSO', 5: 'CANCELADO', 6: 'FALHOU'}.get(rf.result().status, str(rf.result().status))
        for _ in range(20):
            rclpy.spin_once(n, timeout_sec=0.05)
        gp, gyaw = st['gt'].position, yaw_of(st['gt'].orientation)
        e = amcl_error()
        ok = status == 'SUCESSO'
        results.append((name, ok))
        print(f'[{name}] {status} em {now() - ts:.0f} s, percurso {st["len"]:.1f} m | '
              f'chegada: {math.hypot(gp.x - wx, gp.y - wy) * 100:.0f} cm e {math.degrees(wrap(gyaw - wyaw)):+.0f} graus '
              f'do destino | AMCL: {e[0] * 100:.1f} cm / {e[1]:+.1f} graus', flush=True)

    moved = {p: math.dist((p0[p].x, p0[p].y), (q.x, q.y)) for p, q in ((p, entity(p)) for p in pallets)}
    print('\n===== RESUMO =====')
    print(f'destinos atingidos: {sum(ok for _, ok in results)}/{len(GOALS)}')
    print(f'maior erro do AMCL durante as rotas: {worst_amcl[0] * 100:.1f} cm ({worst_amcl[1]})')
    d, who, where = st['clear']
    print(f'menor folga real contorno-obstaculo: {d * 100:.1f} cm (com {who}, robo em {where})')
    print('paletes empurrados (> 1 cm): ' + (', '.join(f'{p} {m * 100:.1f} cm' for p, m in moved.items() if m > 0.01) or 'nenhum'))


if __name__ == '__main__':
    main()
