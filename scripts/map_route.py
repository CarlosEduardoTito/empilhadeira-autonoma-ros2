#!/usr/bin/env python3
"""Rota de mapeamento do atacarejo: faz o papel do OPERADOR que dirige a empilhadeira durante o mapeamento.

Usa /ground_truth SO para dirigir (como um humano olhando o caminho). O mapa sai do slam_toolbox,
que usa apenas /scan + /odom (encoders). Gira devagar (0.4 rad/s) para nao borrar o mapa.
Checa no fim se algum palete foi empurrado (paletes sao invisiveis ao lidar).

Uso: com slam.launch.py rodando -> python3 map_route.py
"""
import math
import time

import rclpy
import tf2_ros
from gazebo_msgs.srv import GetEntityState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

# Pontos no centro dos corredores (folga >= 0.5 m p/ girar no lugar). Comeca na base (-5.0, 5.5).
ROUTE = [
    (-7.5, 5.5), (-7.5, 2.0), (-3.4, 2.0),                     # recebimento
    (-3.4, -1.9), (-9.15, -1.9), (-9.15, -4.1), (-3.4, -4.1),  # estoque: corredores A-B e B-C
    (-3.4, -6.2), (-9.15, -6.2), (-9.15, 0.5), (-3.4, 0.5),    # corredor C-D, volta pelo oeste
    (-3.4, -1.0), (-1.4, -1.0),                                 # passagem estoque -> salao
    (-1.4, 5.2), (1.1, 5.2), (1.1, -4.35), (3.3, -4.35),        # salao: corredores das gondolas
    (3.3, 5.2), (5.5, 5.2), (5.5, -4.35), (8.1, -4.35),
    (8.1, 6.6), (-1.4, 6.6), (-1.4, 4.0), (-5.0, 4.0),          # fundo do salao, volta ao recebimento
    (-5.0, 5.5),                                                # base (fecha o laco)
]
V_MAX, W_MAX = 0.20, 0.4
HOME = (-5.0, 5.5, 0.0)  # pose inicial = origem do frame map do SLAM (igual a gen_market.HOME)
PALLETS = ['pallet_1', 'pallet_2', 'pallet_3', 'pallet_4', 'pallet_5']


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def main():
    rclpy.init()
    n = rclpy.create_node('map_route', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    st = {'gt': None}
    n.create_subscription(Odometry, '/ground_truth', lambda m: st.__setitem__('gt', m.pose.pose), 10)
    cmd = n.create_publisher(Twist, '/cmd_vel', 10)
    cli = n.create_client(GetEntityState, '/gazebo/get_entity_state')
    tf_buf = tf2_ros.Buffer()
    tf_listener = tf2_ros.TransformListener(tf_buf, n)  # noqa: F841 (precisa ficar vivo)
    slam_err = []  # (t, erro de posicao m, erro de rumo graus)

    def log_slam_error(t):
        """Erro da pose estimada pelo SLAM (map->base_footprint) contra a posicao real."""
        try:
            tr = tf_buf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
        except tf2_ros.TransformException:
            return
        c, s = math.cos(HOME[2]), math.sin(HOME[2])
        ex = HOME[0] + c * tr.translation.x - s * tr.translation.y
        ey = HOME[1] + s * tr.translation.x + c * tr.translation.y
        g = st['gt']
        e = math.hypot(ex - g.position.x, ey - g.position.y)
        ey_deg = math.degrees(wrap(yaw_of(tr.rotation) + HOME[2] - yaw_of(g.orientation)))
        slam_err.append((t, e, ey_deg))

    def entity(name):
        fut = cli.call_async(GetEntityState.Request(name=name, reference_frame='world'))
        rclpy.spin_until_future_complete(n, fut, timeout_sec=5)
        return fut.result().state.pose.position

    def now():
        return n.get_clock().now().nanoseconds * 1e-9

    t0 = time.time()
    while st['gt'] is None or not cli.service_is_ready():
        rclpy.spin_once(n, timeout_sec=0.2)
        if time.time() - t0 > 120:
            raise SystemExit('nao ficou pronto')
    p0 = {p: entity(p) for p in PALLETS}
    start, dist_total, next_log = now(), 0.0, 0.0

    for k, (gx, gy) in enumerate(ROUTE, 1):
        last_progress, best = now(), math.inf
        prev = (st['gt'].position.x, st['gt'].position.y)
        while True:
            rclpy.spin_once(n, timeout_sec=0.02)
            g = st['gt']
            x, y = g.position.x, g.position.y
            dist_total += math.hypot(x - prev[0], y - prev[1])
            prev = (x, y)
            if now() - start >= next_log:
                log_slam_error(now() - start)
                next_log += 2.0
            d = math.hypot(gx - x, gy - y)
            if d < 0.05:
                break
            if d < best - 0.01:
                best, last_progress = d, now()
            if now() - last_progress > 30.0:
                cmd.publish(Twist())
                raise SystemExit(f'TRAVADO indo para o ponto {k} ({gx}, {gy}); robo em ({x:.2f}, {y:.2f})')
            err = wrap(math.atan2(gy - y, gx - x) - yaw_of(g.orientation))
            t = Twist()
            if abs(err) > 0.2:   # gira no lugar
                t.angular.z = max(-W_MAX, min(W_MAX, 1.5 * err))
            else:                # anda corrigindo o rumo
                t.linear.x = min(V_MAX, 0.5 * d + 0.03)
                t.angular.z = max(-W_MAX, min(W_MAX, 2.0 * err))
            cmd.publish(t)
        e = f' | erro SLAM {slam_err[-1][1]:.2f} m {slam_err[-1][2]:+.1f} graus' if slam_err else ''
        print(f'ponto {k:2d}/{len(ROUTE)} ({gx:+.2f}, {gy:+.2f}) t={now() - start:6.1f} s{e}', flush=True)

    for _ in range(10):
        cmd.publish(Twist())
        rclpy.spin_once(n, timeout_sec=0.05)
    moved = {p: math.dist((p0[p].x, p0[p].y), (q.x, q.y)) for p, q in ((p, entity(p)) for p in PALLETS)}
    print('===== ROTA CONCLUIDA =====')
    print(f'distancia percorrida {dist_total:.1f} m em {now() - start:.0f} s simulados')
    print('paletes empurrados (> 1 cm): ' + (', '.join(f'{p} {m * 100:.1f} cm' for p, m in moved.items() if m > 0.01) or 'nenhum'))
    if slam_err:
        worst = max(slam_err, key=lambda r: r[1])
        jumps = [(a[0], b[1] - a[1]) for a, b in zip(slam_err, slam_err[1:]) if abs(b[1] - a[1]) > 0.15]
        print(f'erro do SLAM vs real: final {slam_err[-1][1]:.2f} m / {slam_err[-1][2]:+.1f} graus, '
              f'pior {worst[1]:.2f} m em t={worst[0]:.0f} s, medio {sum(r[1] for r in slam_err) / len(slam_err):.2f} m')
        print('saltos > 15 cm em 2 s: ' + (', '.join(f't={t:.0f}s {d:+.2f} m' for t, d in jumps) or 'nenhum'))
        with open('/tmp/slam_error.csv', 'w') as f:
            f.write('t,erro_m,erro_graus\n' + ''.join(f'{t:.1f},{e:.3f},{a:.2f}\n' for t, e, a in slam_err))


if __name__ == '__main__':
    main()
