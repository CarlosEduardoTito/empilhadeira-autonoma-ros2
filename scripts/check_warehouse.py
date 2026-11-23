#!/usr/bin/env python3
"""Verifica o armazem: lidar mede as distancias esperadas, paletes estaveis, robo anda reto, fator de tempo real.

Uso: com warehouse.launch.py rodando (pose padrao x=-2.6 y=0 yaw=0) -> python3 check_warehouse.py
"""
import math
import time

import rclpy
from gazebo_msgs.srv import GetEntityState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

LIDAR_X = 0.12  # lidar a frente do base_footprint (mast_x)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Checker:
    def __init__(self):
        self.n = rclpy.create_node('check_warehouse', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.gt = self.odom = self.scan = None
        self.scan_stamps = []
        self.n.create_subscription(Odometry, '/ground_truth', lambda m: setattr(self, 'gt', m.pose.pose), 10)
        self.n.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m.pose.pose), 10)
        self.n.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.cmd = self.n.create_publisher(Twist, '/cmd_vel', 10)
        self.state = self.n.create_client(GetEntityState, '/gazebo/get_entity_state')

    def on_scan(self, m):
        self.scan = m
        self.scan_stamps.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)

    def spin(self, secs):
        t0 = self.n.get_clock().now()
        while (self.n.get_clock().now() - t0).nanoseconds < secs * 1e9:
            rclpy.spin_once(self.n, timeout_sec=0.02)

    def entity(self, name):
        fut = self.state.call_async(GetEntityState.Request(name=name, reference_frame='world'))
        rclpy.spin_until_future_complete(self.n, fut, timeout_sec=5)
        return fut.result().state.pose.position

    def ray(self, angle):
        """Mediana de 5 raios em torno do angulo (rad, frame do lidar)."""
        s = self.scan
        i = int(round((angle - s.angle_min) / s.angle_increment)) % len(s.ranges)
        vals = sorted(s.ranges[(i + k) % len(s.ranges)] for k in range(-2, 3))
        return vals[2]

    def expected(self):
        """Distancia esperada as paredes nos 4 eixos, a partir da pose real (so vale com yaw ~0)."""
        lx = self.gt.position.x + LIDAR_X
        y = self.gt.position.y
        return {0.0: 3.95 - lx, math.pi / 2: 2.95 - y, math.pi: lx + 3.95, -math.pi / 2: y + 2.95}

    def check_rays(self, label):
        print(f'[{label}] robo real x={self.gt.position.x:.3f} y={self.gt.position.y:+.3f} '
              f'yaw={math.degrees(yaw_of(self.gt.orientation)):+.1f} graus')
        worst = 0.0
        for ang, exp in self.expected().items():
            got = self.ray(ang)
            worst = max(worst, abs(got - exp))
            print(f'   raio {math.degrees(ang):+5.0f} graus: medido {got:.3f} m, esperado {exp:.3f} m, erro {got - exp:+.3f}')
        return worst

    def drive(self, speed, dist):
        x0, y0 = self.gt.position.x, self.gt.position.y
        t = Twist()
        t.linear.x = speed
        while math.hypot(self.gt.position.x - x0, self.gt.position.y - y0) < dist:
            self.cmd.publish(t)
            rclpy.spin_once(self.n, timeout_sec=0.02)
        for _ in range(10):
            self.cmd.publish(Twist())
            rclpy.spin_once(self.n, timeout_sec=0.02)
        self.spin(1.5)


def main():
    rclpy.init()
    c = Checker()
    t0 = time.time()
    while c.gt is None or c.odom is None or c.scan is None or not c.state.service_is_ready():
        rclpy.spin_once(c.n, timeout_sec=0.2)
        if time.time() - t0 > 120:
            raise SystemExit(f'nao ficou pronto: gt={c.gt is not None} odom={c.odom is not None} '
                             f'scan={c.scan is not None} state={c.state.service_is_ready()}')

    pallets = ['pallet_1', 'pallet_2', 'pallet_3', 'load_1', 'load_2', 'load_3']
    p0 = {p: c.entity(p) for p in pallets}

    # taxa do scan em tempo de simulacao (fator de tempo real: medir com /clock, nao com este no)
    sim0 = c.n.get_clock().now().nanoseconds * 1e-9
    c.spin(5.0)
    stamps = [s for s in c.scan_stamps if s >= sim0]
    scan_hz = (len(stamps) - 1) / (stamps[-1] - stamps[0]) if len(stamps) > 2 else float('nan')

    s = c.scan
    valid = sum(1 for r in s.ranges if s.range_min < r < s.range_max)
    print(f'scan: {len(s.ranges)} raios, {valid} validos, frame={s.header.frame_id}, '
          f'max={s.range_max} m, taxa={scan_hz:.1f} Hz (tempo sim)')
    w1 = c.check_rays('inicio')

    yaw0 = yaw_of(c.gt.orientation)
    g0 = (c.gt.position.x, c.gt.position.y)
    o0 = (c.odom.position.x, c.odom.position.y)
    c.drive(0.15, 1.0)
    w2 = c.check_rays('apos 1 m a frente')
    dyaw = math.degrees(yaw_of(c.gt.orientation) - yaw0)
    d_gt = math.hypot(c.gt.position.x - g0[0], c.gt.position.y - g0[1])
    d_od = math.hypot(c.odom.position.x - o0[0], c.odom.position.y - o0[1])
    c.drive(-0.15, 1.0)

    moved = max(math.dist((p0[p].x, p0[p].y, p0[p].z), (q.x, q.y, q.z))
                for p, q in ((p, c.entity(p)) for p in pallets))

    print('\n===== RESUMO =====')
    print(f'erro maximo do lidar vs geometria: {max(w1, w2) * 100:.1f} cm')
    print(f'desvio de rumo andando 1 m: {dyaw:+.2f} graus')
    print(f'odometria: {d_od:.3f} m para {d_gt:.3f} m reais ({(d_od / d_gt - 1) * 100:+.1f}%)')
    print(f'maior deslocamento de palete/carga parados: {moved * 1000:.1f} mm')
    print(f'scan: {scan_hz:.1f} Hz')


if __name__ == '__main__':
    main()
