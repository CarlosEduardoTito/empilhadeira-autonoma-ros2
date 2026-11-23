#!/usr/bin/env python3
"""Teste de fisica da empilhadeira (decisivo): encaixar, levantar, transportar (re + giro 90 + frente), baixar.

Mede: altura do palete/carga, escorregamento do palete em relacao ao robo, inclinacao maxima do robo.
A posicao real (/ground_truth e /gazebo/get_entity_state) e usada so para dirigir o teste e medir.
Uso: com lift_test.launch.py rodando -> python3 eval_lift.py
"""
import math
import time

import rclpy
from builtin_interfaces.msg import Duration
from gazebo_msgs.srv import GetEntityState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

LIFT_H = 0.10


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pitch_roll(q):
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    return abs(math.degrees(pitch)), abs(math.degrees(roll))


class Tester:
    def __init__(self):
        self.n = rclpy.create_node('eval_lift', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.gt = None
        self.fork = None
        self.max_tilt = 0.0
        self.n.create_subscription(Odometry, '/ground_truth', self.on_gt, 10)
        self.n.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.cmd = self.n.create_publisher(Twist, '/cmd_vel', 10)
        self.traj = self.n.create_publisher(JointTrajectory, '/fork_controller/joint_trajectory', 10)
        self.state = self.n.create_client(GetEntityState, '/gazebo/get_entity_state')

    def on_gt(self, m):
        self.gt = m.pose.pose
        self.max_tilt = max(self.max_tilt, *pitch_roll(m.pose.pose.orientation))

    def on_js(self, m):
        if 'fork_joint' in m.name:
            self.fork = m.position[m.name.index('fork_joint')]

    def spin(self, secs):
        t0 = self.n.get_clock().now()
        while (self.n.get_clock().now() - t0).nanoseconds < secs * 1e9:
            rclpy.spin_once(self.n, timeout_sec=0.02)

    def entity(self, name):
        req = GetEntityState.Request(name=name, reference_frame='world')
        fut = self.state.call_async(req)
        rclpy.spin_until_future_complete(self.n, fut, timeout_sec=5)
        return fut.result().state.pose

    def rel_to_robot(self, name):
        """Posicao (x, y) da entidade no frame do robo."""
        p, r = self.entity(name).position, self.gt
        yaw = yaw_of(r.orientation)
        dx, dy = p.x - r.position.x, p.y - r.position.y
        return (math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy)

    def drive(self, speed, dist):
        x0, y0 = self.gt.position.x, self.gt.position.y
        t = Twist()
        t.linear.x = speed
        while math.hypot(self.gt.position.x - x0, self.gt.position.y - y0) < dist:
            self.cmd.publish(t)
            rclpy.spin_once(self.n, timeout_sec=0.02)
        self.stop()

    def turn(self, rate, angle):
        y_prev, done = yaw_of(self.gt.orientation), 0.0
        t = Twist()
        t.angular.z = rate
        while done < angle:
            self.cmd.publish(t)
            rclpy.spin_once(self.n, timeout_sec=0.02)
            y = yaw_of(self.gt.orientation)
            done += abs((y - y_prev + math.pi) % (2 * math.pi) - math.pi)
            y_prev = y
        self.stop()

    def stop(self):
        for _ in range(10):
            self.cmd.publish(Twist())
            rclpy.spin_once(self.n, timeout_sec=0.02)
        self.spin(1.5)

    def fork_to(self, h, secs=3.0):
        msg = JointTrajectory(joint_names=['fork_joint'])
        msg.points = [JointTrajectoryPoint(positions=[h], time_from_start=Duration(sec=int(secs)))]
        self.traj.publish(msg)
        self.spin(secs + 3.0)

    def report(self, stage):
        pl, ld = self.entity('pallet').position, self.entity('load').position
        rx, ry = self.rel_to_robot('pallet')
        print(f'[{stage}] garfo={self.fork if self.fork is not None else float("nan"):.3f} m | '
              f'palete z={pl.z:.3f} (rel. robo x={rx:.3f} y={ry:+.3f}) | carga z={ld.z:.3f} | '
              f'inclinacao max ate agora={self.max_tilt:.1f} graus')
        return rx, ry, pl.z, ld.z


def main():
    rclpy.init()
    t = Tester()
    t0 = time.time()
    while (t.gt is None or t.fork is None or t.traj.get_subscription_count() == 0
           or not t.state.service_is_ready()):
        rclpy.spin_once(t.n, timeout_sec=0.2)
        if time.time() - t0 > 120:
            raise SystemExit(f'nao ficou pronto: gt={t.gt is not None} fork={t.fork is not None} '
                             f'traj_subs={t.traj.get_subscription_count()} state={t.state.service_is_ready()}')
    t.spin(2.0)
    _, _, z_pal0, z_load0 = t.report('inicio')

    t.drive(0.08, 0.30)
    t.report('garfos sob o palete')

    t.fork_to(LIFT_H)
    rx0, ry0, z_pal, z_load = t.report('levantado')
    lifted = z_pal - z_pal0

    t.drive(-0.10, 0.50)
    t.report('apos re 0.5 m')
    t.turn(0.4, math.pi / 2)
    t.report('apos giro 90')
    t.drive(0.10, 0.50)
    rx1, ry1, _, z_load1 = t.report('apos frente 0.5 m')

    t.fork_to(0.0)
    t.report('baixado')
    t.drive(-0.08, 0.40)
    _, _, z_pal_end, z_load_end = t.report('robo recuou')

    print('\n===== RESUMO =====')
    print(f'palete subiu {lifted * 100:.1f} cm (pedido {LIFT_H * 100:.0f} cm)')
    print(f'escorregamento do palete no transporte: {math.hypot(rx1 - rx0, ry1 - ry0) * 100:.1f} cm')
    print(f'carga continuou no palete: {"SIM" if abs((z_load1 - z_pal) - (z_load - z_pal)) < 0.02 else "NAO"}')
    print(f'palete no chao no fim: {"SIM" if abs(z_pal_end - z_pal0) < 0.01 else "NAO"} '
          f'(z={z_pal_end:.3f}), carga em cima: {"SIM" if abs((z_load_end - z_pal_end) - (z_load0 - z_pal0)) < 0.02 else "NAO"}')
    print(f'inclinacao maxima do robo: {t.max_tilt:.1f} graus')


if __name__ == '__main__':
    main()
