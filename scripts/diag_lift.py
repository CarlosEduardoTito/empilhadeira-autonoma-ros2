#!/usr/bin/env python3
"""Diagnostico do escorregamento: oscilacao do garfo parado e serie temporal durante a re."""
import math, os, statistics, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy
from geometry_msgs.msg import Twist
import eval_lift as E

rclpy.init()
t = E.Tester()
while t.gt is None or t.fork is None or t.traj.get_subscription_count() == 0 or not t.state.service_is_ready():
    rclpy.spin_once(t.n, timeout_sec=0.2)
t.spin(2.0)
t.drive(0.08, 0.30)
t.fork_to(0.10)
samples = []
t0 = t.n.get_clock().now()
while (t.n.get_clock().now() - t0).nanoseconds < 5e9:
    rclpy.spin_once(t.n, timeout_sec=0.005); samples.append(t.fork)
pc0 = E.pitch_roll(t.entity('forklift::carriage').orientation)[0]; print(f'pitch do garfo parado com carga: {pc0:.2f} graus')
print(f'garfo parado 5 s: media={statistics.mean(samples):.4f} desvio={statistics.pstdev(samples)*1000:.2f} mm min={min(samples):.4f} max={max(samples):.4f} (n={len(samples)})')
print('re a 0.05 m/s: t(s) | robo x | garfo | palete rel x | palete z | pitch garfo | pitch robo | pitch palete')
tw = Twist(); tw.linear.x = -0.05
x0 = t.gt.position.x; t0 = t.n.get_clock().now(); last = -1
while t.gt.position.x > x0 - 0.30:
    t.cmd.publish(tw); rclpy.spin_once(t.n, timeout_sec=0.02)
    el = (t.n.get_clock().now() - t0).nanoseconds / 1e9
    if int(el * 2) != last:
        last = int(el * 2)
        rx, _ = t.rel_to_robot('pallet'); pz = t.entity('pallet').position.z
        pc = E.pitch_roll(t.entity('forklift::carriage').orientation)[0]; pr = E.pitch_roll(t.gt.orientation)[0]; pp = E.pitch_roll(t.entity('pallet').orientation)[0]
        print(f'  {el:5.1f} | {t.gt.position.x:+.3f} | {t.fork:.4f} | {rx:.3f} | {pz:.3f} | {pc:.2f} | {pr:.2f} | {pp:.2f}')
t.stop()
