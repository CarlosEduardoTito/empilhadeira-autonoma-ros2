#!/usr/bin/env python3
"""Saude da localizacao a cada 10 s (tempo real): taxa do /scan, idade do map->odom (AMCL) e da odometria,
em relacao ao /clock. Uso: python3 health_probe.py"""
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, qos_profile_sensor_data, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

rclpy.init()
n = rclpy.create_node('health_probe')
st = {'clock': 0.0, 'scan': 0, 'scan_t': 0.0, 'm2o': 0.0, 'odom': 0.0}
stamp = lambda s: s.sec + s.nanosec * 1e-9  # noqa: E731
n.create_subscription(Clock, '/clock', lambda m: st.__setitem__('clock', stamp(m.clock)), qos_profile_sensor_data)


def on_scan(m):
    st['scan'] += 1
    st['scan_t'] = stamp(m.header.stamp)


def on_tf(m):
    for t in m.transforms:
        if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
            st['m2o'] = stamp(t.header.stamp)


n.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
n.create_subscription(TFMessage, '/tf', on_tf, QoSProfile(depth=100))
n.create_subscription(Odometry, '/odom', lambda m: st.__setitem__('odom', stamp(m.header.stamp)), 10)
w0, c0, s0 = time.time(), None, 0
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.time() - w0 >= 10:
        c = st['clock']
        rate = (st['scan'] - s0) / max(c - (c0 or c), 1e-6) if c0 is not None else float('nan')
        print(f"{time.strftime('%H:%M:%S')} sim {c:7.1f} | scan {rate:4.1f} Hz (sim), atraso {c - st['scan_t']:5.2f} s | "
              f"map->odom atraso {c - st['m2o']:6.2f} s | odom atraso {c - st['odom']:5.2f} s", flush=True)
        w0, c0, s0 = time.time(), c, st['scan']
