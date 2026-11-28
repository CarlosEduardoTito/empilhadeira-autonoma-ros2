#!/usr/bin/env python3
"""Vigia da localizacao: se o AMCL parar de publicar map->odom com o lidar chegando, reinicia a localizacao.

Por que: com o simulador carregado (sombras, varias simulacoes, lidars extras) o AMCL do Humble passou a descartar
scans ("anteriores a todo o cache de TF") e, a partir de um ponto, parou de vez de publicar map->odom -- o processo
nao cai e o lidar continua chegando. Sem map->odom o Nav2 fica cego. Causa exata nao encontrada.

O que faz (a cada 0.5 s, tempo simulado):
  - guarda a ultima map->odom boa;
  - se /scan esta em dia (< 1 s) e a map->odom esta parada ha mais de STALE s: RESET + STARTUP no gerenciador de
    ciclo de vida da localizacao (map_server + amcl) e publica /initialpose = ultima map->odom boa x odometria atual
    (a deriva da odometria em poucos segundos e de milimetros);
  - publica a contagem em /localization/recoveries (a missao tenta de novo o trecho do Nav2 que falhou).
"""
import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32
from tf2_msgs.msg import TFMessage

STALE = 3.0        # s sem map->odom novo (o AMCL carimba ~1 s a frente; normal e "atrasado" -1 s)
COOLDOWN = 20.0    # s entre recuperacoes


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(s):
    return s.sec + s.nanosec * 1e-9


class Watchdog(Node):
    def __init__(self):
        super().__init__('localization_watchdog')
        self.m2o = None          # (stamp, x, y, yaw) da ultima map->odom
        self.odom = None         # (x, y, yaw)
        self.scan_t = -1.0
        self.last_recovery = -1e9
        self.count = 0
        self.busy = False
        self.create_subscription(TFMessage, '/tf', self._on_tf, QoSProfile(depth=100))
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan_t', stamp(m.header.stamp)),
                                 qos_profile_sensor_data)
        self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.pub_count = self.create_publisher(Int32, '/localization/recoveries', 10)
        self.mgr = self.create_client(ManageLifecycleNodes, '/lifecycle_manager_localization/manage_nodes')
        self.create_timer(0.5, self._check)
        self.get_logger().info('vigia da localizacao pronto')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                r = t.transform
                self.m2o = (stamp(t.header.stamp), r.translation.x, r.translation.y, yaw_of(r.rotation))

    def _on_odom(self, m):
        p = m.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))

    def _check(self):
        self.pub_count.publish(Int32(data=self.count))
        t = self.now()
        if self.busy and t - self.last_recovery > 20.0:   # o gerenciador nao respondeu: libera e tenta de novo
            self.get_logger().warn('recuperacao sem resposta do gerenciador em 20 s: tentando de novo')
            self.busy = False
        if self.busy or self.m2o is None or self.odom is None or t < 10.0:
            return
        if t - self.scan_t > 1.0 or t - self.m2o[0] < STALE or t - self.last_recovery < COOLDOWN or self.count > 20:
            return
        # pose no mapa = ultima map->odom boa (+) odometria atual
        _, mx, my, myaw = self.m2o
        ox, oy, oyaw = self.odom
        c, s = math.cos(myaw), math.sin(myaw)
        pose = (mx + c * ox - s * oy, my + s * ox + c * oy, myaw + oyaw)
        self.get_logger().warn(f'map->odom parada ha {t - self.m2o[0]:.1f} s com o lidar em dia: reiniciando a '
                               f'localizacao em ({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.0f} graus)')
        self.busy, self.last_recovery = True, t
        self.mgr.call_async(ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.RESET)) \
            .add_done_callback(lambda f: self._startup(pose))

    def _startup(self, pose):
        self.mgr.call_async(ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP)) \
            .add_done_callback(lambda f: self._seed(pose, f))

    def _seed(self, pose, fut):
        ok = fut.result() is not None and fut.result().success
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose[0], pose[1]
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.05 ** 2
        msg.pose.covariance[35] = math.radians(3) ** 2
        for _ in range(3):
            self.pub_pose.publish(msg)
        self.count += 1
        self.busy = False
        self.get_logger().warn(f'localizacao reiniciada (STARTUP {"ok" if ok else "FALHOU"}), recuperacao {self.count}')


def main():
    rclpy.init()
    n = Watchdog()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
