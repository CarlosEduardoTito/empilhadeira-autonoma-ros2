#!/usr/bin/env python3
"""Camada de seguranca entre TODO comando de velocidade e as rodas: /cmd_vel -> /cmd_vel_safe.

Sensores: 3 lidars de seguranca a 8 cm do chao (cantos da frente, a frente da placa do carro, 270 graus cada;
traseira, 180 graus). A 8 cm o plano passa acima dos garfos abaixados (topo 5.5 cm) e abaixo do palete carregado
(fundo 10.6 cm): ve pernas, pes, paletes no chao e montantes, inclusive por baixo da carga.

Como decide (campos que mudam com a velocidade, como num scanner de seguranca industrial):
  1. contorno REAL do robo: corpo (x -1.30 a 0.42, +-0.505) + garfos (ate 1.46, +-0.35) ou, carregando
     (garfo > 5 cm), a carga (ate 1.57, +-0.55);
  2. pontos do proprio robo sao ignorados: regiao do chassi/rodas/mastro e, carregando, a regiao da carga (a ponta
     do palete carregado pode descer abaixo do plano). Na regiao dos garfos vazios um ponto e obstaculo real;
  3. pontos dentro da area de muting (/safety/mute, frame odom) sao ignorados -- o encaixe publica a area do
     palete-alvo (pegar) ou do vao (guardar); expira em 30 s;
  4. simula o comando atual (v, w) por ate 2 s e acha quando o contorno (+5 cm) encostaria num ponto; para frente
     so contam pontos a frente do eixo, de re so os de tras (o que fica para tras nao impede de se afastar);
  5. linear: distancia ate o contato d; para se d <= v^2/(2a) + v*t + 10 cm (a = 0.4 m/s^2, t = 0.35 s); abaixo
     do dobro disso limita a velocidade a que ainda para a tempo. Giro no lugar: para se o contato e < 1 s;
  6. campo de alerta: alguem ate 2.5 m a frente na faixa do robo (+-0.8 m) -> no maximo 0.3 m/s;
  7. lidar de seguranca sem dados novos ha 0.5 s -> para (falha segura).
Publica /safety/state ('livre' | 'reduzindo' | 'parado' | 'sem_sensor') a cada mudanca e a 2 Hz; registra a causa
de cada parada.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PolygonStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String

# montagem dos lidars no frame base_footprint (igual ao URDF: macro safety_lidar)
MOUNTS = {'scan_fl': (0.42, 0.52, math.pi / 4), 'scan_fr': (0.42, -0.52, -math.pi / 4), 'scan_rear': (-1.33, 0.0, math.pi)}
BODY = (-1.30, 0.42, 0.505)         # corpo: de x, ate x, meia largura
FORKS = (0.42, 1.46, 0.35)          # garfos vazios (lamina externa em 0.285 + folga)
LOAD = (0.42, 1.57, 0.55)           # palete PBR carregado (1.2 x 1.0)
LOADED_FORK = 0.05                  # garfo acima disso = carregando
SELF_BOX = (-1.36, 0.44, 0.60)      # onde o proprio robo aparece no plano (chassi, rodas, mastro, lidars)
SELF_LOAD = (0.44, 1.62, 0.56)      # carregando: a carga
HIT_MARGIN = 0.05
DECEL = 0.4                         # m/s^2, conservador (roda: 3 rad/s^2 x raio 0.18 m = 0.54)
T_REACT = 0.35                      # s: scan a 10 Hz + processamento + atraso do comando, com folga
STOP_MARGIN = 0.10
HORIZON, DT = 2.0, 0.1
MIN_PTS = 3                         # pontos para considerar obstaculo (ruido do lidar nao para o robo)
WARN_LEN, WARN_HALF, WARN_V = 2.5, 0.8, 0.30
MUTE_TTL = 30.0
SCAN_TIMEOUT = 0.5


def stop_dist(v):
    return v * v / (2 * DECEL) + abs(v) * T_REACT + STOP_MARGIN


def v_allowed(d):
    """Maior velocidade que ainda para antes de d (inverso de stop_dist)."""
    d = d - STOP_MARGIN
    if d <= 0:
        return 0.0
    return DECEL * (-T_REACT + math.sqrt(T_REACT ** 2 + 2 * d / DECEL))


def in_box(x, y, box, m=0.0):
    x0, x1, h = box
    return (x > x0 - m) & (x < x1 + m) & (np.abs(y) < h + m)


class SafetyMonitor(Node):
    def __init__(self):
        super().__init__('safety_monitor')
        self.pts = {k: (np.zeros((0, 2)), -1.0) for k in MOUNTS}
        self.odom = (0.0, 0.0, 0.0)
        self.fork = 0.0
        self.mute, self.mute_t = None, -1e9
        self.state = None
        self.hit_pt = (0.0, 0.0)
        self.cache = None                   # (t, v, w, escala) da ultima decisao
        for k in MOUNTS:
            self.create_subscription(LaserScan, f'/safety/{k}', lambda m, k=k: self._on_scan(k, m), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(JointState, '/joint_states', self._on_js, 10)
        self.create_subscription(PolygonStamped, '/safety/mute', self._on_mute, 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.out = self.create_publisher(Twist, '/cmd_vel_safe', 10)
        self.pub_state = self.create_publisher(String, '/safety/state', 10)
        self.create_timer(0.5, self._heartbeat)
        self.get_logger().info('monitor de seguranca pronto')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @property
    def loaded(self):
        return self.fork > LOADED_FORK

    def outline(self):
        return [BODY, LOAD if self.loaded else FORKS]

    def _on_scan(self, k, m):
        mx, my, myaw = MOUNTS[k]
        r = np.asarray(m.ranges, float)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment + myaw
        ok = np.isfinite(r) & (r > m.range_min) & (r < m.range_max)
        self.pts[k] = (np.stack([mx + r[ok] * np.cos(a[ok]), my + r[ok] * np.sin(a[ok])], 1), self.now())

    def _on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.odom = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def _on_js(self, m):
        if 'fork_joint' in m.name:
            self.fork = m.position[m.name.index('fork_joint')]

    def _on_mute(self, m):
        self.mute = np.array([(p.x, p.y) for p in m.polygon.points]) if len(m.polygon.points) >= 3 else None
        self.mute_t = self.now()

    def _obstacles(self):
        P = np.concatenate([p for p, _ in self.pts.values()])
        own = in_box(P[:, 0], P[:, 1], SELF_BOX)
        if self.loaded:
            own |= in_box(P[:, 0], P[:, 1], SELF_LOAD)
        P = P[~own & (np.hypot(P[:, 0], P[:, 1]) < 6.0)]
        if self.mute is not None and self.now() - self.mute_t < MUTE_TTL and len(P):
            x, y, th = self.odom
            c, s = math.cos(th), math.sin(th)
            W = np.stack([x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1]], 1)
            P = P[~inside_poly(W, self.mute)]
        return P

    def _time_to_contact(self, P, v, w):
        """Primeiro instante em que o contorno real (+5 cm) encostaria em >= MIN_PTS pontos, ou None."""
        if abs(v) > 0.02:
            P = P[P[:, 0] > 0.0] if v > 0 else P[P[:, 0] < 0.0]
        # so os pontos ao alcance: extensao do robo (canto mais longe ~1.7 m) + o que ele anda no horizonte
        if len(P):
            P = P[np.hypot(P[:, 0], P[:, 1]) < 1.8 + abs(v) * HORIZON]
        if not len(P):
            return None
        boxes = self.outline()
        for t in np.arange(DT, HORIZON + 1e-9, DT):
            th = w * t
            if abs(w) < 1e-3:
                px, py = v * t, 0.0
            else:
                px, py = v / w * math.sin(th), v / w * (1 - math.cos(th))
            c, s = math.cos(th), math.sin(th)
            dx, dy = P[:, 0] - px, P[:, 1] - py
            fx, fy = c * dx + s * dy, -s * dx + c * dy          # pontos no frame do robo no instante t
            hit = np.zeros(len(P), bool)
            for b in boxes:
                hit |= in_box(fx, fy, b, HIT_MARGIN)
            if hit.sum() >= MIN_PTS:
                self.hit_pt = P[hit].mean(0)
                return t
        return None

    def _on_cmd(self, m):
        v, w = m.linear.x, m.angular.z
        # o encaixe manda 50 comandos/s: com o mesmo pedido, reusa a decisao por 50 ms (CPU; scans chegam a 10 Hz)
        t = self.now()
        if self.cache and t - self.cache[0] < 0.05 and abs(v - self.cache[1]) < 1e-3 and abs(w - self.cache[2]) < 1e-3:
            out = Twist()
            out.linear.x, out.angular.z = v * self.cache[3], w * self.cache[3]
            self.out.publish(out)
            return
        out = Twist()
        if any(self.now() - t > SCAN_TIMEOUT for _, t in self.pts.values()):
            self._set_state('sem_sensor')
            self.out.publish(out)
            return
        P = self._obstacles()
        scale, state, tc = 1.0, 'livre', None
        if abs(v) > 0.02:
            tc = self._time_to_contact(P, v, w)
            if tc is not None:
                d = abs(v) * tc
                if d <= stop_dist(v):
                    scale = 0.0
                elif d <= 2 * stop_dist(v):
                    scale = min(1.0, v_allowed(d) / abs(v))
            if v > WARN_V and scale > 0.0 and len(P):     # campo de alerta vale sempre
                front = (LOAD if self.loaded else FORKS)[1]
                ahead = (P[:, 0] > SELF_BOX[1]) & (P[:, 0] < front + WARN_LEN) & (np.abs(P[:, 1]) < WARN_HALF)
                if ahead.sum() >= MIN_PTS and v * scale > WARN_V:
                    scale = WARN_V / v
        elif abs(w) > 0.02:
            tc = self._time_to_contact(P, 0.0, w)
            if tc is not None and tc < 1.0:
                scale = 0.0
        state = 'parado' if scale == 0.0 else ('reduzindo' if scale < 1.0 else 'livre')
        self.cache = (t, v, w, scale)
        out.linear.x, out.angular.z = v * scale, w * scale
        why = ''
        if state == 'parado' and state != self.state and tc is not None:
            hp = self.hit_pt
            why = (f' (v {v:+.2f} w {w:+.2f}, {"carregado" if self.loaded else "vazio"}, contato previsto em '
                   f'{tc:.1f} s, pontos em ({hp[0]:+.2f}, {hp[1]:+.2f}))')
        self._set_state(state, why)
        self.out.publish(out)

    def _set_state(self, s, why=''):
        if s != self.state:
            self.state = s
            self.pub_state.publish(String(data=s))
            if s in ('parado', 'sem_sensor'):
                self.get_logger().info(f'seguranca: {s}{why}')

    def _heartbeat(self):
        if self.state:
            self.pub_state.publish(String(data=self.state))


def inside_poly(P, poly):
    """Pontos P (N x 2) dentro do poligono (M x 2), regra par-impar."""
    x, y = P[:, 0], P[:, 1]
    inside = np.zeros(len(P), bool)
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        cross = ((yi > y) != (yj > y)) & (x < (xj - xi) * (y - yi) / (yj - yi + 1e-12) + xi)
        inside ^= cross
        j = i
    return inside


def main():
    rclpy.init()
    n = SafetyMonitor()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
