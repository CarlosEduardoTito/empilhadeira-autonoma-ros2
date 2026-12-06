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
  7. lidar de seguranca sem dados novos ha 0.5 s -> para (falha segura);
  8. o ultimo comando e reavaliado a cada 50 ms com os scans novos, mesmo sem comando novo, e sem comando novo ha
     0.5 s manda parar: a tracao (gazebo_ros_diff_drive) repete o ultimo comando para sempre -- quando o Nav2 parou
     de publicar (localizacao perdida), o robo seguiu 26 s a 0.6 m/s e bateu na parede sem o monitor agir.
  9. obstaculos EM MOVIMENTO (pessoas andando): cada scan e dividido em segmentos pequenos (<= 60 cm, com as duas
     pontas na frente do fundo -- nao a beira de uma sombra; fora dos garfos/carga e da area de muting) e cada
     segmento e rastreado no frame odom (odometria
     interpolada no instante do scan; velocidade media em ~0.5 s); visto por >= 0.3 s e a 0.35-1.8 m/s, a posicao e extrapolada por ate 3 s e
     simulada junto com o robo (raio 25 cm). Se o contato vem antes do que o robo leva para parar (v/a + t + 0.3 s)
     -> para; ate 1.5 s depois disso -> no maximo 0.3 m/s. So contato com o robo ANDANDO conta: a pessoa que cruza
     a frente faz o robo esperar antes da linha dela; a que vai passar atras dele nao o segura. Por que: a pessoa
     que atravessa o corredor de lado so entra no campo da frente quando ja esta na lateral do robo (missao com
     pessoas, 30/11: 3 pessoas tocaram a lateral com o robo a 0.3-0.6 m/s). Depois que a previsao some, segura
     a parada mais 1.5 s: a pessoa encostada na lateral entra na regiao do proprio robo (ignorada) e o rastro some.
Publica /safety/state ('livre' | 'reduzindo' | 'parado' | 'sem_sensor') a cada mudanca e a 2 Hz; registra a causa
de cada parada.
"""
import math
from collections import deque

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
HIGH_FORK = 0.60                    # ... ate aqui; acima, nivel elevado: a carga nao cruza o plano (ver loaded)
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
CMD_TIMEOUT = 0.5                   # s sem comando novo -> parar
WATCH_DT = 0.05
# rastreio de obstaculos em movimento
TRACK_GAP = 0.15                    # m entre pontos vizinhos do mesmo segmento
SEG_MAX = 0.60                      # m: segmento maior que isso e parede/estante, nao pessoa
TRACK_RANGE = 8.0
TRACK_GATE = 0.30                   # m entre a posicao prevista e a medida para ser o mesmo objeto
TRACK_TTL = 0.5                     # s sem ver -> esquece
TRACK_WINDOW = 6                    # leituras (~0.5 s) para medir a velocidade
MOVE_MIN_SPAN, MOVE_MIN_V, MOVE_MAX_V = 0.3, 0.35, 1.8
MOVE_HORIZON = 3.0
R_MOVER = 0.25                      # raio de uma pessoa em volta do ponto rastreado
MOVE_HOLD = 1.5                     # s parado depois que a previsao de contato com quem anda some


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
        self.last_cmd = None                # (v, w, t) do ultimo comando recebido
        self.idle_sent = False              # ja mandou parar por falta de comando
        self.odom_hist = deque(maxlen=150)  # (t, x, y, yaw) para achar a pose no instante de cada scan
        self.tracks = []                    # dicts: k (lidar), p, v (frame odom), t, age
        self.mover = None                   # (velocidade) do obstaculo em movimento da ultima parada
        self.hold_until = -1e9              # parada por pessoa em movimento: segura ate este instante
        for k in MOUNTS:
            self.create_subscription(LaserScan, f'/safety/{k}', lambda m, k=k: self._on_scan(k, m), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(JointState, '/joint_states', self._on_js, 10)
        self.create_subscription(PolygonStamped, '/safety/mute', self._on_mute, 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.out = self.create_publisher(Twist, '/cmd_vel_safe', 10)
        self.pub_state = self.create_publisher(String, '/safety/state', 10)
        self.create_timer(0.5, self._heartbeat)
        self.create_timer(WATCH_DT, self._watch)
        self.get_logger().info('monitor de seguranca pronto')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @property
    def loaded(self):
        # garfo alto (pegar no nivel de 1.5 m): o palete, se houver, esta muito acima do plano dos lidars; no plano o
        # contorno e o dos garfos. Com o contorno da carga (+-0.55) o encaixe no nivel elevado parava no montante do
        # vao com o garfo ainda vazio (robo 5 graus torto, corrigindo)
        return LOADED_FORK < self.fork < HIGH_FORK

    def outline(self):
        return [BODY, LOAD if self.loaded else FORKS]

    def _on_scan(self, k, m):
        mx, my, myaw = MOUNTS[k]
        r = np.asarray(m.ranges, float)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment + myaw
        ok = np.isfinite(r) & (r > m.range_min) & (r < m.range_max)
        self.pts[k] = (np.stack([mx + r[ok] * np.cos(a[ok]), my + r[ok] * np.sin(a[ok])], 1), self.now())
        self._track_scan(k, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, r, a, mx, my, m.range_min,
                         min(m.range_max, TRACK_RANGE))

    # ---------- obstaculos em movimento ----------
    def _odom_at(self, ts):
        h = self.odom_hist
        if len(h) < 2 or ts < h[0][0] - 0.2 or ts > h[-1][0] + 0.2:
            return None
        if ts <= h[0][0]:
            return h[0][1:]
        if ts >= h[-1][0]:
            return h[-1][1:]
        for i in range(len(h) - 1, 0, -1):
            if h[i - 1][0] <= ts:
                (t0, x0, y0, a0), (t1, x1, y1, a1) = h[i - 1], h[i]
                f = (ts - t0) / max(t1 - t0, 1e-6)
                da = math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))
                return x0 + f * (x1 - x0), y0 + f * (y1 - y0), a0 + f * da
        return None

    def _track_scan(self, k, ts, r, a, mx, my, rmin, rmax):
        pose = self._odom_at(ts)
        if pose is None:
            return
        valid = np.isfinite(r) & (r > rmin) & (r < rmax)
        rr = np.where(valid, r, 0.0)
        X, Y = mx + rr * np.cos(a), my + rr * np.sin(a)
        own = in_box(X, Y, SELF_BOX)
        if self.loaded:
            own |= in_box(X, Y, SELF_LOAD)
        fg = valid & ~own
        idx = np.flatnonzero(fg)
        cents = []
        if len(idx) >= 2:
            P = np.stack([X[idx], Y[idx]], 1)
            brk = np.flatnonzero((np.diff(idx) > 1) | (np.hypot(*np.diff(P, axis=0).T) > TRACK_GAP)) + 1
            n = len(r)
            for seg in np.split(np.arange(len(idx)), brk):
                if len(seg) < 2 or np.hypot(*(P[seg[-1]] - P[seg[0]])) > SEG_MAX:
                    continue
                near = r[idx[seg]].min()
                # as duas pontas tem de estar na frente do vizinho (senao e a beira de uma sombra, que "anda")
                ends_ok = all(j < 0 or j >= n or not valid[j] or own[j] or r[j] > near + 0.3
                              for j in (idx[seg[0]] - 1, idx[seg[-1]] + 1))
                q = P[seg].mean(0)
                # nos garfos/carga quem decide e o campo fixo (garfo subindo/descendo cruza o plano do lidar)
                if ends_ok and not in_box(q[0], q[1], LOAD if self.loaded else FORKS, 0.1):
                    cents.append(q)
        x, y, th = pose
        c, s_ = math.cos(th), math.sin(th)
        C = [np.array([x + c * q[0] - s_ * q[1], y + s_ * q[0] + c * q[1]]) for q in cents]
        if C and self.mute is not None and self.now() - self.mute_t < MUTE_TTL:
            keep = ~inside_poly(np.array(C), self.mute)
            C = [q for q, kq in zip(C, keep) if kq]
        mine = [tr for tr in self.tracks if tr['k'] == k]
        pairs = sorted((np.hypot(*(tr['p'] + tr['v'] * (ts - tr['t']) - q)), i, j)
                       for i, tr in enumerate(mine) for j, q in enumerate(C))
        used_t, used_c = set(), set()
        for d, i, j in pairs:
            if d > TRACK_GATE or i in used_t or j in used_c:
                continue
            used_t.add(i)
            used_c.add(j)
            tr = mine[i]
            if ts - tr['t'] > 1e-3:
                tr['h'].append((ts, C[j]))
                t0, p0 = tr['h'][0]
                if ts - t0 > 0.1:    # velocidade media na janela: troca de associacao entre vizinhos nao vira 2 m/s
                    tr['v'] = (C[j] - p0) / (ts - t0)
                tr['p'], tr['t'], tr['age'] = C[j], ts, tr['age'] + 1
        others = [tr for tr in self.tracks if tr['k'] != k]
        mine = [tr for tr in mine if ts - tr['t'] < TRACK_TTL]
        mine += [{'k': k, 'p': C[j], 'v': np.zeros(2), 't': ts, 'age': 1, 'h': deque([(ts, C[j])], maxlen=TRACK_WINDOW)}
                 for j in range(len(C)) if j not in used_c]
        self.tracks = others + mine[:200]

    def _movers(self):
        t = self.now()
        out = []
        for tr in self.tracks:
            sp = float(np.hypot(*tr['v']))
            span = tr['h'][-1][0] - tr['h'][0][0]
            if span >= MOVE_MIN_SPAN and MOVE_MIN_V <= sp <= MOVE_MAX_V and t - tr['t'] < 0.3:
                out.append((tr['p'] + tr['v'] * (t - tr['t']), tr['v']))
        return out

    def _moving_contact(self, v, w):
        """Primeiro instante (ate 3 s) em que o robo, seguindo (v, w), encostaria numa pessoa em movimento."""
        M = self._movers()
        if not M:
            return None
        P0 = np.array([m[0] for m in M])
        V = np.array([m[1] for m in M])
        x0, y0, th0 = self.odom
        c0, s0 = math.cos(th0), math.sin(th0)
        boxes = self.outline()
        for t in np.arange(DT, MOVE_HORIZON + 1e-9, DT):
            th = w * t
            if abs(w) < 1e-3:
                px, py = v * t, 0.0
            else:
                px, py = v / w * math.sin(th), v / w * (1 - math.cos(th))
            X, Y, T = x0 + c0 * px - s0 * py, y0 + s0 * px + c0 * py, th0 + th
            Q = P0 + V * t
            dx, dy = Q[:, 0] - X, Q[:, 1] - Y
            c, s_ = math.cos(T), math.sin(T)
            fx, fy = c * dx + s_ * dy, -s_ * dx + c * dy
            hit = np.zeros(len(Q), bool)
            for b in boxes:
                hit |= in_box(fx, fy, b, HIT_MARGIN + R_MOVER)
            if hit.any():
                i = int(np.argmax(hit))
                # ponto de contato no frame do robo AGORA (para o registro)
                ex, ey = P0[i, 0] - x0, P0[i, 1] - y0
                self.hit_pt = (c0 * ex + s0 * ey, -s0 * ex + c0 * ey)
                self.mover = V[i]
                return t
        return None

    def _on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.odom = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        self.odom_hist.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, *self.odom))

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
        self.last_cmd = (v, w, self.now())
        self.idle_sent = False
        self._gate(v, w)

    def _watch(self):
        """Sem depender de comando novo: reavalia o ultimo com os scans atuais; sem comando ha 0.5 s, para."""
        if self.last_cmd is None:
            return
        v, w, t = self.last_cmd
        if self.now() - t > CMD_TIMEOUT:
            if not self.idle_sent:
                if abs(v) > 1e-3 or abs(w) > 1e-3:
                    self.get_logger().info(f'seguranca: sem comando ha {self.now() - t:.1f} s com o robo andando '
                                           f'(v {v:+.2f} w {w:+.2f}) -> parando')
                self.out.publish(Twist())
                self.idle_sent = True
            return
        if abs(v) > 0.02 or abs(w) > 0.02:
            self._gate(v, w)

    def _gate(self, v, w):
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
        moving = False
        if scale > 0.0 and (abs(v) > 0.02 or abs(w) > 0.02):
            vv = v if abs(v) > 0.02 else 0.0
            tm = self._moving_contact(vv, w)
            if tm is not None:
                need = abs(vv) / DECEL + T_REACT + 0.3 if vv else 1.0
                if tm <= need:
                    scale, tc, moving = 0.0, tm, True
                    self.hold_until = t + MOVE_HOLD
                elif abs(vv) > WARN_V and tm <= need + 1.5:
                    scale = min(scale, WARN_V / abs(vv))
            if scale > 0.0 and t < self.hold_until:
                scale = 0.0
        state = 'parado' if scale == 0.0 else ('reduzindo' if scale < 1.0 else 'livre')
        self.cache = (t, v, w, scale)
        out.linear.x, out.angular.z = v * scale, w * scale
        why = ''
        if state == 'parado' and state != self.state and tc is not None:
            hp = self.hit_pt
            why = (f' (v {v:+.2f} w {w:+.2f}, {"carregado" if self.loaded else "vazio"}, contato previsto em '
                   f'{tc:.1f} s, pontos em ({hp[0]:+.2f}, {hp[1]:+.2f})'
                   + (f', em movimento a {math.hypot(*self.mover):.1f} m/s' if moving else '') + ')')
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
