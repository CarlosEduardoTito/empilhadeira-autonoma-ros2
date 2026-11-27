#!/usr/bin/env python3
"""Encaixe guiado por ArUco: pegar um palete (marcador na carga) ou guardar o palete carregado num vao
(etiqueta de endereco na longarina).

Fases (a partir da pose de aproximacao, ~1 m antes do pre-encaixe, onde o Nav2 deixa o robo):
  1. parado, mede o marcador (media de varias deteccoes) -> linha de entrada no frame odom
  2. segue a linha a 0.12 m/s (controle de erro lateral + rumo), atualizando a linha enquanto o marcador
     esta no quadro; perto demais a camera perde o marcador e o final e feito so com odometria
  3. pegar: para com o carro do garfo a 3 cm da carga e sobe o garfo 15 cm
     guardar: para com o centro do palete no centro do vao e baixa o garfo
  4. recua em linha reta ate os garfos sairem
Usa SO camera, odometria (/odom, TF) e o estado do garfo. Nada de posicao real.

Uso como biblioteca: Docker(node).pick(marker_id) / .place(marker_id)
"""
import math

import rclpy
import tf2_ros
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# geometria (frame base_footprint = eixo dianteiro; ver URDF e pallet_models)
CARRIAGE_FACE = 0.36      # face do carro porta-garfos
PICK_GAP = 0.03           # carro para a 3 cm da face da carga
LOADED_CX = CARRIAGE_FACE + PICK_GAP + 0.60   # centro do palete carregado (nominal)
LABEL_TO_SLOT = 0.60 - 0.0485                 # da etiqueta (4.85 cm dentro da face) ate o centro do vao
LIFT_H = 0.15
V_DOCK, V_SLOW = 0.12, 0.06
W_MAX = 0.35
K_PSI, K_E = 1.6, 8.0     # dinamica do erro lateral: s^2 + K_PSI s + v K_E (wn ~1 rad/s, amortecida)
FREEZE_DIST = 1.15        # m entre eixo e marcador: abaixo disso a linha nao e mais atualizada
PSI_MAX = 0.30            # rad (17 graus): maior desvio de rumo ao corrigir erro lateral (marcador fica no quadro)
STUCK_S = 25.0
CTRL_DT = 0.02            # periodo do laco de controle (50 Hz, a mesma taxa da odometria)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class DockError(RuntimeError):
    pass


class Docker:
    def __init__(self, node):
        self.n = node
        self.odom = None
        self.fork = None
        node.create_subscription(Odometry, '/odom', self._on_odom, 10)
        node.create_subscription(JointState, '/joint_states', self._on_js, 10)
        self.cmd = node.create_publisher(Twist, '/cmd_vel', 10)
        self.traj = node.create_publisher(JointTrajectory, '/fork_controller/joint_trajectory', 10)
        self.buf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.buf, node)
        self.log = []

    def _pub(self, t):
        self.cmd.publish(t)

    def _tick(self, dt=None):
        """Espera um periodo de controle (tempo simulado) processando TODA a fila de mensagens.
        Antes o laco girava a cada mensagem recebida: com muitas inscricoes ele publicava a centenas de Hz
        e a odometria ficava atrasada na fila."""
        t_end = self.now() + (CTRL_DT if dt is None else dt)
        while self.now() < t_end:
            rclpy.spin_once(self.n, timeout_sec=0.005)

    # ---------------- utilidades ----------------
    def _on_odom(self, m):
        p = m.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))

    def _on_js(self, m):
        if 'fork_joint' in m.name:
            self.fork = m.position[m.name.index('fork_joint')]

    def now(self):
        return self.n.get_clock().now().nanoseconds * 1e-9

    def spin(self, secs):
        t0 = self.now()
        while self.now() - t0 < secs:
            rclpy.spin_once(self.n, timeout_sec=0.02)

    def stop(self, settle=1.0):
        for _ in range(5):
            self._pub(Twist())
            self._tick()
        self.spin(settle)

    def wait_ready(self, timeout=60.0):
        t0 = self.now()
        while self.odom is None or self.fork is None or self.traj.get_subscription_count() == 0:
            rclpy.spin_once(self.n, timeout_sec=0.1)
            if self.now() - t0 > timeout:
                raise DockError('odometria/garfo nao ficaram prontos')

    def marker_in_odom(self, marker_id, newer_than):
        """(x, y, yaw da normal) do marcador no frame odom, ou None se nao houver deteccao nova."""
        try:
            tr = self.buf.lookup_transform('odom', f'aruco_{marker_id}', rclpy.time.Time())
        except tf2_ros.TransformException:
            return None
        st = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
        if st <= newer_than:
            return None
        q, t = tr.transform.rotation, tr.transform.translation
        nx, ny = 2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x)   # eixo z do marcador
        return t.x, t.y, math.atan2(ny, nx), st

    def observe(self, marker_id, n=8, timeout=6.0):
        """Media de n deteccoes com o robo parado."""
        got, last, t0 = [], 0.0, self.now()
        while len(got) < n:
            rclpy.spin_once(self.n, timeout_sec=0.02)
            m = self.marker_in_odom(marker_id, last)
            if m:
                got.append(m[:3])
                last = m[3]
            if self.now() - t0 > timeout:
                raise DockError(f'marcador {marker_id} nao visto ({len(got)} deteccoes)')
        x = sum(g[0] for g in got) / n
        y = sum(g[1] for g in got) / n
        a = math.atan2(sum(math.sin(g[2]) for g in got), sum(math.cos(g[2]) for g in got))
        return x, y, a

    def fork_to(self, h, secs=3.0):
        msg = JointTrajectory(joint_names=['fork_joint'])
        msg.points = [JointTrajectoryPoint(positions=[h], time_from_start=Duration(sec=int(secs)))]
        self.traj.publish(msg)
        self.spin(secs + 2.0)
        if abs(self.fork - h) > 0.02:
            raise DockError(f'garfo em {self.fork:.3f} m, pedido {h:.3f} m')

    def drive_straight(self, dist, speed):
        """Anda 'dist' m (negativo = re) mantendo o rumo inicial, pela odometria."""
        x0, y0, th0 = self.odom
        t0 = self.now()
        while math.hypot(self.odom[0] - x0, self.odom[1] - y0) < abs(dist):
            t = Twist()
            t.linear.x = math.copysign(speed, dist)
            t.angular.z = max(-W_MAX, min(W_MAX, -2.0 * wrap(self.odom[2] - th0)))
            self._pub(t)
            self._tick()
            if self.now() - t0 > abs(dist) / speed + STUCK_S:
                self.stop()
                raise DockError('travado andando reto')
        self.stop()

    def turn(self, angle, rate=0.3):
        th0, done, prev = self.odom[2], 0.0, self.odom[2]
        while abs(done) < abs(angle) - 0.005:
            t = Twist()
            t.angular.z = math.copysign(min(rate, 0.1 + 1.5 * (abs(angle) - abs(done))), angle)
            self._pub(t)
            self._tick()
            done += wrap(self.odom[2] - prev)
            prev = self.odom[2]
        self.stop()

    # ---------------- encaixe ----------------
    def _target(self, mx, my, ma, mode):
        """Linha de entrada: ponto final do eixo (px, py) e rumo h (olhando para a estante/palete)."""
        h = wrap(ma + math.pi)            # a normal do marcador aponta para o robo; o robo olha para o outro lado
        c, s = math.cos(h), math.sin(h)
        back = CARRIAGE_FACE + PICK_GAP if mode == 'pick' else LOADED_CX - LABEL_TO_SLOT
        return mx - back * c, my - back * s, h

    def follow(self, marker_id, mode):
        mx, my, ma = self.observe(marker_id)
        px, py, h = self._target(mx, my, ma, mode)
        line0, odom0 = (px, py, h), self.odom
        last, frozen, t0 = self.now(), False, self.now()
        hist = [(mx, my, ma)]
        x0, y0, _ = self.odom
        start_s = (px - x0) * math.cos(h) + (py - y0) * math.sin(h)
        if not 0.3 < start_s < 3.5:
            raise DockError(f'distancia ate o encaixe fora do esperado: {start_s:.2f} m')
        self.log = []
        while True:
            self._tick()
            x, y, th = self.odom
            m = None
            if not frozen:
                m = self.marker_in_odom(marker_id, last)
                if m:
                    last = m[3]
                    if math.hypot(m[0] - x, m[1] - y) < FREEZE_DIST:
                        frozen = True
                    else:
                        hist = (hist + [m[:3]])[-5:]
                        mx = sum(v[0] for v in hist) / len(hist)
                        my = sum(v[1] for v in hist) / len(hist)
                        ma = math.atan2(sum(math.sin(v[2]) for v in hist), sum(math.cos(v[2]) for v in hist))
                        px, py, h = self._target(mx, my, ma, mode)
                elif self.now() - last > 1.0:
                    frozen = True             # saiu do quadro: segue so com a odometria
            c, s = math.cos(h), math.sin(h)
            along = (px - x) * c + (py - y) * s          # quanto falta ao longo da linha
            e = -(x - px) * s + (y - py) * c             # erro lateral (+ = robo a esquerda da linha)
            psi = wrap(th - h)
            if along <= 0.0:
                break
            if self.now() - t0 > start_s / V_SLOW + STUCK_S:
                self.stop()
                raise DockError('encaixe nao terminou (travado?)')
            t = Twist()
            t.linear.x = V_DOCK if along > 0.25 else V_SLOW
            # rumo de referencia limitado: com erro grande o robo virava ate ~45 graus, a etiqueta saia do quadro
            # (camera +-34 graus) e a linha congelava cedo, na estimativa de longe (guardar com 10-13 cm de erro).
            # Com |e| < PSI_MAX*K_PSI/K_E (6 cm) a lei e a mesma de antes: -K_PSI*psi - K_E*e
            psi_ref = max(-PSI_MAX, min(PSI_MAX, -K_E / K_PSI * e))
            t.angular.z = max(-W_MAX, min(W_MAX, -K_PSI * (psi - psi_ref)))
            self._pub(t)
            # registro por passo: t, falta, erro lateral, rumo, linha congelada, marcador visto neste passo
            self.log.append((round(self.now() - t0, 2), round(along, 3), round(e, 4), round(math.degrees(psi), 2),
                             int(frozen), int(m is not None)))
        self.stop()
        x, y, th = self.odom
        return {'e_lat': -(x - px) * math.sin(h) + (y - py) * math.cos(h), 'psi': math.degrees(wrap(th - h)),
                'start': start_s, 'line0': line0, 'line': (px, py, h), 'odom0': odom0, 'odom': (x, y, th),
                'congelou_falta': next((r[1] for r in self.log if r[4]), None),   # quanto faltava quando congelou
                'rumo_max': max((abs(r[3]) for r in self.log), default=0.0), 'log': list(self.log)}

    def pick(self, marker_id, back_out=1.3):
        self.fork_to(0.0)
        r = self.follow(marker_id, 'pick')
        self.fork_to(LIFT_H)
        self.drive_straight(-back_out, V_DOCK)
        return r

    def place(self, marker_id, back_out=1.3):
        r = self.follow(marker_id, 'place')
        self.fork_to(0.0)
        self.drive_straight(-back_out, V_DOCK)
        return r
