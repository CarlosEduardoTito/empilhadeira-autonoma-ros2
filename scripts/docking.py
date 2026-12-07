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

Pegar sem ArUco: Docker(node, pick_source='ml') usa a face de entrada do palete achada pelo detector de ML
(pallet_detector.py -> /pallet_faces) no lugar do marcador da carga. Guardar continua pela etiqueta da longarina.

Uso como biblioteca: Docker(node).pick(marker_id) / .place(marker_id)
"""
import math

import rclpy
from std_msgs.msg import String
import tf2_ros
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point32, PolygonStamped, PoseArray, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# geometria (frame base_footprint = eixo dianteiro; ver URDF e pallet_models)
CARRIAGE_FACE = 0.36      # face do carro porta-garfos
PICK_GAP = 0.03           # carro para a 3 cm da face da carga
LOADED_CX = CARRIAGE_FACE + PICK_GAP + 0.60   # centro do palete carregado (nominal)
LABEL_TO_SLOT = 0.60 - 0.0485                 # da etiqueta (4.85 cm dentro da face) ate o centro do vao
LIFT_H = 0.15
V_DOCK, V_SLOW = 0.12, 0.06   # V_DOCK: velocidade de referencia dos ganhos; V_SLOW: piso no fim do encaixe
# perfil do encaixe: acelera ate V_MAX_DOCK e freia com A_DEC de modo a chegar ao ponto final a V_SLOW, como um
# operador faria (antes: 0.12 m/s constantes e 0.06 nos ultimos 25 cm, ~20 s para 2.2 m)
V_MAX_DOCK, A_ACC, A_DEC = 0.25, 0.25, 0.10
V_BACK = 0.25             # re para tirar os garfos (antes 0.12)
FORK_S, FORK_TOL, FORK_SETTLE = 2.0, 0.008, 0.6   # garfo: tempo da trajetoria, tolerancia, espera p/ a carga assentar
W_MAX = 0.35
K_PSI, K_E = 1.6, 8.0     # dinamica do erro lateral: s^2 + K_PSI s + v K_E (wn ~1 rad/s, amortecida) a V_DOCK;
                          # K_E e escalado por V_DOCK/v para manter v*K_E (mesma dinamica no tempo) a qualquer v
FREEZE_DIST = 1.15        # m entre eixo e marcador: abaixo disso a linha nao e mais atualizada
PSI_MAX = 0.30            # rad (17 graus): maior desvio de rumo ao corrigir erro lateral (marcador fica no quadro)
STUCK_S = 25.0
# muting da seguranca (safety_monitor): area ignorada pelos lidars de seguranca durante o encaixe, em relacao a
# face (marcador/etiqueta), ao longo da entrada: palete-alvo (pegar) ou vao (guardar) + painel do fundo
# guardar: +-0.80 cobre os montantes do vao (+-0.65 a 0.75); sem isso a previsao de giro parava o encaixe no meio
MUTE = {'pick': (-0.10, 1.55, 0.60), 'place': (-0.10, 1.45, 0.80)}   # (de, ate, meia largura) m
HOLD_MAX = 60.0           # s seguidos segurado pela seguranca -> desiste (DockError) em vez de esperar para sempre
# sem deteccao nova por GAP_FREEZE s a linha congela (marcador saiu do quadro). Era 1 s: com a maquina carregada
# (cena decorada + lidars de seguranca + simulacoes em paralelo) buracos de 1 s sao comuns e a linha congelava a
# 1.5-2 m na estimativa de longe (guardar com 4-11 cm de erro). Sem deteccao a linha nao muda de qualquer jeito;
# congelar cedo so impedia as correcoes de perto. O congelamento por distancia (FREEZE_DIST) continua.
GAP_FREEZE = 3.0
CTRL_DT = 0.02            # periodo do laco de controle (50 Hz, a mesma taxa da odometria)
# ML: a face do palete fica 0.85 cm a frente da placa do marcador (carga 1.18 m, placa 1.5 mm fora dela, palete 1.20)
ML_FACE_AHEAD = 0.60 - (0.59 + 0.0015)
FREEZE_DIST_ML = 1.30     # m entre eixo e face: abaixo disso os cantos de baixo ja sairam do quadro
ML_GATE = 0.40            # m: deteccao mais longe que isso da estimativa atual e outro palete
# palete no nivel elevado: o carro do garfo tapa a camera acima de ~1.38 m, entao o encaixe segue a placa com o garfo
# embaixo ate faltar RAISE_AT, para, congela a linha e sobe o garfo; o resto e so odometria. Em RAISE_AT a ponta dos
# garfos (1.46 m a frente do eixo) ainda esta ~22 cm antes do palete
RAISE_AT = 1.30
ENTER_ABOVE = 0.02        # garfo (curso) acima da base do palete: fundo do garfo 3 cm acima da longarina, 2.5 cm abaixo do tampo
FORK_V = 0.25             # m/s do garfo (limite da junta 0.3) para calcular o tempo da trajetoria


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class DockError(RuntimeError):
    pass


class Docker:
    def __init__(self, node, pick_source='aruco'):
        assert pick_source in ('aruco', 'ml')
        self.n = node
        self.odom = None
        self.fork = None
        self.pick_source = pick_source
        self.force_aruco = False     # pegar pela placa mesmo no modo ML (palete elevado)
        self.faces = None
        if pick_source == 'ml':
            node.create_subscription(PoseArray, '/pallet_faces', self._on_faces, 10)
        node.create_subscription(Odometry, '/odom', self._on_odom, 10)
        node.create_subscription(JointState, '/joint_states', self._on_js, 10)
        self.cmd = node.create_publisher(Twist, '/cmd_vel', 10)
        self.traj = node.create_publisher(JointTrajectory, '/fork_controller/joint_trajectory', 10)
        self.mute_pub = node.create_publisher(PolygonStamped, '/safety/mute', 10)
        self.safety, self.held = 'livre', 0.0      # estado da seguranca; tempo total segurado por ela (s)
        self.hold_run = 0.0                        # tempo segurado sem interrupcao (s)
        node.create_subscription(String, '/safety/state', lambda m: setattr(self, 'safety', m.data), 10)
        self.buf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.buf, node)
        self.log = []
        self.gt_fn = None    # pose real (x, y, yaw) para o registro do encaixe; a missao preenche

    def _pub(self, t):
        self.cmd.publish(t)

    def _tick(self, dt=None):
        """Espera um periodo de controle (tempo simulado) processando TODA a fila de mensagens.
        Antes o laco girava a cada mensagem recebida: com muitas inscricoes ele publicava a centenas de Hz
        e a odometria ficava atrasada na fila."""
        t0 = self.now()
        t_end = t0 + (CTRL_DT if dt is None else dt)
        while self.now() < t_end:
            rclpy.spin_once(self.n, timeout_sec=0.005)
        if self.safety in ('parado', 'sem_sensor'):
            self.held += self.now() - t0
            self.hold_run += self.now() - t0
            if self.hold_run > HOLD_MAX:
                self.hold_run = 0.0
                self.stop()
                self._mute(None, None, None, None)
                raise DockError(f'seguranca segurou o robo por mais de {HOLD_MAX:.0f} s (obstaculo no caminho)')
        else:
            self.hold_run = 0.0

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

    def stop(self, settle=0.3):
        # settle: espera depois de zerar o comando (era 1.0 s). Rodas a 3 rad/s^2 (0.54 m/s^2): o robo para em
        # ~0.1 s no fim do encaixe (0.06 m/s) e em ~0.5 s depois da re (0.25 m/s); 5 passos + 0.3 s cobrem isso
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

    def _on_faces(self, m):
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.faces = (st, [(p.position.x, p.position.y, yaw_of(p.orientation)) for p in m.poses])

    def face_in_odom(self, newer_than, ref=None):
        """Face de entrada de palete do detector de ML (x, y, yaw da normal para fora, stamp) no frame odom.
        Sem 'ref': a face a frente do robo, virada para ele, mais perto do eixo dele (o Nav2 deixa o robo de
        frente para o palete). Com 'ref' (x, y): a deteccao mais perto da estimativa atual, ate ML_GATE."""
        if self.faces is None or self.faces[0] <= newer_than or not self.faces[1]:
            return None
        st, fs = self.faces
        x, y, th = self.odom
        if ref is None:
            cand = []
            for f in fs:
                dx, dy = f[0] - x, f[1] - y
                along = dx * math.cos(th) + dy * math.sin(th)
                lat = -dx * math.sin(th) + dy * math.cos(th)
                if 0.5 < along < 5.0 and abs(wrap(f[2] - (th + math.pi))) < math.radians(40):
                    cand.append((abs(lat), f))
            if not cand:
                return None
            f = min(cand)[1]
        else:
            f = min(fs, key=lambda f: math.hypot(f[0] - ref[0], f[1] - ref[1]))
            if math.hypot(f[0] - ref[0], f[1] - ref[1]) > ML_GATE:
                return None
        return f[0], f[1], f[2], st

    def _ml(self, mode):
        return mode == 'pick' and self.pick_source == 'ml' and not self.force_aruco

    def _measure(self, marker_id, mode, newer_than, ref=None):
        if self._ml(mode):
            return self.face_in_odom(newer_than, ref)
        return self.marker_in_odom(marker_id, newer_than)

    def observe(self, marker_id, n=8, timeout=6.0, mode='pick'):
        """Media de n deteccoes com o robo parado."""
        got, last, t0 = [], 0.0, self.now()
        while len(got) < n:
            rclpy.spin_once(self.n, timeout_sec=0.02)
            m = self._measure(marker_id, mode, last, got[0][:2] if got else None)
            if m:
                got.append(m[:3])
                last = m[3]
            if self.now() - t0 > timeout:
                what = 'palete (ML)' if self._ml(mode) else f'marcador {marker_id}'
                raise DockError(f'{what} nao visto ({len(got)} deteccoes)')
        x = sum(g[0] for g in got) / n
        y = sum(g[1] for g in got) / n
        a = math.atan2(sum(math.sin(g[2]) for g in got), sum(math.cos(g[2]) for g in got))
        return x, y, a

    def fork_to(self, h, secs=FORK_S):
        """Move o garfo e espera chegar (+ FORK_SETTLE para a carga assentar). Antes esperava sempre secs + 2 s,
        inclusive quando o garfo ja estava na altura (5 s parados no inicio de cada pegar)."""
        if abs(self.fork - h) < FORK_TOL:
            return
        secs = max(secs, abs(h - self.fork) / FORK_V)    # subir/descer 1.5 m leva ~6 s
        msg = JointTrajectory(joint_names=['fork_joint'])
        msg.points = [JointTrajectoryPoint(positions=[h], time_from_start=Duration(sec=int(secs),
                                                                                  nanosec=int(secs % 1 * 1e9)))]
        self.traj.publish(msg)
        t0 = self.now()
        while self.now() - t0 < secs + 2.0:
            rclpy.spin_once(self.n, timeout_sec=0.02)
            if self.now() - t0 > secs and abs(self.fork - h) < FORK_TOL:
                break
        self.spin(FORK_SETTLE)
        if abs(self.fork - h) > 0.02:
            raise DockError(f'garfo em {self.fork:.3f} m, pedido {h:.3f} m')

    def drive_straight(self, dist, speed):
        """Anda 'dist' m (negativo = re) mantendo o rumo inicial, pela odometria."""
        x0, y0, th0 = self.odom
        t0, h0 = self.now(), self.held
        while math.hypot(self.odom[0] - x0, self.odom[1] - y0) < abs(dist):
            t = Twist()
            t.linear.x = math.copysign(speed, dist)
            t.angular.z = max(-W_MAX, min(W_MAX, -2.0 * wrap(self.odom[2] - th0)))
            self._pub(t)
            self._tick()
            if self.now() - t0 - (self.held - h0) > abs(dist) / speed + STUCK_S:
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
        if self._ml(mode):
            back -= ML_FACE_AHEAD         # mesmo ponto de parada do marcador: carro a 3 cm da carga
        return mx - back * c, my - back * s, h

    def follow(self, marker_id, mode, raise_h=None):
        """raise_h: nivel elevado -- garfo embaixo ate faltar RAISE_AT, ai para, congela a linha e sobe a raise_h.
        Pegar: garfo vazio no chao. Guardar: carga na altura de transporte (LIFT_H); com ela erguida a carga tapa a
        camera, entao tambem aqui o resto e so odometria."""
        ml = self._ml(mode)
        freeze = FREEZE_DIST_ML if ml else FREEZE_DIST
        self.log = []
        raised = raise_h is None
        if not raised:   # carro/carga embaixo: a camera precisa ver a placa/etiqueta (tambem na 2a tentativa)
            self.fork_to(0.0 if mode == 'pick' else LIFT_H)
        mx, my, ma = self.observe(marker_id, mode=mode)
        px, py, h = self._target(mx, my, ma, mode)
        line0, odom0 = (px, py, h), self.odom
        last, frozen, t0, h0 = self.now(), False, self.now(), self.held
        self._mute(mx, my, h, mode)
        mute_t = self.now()
        hist = [(mx, my, ma)]
        x0, y0, _ = self.odom
        start_s = (px - x0) * math.cos(h) + (py - y0) * math.sin(h)
        if not 0.3 < start_s < 3.5:
            raise DockError(f'distancia ate o encaixe fora do esperado: {start_s:.2f} m')
        v_cmd = V_SLOW
        while True:
            self._tick()
            x, y, th = self.odom
            m = None
            if not frozen:
                m = self._measure(marker_id, mode, last, (mx, my))
                if m:
                    last = m[3]
                    if math.hypot(m[0] - x, m[1] - y) < freeze:
                        frozen = True
                    else:
                        hist = (hist + [m[:3]])[-5:]
                        mx = sum(v[0] for v in hist) / len(hist)
                        my = sum(v[1] for v in hist) / len(hist)
                        ma = math.atan2(sum(math.sin(v[2]) for v in hist), sum(math.cos(v[2]) for v in hist))
                        px, py, h = self._target(mx, my, ma, mode)
                elif self.now() - last > GAP_FREEZE:
                    frozen = True             # saiu do quadro: segue so com a odometria
            c, s = math.cos(h), math.sin(h)
            along = (px - x) * c + (py - y) * s          # quanto falta ao longo da linha
            e = -(x - px) * s + (y - py) * c             # erro lateral (+ = robo a esquerda da linha)
            psi = wrap(th - h)
            if along <= 0.0:
                break
            if not raised and along <= RAISE_AT:
                self.stop(settle=0.1)
                frozen, raised = True, True       # o carro vai tapar a camera: daqui em diante so odometria
                t_r = self.now()
                self._mute(mx, my, h, mode)
                self.fork_to(raise_h)
                t0 += self.now() - t_r            # subir o garfo nao conta como "travado"
                mute_t, v_cmd = 0.0, V_SLOW
                continue
            if self.now() - mute_t > 0.5:          # renova o muting (expira em 30 s se o encaixe morrer)
                self._mute(mx, my, h, mode)
                mute_t = self.now()
            if self.now() - t0 - (self.held - h0) > start_s / V_SLOW + STUCK_S:
                self.stop()
                self._mute(None, None, None, None)
                raise DockError('encaixe nao terminou (travado?)')
            t = Twist()
            if self.safety == 'parado':
                v_cmd = V_SLOW                         # segurado pela seguranca: retoma devagar
            v_cmd = min(V_MAX_DOCK, math.sqrt(V_SLOW ** 2 + 2 * A_DEC * max(0.0, along)), v_cmd + A_ACC * CTRL_DT)
            t.linear.x = v_cmd
            # rumo de referencia limitado: com erro grande o robo virava ate ~45 graus, a etiqueta saia do quadro
            # (camera +-34 graus) e a linha congelava cedo, na estimativa de longe (guardar com 10-13 cm de erro).
            # Com |e| < PSI_MAX*K_PSI/k_e a lei e -K_PSI*psi - k_e*e, com k_e*v constante
            k_e = K_E * V_DOCK / v_cmd
            psi_ref = max(-PSI_MAX, min(PSI_MAX, -k_e / K_PSI * e))
            t.angular.z = max(-W_MAX, min(W_MAX, -K_PSI * (psi - psi_ref)))
            self._pub(t)
            # registro por passo: t, falta, erro lateral, rumo, linha congelada, marcador visto neste passo,
            # estado da seguranca, pose real (se a missao passou gt_fn)
            gt = self.gt_fn() if self.gt_fn else (math.nan,) * 3
            self.log.append((round(self.now() - t0, 2), round(along, 3), round(e, 4), round(math.degrees(psi), 2),
                             int(frozen), int(m is not None), self.safety,
                             round(gt[0], 3), round(gt[1], 3), round(math.degrees(gt[2]), 1)))
        self.stop()
        self._mute(None, None, None, None)   # fim do muting
        x, y, th = self.odom
        return {'e_lat': -(x - px) * math.sin(h) + (y - py) * math.cos(h), 'psi': math.degrees(wrap(th - h)),
                'start': start_s, 'line0': line0, 'line': (px, py, h), 'odom0': odom0, 'odom': (x, y, th),
                'congelou_falta': next((r[1] for r in self.log if r[4]), None),   # quanto faltava quando congelou
                'rumo_max': max((abs(r[3]) for r in self.log), default=0.0), 'log': list(self.log)}

    def _mute(self, fx, fy, h, mode):
        """Publica a area de muting (frame odom) a partir da face (fx, fy) e do rumo de entrada h; None limpa."""
        msg = PolygonStamped()
        msg.header.frame_id = 'odom'
        msg.header.stamp = self.n.get_clock().now().to_msg()
        if fx is not None:
            a0, a1, hw = MUTE[mode]
            c, s = math.cos(h), math.sin(h)
            for al, la in ((a0, -hw), (a1, -hw), (a1, hw), (a0, hw)):
                msg.polygon.points.append(Point32(x=fx + al * c - la * s, y=fy + al * s + la * c, z=0.0))
        self.mute_pub.publish(msg)

    def retreat(self, dist=1.5):
        """Depois de uma falha: limpa o muting e recua em linha reta (pela seguranca), para nao girar com os
        garfos dentro do palete/vao. Erros aqui so param o robo."""
        self._mute(None, None, None, None)
        try:
            self.drive_straight(-dist, V_BACK)
        except DockError:
            self.stop()

    def pick(self, marker_id, back_out=1.3):
        self.fork_to(0.0)
        r = self.follow(marker_id, 'pick')
        self.fork_to(LIFT_H)
        self.drive_straight(-back_out, V_BACK)
        return r

    def place(self, marker_id, back_out=1.3):
        r = self.follow(marker_id, 'place')
        self.fork_to(0.0)
        self.drive_straight(-back_out, V_BACK)
        return r
