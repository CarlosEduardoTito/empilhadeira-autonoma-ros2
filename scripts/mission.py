#!/usr/bin/env python3
"""Missao completa: ordens "palete A -> vao B" com Nav2 + encaixe por ArUco, medidas contra a posicao real.

Por ordem:
  1. Nav2 ate a pose de aproximacao do palete (pre-encaixe recuado 1 m)
  2. encaixe pela camera: pega (garfo 15 cm) e da re 2.2 m          (docking.Docker)
  3. Nav2 CARREGADO ate a aproximacao do vao de destino
  4. encaixe pela etiqueta da longarina: guarda e da re 2.2 m
No fim volta para a base. O robo usa SO Nav2/AMCL, camera e odometria; a posicao real (/ground_truth,
/gazebo/get_entity_state) serve SO para medir.

Uso: com nav.launch.py rodando -> python3 mission.py [--ml] [--curta]
     python3 mission.py --check [--curta]   (so confere as poses de aproximacao na planta, sem ROS)
     --curta: 2 ordens no estoque, perto da base, uma delas no nivel de 1.5 m (ORDERS_CURTAS)
"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_market as gm  # noqa: E402
import pallet_models as pm  # noqa: E402

# Aproximacao = pre-encaixe recuado ~1 m (o encaixe corrige o erro do Nav2 nesse trecho) e re depois de
# pegar/guardar so o necessario para girar (ver backout). Os dois pontos sao escolhidos POR ALVO: o robo gira no lugar ali (Nav2), entao o circulo de
# giro (1.49 m vazio, 1.70 m carregado) precisa de folga. Com 1 m fixo, no corredor leste (4.2 m) a frente do
# palete passou a 5 cm da parede girando. Preferencia: o mais perto do nominal com folga >= SPIN_MARGIN.
APPROACH_BACKS = [1.0, 0.9, 1.1, 0.8, 1.2, 0.7, 1.3, 0.6, 1.4, 0.5, 1.5, 0.4, 1.6, 0.3]
BACK_OUTS = [round(1.0 + 0.1 * i, 1) for i in range(21)]   # 1.0 a 3.0 m, da menor para a maior
BACKOUT_MARGIN = 0.20     # folga de giro (footprint do Nav2) pedida depois da re; aproximacoes usam SPIN_MARGIN
SPIN_MARGIN = 0.15
LOADED_CX = 0.36 + 0.03 + 0.60   # eixo -> centro do palete no fim do encaixe (pegar e guardar), ver docking.py
NAV_TIMEOUT = 400.0       # s simulados por trecho do Nav2
FALSE_SUCCESS_M = 0.5     # 'chegou' mais longe que isso do alvo = sucesso falso (repete o trecho)
ORDERS = [('pallet_3', 'drop_2'),   # estoque junto a parede -> salao
          ('pallet_1', 'drop_1'),   # doca de recebimento -> salao
          ('pallet_6', 'drop_3')]   # salao -> corredor leste
# --curta: 2 ordens no mesmo corredor do estoque, perto da base: um palete do chao e um do nivel de 1.5 m
ORDERS_CURTAS = [('pallet_5', 'rackM_f1_b2_s0'),   # chao da estante N -> chao da M, do outro lado do corredor
                 ('pallet_7', 'rackN_f0_b2_s0')]   # nivel 1.5 m da M -> chao da N (onde estava o pallet_5)
if '--curta' in sys.argv:
    ORDERS = ORDERS_CURTAS
# --mercearia: do chao do estoque para o nivel de 1.5 m da mercearia (gen_market.HIGH_DROPS); no mundo
# market_ml_mercearia.world uma pessoa cruza o corredor da mercearia na frente do robo
ORDERS_MERCEARIA = [('pallet_4', 'row1_f0_b3_s1')]
if '--mercearia' in sys.argv:
    ORDERS = ORDERS_MERCEARIA
LOADED_FRONT = 0.36 + 0.03 + pm.PALLET_X   # frente do palete carregado (frame do eixo dianteiro)
PALLET_NAMES = [p[0] for p in gm.PALLETS]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def slot_of(dest):
    sn = gm.DROPS.get(dest, dest)
    return sn, gm.SLOTS[sn]


_SPIN_RECTS = None


def spin_rects():
    """Obstaculos para o circulo de giro: paredes, montantes, balcoes + vaos de estante e docas (paletes ficam neles)."""
    global _SPIN_RECTS
    if _SPIN_RECTS is None:
        import gen_keepout as gk
        _SPIN_RECTS = gm.obstacle_rects(skip=PALLET_NAMES) + gk.keepout_rects()
    return _SPIN_RECTS


def spot(x, y, ay, ks, radius):
    """Ponto do eixo a k m do centro do alvo (de frente para ele) onde o robo consegue girar: (k, folga)."""
    best = None
    for k in ks:
        c = gm.circle_clear(x - k * math.cos(ay), y - k * math.sin(ay), radius, spin_rects())[0]
        if c >= SPIN_MARGIN:
            return k, c
        if best is None or c > best[1]:
            best = (k, c)
    return best


def approach(x, y, yaw, loaded=False, info=False):
    """Pose de aproximacao (eixo, rumo para o alvo) para o Nav2; vazio p/ pegar, carregado p/ guardar."""
    px, py, ay = gm.pre_pick(x, y, yaw)
    k0 = math.hypot(px - x, py - y)
    k, c = spot(x, y, ay, [k0 + b for b in APPROACH_BACKS], gm.R_LOADED if loaded else gm.R_EMPTY)
    pose = (x - k * math.cos(ay), y - k * math.sin(ay), ay)
    return (pose, k - k0, c) if info else pose


def backout(x, y, yaw, loaded, info=False):
    """Distancia de re depois do encaixe (pegar: sai carregado; guardar: sai vazio): a MENOR re cujo circulo de giro
    tem folga >= BACKOUT_MARGIN; se nenhuma tem, a de maior folga. Antes era 2.2 m quase sempre, mas 1.3-1.7 m ja
    bastam e, em corredor estreito, 2.2 m levava o robo para perto da estante do outro lado (folga 16 cm x 46 cm)."""
    # o giro depois da re e feito pelo Nav2, cujo footprint e SEMPRE o carregado (frente 1.60 m), entao o raio e
    # R_LOADED mesmo saindo vazio (com R_EMPTY a re de 1.4 m dava "25 cm" que para o Nav2 eram ~4 cm: o Spin e o
    # RPP acusaram colisao e o robo nao saiu do lugar)
    ay = gm.pre_pick(x, y, yaw)[2]
    R = gm.R_LOADED
    best = None
    for b in BACK_OUTS:
        k = LOADED_CX + b
        c = gm.circle_clear(x - k * math.cos(ay), y - k * math.sin(ay), R, spin_rects())[0]
        if c >= BACKOUT_MARGIN:
            best = (b, c)
            break
        if best is None or c > best[1]:
            best = (b, c)
    return best if info else best[0]


def clear(x, y, yaw, rects, front):
    """Menor distancia entre o contorno do robo (frente = garfos ou palete carregado) e os obstaculos."""
    c, s = math.cos(yaw), math.sin(yaw)
    xr, hw = gm.FOOT[0], gm.FOOT[2]
    pts = [(xr + (front - xr) * i / 28, sy * hw) for i in range(29) for sy in (1, -1)]
    pts += [(fx, -hw + 2 * hw * i / 10) for i in range(11) for fx in (xr, front)]
    best = (math.inf, '')
    for fx, fy in pts:
        px, py = x + c * fx - s * fy, y + s * fx + c * fy
        for r in rects:
            d = gm.dist_rect(px, py, r)
            if d < best[0]:
                best = (d, r[0])
    return best


def pallet_rect(name, x, y, yaw):
    hx, hy = (pm.PALLET_X / 2, pm.PALLET_Y / 2) if abs(math.sin(yaw)) < 0.5 else (pm.PALLET_Y / 2, pm.PALLET_X / 2)
    return (name, x - hx, y - hy, x + hx, y + hy)


def check():
    """Na planta: aproximacoes livres (vazia p/ pegar, carregada p/ guardar) e vaos de destino vazios."""
    static = gm.obstacle_rects(skip=PALLET_NAMES)
    where = {p[0]: p[2:5] for p in gm.PALLETS}
    ok = True
    for pallet, dest in ORDERS:
        sn, (sx, sy, syaw) = slot_of(dest)
        others = [pallet_rect(p, *where[p]) for p in where if p != pallet]
        a1, b1, g1 = approach(*where[pallet], loaded=False, info=True)
        d1, w1 = clear(*a1, static + others + [pallet_rect(pallet, *where[pallet])], gm.FOOT[1])
        r1, gr1 = backout(*where[pallet], loaded=True, info=True)
        a2, b2, g2 = approach(sx, sy, syaw, loaded=True, info=True)
        d2, w2 = clear(*a2, static + others, LOADED_FRONT)
        r2, gr2 = backout(sx, sy, syaw, loaded=False, info=True)
        busy = [p for p in where if math.dist(where[p][:2], (sx, sy)) < 0.5]
        print(f'{pallet} -> {dest} ({sn}): vao {"OCUPADO por " + busy[0] if busy else "vazio"}\n'
              f'   pegar  : aproximacao +{b1:.1f} m (contorno {d1 * 100:.0f} cm de {w1}; giro vazio {g1 * 100:.0f} cm) | '
              f're {r1:.1f} m (giro carregado {gr1 * 100:.0f} cm)\n'
              f'   guardar: aproximacao +{b2:.1f} m (contorno {d2 * 100:.0f} cm de {w2}; giro carregado {g2 * 100:.0f} cm) | '
              f're {r2:.1f} m (giro com footprint do Nav2 {gr2 * 100:.0f} cm)')
        # circulo de giro = giro de 360 graus (conservador: o Nav2 gira no maximo 180). Abaixo da meta so avisa;
        # abaixo do footprint_padding do Nav2 (5 cm) reprova.
        g = min(g1, gr1, g2, gr2)
        if g < SPIN_MARGIN:
            print(f'   AVISO: folga de giro {g * 100:.0f} cm < meta {SPIN_MARGIN * 100:.0f} cm')
        ok &= d1 > 0.10 and d2 > 0.10 and not busy and g >= 0.05
        where[pallet] = (sx, sy, syaw)
    hx, hy, hyaw = gm.HOME
    print(f'base: folga {clear(hx, hy, hyaw, static + [pallet_rect(p, *where[p]) for p in where], gm.FOOT[1])[0] * 100:.0f} cm')
    print('CHECK OK' if ok else 'CHECK FALHOU')
    return ok


def main():
    import rclpy
    import tf2_ros
    from std_msgs.msg import Int32
    from gazebo_msgs.srv import GetEntityState
    from geometry_msgs.msg import Quaternion
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    import docking as dk

    rclpy.init()
    n = rclpy.create_node('mission', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    st = {'gt': None, 'len': 0.0, 'last': None, 'clear': None, 'rects': None, 'front': gm.FOOT[1], 'recov': 0}

    def on_gt(m):
        p = m.pose.pose.position
        if st['last']:
            st['len'] += math.hypot(p.x - st['last'][0], p.y - st['last'][1])
        st['last'] = (p.x, p.y)
        st['gt'] = m.pose.pose
        st['hist'] = (st.get('hist', []) + [(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y,
                                              yaw_of(m.pose.pose.orientation))])[-400:]
        if st['rects'] is not None:
            d = clear(p.x, p.y, yaw_of(m.pose.pose.orientation), st['rects'], st['front'])
            if st['clear'] is None or d[0] < st['clear'][0]:
                st['clear'] = (d[0], d[1], (round(p.x, 1), round(p.y, 1)))

    n.create_subscription(Odometry, '/ground_truth', on_gt, 10)
    from geometry_msgs.msg import Twist
    n.create_subscription(Twist, '/cmd_vel', lambda m: st.__setitem__('cmd', (m.linear.x, m.angular.z)), 10)
    n.create_subscription(Int32, '/localization/recoveries', lambda m: st.__setitem__('recov', m.data), 10)
    # diagnostico de trecho que falha: caminho planejado e costmaps (os costmaps publicam com transient_local)
    from nav_msgs.msg import OccupancyGrid, Path
    from nav2_msgs.srv import ClearEntireCostmap
    from rclpy.qos import DurabilityPolicy, QoSProfile
    n.create_subscription(Path, '/plan', lambda m: st.__setitem__('plan', m), 10)
    qmap = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for cm in ('global_costmap', 'local_costmap'):
        n.create_subscription(OccupancyGrid, f'/{cm}/costmap', lambda m, cm=cm: st.__setitem__(cm, m), qmap)
    clear_cli = [n.create_client(ClearEntireCostmap, f'/{cm}/clear_entirely_{cm}')
                 for cm in ('global_costmap', 'local_costmap')]
    trace_dir = os.environ.get('MISSION_TRACE', os.path.expanduser('~/forklift_out/trace'))
    os.makedirs(trace_dir, exist_ok=True)
    buf = tf2_ros.Buffer()
    tfl = tf2_ros.TransformListener(buf, n)  # noqa: F841
    ac = ActionClient(n, NavigateToPose, 'navigate_to_pose')
    cli = n.create_client(GetEntityState, '/gazebo/get_entity_state')
    # --ml (ou PICK_SOURCE=ml): pega o palete pela face achada pelo detector de ML (pallet_detector.py), sem ArUco
    pick_source = 'ml' if '--ml' in sys.argv else os.environ.get('PICK_SOURCE', 'aruco')
    print(f'pegar por: {pick_source}', flush=True)
    d = dk.Docker(n, pick_source=pick_source)
    hx, hy, hyaw = gm.HOME
    ch, sh = math.cos(hyaw), math.sin(hyaw)

    def now():
        return n.get_clock().now().nanoseconds * 1e-9

    def entity(name):
        fut = cli.call_async(GetEntityState.Request(name=name, reference_frame='world'))
        rclpy.spin_until_future_complete(n, fut, timeout_sec=5)
        p = fut.result().state.pose
        return p.position.x, p.position.y, p.position.z, yaw_of(p.orientation)

    def robot_frame(px, py):
        g = st['gt']
        gx, gy, gyaw = g.position.x, g.position.y, yaw_of(g.orientation)
        c, s = math.cos(gyaw), math.sin(gyaw)
        return c * (px - gx) + s * (py - gy), -s * (px - gx) + c * (py - gy), gyaw

    def gt_pose():
        g = st['gt']
        return g.position.x, g.position.y, yaw_of(g.orientation)

    d.gt_fn = gt_pose     # pose real em cada passo do registro do encaixe
    LOG_HEADER = 't,falta,e_lat,rumo_graus,congelada,marcador_visto,seguranca,gt_x,gt_y,gt_yaw_graus\n'

    def diag(tag, r, gt0, cx, cy):
        """O que da para afirmar sobre o encaixe sem misturar referenciais: quanto a linha da camera mudou
        entre a 1a medida (parado, de longe) e a ultima, e quanto o robo terminou fora dela (odometria).
        (Separar 'erro da linha' de 'deriva da odometria' exigiria o instante de cada atualizacao da linha.)"""
        lx0, ly0, _ = r['line0']
        lx, ly, lh = r['line']
        moved = -(lx0 - lx) * math.sin(lh) + (ly0 - ly) * math.cos(lh)
        fz = r.get('congelou_falta')
        print(f"  [diag {tag}] linha da camera mudou {moved * 100:+.1f} cm desde a 1a medida | rumo max "
              f"{r.get('rumo_max', 0):.0f} graus | linha congelou faltando {('%.2f m' % fz) if fz is not None else '-'} | "
              f"robo x linha no fim (odometria) {r['e_lat'] * 100:+.1f} cm", flush=True)
        with open(os.path.join(trace_dir, f'{len(os.listdir(trace_dir)):02d}_encaixe_{tag}.csv'), 'w') as fh:
            fh.write(LOG_HEADER + '\n'.join(','.join(map(str, row)) for row in r.get('log', [])) + '\n')
        return {'linha_mudou_cm': moved * 100, 'e_lat_cm': r['e_lat'] * 100, 'congelou_falta': fz,
                'rumo_max': r.get('rumo_max')}

    def fail_trace(tag, err):
        '''Registro do encaixe que falhou (o diag so grava os que terminam): passos do controle + pose real.'''
        with open(os.path.join(trace_dir, f'{len(os.listdir(trace_dir)):02d}_encaixe_{tag}_FALHA.csv'), 'w') as fh:
            fh.write(f'# {err}\n' + LOG_HEADER + '\n'.join(','.join(map(str, row)) for row in d.log) + '\n')

    def dock(row, tag, marker, mode, raise_h=None):
        '''Encaixe com uma 2a tentativa: se falhar, grava o registro, recua em linha reta ate o ponto onde o encaixe
        comecou e refaz o encaixe pela camera. Caso visto: palete raspando no montante do vao. (Voltar pelo Nav2 nao
        serve: com a estante a ~1 m e o palete nos garfos o RPP acusa "collision ahead" e nao sai do lugar.)'''
        o0 = d.odom

        def back_to_start():
            '''Recua ate o ponto onde o encaixe comecou (a pose de aproximacao, onde o robo cabe para girar).'''
            back = min(2.0, max(0.3, math.hypot(d.odom[0] - o0[0], d.odom[1] - o0[1])))
            d.retreat(back)
            return back

        try:
            return d.follow(marker, mode, raise_h)
        except dk.DockError as e:
            fail_trace(tag, e)
            row.setdefault('encaixe_2a', []).append(tag)
            print(f'  [{tag}] encaixe FALHOU ({e}): recuando {back_to_start():.2f} m para a 2a tentativa', flush=True)
            try:
                return d.follow(marker, mode, raise_h)
            except dk.DockError as e2:
                fail_trace(f'{tag}_2a', e2)
                # recuo fixo de 1.5 m (retreat padrao) deixava o robo carregado com a traseira a 10 cm da estante
                # do outro lado do corredor, e o Nav2 nao conseguia sair dali
                back_to_start()
                e2.retreated = True
                raise

    def amcl_error():
        try:
            tr = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except tf2_ros.TransformException:
            return None
        stamp = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
        tr = tr.transform
        ex = hx + ch * tr.translation.x - sh * tr.translation.y
        ey = hy + sh * tr.translation.x + ch * tr.translation.y
        # compara com a posicao real NO MESMO INSTANTE da TF (a TF mais recente pode ter ate ~1 s de atraso)
        hist = st.get('hist') or []
        if not hist:
            return None
        _, gx, gy, gyaw = min(hist, key=lambda h: abs(h[0] - stamp))
        return (math.hypot(ex - gx, ey - gy), math.degrees(wrap(yaw_of(tr.rotation) + hyaw - gyaw)))

    def plan_world():
        p = st.get('plan')
        if p is None or not p.poses:
            return []
        return [(hx + ch * q.pose.position.x - sh * q.pose.position.y,
                 hy + sh * q.pose.position.x + ch * q.pose.position.y) for q in p.poses]

    def save_failure(label):
        """Costmaps + caminho + pose real no instante da falha (para achar a causa depois)."""
        import numpy as np
        out = {}
        for cm in ('global_costmap', 'local_costmap'):
            m = st.get(cm)
            if m is not None:
                out[cm] = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
                o = m.info.origin.position
                out[cm + '_info'] = np.array([m.info.resolution, o.x, o.y, yaw_of(m.info.origin.orientation)])
        out['plan_world'] = np.array(plan_world())
        g_ = st['gt']
        out['gt'] = np.array([g_.position.x, g_.position.y, yaw_of(g_.orientation)])
        out['home'] = np.array([hx, hy, hyaw])
        f = os.path.join(trace_dir, f'falha_{label.replace(" ", "_")}.npz')
        np.savez_compressed(f, **out)
        print(f'  [diag] costmaps e caminho salvos em {f}', flush=True)

    def clear_costmaps():
        for c in clear_cli:
            if c.service_is_ready():
                fut = c.call_async(ClearEntireCostmap.Request())
                rclpy.spin_until_future_complete(n, fut, timeout_sec=5)

    def nav(label, wx, wy, wyaw, carried=None):
        """Trecho do Nav2; se falhar, tenta mais uma vez: com a localizacao reiniciada pelo vigia ou, senao, com os
        costmaps limpos (obstaculo que ja saiu -- uma pessoa -- pode ter ficado marcado e travado o planejador)."""
        r0 = st['recov']
        r = nav_once(label, wx, wy, wyaw, carried)
        if not r['ok'] and st['recov'] > r0:
            print('  [Nav2] o vigia reiniciou a localizacao durante o trecho: tentando de novo', flush=True)
            d.spin(3.0)
            r = nav_once(label + ' (2a tentativa)', wx, wy, wyaw, carried)
        elif not r['ok']:
            print('  [Nav2] trecho falhou: limpando os costmaps e tentando de novo', flush=True)
            clear_costmaps()
            d.spin(3.0)
            r = nav_once(label + ' (2a tentativa, costmaps limpos)', wx, wy, wyaw, carried)
        r['recuperacoes'] = st['recov'] - r0
        return r

    def nav_once(label, wx, wy, wyaw, carried=None):
        """Um trecho do Nav2 ate (wx, wy, wyaw) no MUNDO; mede tempo, percurso, chegada, AMCL e folga real."""
        static = gm.obstacle_rects(skip=PALLET_NAMES)
        st['rects'] = static + [pallet_rect(p, *(lambda e: (e[0], e[1], e[3]))(entity(p))) for p in PALLET_NAMES if p != carried]
        st['front'] = LOADED_FRONT if carried else gm.FOOT[1]
        st['clear'], st['len'] = None, 0.0
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        dx, dy = wx - hx, wy - hy
        g.pose.pose.position.x, g.pose.pose.position.y = ch * dx + sh * dy, -sh * dx + ch * dy
        myaw = wrap(wyaw - hyaw)
        g.pose.pose.orientation = Quaternion(z=math.sin(myaw / 2), w=math.cos(myaw / 2))
        ts, worst = now(), 0.0
        fut = ac.send_goal_async(g)
        rclpy.spin_until_future_complete(n, fut, timeout_sec=10)
        h = fut.result()
        if h is None or not h.accepted:
            st['rects'] = None
            return {'ok': False, 'status': 'REJEITADO', 'label': label}
        rf = h.get_result_async()
        trace, t_tr = [], 0.0
        while not rf.done() and now() - ts < NAV_TIMEOUT:
            rclpy.spin_once(n, timeout_sec=0.05)
            e = amcl_error()
            if e and e[0] > worst:
                worst = e[0]
            if now() - t_tr >= 0.2:          # trajetoria: real x AMCL x comando, a 5 Hz
                t_tr = now()
                try:
                    tf_ = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
                    ax = hx + ch * tf_.translation.x - sh * tf_.translation.y
                    ay = hy + sh * tf_.translation.x + ch * tf_.translation.y
                    ayaw = yaw_of(tf_.rotation) + hyaw
                except tf2_ros.TransformException:
                    ax = ay = ayaw = float('nan')
                gx, gy, gyaw = gt_pose()
                c_ = st.get('cmd', (0.0, 0.0))
                pw = plan_world()
                pl = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pw, pw[1:]))
                pe = pw[-1] if pw else (float('nan'), float('nan'))
                trace.append(f'{t_tr - ts:.1f},{gx:.3f},{gy:.3f},{gyaw:.3f},{ax:.3f},{ay:.3f},{ayaw:.3f},'
                             f'{c_[0]:.3f},{c_[1]:.3f},{(e[0] if e else float("nan")):.3f},'
                             f'{len(pw)},{pl:.2f},{pe[0]:.2f},{pe[1]:.2f}')
        fname = os.path.join(trace_dir, f'{len(os.listdir(trace_dir)):02d}_{label.replace(" ", "_")}.csv')
        with open(fname, 'w') as fh:
            fh.write('t,gt_x,gt_y,gt_yaw,amcl_x,amcl_y,amcl_yaw,v,w,amcl_err,plan_n,plan_len,plan_end_x,plan_end_y\n' + '\n'.join(trace) + '\n')
        if not rf.done():
            h.cancel_goal_async()
            status = 'TIMEOUT'
        else:
            status = {4: 'SUCESSO', 5: 'CANCELADO', 6: 'FALHOU'}.get(rf.result().status, str(rf.result().status))
        g0 = st['gt']
        off = math.hypot(g0.position.x - wx, g0.position.y - wy)
        if status == 'SUCESSO' and off > FALSE_SUCCESS_M:
            # controller_server do Humble: se a TF map->odom falha ao converter o alvo, ele compara o robo com a pose
            # zero -- com o robo perto da origem da odometria (a base) "chega" sem sair do lugar (missao 30/11)
            print(f'  [Nav2] respondeu "chegou" com o robo a {off:.1f} m do alvo: sucesso falso', flush=True)
            status = 'SUCESSO FALSO'
        if status != 'SUCESSO':
            save_failure(label)
        d.spin(1.5)                       # deixa o suavizador de velocidade do Nav2 zerar antes do encaixe
        st['rects'] = None
        g_ = st['gt']
        e = amcl_error()
        lat = -(g_.position.x - wx) * math.sin(wyaw) + (g_.position.y - wy) * math.cos(wyaw)
        r = {'ok': status == 'SUCESSO', 'status': status, 'label': label, 't': now() - ts, 'len': st['len'],
             'chegada_cm': math.hypot(g_.position.x - wx, g_.position.y - wy) * 100, 'lat_cm': lat * 100,
             'rumo': math.degrees(wrap(yaw_of(g_.orientation) - wyaw)), 'amcl_cm': e[0] * 100 if e else float('nan'),
             'amcl_pior_cm': worst * 100, 'folga_cm': st['clear'][0] * 100 if st['clear'] else float('nan'),
             'folga_com': st['clear'][1] if st['clear'] else ''}
        print(f"  [Nav2] {label}: {status} em {r['t']:.0f} s, {r['len']:.1f} m | chegada {r['chegada_cm']:.0f} cm "
              f"(lateral {r['lat_cm']:+.0f} cm, rumo {r['rumo']:+.1f} graus) | AMCL {r['amcl_cm']:.1f} cm "
              f"(pior no trecho {r['amcl_pior_cm']:.1f}) | menor folga real {r['folga_cm']:.0f} cm ({r['folga_com']})",
              flush=True)
        return r

    # ---------------- prontidao ----------------
    t0 = time.time()
    while st['gt'] is None or amcl_error() is None or not ac.server_is_ready() or not cli.service_is_ready():
        rclpy.spin_once(n, timeout_sec=0.2)
        if time.time() - t0 > 180:
            raise SystemExit('nao ficou pronto (gt/amcl/nav2/gazebo)')
    d.wait_ready()
    start = {p: entity(p) for p in PALLET_NAMES}
    print(f'pronto. AMCL inicial {amcl_error()[0] * 100:.1f} cm', flush=True)
    t_mission = now()

    results = []
    stuck = None      # palete que ficou nos garfos depois de uma ordem que falhou
    for k, (pallet, dest) in enumerate(ORDERS):
        sn, (sx, sy, syaw) = slot_of(dest)
        row = {'ordem': f'{pallet} -> {dest}', 'ok': False}
        t_order = now()
        print(f'\n=== ORDEM {pallet} -> {dest} ({sn}) ===', flush=True)
        try:
            # 1. ate o palete (pose planejada; o encaixe acha o palete pela camera)
            px, py, _, pyaw = start[pallet]
            row['nav1'] = nav(f'ate o {pallet}', *approach(px, py, pyaw, loaded=False))
            if not row['nav1']['ok']:
                raise dk.DockError('Nav2 nao chegou ao palete')
            # 2. pegar (no chao, ou no nivel elevado: placa na carga, garfo sobe perto da estante)
            lvl = gm.PALLET_Z.get(pallet, 0.0)
            d.fork_to(0.0)
            p0 = entity(pallet)
            gt0 = gt_pose()
            d.force_aruco = lvl > 0
            try:
                r = dock(row, 'pegar', gm.MARKER_ID[pallet], 'pick', lvl + dk.ENTER_ABOVE if lvl > 0 else None)
            finally:
                d.force_aruco = False
            p1 = entity(pallet)
            row['diag_pegar'] = diag('pegar', r, gt0, p0[0], p0[1])
            d.fork_to(lvl + dk.LIFT_H)
            p2 = entity(pallet)
            fx, fy, gyaw = robot_frame(p2[0], p2[1])
            row['pegar'] = {'empurrado_cm': math.dist(p0[:2], p1[:2]) * 100, 'subiu_cm': (p2[2] - p0[2]) * 100,
                            'desalinhado_cm': fy * 100, 'ctrl': r}
            print(f"  [pegar] empurrado {row['pegar']['empurrado_cm']:.1f} cm, subiu {row['pegar']['subiu_cm']:.1f} cm, "
                  f"palete x garfos {fy * 100:+.1f} cm (encaixe comecou a {r['start']:.2f} m)"
                  + (f" | nivel {lvl:.2f} m" if lvl > 0 else ''), flush=True)
            if row['pegar']['subiu_cm'] < 5:
                raise dk.DockError('palete nao subiu')
            d.drive_straight(-backout(px, py, pyaw, loaded=True), dk.V_BACK)
            if lvl > 0:
                d.fork_to(dk.LIFT_H)          # fora da estante: desce para andar com a carga baixa
            rel0 = robot_frame(*entity(pallet)[:2])[:2]
            # 3. carregado ate o vao
            row['nav2'] = nav(f'carregado ate {dest}', *approach(sx, sy, syaw, loaded=True), carried=pallet)
            rel1 = robot_frame(*entity(pallet)[:2])[:2]
            row['escorregou_cm'] = math.dist(rel0, rel1) * 100
            print(f"  [transporte] palete escorregou {row['escorregou_cm']:.1f} cm nos garfos", flush=True)
            if not row['nav2']['ok']:
                raise dk.DockError('Nav2 nao chegou ao vao')
            # 4. guardar (no chao, ou no nivel elevado: segue a etiqueta com a carga baixa, sobe a carga perto da
            # estante, entra so pela odometria, desce ate a carga apoiar nas longarinas e sai com o garfo no bolso)
            lvl_p = gm.HIGH_DROPS.get(sn, 0.0)
            gt0 = gt_pose()
            r = dock(row, 'guardar', gm.MARKER_ID[sn], 'place', lvl_p + dk.LIFT_H if lvl_p > 0 else None)
            row['diag_guardar'] = diag('guardar', r, gt0, sx, sy)
            d.fork_to(lvl_p + dk.ENTER_ABOVE if lvl_p > 0 else 0.0)
            d.drive_straight(-backout(sx, sy, syaw, loaded=False), dk.V_BACK)
            if lvl_p > 0:
                d.fork_to(0.0)                # fora da estante: garfo embaixo para andar
            p3 = entity(pallet)
            c, s = math.cos(syaw), math.sin(syaw)
            ex, ey = p3[0] - sx, p3[1] - sy
            rumo = math.degrees(wrap(p3[3] - syaw))
            row['guardar'] = {'prof_cm': (c * ex + s * ey) * 100, 'lat_cm': (-s * ex + c * ey) * 100,
                              'rumo': min(abs(rumo), 180 - abs(rumo)), 'no_chao': abs(p3[2] - lvl_p) < 0.02,
                              'nivel': lvl_p, 'z': p3[2], 'ctrl': r}
            gq = row['guardar']
            onde = f'na longarina ({p3[2]:.2f} m)' if lvl_p > 0 else 'no chao'
            print(f"  [guardar] lateral {gq['lat_cm']:+.1f} cm, profundidade {gq['prof_cm']:+.1f} cm, rumo "
                  f"{gq['rumo']:.1f} graus, {onde} {'SIM' if gq['no_chao'] else 'NAO'}", flush=True)
            row['ok'] = gq['no_chao'] and abs(gq['lat_cm']) < 15
        except dk.DockError as e:
            d.stop()
            row['erro'] = str(e)
            print(f'  FALHOU: {e}', flush=True)
            if not getattr(e, 'retreated', False):
                d.retreat()     # recua antes da proxima ordem (nao girar com os garfos no palete)
        row['palete'] = pallet
        row['t'] = now() - t_order
        print(f"  ordem {'CONCLUIDA' if row['ok'] else 'FALHOU'} em {row['t']:.0f} s simulados", flush=True)
        results.append(row)
        # Guardar (ou o trecho carregado) que falhou deixa o palete levantado nos garfos: com ele as proximas ordens
        # nao tem como dar certo (o robo ia ate o proximo palete carregando este e travava; caso visto). Cancela o
        # resto e volta para a base carregado, para alguem descarregar.
        zp = entity(pallet)[2]
        if not row['ok'] and zp > 0.05 and abs(zp - start[pallet][2]) > 0.05:   # nem no chao nem onde estava
            stuck = row['palete_nos_garfos'] = pallet
            print(f'  {pallet} continua nos garfos: ordens restantes canceladas, voltando para a base carregado',
                  flush=True)
            for p2, d2 in ORDERS[k + 1:]:
                results.append({'ordem': f'{p2} -> {d2}', 'ok': False, 'erro': 'cancelada (palete preso nos garfos)',
                                'palete': None, 't': 0.0})
                print(f'\n=== ORDEM {p2} -> {d2}: CANCELADA ===', flush=True)
            break

    print('\n=== VOLTA PARA A BASE ===', flush=True)
    home = nav('base', *gm.HOME, carried=stuck)
    t_total = now() - t_mission

    end = {p: entity(p) for p in PALLET_NAMES}
    moved = [p for p in PALLET_NAMES if p not in [r['palete'] for r in results]
             and math.dist(start[p][:2], end[p][:2]) > 0.01]
    navs = [r[k] for r in results for k in ('nav1', 'nav2') if k in r] + [home]
    ok = [r for r in results if r['ok']]
    print('\n===== RESUMO =====')
    print(f'ordens concluidas: {len(ok)}/{len(results)} | volta a base: {home["status"]} | '
          f'tempo total {t_total / 60:.1f} min simulados')
    print(f"encaixes refeitos (2a tentativa): {sum(len(r.get('encaixe_2a', [])) for r in results)}")
    print(f"Nav2: {sum(v['ok'] for v in navs)}/{len(navs)} trechos, {sum(v.get('len', 0) for v in navs):.0f} m; "
          f"chegada ate {max(v.get('chegada_cm', 0) for v in navs):.0f} cm; AMCL pior {max(v.get('amcl_pior_cm', 0) for v in navs):.1f} cm; "
          f"menor folga real {min(v.get('folga_cm', math.inf) for v in navs):.0f} cm")
    if ok:
        print(f"pegar: empurrado ate {max(r['pegar']['empurrado_cm'] for r in ok):.1f} cm, palete x garfos ate "
              f"{max(abs(r['pegar']['desalinhado_cm']) for r in ok):.1f} cm; escorregou no transporte ate "
              f"{max(r['escorregou_cm'] for r in ok):.1f} cm")
        print(f"guardar: lateral ate {max(abs(r['guardar']['lat_cm']) for r in ok):.1f} cm, profundidade ate "
              f"{max(abs(r['guardar']['prof_cm']) for r in ok):.1f} cm, rumo ate {max(r['guardar']['rumo'] for r in ok):.1f} graus")
    print('outros paletes empurrados (> 1 cm): ' + (', '.join(moved) or 'nenhum'))


if __name__ == '__main__':
    if '--check' in sys.argv:
        sys.exit(0 if check() else 1)
    main()
