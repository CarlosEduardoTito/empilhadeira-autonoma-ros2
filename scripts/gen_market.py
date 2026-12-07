#!/usr/bin/env python3
"""Gera worlds/market.world: atacarejo 40 x 30 m em tamanho real (recebimento, estoque, salao de vendas).

Uso: python3 gen_market.py [saida.world] [--png planta.png] [--check] [--sem-aruco-paletes] [--sem-decor] [--pessoas]
(--sem-decor: sem a camada visual de gen_decor.py -- piso, produtos, placas, caixas, pessoas; so visual)
(--sem-aruco-paletes: paletes sem marcador na carga, para pegar pelo detector de ML -> market_ml.world)
(--pessoas: pessoas animadas andando pelos corredores, ver gen_people.py -> market_ml_pessoas.world; elas param
 quando a empilhadeira esta no caminho. --pessoas-sem-ceder: seguem a rota sem olhar o robo, pior caso da
 avaliacao de seguranca -> market_ml_pessoas_sem_ceder.world)
Edite as listas/constantes abaixo (nao o .world). Metros, origem no centro; x para leste, y para norte.

Regras de projeto (empilhadeira de 2.76 m com garfos, 1.01 m de largura, gira em torno do eixo dianteiro):
- Girando no lugar ela varre um circulo de 1.49 m de raio vazia e ~1.70 m carregada (palete PBR).
  Corredores de trabalho = 4.5 m; corredor mais estreito = 4.2 m (leste do salao).
- Para pegar um palete no chao de uma estante: palete (1.2) + folga (0.15) + robo (2.76) = 4.1 m de fundo,
  por isso 4.5 m entre faces de estante.
- Lidar a ~2.1 m do chao: tudo que deve aparecer no mapa (paredes, painel de fundo das estantes, montantes,
  pilares, postes dos caixas, camara fria) passa de 2.1 m. Longarinas (vigas) a 1.5 m e 3.0 m ficam fora do
  plano do lidar. Paletes com carga (1.14 m) sao invisiveis ao lidar de proposito (nao entram no mapa).
- Estante porta-palete: montantes a cada 2.55 m, 2 paletes PBR por vao no nivel do chao (folga de 15 cm),
  painel de fundo de 4 m. O nivel de 1.5 m fica pronto para armazenagem elevada (garfo sobe ate 1.5 m).
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pallet_models import LABEL_SIDE, MAT, PALLET_X, PALLET_Y, aruco_plate, pallet  # noqa: E402

XMAX, YMAX = 20.0, 15.0
H = 6.0        # paredes externas e divisoria (pe-direito)
T = 0.2        # espessura das paredes
PART_X = -6.0  # divisoria: recebimento/estoque (oeste) x salao de vendas (leste)
LIDAR_Z = 2.1

RACK_H = 4.0
BAY = 2.55          # passo entre montantes (2 paletes PBR + 3 folgas de 15 cm + montante)
UPR = 0.10          # montante 10 x 10 cm
SLOT_DEPTH = 1.20   # fundo do vao = comprimento do palete
PANEL_T = 0.10
BEAM_Z = (1.45, 2.95)   # centro das longarinas (topo do 1o nivel em 1.50 m)

WALLS = [  # (nome, x1, y1, x2, y2)
    ('wall_s', -XMAX, -YMAX, XMAX, -YMAX),
    ('wall_n', -XMAX, YMAX, XMAX, YMAX),
    ('wall_w', -XMAX, -YMAX, -XMAX, YMAX),
    ('wall_e', XMAX, -YMAX, XMAX, YMAX),
    # divisoria com 2 portas de 5 m: y [-6, -1] (estoque <-> salao) e y [6, 11] (recebimento <-> salao)
    ('part_1', PART_X, -YMAX, PART_X, -6.0),
    ('part_2', PART_X, -1.0, PART_X, 6.0),
    ('part_3', PART_X, 11.0, PART_X, YMAX),
]

BLOCKS = []   # (nome, cx, cy, sx, sy, altura, material, zona) -- do chao ate 'altura'
DECOR = []    # (nome, cx, cy, sx, sy, sz, cz, material) -- longarinas etc. (fora do plano do lidar)
SLOTS = {}    # nome do vao -> (x, y, yaw) da posicao do palete
LABELS = {}   # nome do vao -> (x, y, z, yaw da normal) da etiqueta ArUco de endereco
LABEL_Z = 1.56   # centro da etiqueta: de 1.40 (base da longarina) a 1.72 m; acima da carga (topo 1.14 m)


def rack(name, axis, u0, nbays, v0, kind, zone, color='Gazebo/Blue'):
    """Estante porta-palete. axis='x': comprimento ao longo de x (faces olham para +-y); 'y': o contrario.
    u0 = centro do 1o montante; v0 = coordenada da borda inferior (em v) da estante.
    kind: 'single+' (face para +v, fundo em v0), 'single-' (face para -v, fundo em v0+1.3), 'double'."""
    depth = SLOT_DEPTH + PANEL_T if kind != 'double' else 2 * SLOT_DEPTH + PANEL_T
    u1 = u0 + nbays * BAY
    if kind == 'single+':
        panel_v, faces = v0 + PANEL_T / 2, [(v0 + depth, +1)]
    elif kind == 'single-':
        panel_v, faces = v0 + depth - PANEL_T / 2, [(v0, -1)]
    else:
        panel_v, faces = v0 + SLOT_DEPTH + PANEL_T / 2, [(v0, -1), (v0 + depth, +1)]

    def put(n, uc, vc, su, sv, h):
        if axis == 'x':
            BLOCKS.append((n, uc, vc, su, sv, h, color if 'upr' in n else 'Gazebo/Grey', zone))
        else:
            BLOCKS.append((n, vc, uc, sv, su, h, color if 'upr' in n else 'Gazebo/Grey', zone))

    def beam(n, uc, vc, su, z):
        if axis == 'x':
            DECOR.append((n, uc, vc, su, UPR, 0.10, z, 'Gazebo/Orange'))
        else:
            DECOR.append((n, vc, uc, UPR, su, 0.10, z, 'Gazebo/Orange'))

    put(f'{name}_panel', (u0 + u1) / 2, panel_v, u1 - u0 + UPR, PANEL_T, RACK_H)
    for fi, (fv, sgn) in enumerate(faces):
        vu = fv - sgn * UPR / 2          # montante rente a face
        for k in range(nbays + 1):
            put(f'{name}_upr{fi}_{k}', u0 + k * BAY, vu, UPR, UPR, RACK_H)
        for bi, z in enumerate(BEAM_Z):
            beam(f'{name}_beam{fi}_{bi}', (u0 + u1) / 2, fv - sgn * 0.10, u1 - u0, z)
        # longarina traseira do 1o nivel: o palete elevado apoia nas duas pontas (frente e fundo do vao)
        beam(f'{name}_beam{fi}_0t', (u0 + u1) / 2, fv - sgn * (SLOT_DEPTH - 0.10), u1 - u0, BEAM_Z[0])
        for k in range(nbays):
            for s, du in enumerate((0.70, 1.85)):
                u, v = u0 + k * BAY + du, fv - sgn * SLOT_DEPTH / 2
                yaw = math.pi / 2 if axis == 'x' else 0.0
                sn = f'{name}_f{fi}_b{k}_s{s}'
                SLOTS[sn] = (round(u, 3), round(v, 3), yaw) if axis == 'x' else (round(v, 3), round(u, 3), yaw)
                # etiqueta de endereco: na frente da longarina de baixo, centrada no vao, virada para o corredor
                lv = fv - sgn * (0.05 - 0.0015)
                if axis == 'x':
                    LABELS[sn] = (round(u, 3), round(lv, 4), LABEL_Z, math.pi / 2 if sgn > 0 else -math.pi / 2)
                else:
                    LABELS[sn] = (round(lv, 4), round(u, 3), LABEL_Z, 0.0 if sgn > 0 else math.pi)
    return depth


# ---- estoque (sudoeste): 3 fileiras ao longo de x, corredores de 4.5 m, acesso pelo leste (x > -11.15).
# Comecam 1.1 m depois da parede oeste: no 1o vao o robo precisa girar no lugar (raio 1.5-1.7 m).
rack('rackS', 'x', -18.8, 3, -14.85, 'single+', 'estoque')       # encostada na parede sul, face y=-13.55
rack('rackM', 'x', -18.8, 3, -9.05, 'double', 'estoque')         # faces y=-9.05 e y=-6.55
rack('rackN', 'x', -18.8, 3, -2.05, 'single-', 'estoque')        # face y=-2.05, fundo y=-0.75
# ---- salao de vendas (leste): fileiras ao longo de y (porta-palete de loja), corredores de 4.5 m
rack('row1', 'y', -8.0, 7, -0.8, 'double', 'salao', 'Gazebo/Red')        # x [-0.8, 1.7]
rack('row2s', 'y', -8.0, 3, 6.2, 'double', 'salao', 'Gazebo/Red')        # x [6.2, 8.7], y [-8, -0.35]
rack('row2n', 'y', 4.15, 2, 6.2, 'double', 'salao', 'Gazebo/Red')        # passagem de 4.5 m no meio
rack('row3', 'y', -8.0, 5, 13.2, 'double', 'salao', 'Gazebo/Red')        # x [13.2, 15.7], y [-8, 4.75]

BLOCKS += [
    ('cold_room', 18.2, 12.95, 3.4, 3.7, 3.0, 'Gazebo/White', 'salao'),       # camara fria (canto NE)
    ('column_1', -13.0, 8.5, 0.5, 0.5, H, 'Gazebo/Grey', 'recebimento'),     # pilares
    ('column_2', 0.45, 10.4, 0.5, 0.5, H, 'Gazebo/Grey', 'salao'),
    ('column_3', 14.45, 5.3, 0.5, 0.5, H, 'Gazebo/Grey', 'salao'),
    ('dock_door_1', -19.55, 3.5, 0.7, 0.2, 3.0, 'Gazebo/DarkGrey', 'recebimento'),   # batentes das docas
    ('dock_door_2', -19.55, 8.5, 0.7, 0.2, 3.0, 'Gazebo/DarkGrey', 'recebimento'),
    ('dock_door_3', -19.55, 13.5, 0.7, 0.2, 3.0, 'Gazebo/DarkGrey', 'recebimento'),
]
for i, x in enumerate((1.0, 3.5, 6.0, 8.5, 11.0, 13.5)):   # caixas: balcao 0.9 m + poste com numero 2.4 m
    BLOCKS.append((f'checkout_{i + 1}', x, -13.0, 0.6, 2.0, 0.9, 'Gazebo/Black', 'salao'))
    BLOCKS.append((f'checkout_post_{i + 1}', x, -11.9, 0.15, 0.15, 2.4, 'Gazebo/Yellow', 'salao'))

HOME = (-10.5, 13.0, 0.0)   # base/carregador da empilhadeira (x, y, yaw) = origem do mapa

# Marcas no chao (so visuais): (nome, x, y, sx, sy, material)
MARKS = [
    ('dock_1', -18.5, 11.0, 1.4, 1.2, 'Gazebo/Green'),
    ('dock_2', -18.5, 6.0, 1.4, 1.2, 'Gazebo/Green'),
    ('home', HOME[0] - 0.4, HOME[1], 2.9, 1.2, 'Gazebo/Yellow'),
]
DROPS = {   # vaos vazios no salao onde a empilhadeira abastece
    'drop_1': 'row1_f1_b4_s0',
    'drop_2': 'row2s_f0_b1_s1',
    'drop_3': 'row3_f1_b3_s0',
}
for dn, slot in DROPS.items():
    x, y, yaw = SLOTS[slot]
    sx, sy = (PALLET_X, PALLET_Y) if yaw == 0.0 else (PALLET_Y, PALLET_X)
    MARKS.append((dn, x, y, sx + 0.1, sy + 0.1, 'Gazebo/Blue'))

# (palete, carga, x, y, yaw, cor) -- yaw 0: garfos entram na direcao x; pi/2: direcao y
_P = [('pallet_1', 'load_1', 'dock_1', 'Gazebo/Red', 600),
      ('pallet_2', 'load_2', 'dock_2', 'Gazebo/Purple', 450),
      ('pallet_3', 'load_3', 'rackS_f0_b0_s0', 'Gazebo/Orange', 800),
      ('pallet_4', 'load_4', 'rackM_f1_b1_s1', 'Gazebo/Turquoise', 350),
      ('pallet_5', 'load_5', 'rackN_f0_b2_s0', 'Gazebo/Green', 700),
      ('pallet_6', 'load_6', 'row3_f0_b2_s0', 'Gazebo/Blue', 500),
      ('pallet_7', 'load_7', 'rackM_f1_b2_s1', 'Gazebo/Yellow', 300)]   # no nivel de 1.5 m (PALLET_Z)
SLOTS['dock_1'] = (-18.5, 11.0, 0.0)
SLOTS['dock_2'] = (-18.5, 6.0, 0.0)
PALLETS = [(pn, ln, *SLOTS[s][:3], m) for pn, ln, s, m, _ in _P]
# paletes no 1o nivel elevado (sobre as longarinas, topo em 1.50 m); os outros ficam no chao. Placa ArUco pequena e
# baixa na carga (pallet_models.SMALL_IDS) mesmo no mundo sem marcadores: o detector de ML so conhece palete no chao
LEVEL1_Z = BEAM_Z[0] + 0.05
PALLET_Z = {'pallet_7': LEVEL1_Z}
HIGH_SLOTS = {s: PALLET_Z[pn] for pn, _, s, _, _ in _P if pn in PALLET_Z}   # vao -> altura (sem etiqueta do chao)
# vaos de destino no 1o nivel elevado (guardar a 1.5 m): sem decoracao nesse nivel; a etiqueta do vao de chao fica,
# o robo se guia por ela (mesma posicao no corredor, logo abaixo da longarina)
HIGH_DROPS = {'row1_f0_b3_s1': LEVEL1_Z}   # mercearia
LOAD_MASS = {ln: kg for _, ln, _, _, kg in _P}

# ids ArUco (DICT_4X4_250): palete k -> k (placa na carga); vaos -> 20, 21, ... em ordem alfabetica
MARKER_ID = {pn: int(pn.split('_')[1]) for pn, *_ in PALLETS}
MARKER_ID.update({sn: 20 + i for i, sn in enumerate(sorted(LABELS))})


def wall_rect(x1, y1, x2, y2):
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    sx = abs(x2 - x1) + T if x1 != x2 else T
    sy = abs(y2 - y1) + T if y1 != y2 else T
    return cx - sx / 2, cy - sy / 2, sx, sy


def box_model(name, x, y, z, sx, sy, sz, material, collision=True):
    col = f'<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>' if collision else ''
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {z} 0 0 0</pose>
      <link name="link">
        {col}
        <visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>{MAT.format(material)}</visual>
      </link>
    </model>"""


def write_world(out, pallet_markers=True, decor=True, people=False, mercearia=False):
    body = ''
    for n, *w in WALLS:
        x, y, sx, sy = wall_rect(*w)
        body += box_model(n, x + sx / 2, y + sy / 2, H / 2, sx, sy, H, 'Gazebo/Grey')
    body += ''.join(box_model(n, x, y, h / 2, sx, sy, h, m) for n, x, y, sx, sy, h, m, _ in BLOCKS)
    body += ''.join(box_model(n, x, y, cz, sx, sy, sz, m) for n, x, y, sx, sy, sz, cz, m in DECOR)
    body += ''.join(box_model(n, x, y, 0.001, sx, sy, 0.002, m, collision=False) for n, x, y, sx, sy, m in MARKS)
    for pn, ln, x, y, yaw, mat in PALLETS:
        body += pallet(pn, x, y, yaw, LOAD_MASS[ln], mat,
                       MARKER_ID[pn] if pallet_markers or pn in PALLET_Z else None,
                       z=PALLET_Z.get(pn, 0.0) + (0.001 if pn in PALLET_Z else 0.0))   # palete + carga = um corpo
    # a etiqueta do vao de chao fica atras do palete elevado (1.40-1.72 m): nao vai (os ids das outras nao mudam)
    plates = ''.join(aruco_plate(f'label_{sn}', x, y, z, yaw, LABEL_SIDE, MARKER_ID[sn])
                     for sn, (x, y, z, yaw) in sorted(LABELS.items()) if sn not in HIGH_SLOTS)
    body += f"""
    <model name="rack_labels">
      <static>true</static>
      <link name="link">{plates}
      </link>
    </model>"""
    ground, extra = '\n    <include><uri>model://ground_plane</uri></include>', ''
    if decor:   # camada so visual (sem colisao): ver gen_decor.py
        import gen_decor
        ground, extra, summary = gen_decor.build(sys.modules[__name__])
        print(summary)
    body += extra
    if people:   # actors animados + corpo com colisao para os lidars
        import gen_people
        body += gen_people.sdf(ceder=people != 'sem_ceder', mercearia=mercearia)
    world = f"""<?xml version="1.0"?>
<!-- GERADO por scripts/gen_market.py -- edite o script, nao este arquivo -->
<sdf version="1.6">
  <world name="market">
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_update_rate>1000</real_time_update_rate>
      <ode><solver><iters>50</iters></solver></ode>
    </physics>
    <include><uri>model://sun</uri></include>{ground}
    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros><namespace>/gazebo</namespace></ros>
      <update_rate>20</update_rate>
    </plugin>
    <gui><camera name="user_camera"><pose>0 -36 30 0 0.78 1.5708</pose></camera></gui>{body}
  </world>
</sdf>
"""
    with open(out, 'w') as f:
        f.write(world)
    print(f'mundo salvo em {out}: {len(BLOCKS)} blocos, {len(DECOR)} longarinas, {len(MARKS)} marcas, '
          f'{len(PALLETS)} paletes')


# ---------------- verificacao geometrica (sem simulador) ----------------
FOOT = (-1.30, 1.46, 0.505)      # traseira, ponta dos garfos, meia largura (frame do eixo dianteiro)
R_EMPTY, R_LOADED = 1.49, 1.70   # raio varrido girando no lugar (vazia / com palete PBR)
APPROACH_GAP = 0.15              # ponta do garfo ate a face do palete na pose de pre-encaixe


def obstacle_rects(skip=()):
    out = []
    for n, *w in WALLS:
        x, y, sx, sy = wall_rect(*w)
        out.append((n, x, y, x + sx, y + sy))
    for n, x, y, sx, sy, *_ in BLOCKS:
        out.append((n, x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2))
    for pn, _, x, y, yaw, _ in PALLETS:
        if pn in skip:
            continue
        hx, hy = (PALLET_X / 2, PALLET_Y / 2) if abs(math.sin(yaw)) < 0.5 else (PALLET_Y / 2, PALLET_X / 2)
        out.append((pn, x - hx, y - hy, x + hx, y + hy))
    return out


def dist_rect(px, py, r):
    return math.hypot(max(r[1] - px, 0, px - r[3]), max(r[2] - py, 0, py - r[4]))


def footprint_clear(x, y, yaw, rects):
    c, s = math.cos(yaw), math.sin(yaw)
    xr, xf, hw = FOOT
    pts = []
    for i in range(29):
        fx = xr + (xf - xr) * i / 28
        pts += [(fx, hw), (fx, -hw)]
    for i in range(11):
        fy = -hw + 2 * hw * i / 10
        pts += [(xr, fy), (xf, fy)]
    best = (math.inf, '')
    for fx, fy in pts:
        px, py = x + c * fx - s * fy, y + s * fx + c * fy
        for r in rects:
            d = dist_rect(px, py, r)
            if d < best[0]:
                best = (d, r[0])
    return best


def circle_clear(x, y, radius, rects):
    d, who = min((dist_rect(x, y, r), r[0]) for r in rects)
    return d - radius, who


def pre_pick(x, y, yaw):
    """Pose do eixo dianteiro de frente para o palete (escolhe o lado com mais espaco)."""
    best = None
    for sgn in (1, -1):
        ay = yaw if sgn == 1 else yaw + math.pi   # robo olha na direcao 'ay' para o palete
        back = PALLET_X / 2 + APPROACH_GAP + FOOT[1]
        px, py = x - back * math.cos(ay), y - back * math.sin(ay)
        if abs(px) > XMAX or abs(py) > YMAX:
            continue
        d = footprint_clear(px, py, ay, obstacle_rects())[0]
        if best is None or d > best[0]:
            best = (d, px, py, ay)
    return best[1:]


def check():
    ok = True
    targets = [(pn, x, y, yaw) for pn, _, x, y, yaw, _ in PALLETS] + \
              [(dn, *SLOTS[s]) for dn, s in DROPS.items()]
    print(f'{"alvo":10s} {"pre-encaixe (eixo)":>22s} {"folga contorno":>16s} {"re ate girar":>13s} {"folga giro":>11s}')
    for name, x, y, yaw in targets:
        px, py, ay = pre_pick(x, y, yaw)
        rects = obstacle_rects(skip=(name,))
        fc, fwho = footprint_clear(px, py, ay, rects)
        # com o palete no garfo, recua ate conseguir girar carregada (raio 1.70 m)
        rev, gc, gwho = None, None, ''
        for i in range(0, 31):
            d = i * 0.1
            cx, cy = px - d * math.cos(ay), py - d * math.sin(ay)
            gc, gwho = circle_clear(cx, cy, R_LOADED, rects)
            if gc >= 0.05:
                rev = d
                break
        good = fc >= 0.10 and rev is not None
        ok &= good
        print(f'{name:10s} ({px:7.2f},{py:7.2f},{math.degrees(ay):5.0f}) {fc * 100:9.0f} cm ({fwho[:12]:12s}) '
              f'{"--" if rev is None else f"{rev:.1f} m":>8s} {gc * 100:7.0f} cm  {"OK" if good else "FALHA"}')
    hx, hy, hyaw = HOME
    fc, fwho = footprint_clear(hx, hy, hyaw, obstacle_rects())
    gc, gwho = circle_clear(hx, hy, R_EMPTY, obstacle_rects())
    print(f'home: folga do contorno {fc * 100:.0f} cm ({fwho}), folga girando vazia {gc * 100:.0f} cm ({gwho})')
    ok &= fc > 0.1 and gc > 0
    low = [n for n, *_, h, m, z in BLOCKS if h < LIDAR_Z and not n.startswith('checkout_') ]
    print('blocos baixos demais para o lidar (fora os balcoes, que tem poste):', low or 'nenhum')
    print('VERIFICACAO:', 'OK' if ok else 'FALHOU')
    return ok


def write_png(out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon, Rectangle

    fig, ax = plt.subplots(figsize=(14, 10.8), dpi=110)
    ax.add_patch(Rectangle((-XMAX, -YMAX), 2 * XMAX, 2 * YMAX, color='#f4f1ea', zorder=0))
    ax.add_patch(Rectangle((-XMAX, -YMAX), PART_X + XMAX, 2 * YMAX, color='#e8eef4', zorder=0))
    for n, *w in WALLS:
        x, y, sx, sy = wall_rect(*w)
        ax.add_patch(Rectangle((x, y), sx, sy, color='#555555', zorder=3))
    colors = {'Gazebo/Blue': '#1f5fbf', 'Gazebo/Red': '#c62828', 'Gazebo/Grey': '#8a8a8a',
              'Gazebo/Black': '#222222', 'Gazebo/White': '#b0bec5', 'Gazebo/DarkGrey': '#444',
              'Gazebo/Yellow': '#f9a825'}
    for n, x, y, sx, sy, h, m, _ in BLOCKS:
        ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, color=colors[m], lw=0, zorder=2))
    for n, x, y, sx, sy, sz, cz, m in DECOR:
        ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, color='#ff9800', alpha=0.5, lw=0, zorder=1))
    for name, (x, y, yaw) in SLOTS.items():
        if name.startswith('dock'):
            continue
        sx, sy = (PALLET_X, PALLET_Y) if yaw == 0.0 else (PALLET_Y, PALLET_X)
        ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, fill=False, ec='#999', lw=0.5, ls=':', zorder=1))
    mark_c = {'Gazebo/Green': '#4caf50', 'Gazebo/Blue': '#42a5f5', 'Gazebo/Yellow': '#fdd835'}
    for n, x, y, sx, sy, m in MARKS:
        ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, color=mark_c[m], alpha=0.45, zorder=1))
        ax.text(x, y - sy / 2 - 0.2, n, ha='center', va='top', fontsize=7, zorder=5)
    load_c = {'Gazebo/Red': '#e53935', 'Gazebo/Purple': '#8e24aa', 'Gazebo/Orange': '#fb8c00',
              'Gazebo/Turquoise': '#26a69a', 'Gazebo/Blue': '#1e88e5', 'Gazebo/Green': '#43a047'}
    for pn, ln, x, y, yaw, m in PALLETS:
        sx, sy = (PALLET_X, PALLET_Y) if yaw == 0.0 else (PALLET_Y, PALLET_X)
        ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, color='#a1887f', zorder=4))
        ax.add_patch(Rectangle((x - sx / 2 + 0.08, y - sy / 2 + 0.08), sx - 0.16, sy - 0.16, color=load_c[m], zorder=4))
        ax.text(x, y, pn.replace('pallet_', 'P'), ha='center', va='center', fontsize=8, weight='bold',
                color='white', zorder=5)
    hx, hy, hyaw = HOME
    c, s = math.cos(hyaw), math.sin(hyaw)
    xr, xf, hw = FOOT
    poly = [(hx + c * fx - s * fy, hy + s * fx + c * fy) for fx, fy in ((xr, hw), (xf, hw), (xf, -hw), (xr, -hw))]
    ax.add_patch(Polygon(poly, color='#ff9800', ec='k', zorder=4))
    ax.add_patch(Circle((hx, hy), R_LOADED, fill=False, ls='--', ec='#e65100', lw=1, zorder=4))
    ax.text(hx, hy - R_LOADED - 0.25, 'giro carregada (r=1.7 m)', ha='center', va='top', fontsize=7, color='#e65100')
    for txt, x, y in (('RECEBIMENTO', -13.0, 14.2), ('ESTOQUE', -15.8, -4.3), ('SALAO DE VENDAS', 7.0, 14.2),
                      ('caixas', 7.25, -14.4), ('camara\nfria', 18.2, 12.95), ('docas', -19.0, 1.8)):
        ax.text(x, y, txt, ha='center', va='center', fontsize=10, weight='bold', color='#333', zorder=6)
    for y in (-3.5, 8.5):
        ax.annotate('', xy=(-4.6, y), xytext=(-7.4, y), arrowprops=dict(arrowstyle='<->', color='#333'))
    for (x0, y0, x1, y1, lab) in ((-16, -13.55, -16, -9.05, '4.5 m'), (1.7, 1.0, 6.2, 1.0, '4.5 m'),
                                  (15.7, 1.0, 19.9, 1.0, '4.2 m'), (-6.0, 2.5, -0.8, 2.5, '5.2 m')):
        ax.annotate('', xy=(x1, y1), xytext=(x0, y0), arrowprops=dict(arrowstyle='<->', color='#555', lw=0.8))
        if lab:
            ax.text((x0 + x1) / 2 + 0.15, (y0 + y1) / 2 + 0.15, lab, fontsize=7, color='#333')
    ax.set_xlim(-XMAX - 0.5, XMAX + 0.5)
    ax.set_ylim(-YMAX - 0.5, YMAX + 0.5)
    ax.set_aspect('equal')
    ax.set_xticks(range(-20, 21, 5))
    ax.set_yticks(range(-15, 16, 5))
    ax.grid(True, alpha=0.25, zorder=0)
    ax.set_title('Atacarejo 40 x 30 m em tamanho real - empilhadeira (laranja, 2.76 x 1.01 m) na base; '
                 'P1..P6 = paletes PBR com carga; pontilhado = vaos de estante')
    fig.tight_layout()
    fig.savefig(out)
    print(f'planta salva em {out}')


def main():
    args = sys.argv[1:]
    png = None
    if '--png' in args:
        i = args.index('--png')
        png = args[i + 1]
        del args[i:i + 2]
    do_check = '--check' in args
    markers = '--sem-aruco-paletes' not in args
    decor = '--sem-decor' not in args
    people = 'sem_ceder' if '--pessoas-sem-ceder' in args else '--pessoas' in args
    mercearia = '--pessoa-mercearia' in args     # + pessoa_7 cruzando o corredor da mercearia (missao --mercearia)
    args = [a for a in args if a not in ('--check', '--sem-aruco-paletes', '--sem-decor', '--pessoas',
                                         '--pessoas-sem-ceder', '--pessoa-mercearia')]
    write_world(args[0] if args else 'market.world', markers, decor, people, mercearia)
    if png:
        write_png(png)
    if do_check:
        sys.exit(0 if check() else 1)


if __name__ == '__main__':
    main()
