#!/usr/bin/env python3
"""Visual do atacarejo: piso, faixas, paredes pintadas, produtos nas estantes, placas, caixas, pessoas, luminarias.

SO VISUAL, nada aqui tem colisao: o lidar (sensor 'ray', usa a colisao), o mapa, o Nav2 e a fisica nao mudam.
O chao vira um modelo proprio com a MESMA colisao e atrito do ground_plane do Gazebo (mu 100 / mu2 50).
Chamado por gen_market.write_world (desligar com --sem-decor). Gera meshes/market/*.dae e *.png (texturas).

Regras:
- produtos no chao das estantes so nos vaos sem uso (vaos com palete da missao, destinos e cenarios do
  eval_docking ficam vazios); nos niveis de 1.5 e 3.0 m em todos os vaos, recuados 10 cm da face (a etiqueta
  ArUco de endereco, 1.40-1.72 m, fica na frente).
- pessoas so na area dos caixas (fora das rotas da empilhadeira).
"""
import math
import os
import re
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_meshes as gmsh  # noqa: E402
from gen_meshes import Mesh, box, cyl, lathe, place, rbox, rod, write_dae  # noqa: E402

FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
URI = 'model://forklift_bot/meshes/market'

# vaos usados pela missao (origem/destino) e pelo eval_docking: nada de produto no chao do vao inteiro
EVAL_DEST = ('row3_f0_b2_s1', 'rackS_f0_b0_s1', 'rackM_f1_b1_s0')

# cores extras (difusa, emissao, especular) -- usadas pelo write_dae do gen_meshes
COLORS = {
    'wood': (0.62, 0.47, 0.30), 'kraft': (0.66, 0.52, 0.36), 'kraft2': (0.58, 0.45, 0.31),
    'white': (0.92, 0.92, 0.90), 'cream': (0.90, 0.87, 0.78), 'paint_g': (0.13, 0.38, 0.27),
    'line_y': (0.98, 0.78, 0.05), 'line_w': (0.95, 0.95, 0.95), 'belt': (0.08, 0.08, 0.09),
    'steel': (0.62, 0.64, 0.67), 'skin1': (0.94, 0.76, 0.62), 'skin2': (0.72, 0.52, 0.38),
    'skin3': (0.45, 0.31, 0.22), 'hair1': (0.10, 0.07, 0.05), 'hair2': (0.45, 0.30, 0.15),
    'jeans': (0.16, 0.22, 0.38), 'pants_k': (0.12, 0.12, 0.13), 'shoe': (0.07, 0.07, 0.07),
    'uniform': (0.85, 0.20, 0.10),
    # produtos
    'cola': (0.75, 0.05, 0.06), 'guarana': (0.10, 0.55, 0.18), 'orange_s': (0.96, 0.55, 0.06),
    'water': (0.35, 0.65, 0.95), 'beer': (0.55, 0.30, 0.08), 'beer2': (0.95, 0.80, 0.20),
    'rice': (0.96, 0.96, 0.93), 'beans': (0.36, 0.20, 0.12), 'oil': (0.98, 0.84, 0.25),
    'pasta': (0.15, 0.30, 0.70), 'coffee': (0.30, 0.16, 0.08), 'sugar': (0.95, 0.40, 0.55),
    'deterg': (0.25, 0.75, 0.95), 'bleach': (0.95, 0.95, 1.00), 'soap': (0.65, 0.35, 0.85),
    'softener': (0.98, 0.60, 0.80), 'tissue': (0.97, 0.97, 0.97), 'diaper': (0.55, 0.80, 0.98),
    'shampoo': (0.95, 0.70, 0.20), 'tooth': (0.20, 0.45, 0.85),
}
EMIT = {'lamp': ((0.95, 0.95, 0.92), (0.95, 0.95, 0.90)), 'screen2': ((0.10, 0.25, 0.40), (0.05, 0.20, 0.35))}
for k, c in COLORS.items():
    gmsh.MATS[k] = (c, (0, 0, 0), 0.15)
for k, (d, e) in EMIT.items():
    gmsh.MATS[k] = (d, e, 0.3)

# produtos por setor: (cores alternadas, n ao longo dos 1.2 m, n ao longo dos 1.0 m, altura da camada)
SECTOR_GOODS = {
    'MERCEARIA': [(('rice', 'white'), 3, 2, 0.22), (('beans', 'kraft'), 3, 2, 0.22), (('oil', 'kraft'), 4, 3, 0.30),
                  (('pasta', 'kraft2'), 4, 3, 0.25), (('coffee', 'kraft'), 4, 3, 0.20), (('sugar', 'white'), 3, 2, 0.22)],
    'BEBIDAS': [(('cola', 'cola'), 4, 3, 0.33), (('guarana', 'guarana'), 4, 3, 0.33), (('water', 'water'), 4, 3, 0.35),
                (('beer', 'kraft'), 4, 3, 0.25), (('beer2', 'kraft2'), 4, 3, 0.25), (('orange_s', 'orange_s'), 4, 3, 0.33)],
    'LIMPEZA': [(('deterg', 'kraft'), 4, 3, 0.28), (('bleach', 'white'), 3, 3, 0.32), (('soap', 'kraft'), 4, 3, 0.26),
                (('softener', 'kraft2'), 3, 3, 0.32)],
    'HIGIENE': [(('tissue', 'white'), 2, 2, 0.45), (('diaper', 'white'), 3, 2, 0.40), (('shampoo', 'kraft'), 4, 3, 0.26),
                (('tooth', 'kraft2'), 4, 3, 0.22)],
    'ESTOQUE': [(('kraft', 'kraft2'), 3, 2, 0.30), (('kraft2', 'kraft'), 4, 3, 0.25), (('kraft', 'white'), 3, 3, 0.28)],
}
# setor de cada face de estante (o corredor que ela atende)
FACE_SECTOR = {'row1_f0': 'MERCEARIA', 'row1_f1': 'BEBIDAS', 'row2s_f0': 'BEBIDAS', 'row2n_f0': 'BEBIDAS',
               'row2s_f1': 'LIMPEZA', 'row2n_f1': 'LIMPEZA', 'row3_f0': 'LIMPEZA', 'row3_f1': 'HIGIENE'}
LEVELS = ((1.50, 1.25), (3.00, 0.90))   # (topo da longarina, altura maxima da carga) nos niveis elevados
GROUND_HMAX = 1.20                       # longarina de baixo comeca em 1.40 m
GROUND_FILLED = set()                    # vaos com produto no chao (para o gerador de dataset evitar)
DOCK_Y = (11.0, 6.0)                     # centro das portas das docas 1 e 2 (entre os batentes dock_door_*)


# ---------------- texturas e quad texturizado ----------------
def floor_texture(path, px=1024, seed=3):
    """Concreto polido claro, 1 textura = 4 x 4 m, com junta serrada nas bordas."""
    rng = np.random.default_rng(seed)
    img = np.zeros((px, px), np.float32)
    for scale, amp in ((128, 10), (32, 6), (8, 4), (2, 3)):
        n = rng.normal(0, 1, (px // scale + 2, px // scale + 2)).astype(np.float32)
        img += amp * np.array(Image.fromarray(n).resize((px + 2 * scale, px + 2 * scale), Image.BICUBIC))[
            scale:scale + px, scale:scale + px]
    img += 178
    spk = rng.random((px, px)) < 0.004
    img[spk] -= rng.uniform(20, 45, spk.sum())
    img[:3, :] -= 55
    img[:, :3] -= 55
    rgb = np.stack([img * 1.0, img * 0.99, img * 0.95], -1)
    Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8)).save(path)


def rollup_texture(path, w=512, h=384):
    """Porta de enrolar: aco cinza com gomos horizontais."""
    img = np.full((h, w, 3), 150, np.float32)
    for r in range(0, h, 16):
        img[r:r + 3] = 105
        img[r + 3:r + 6] = 185
    img[:, :10] = img[:, -10:] = 90
    img[-24:] = (200, 160, 20)          # soleira amarela
    Image.fromarray(img.astype(np.uint8)).save(path)


def hatch_texture(path, px=256):
    """Faixas diagonais pretas e amarelas (zona de risco)."""
    yy, xx = np.mgrid[:px, :px]
    band = ((xx + yy) // (px // 4)) % 2 == 0
    img = np.where(band[..., None], np.array([240, 190, 20]), np.array([25, 25, 25]))
    Image.fromarray(img.astype(np.uint8)).save(path)


def sign_texture(path, text, bg, fg, w_px, h_px, sub=None):
    im = Image.new('RGB', (w_px, h_px), bg)
    d = ImageDraw.Draw(im)
    bw = max(4, h_px // 25)
    d.rectangle([bw, bw, w_px - bw - 1, h_px - bw - 1], outline=fg, width=bw)
    main_h = h_px * (0.55 if sub else 0.70)
    size = int(main_h)
    while size > 8:
        font = ImageFont.truetype(FONT, size)
        x0, y0, x1, y1 = d.textbbox((0, 0), text, font=font)
        if x1 - x0 <= w_px * 0.88 and y1 - y0 <= main_h:
            break
        size -= 2
    cy = h_px * (0.40 if sub else 0.5)
    d.text((w_px / 2, cy), text, fill=fg, font=font, anchor='mm')
    if sub:
        f2 = ImageFont.truetype(FONT, int(h_px * 0.18))
        d.text((w_px / 2, h_px * 0.78), sub, fill=fg, font=f2, anchor='mm')
    im.save(path)


def write_quad_dae(path, png, w, h, rep=(1, 1), double=True, emission=0.35, up=False):
    """Retangulo texturizado. up=False: no plano y-z local, normal +x (u ao longo de +y, v ao longo de +z);
    up=True: no plano x-y, normal +z (piso). double: verso com a textura espelhada para ler dos dois lados."""
    a, b = w / 2, h / 2
    ru, rv = rep
    if up:
        V = [(-a, -b, 0), (a, -b, 0), (a, b, 0), (-a, b, 0)]
        N = [(0, 0, 1)] * 4
    else:
        V = [(0, -a, -b), (0, a, -b), (0, a, b), (0, -a, b)]
        N = [(1, 0, 0)] * 4
    T = [(0, 0), (ru, 0), (ru, rv), (0, rv)]
    F = [(0, 1, 2), (0, 2, 3)]
    if double and not up:
        V += [(0, a, -b), (0, -a, -b), (0, -a, b), (0, a, b)]   # verso: u ao longo de -y
        N += [(-1, 0, 0)] * 4
        T += T[:4]
        F += [(4, 5, 6), (4, 6, 7)]
    fl = lambda s: ' '.join(f'{v:.5f}' for t in s for v in t)  # noqa: E731
    p = ' '.join(f'{i} {i} {i}' for tri in F for i in tri)
    e = emission
    xml = f'''<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
<library_images><image id="img"><init_from>{png}</init_from></image></library_images>
<library_effects><effect id="fx"><profile_COMMON>
<newparam sid="surf"><surface type="2D"><init_from>img</init_from></surface></newparam>
<newparam sid="samp"><sampler2D><source>surf</source></sampler2D></newparam>
<technique sid="common"><lambert><emission><color>{e} {e} {e} 1</color></emission>
<diffuse><texture texture="samp" texcoord="UVSET0"/></diffuse></lambert></technique></profile_COMMON></effect></library_effects>
<library_materials><material id="mat"><instance_effect url="#fx"/></material></library_materials>
<library_geometries><geometry id="g"><mesh>
<source id="p"><float_array id="pa" count="{3 * len(V)}">{fl(V)}</float_array><technique_common><accessor source="#pa" count="{len(V)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<source id="n"><float_array id="na" count="{3 * len(N)}">{fl(N)}</float_array><technique_common><accessor source="#na" count="{len(N)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<source id="t"><float_array id="ta" count="{2 * len(T)}">{fl(T)}</float_array><technique_common><accessor source="#ta" count="{len(T)}" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common></source>
<vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
<triangles material="mat" count="{len(F)}"><input semantic="VERTEX" source="#v" offset="0"/><input semantic="NORMAL" source="#n" offset="1"/><input semantic="TEXCOORD" source="#t" offset="2" set="0"/><p>{p}</p></triangles>
</mesh></geometry></library_geometries>
<library_visual_scenes><visual_scene id="s"><node id="nd"><instance_geometry url="#g"><bind_material><technique_common><instance_material symbol="mat" target="#mat"><bind_vertex_input semantic="UVSET0" input_semantic="TEXCOORD" input_set="0"/></instance_material></technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes>
<scene><instance_visual_scene url="#s"/></scene>
</COLLADA>
'''
    with open(path, 'w') as fh:
        fh.write(xml)


def visual_model(name, dae, pose=(0, 0, 0, 0), shadows=True):
    x, y, z, yaw = pose
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {z} 0 0 {yaw}</pose>
      <link name="link">
        <visual name="v"><cast_shadows>{'true' if shadows else 'false'}</cast_shadows>
          <geometry><mesh><uri>{URI}/{dae}</uri></mesh></geometry></visual>
      </link>
    </model>"""


# ---------------- produtos ----------------
def pallet_load(m, rng, x, y, z, along_x, goods, hmax, pallet=True):
    """Palete PBR (visual) + carga de caixas em grade. along_x: lado de 1.2 m ao longo de x."""
    L, W = (1.2, 1.0) if along_x else (1.0, 1.2)
    z0 = z
    if pallet:
        for k in (-1, 0, 1):
            if along_x:
                place(m, 'wood', *box((1.2, 0.10, 0.10)), t=(x, y + 0.45 * k, z + 0.05))
            else:
                place(m, 'wood', *box((0.10, 1.2, 0.10)), t=(x + 0.45 * k, y, z + 0.05))
        place(m, 'wood', *box((L, W, 0.04)), t=(x, y, z + 0.12))
        z0 = z + 0.14
    mats, n12, n10, lh = goods[rng.integers(len(goods))]
    nx, ny = (n12, n10) if along_x else (n10, n12)
    cx, cy = L / nx, W / ny
    nl = max(1, int((hmax - (z0 - z)) / lh) - int(rng.integers(0, 2)))
    for layer in range(nl):
        top = layer == nl - 1
        keep = rng.uniform(0.45, 1.0) if top else 1.0
        for i in range(nx):
            for j in range(ny):
                if top and rng.random() > keep:
                    continue
                mat = mats[(i + j + layer) % 2] if mats[0] != mats[1] else mats[0]
                px = x - L / 2 + cx * (i + 0.5)
                py = y - W / 2 + cy * (j + 0.5)
                place(m, mat, *box((cx - 0.012, cy - 0.012, lh - 0.008)), t=(px, py, z0 + lh * (layer + 0.5)))


def goods_mesh(gm, rng):
    m = Mesh()
    used = {s for _, _, s, _, _ in gm._P} | set(gm.DROPS.values()) | set(EVAL_DEST)
    pat = re.compile(r'^(\w+?)_f(\d)_b(\d+)_s(\d)$')
    reserved_bays = {pat.match(s).groups()[:3] for s in used if pat.match(s)}
    n_loads = 0
    for sn, (x, y, yaw) in sorted(gm.SLOTS.items()):
        mt = pat.match(sn)
        if not mt:
            continue
        rack, fi, bi, _ = mt.groups()
        sector = FACE_SECTOR.get(f'{rack}_f{fi}', 'ESTOQUE')
        goods = SECTOR_GOODS[sector]
        along_x = abs(yaw) < 1e-6
        nyaw = gm.LABELS[sn][3]
        nxv, nyv = math.cos(nyaw), math.sin(nyaw)      # normal da face, para o corredor
        for zb, hmax in LEVELS:                        # niveis elevados: recuado 10 cm (atras da etiqueta)
            if abs({**gm.HIGH_SLOTS, **gm.HIGH_DROPS}.get(sn, -1.0) - zb) < 0.01:
                pallet_load(Mesh(), rng, x, y, zb, along_x, goods, hmax)   # vao do palete real: descarta (mesmo rng)
                continue
            pallet_load(m, rng, x - 0.10 * nxv, y - 0.10 * nyv, zb, along_x, goods, hmax)
            n_loads += 1
        if (rack, fi, bi) not in reserved_bays:
            pallet_load(m, rng, x, y, 0.0, along_x, goods, GROUND_HMAX)
            GROUND_FILLED.add(sn)
            n_loads += 1
    return m, n_loads


# ---------------- faixas no chao, paredes, luminarias ----------------
def floor_lines_mesh(gm):
    m = Mesh()

    def strip(mat, x0, y0, x1, y1, w, z=0.004):
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        L = math.hypot(x1 - x0, y1 - y0)
        size = (L, w, 0.002) if abs(y1 - y0) < 1e-9 else (w, L, 0.002)
        place(m, mat, *box(size), t=(cx, cy, z))

    faces = {}
    for sn, (lx, ly, _, nyaw) in gm.LABELS.items():
        faces.setdefault(sn.rsplit('_b', 1)[0], []).append((lx, ly, nyaw))
    for f, pts in faces.items():
        nyaw = pts[0][2]
        nx, ny = round(math.cos(nyaw)), round(math.sin(nyaw))
        off = 0.45                                       # faixa amarela 45 cm a frente da face, no corredor
        if nx == 0:                                      # face olha para +-y: faixa ao longo de x
            xs = [p[0] for p in pts]
            yl = pts[0][1] + ny * off
            strip('line_y', min(xs) - 1.0, yl, max(xs) + 1.0, yl, 0.10)
        else:
            ys = [p[1] for p in pts]
            xl = pts[0][0] + nx * off
            strip('line_y', xl, min(ys) - 1.0, xl, max(ys) + 1.0, 0.10)
    for k in range(9):                                   # faixa de pedestres na frente dos caixas
        x = 0.0 + k * 1.6
        place(m, 'line_w', *box((0.8, 1.6, 0.002)), t=(x + 0.4, -10.9, 0.004))
    return m


def walls_mesh(gm):
    """Pintura nas faces internas: barra verde ate 1.2 m e creme acima (1 cm a frente da parede)."""
    m = Mesh()
    inner = []   # (x0, y0, x1, y1, normal x, normal y)
    for name, x1, y1, x2, y2 in gm.WALLS:
        if name == 'wall_s':
            inner.append((x1, y1 + gm.T / 2, x2, y2 + gm.T / 2, 0, 1))
        elif name == 'wall_n':
            inner.append((x1, y1 - gm.T / 2, x2, y2 - gm.T / 2, 0, -1))
        elif name == 'wall_w':
            inner.append((x1 + gm.T / 2, y1, x2 + gm.T / 2, y2, 1, 0))
        elif name == 'wall_e':
            inner.append((x1 - gm.T / 2, y1, x2 - gm.T / 2, y2, -1, 0))
        else:   # divisoria: os dois lados
            inner.append((x1 + gm.T / 2, y1, x2 + gm.T / 2, y2, 1, 0))
            inner.append((x1 - gm.T / 2, y1, x2 - gm.T / 2, y2, -1, 0))
    for x0, y0, x1, y1, nx, ny in inner:
        for mat, z0, z1 in (('paint_g', 0.0, 1.2), ('cream', 1.2, gm.H)):
            cx, cy, cz = (x0 + x1) / 2 + 0.01 * nx, (y0 + y1) / 2 + 0.01 * ny, (z0 + z1) / 2
            L = math.hypot(x1 - x0, y1 - y0)
            size = (0.004, L, z1 - z0) if nx else (L, 0.004, z1 - z0)
            place(m, mat, *box(size), t=(cx, cy, cz))
    return m


def lamps_mesh(gm):
    m = Mesh()
    for x in np.arange(-17.5, 18.0, 5.0):
        for y in np.arange(-12.5, 13.0, 5.0):
            place(m, 'lamp', *box((0.15, 3.0, 0.05)), t=(x, y, gm.H - 0.4))
    return m


# ---------------- caixas e pessoas ----------------
def person(m, x, y, yaw, shirt, skin, hair, pants='jeans', h=1.0):
    R = gmsh.rot(rz=yaw)
    t = np.array([x, y, 0.0])

    def P(mat, V, N, F, at):
        place(m, mat, V @ R.T, N @ R.T, F, t=t + R @ (np.asarray(at, float) * [1, 1, h]))

    for s in (-1, 1):
        P(pants, *cyl(0.075, 0.0, 0.84 * h, 12), (0, 0.10 * s, 0.04))
        P('shoe', *rbox((0.26, 0.11, 0.07), 0.02, 2), (0.04, 0.10 * s, 0.035))
        P(shirt, *cyl(0.055, -0.55 * h, 0.0, 10), (0, 0.25 * s, 1.40))     # braco
        P(skin, *cyl(0.045, -0.12, 0.0, 8), (0, 0.25 * s, 0.86))            # mao
    P(shirt, *rbox((0.26, 0.44, 0.58 * h), 0.06, 3), (0, 0, 1.17))
    P(skin, *cyl(0.05, 0.0, 0.08, 10), (0, 0, 1.45))
    sph = lambda r: lathe([[(0.0, r)] + [(r * math.sin(a), r * math.cos(a)) for a in np.linspace(0.3, math.pi, 8)]], 16)  # noqa: E731
    P(skin, *sph(0.11), (0, 0, 1.63))
    P(hair, *lathe([[(0.0, 0.118)] + [(0.118 * math.sin(a), 0.118 * math.cos(a)) for a in np.linspace(0.3, 1.5, 5)]], 16),
      (-0.01, 0, 1.64))


def checkout_mesh(gm, rng):
    m = Mesh()
    shirts = ['cola', 'guarana', 'water', 'oil', 'soap', 'white', 'pasta', 'orange_s', 'sugar']
    skins, hairs = ['skin1', 'skin2', 'skin3'], ['hair1', 'hair2']
    posts = [(n, x, y) for n, x, y, *_ in gm.BLOCKS if n.startswith('checkout_') and 'post' not in n]
    for k, (_, x, y) in enumerate(posts):
        place(m, 'steel', *box((0.616, 2.016, 0.88)), t=(x, y, 0.44))        # revestimento do balcao
        place(m, 'belt', *box((0.62, 2.02, 0.08)), t=(x, y, 0.04))           # rodape
        place(m, 'white', *box((0.62, 2.02, 0.04)), t=(x, y, 0.92))          # tampo
        place(m, 'belt', *box((0.46, 1.25, 0.02)), t=(x, y - 0.30, 0.95))    # esteira
        place(m, 'steel', *box((0.50, 0.40, 0.08)), t=(x, y + 0.65, 0.98))   # area de ensacar
        rod(m, 'steel', (x + 0.18, y + 0.20, 0.94), (x + 0.18, y + 0.20, 1.25), 0.02, 8)
        place(m, 'screen2', *box((0.04, 0.30, 0.22)), t=(x + 0.18, y + 0.20, 1.35))
        place(m, 'belt', *box((0.30, 0.30, 0.10)), t=(x - 0.20, y + 0.30, 0.99))   # caixa registradora
        # operador(a) do lado +x, de frente para o balcao; cliente do lado -x
        person(m, x + 0.62, y + 0.15, math.pi, 'uniform', skins[k % 3], hairs[k % 2], 'pants_k', 0.98)
        if k % 2 == 0:
            person(m, x - 0.70, y - 0.35 - 0.3 * rng.random(), 0.0, shirts[k % len(shirts)],
                   skins[(k + 1) % 3], hairs[(k + 1) % 2], 'jeans', 1.0 + 0.06 * rng.random())
            for j in range(3):   # compras na esteira
                place(m, shirts[(k + j) % len(shirts)], *box((0.18, 0.14, 0.12 + 0.06 * j)),
                      t=(x, y - 0.75 + 0.25 * j, 0.96 + 0.06 + 0.03 * j))
    return m


# ---------------- placas ----------------
def signs(gm, outdir):
    """(nome, texto, subtitulo, largura, altura, fundo, letra, (x, y, z, yaw da normal), dupla face)."""
    S = [('banner', 'ATACAREJO', 'atacado e varejo', 10.0, 2.0, (200, 30, 30), (255, 255, 255),
          (4.0, gm.YMAX - gm.T / 2 - 0.02, 4.6, -math.pi / 2), False),
         ('recebimento', 'RECEBIMENTO', None, 6.0, 1.0, (25, 70, 140), (255, 255, 255),
          (gm.PART_X - gm.T / 2 - 0.02, 13.0, 4.4, math.pi), False),   # na parede (a porta e y 6-11)
         ('estoque', 'ESTOQUE', None, 5.0, 1.0, (25, 70, 140), (255, 255, 255),
          (gm.PART_X - gm.T / 2 - 0.02, -10.0, 4.4, math.pi), False),
         ('salao', 'SALAO DE VENDAS', None, 6.0, 1.0, (200, 30, 30), (255, 255, 255),
          (gm.PART_X + gm.T / 2 + 0.02, 13.0, 4.4, 0.0), False),
         ('caixas', 'CAIXAS', None, 4.0, 0.9, (250, 200, 20), (30, 30, 30), (7.25, -10.9, 4.2, math.pi / 2), True)]
    for i, y in enumerate(DOCK_Y):   # docas entre os batentes (dock_1 em y=11, dock_2 em y=6)
        S.append((f'doca{i + 1}', f'DOCA {i + 1}', None, 2.0, 0.6, (250, 200, 20), (30, 30, 30),
                  (-gm.XMAX + gm.T / 2 + 0.02, y, 3.75, 0.0), False))
    aisles = [('MERCEARIA', -3.4), ('BEBIDAS', 3.95), ('LIMPEZA', 10.95), ('HIGIENE', 17.85)]
    for k, (txt, x) in enumerate(aisles):
        for j, y in enumerate((-6.0, 3.0)):
            S.append((f'aisle{k}_{j}', txt, f'corredor {k + 1}', 3.0, 0.9, (25, 70, 140), (255, 255, 255),
                      (x, y, 4.6, math.pi / 2), True))
    for i, (n, x, y, *_) in enumerate(b for b in gm.BLOCKS if b[0].startswith('checkout_post')):
        S.append((f'caixa{i + 1}', str(i + 1), None, 0.4, 0.4, (250, 200, 20), (30, 30, 30), (x, y, 2.62, math.pi / 2), True))
    sdf = ''
    # portas de enrolar e niveladoras (faixas pretas/amarelas) das docas
    rollup_texture(os.path.join(outdir, 'rollup.png'))
    hatch_texture(os.path.join(outdir, 'hatch.png'))
    write_quad_dae(os.path.join(outdir, 'rollup.dae'), 'rollup.png', 4.5, 3.4, double=False, emission=0.15)
    write_quad_dae(os.path.join(outdir, 'leveler.dae'), 'hatch.png', 0.6, 3.0, rep=(0.5, 2.5), up=True,
                   emission=0.1)
    for i, y in enumerate(DOCK_Y):
        sdf += visual_model(f'dock_door_panel_{i + 1}', 'rollup.dae', (-gm.XMAX + gm.T / 2 + 0.015, y, 1.7, 0.0), False)
        sdf += visual_model(f'dock_leveler_{i + 1}', 'leveler.dae', (-gm.XMAX + gm.T / 2 + 0.32, y, 0.005, 0.0), False)
    for name, txt, sub, w, h, bg, fg, pose, dbl in S:
        px = 1024 if w / h > 2 else 512
        png = f'sign_{name}.png'
        sign_texture(os.path.join(outdir, png), txt, bg, fg, px, max(64, int(px * h / w)), sub)
        write_quad_dae(os.path.join(outdir, f'sign_{name}.dae'), png, w, h, double=dbl, emission=0.30)
        sdf += visual_model(f'sign_{name}', f'sign_{name}.dae', pose, shadows=False)
        if dbl:   # cabos de suspensao ate o teto
            pass
    return sdf, len(S)


# ---------------- chao (mesma colisao do ground_plane) ----------------
def ground_sdf(gm):
    return f"""
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <surface><contact><collide_bitmask>0xffff</collide_bitmask></contact>
            <friction><ode><mu>100</mu><mu2>50</mu2></ode></friction></surface>
        </collision>
        <visual name="exterior"><pose>0 0 -0.02 0 0 0</pose><cast_shadows>false</cast_shadows>
          <geometry><plane><normal>0 0 1</normal><size>120 120</size></plane></geometry>
          <material><ambient>0.22 0.23 0.24 1</ambient><diffuse>0.25 0.26 0.27 1</diffuse></material></visual>
        <visual name="floor"><cast_shadows>false</cast_shadows>
          <geometry><mesh><uri>{URI}/floor.dae</uri></mesh></geometry></visual>
      </link>
    </model>"""


# SEM sombras: com sombras a camera do robo renderiza o mapa de sombras dos ~100 mil triangulos a cada quadro, o
# gzserver engasga, a odometria/TF chega com buracos e o AMCL para (missao 0/3; sem sombras 3/3) -- ver design.md
SCENE = """
    <scene>
      <ambient>0.60 0.60 0.60 1</ambient>
      <background>0.70 0.78 0.86 1</background>
      <shadows>false</shadows>
    </scene>"""


def build(gm, seed=7):
    """Gera as malhas/texturas em <pacote>/meshes/market e devolve (sdf do chao, sdf da decoracao, resumo)."""
    outdir = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'meshes', 'market')
    os.makedirs(outdir, exist_ok=True)
    rng = np.random.default_rng(seed)
    GROUND_FILLED.clear()
    floor_texture(os.path.join(outdir, 'floor_tile.png'))
    W, Hh = 2 * gm.XMAX + gm.T, 2 * gm.YMAX + gm.T
    write_quad_dae(os.path.join(outdir, 'floor.dae'), 'floor_tile.png', W, Hh, rep=(W / 4, Hh / 4), up=True,
                   emission=0.0)
    parts = {'goods': goods_mesh(gm, rng)[0], 'lines': floor_lines_mesh(gm), 'walls': walls_mesh(gm),
             'lamps': lamps_mesh(gm), 'checkouts': checkout_mesh(gm, rng)}
    sdf, tris = '', {}
    for name, m in parts.items():
        write_dae(m, os.path.join(outdir, f'{name}.dae'))
        tris[name] = m.tris()
        sdf += visual_model(f'decor_{name}', f'{name}.dae', shadows=name in ('goods', 'checkouts'))
    ssdf, nsigns = signs(gm, outdir)
    summary = (f'decoracao: {sum(tris.values())} triangulos ({", ".join(f"{k} {v}" for k, v in tris.items())}), '
               f'{nsigns} placas, {len(GROUND_FILLED)} vaos com produto no chao')
    return ground_sdf(gm), SCENE + sdf + ssdf, summary
