#!/usr/bin/env python3
"""Gera maps/keepout.{pgm,yaml}: mascara de exclusao do Nav2 (camada estatica dos costmaps) com os vaos das estantes e as
posicoes de doca.

Por que: o lidar (2.1 m) passa entre as longarinas (1.45 e 2.95 m), entao no mapa uma estante e so montantes e
painel central -- os vaos aparecem LIVRES e o Nav2 podia planejar por dentro deles (o mastro bate na longarina;
numa missao o robo encalhou no painel da gondola 1). A mascara vale so para os costmaps (planejar e
controlar); o mapa do AMCL continua o do SLAM, que e o que o lidar realmente ve.
Os encaixes (garfos dentro do vao) sao feitos pelo docking.py com o Nav2 parado, entao a mascara nao atrapalha.

Uso: python3 gen_keepout.py [pasta_maps]   (le market.yaml para usar a mesma grade; confere as poses de destino)
"""
import math
import os
import sys

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_market as gm  # noqa: E402
import pallet_models as pm  # noqa: E402

MARGIN = 0.05          # m alem do contorno do palete
PADDING = 0.05         # footprint_padding do Nav2
LOADED_FRONT = 0.36 + 0.03 + pm.PALLET_X


def keepout_rects():
    out = []
    for sn, (x, y, yaw) in gm.SLOTS.items():
        hx, hy = (pm.PALLET_X / 2, pm.PALLET_Y / 2) if abs(math.sin(yaw)) < 0.5 else (pm.PALLET_Y / 2, pm.PALLET_X / 2)
        out.append((sn, x - hx - MARGIN, y - hy - MARGIN, x + hx + MARGIN, y + hy + MARGIN))
    return out


def footprint_gap(x, y, yaw, rects, front):
    """Menor distancia do contorno do robo ate as areas proibidas (0 se sobrepoe)."""
    c, s = math.cos(yaw), math.sin(yaw)
    xr, hw = gm.FOOT[0], gm.FOOT[2]
    pts = [(xr + (front - xr) * i / 40, sy * hw) for i in range(41) for sy in (1, -1)]
    pts += [(fx, -hw + 2 * hw * i / 12) for i in range(13) for fx in (xr, front)]
    pts += [(xr + (front - xr) * i / 20, -hw + 2 * hw * j / 8) for i in range(21) for j in range(9)]  # interior
    best = (math.inf, '')
    for fx, fy in pts:
        px, py = x + c * fx - s * fy, y + s * fx + c * fy
        for r in rects:
            d = gm.dist_rect(px, py, r)
            if d < best[0]:
                best = (d, r[0])
    return best


def main():
    mdir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'maps')
    meta = yaml.safe_load(open(os.path.join(mdir, 'market.yaml')))
    with open(os.path.join(mdir, meta['image']), 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
    res, (ox, oy, _) = meta['resolution'], meta['origin']
    hx, hy, hyaw = gm.HOME
    assert hyaw == 0.0, 'mapa alinhado com o mundo (base com rumo 0)'
    rects = keepout_rects()
    img = bytearray([254]) * (w * h)                 # livre
    n = 0
    for _, x0, y0, x1, y1 in rects:
        i0 = max(0, int(math.floor((x0 - hx - ox) / res)))
        i1 = min(w - 1, int(math.ceil((x1 - hx - ox) / res)))
        j0 = max(0, int(math.floor((y0 - hy - oy) / res)))
        j1 = min(h - 1, int(math.ceil((y1 - hy - oy) / res)))
        for j in range(j0, j1 + 1):
            row = (h - 1 - j) * w
            for i in range(i0, i1 + 1):
                if img[row + i] != 0:
                    img[row + i] = 0             # proibido (ocupado)
                    n += 1
    with open(os.path.join(mdir, 'keepout.pgm'), 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode() + bytes(img))
    with open(os.path.join(mdir, 'keepout.yaml'), 'w') as f:
        f.write('# GERADO por scripts/gen_keepout.py -- mascara de exclusao dos costmaps (vaos de estante e docas)\n')
        yaml.safe_dump({'image': 'keepout.pgm', 'mode': 'trinary', 'resolution': res, 'origin': [ox, oy, 0],
                        'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25}, f, sort_keys=False,
                       default_flow_style=None)
    print(f'mascara salva: {len(rects)} areas ({n * res * res:.0f} m2 proibidos), grade {w}x{h} igual a market.yaml')

    # confere: nenhuma pose de destino do Nav2 encosta na area proibida (contorno carregado = pior caso)
    import mission as ms
    goals = [('base', *gm.HOME)]
    for pallet, dest in ms.ORDERS:
        p = next(q for q in gm.PALLETS if q[0] == pallet)
        goals.append((f'aproximacao {pallet}', *ms.approach(*p[2:5], loaded=False)))
        goals.append((f'aproximacao {dest}', *ms.approach(*ms.slot_of(dest)[1], loaded=True)))
    ok = True
    for name, x, y, yaw in goals:
        d, who = footprint_gap(x, y, yaw, rects, LOADED_FRONT)
        flag = d > PADDING
        ok &= flag
        print(f'  {name:28s} folga ate area proibida {d * 100:5.0f} cm ({who}) {"ok" if flag else "BLOQUEADO"}')
    print('KEEPOUT OK' if ok else 'KEEPOUT FALHOU')
    return ok


if __name__ == '__main__':
    sys.exit(0 if main() else 1)
