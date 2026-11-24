#!/usr/bin/env python3
"""Compara o mapa salvo (pgm + yaml) com a planta verdadeira (gen_market.py).

- precisao: distancia de cada celula OCUPADA do mapa ate o obstaculo real mais proximo
- cobertura: fracao do contorno real (faces visiveis) que tem celula ocupada a ate 10 cm
- gera uma imagem com o mapa e o contorno real por cima (vermelho)

Uso: python3 eval_map.py maps/market.yaml [saida.png]
O frame "map" do SLAM nasce na pose inicial do robo (gen_market.HOME).
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_market as gm  # noqa: E402

LIDAR_Z = gm.LIDAR_Z


def read_yaml(path):
    meta = {}
    for line in open(path):
        if ':' in line:
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    origin = [float(x) for x in meta['origin'].strip('[]').split(',')]
    img = meta['image']
    if not os.path.isabs(img):
        img = os.path.join(os.path.dirname(path), img)
    return img, float(meta['resolution']), origin, float(meta.get('occupied_thresh', 0.65))


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    tokens, i = [], 0
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] != b'\n':
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    w, h = int(tokens[1]), int(tokens[2])
    return np.frombuffer(data[i + 1:i + 1 + w * h], dtype=np.uint8).reshape(h, w)


def rects():
    out = []
    for wl in gm.WALLS:
        x, y, sx, sy = gm.wall_rect(*wl[1:])
        out.append((x, y, x + sx, y + sy))
    for n, x, y, sx, sy, h, m, _ in gm.BLOCKS:
        if h > LIDAR_Z:
            out.append((x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2))
    return np.array(out)


def dist_to_rects(px, py, R):
    dx = np.maximum(np.maximum(R[None, :, 0] - px[:, None], 0), px[:, None] - R[None, :, 2])
    dy = np.maximum(np.maximum(R[None, :, 1] - py[:, None], 0), py[:, None] - R[None, :, 3])
    return np.hypot(dx, dy).min(axis=1)


def main():
    yaml_path = sys.argv[1]
    png_out = sys.argv[2] if len(sys.argv) > 2 else None
    img, res, origin, occ_t = read_yaml(yaml_path)
    grid = read_pgm(img)
    h, w = grid.shape
    hx, hy, hyaw = gm.HOME
    c, s = math.cos(hyaw), math.sin(hyaw)

    rows, cols = np.nonzero(grid < (1 - occ_t) * 255)
    mx = origin[0] + (cols + 0.5) * res
    my = origin[1] + (h - 1 - rows + 0.5) * res
    wx, wy = hx + c * mx - s * my, hy + s * mx + c * my
    R = rects()
    d = dist_to_rects(wx, wy, R)

    # contorno real: amostras a cada 5 cm nas faces, so as que ficam no interior livre
    bx, by = [], []
    for x0, y0, x1, y1 in R:
        for t in np.arange(0, 1.0001, 0.05 / max(x1 - x0, y1 - y0, 0.05)):
            for px, py in ((x0 + t * (x1 - x0), y0 - 0.02), (x0 + t * (x1 - x0), y1 + 0.02),
                           (x0 - 0.02, y0 + t * (y1 - y0)), (x1 + 0.02, y0 + t * (y1 - y0))):
                bx.append(px)
                by.append(py)
    bx, by = np.array(bx), np.array(by)
    inside = (np.abs(bx) < gm.XMAX - gm.T / 2) & (np.abs(by) < gm.YMAX - gm.T / 2)
    free = dist_to_rects(bx, by, R) > 0.0
    bx, by = bx[inside & free], by[inside & free]
    # celula ocupada mais proxima de cada amostra do contorno
    occ = np.stack([wx, wy], axis=1)
    covered = 0
    for k in range(0, len(bx), 2000):
        dd = np.hypot(bx[k:k + 2000, None] - occ[None, :, 0], by[k:k + 2000, None] - occ[None, :, 1]).min(axis=1)
        covered += int((dd <= 0.10).sum())

    print('===== MAPA vs PLANTA =====')
    print(f'mapa {w}x{h} celulas de {res * 100:.0f} cm ({w * res:.1f} x {h * res:.1f} m), {len(d)} celulas ocupadas')
    print(f'precisao: {100 * (d <= 0.10).mean():.1f}% das celulas ocupadas a ate 10 cm de um obstaculo real '
          f'(mediana {np.median(d) * 100:.1f} cm, p95 {np.percentile(d, 95) * 100:.1f} cm, pior {d.max() * 100:.1f} cm)')
    print(f'fantasmas (> 25 cm de qualquer obstaculo real): {(d > 0.25).sum()} celulas')
    print(f'cobertura: {100 * covered / len(bx):.1f}% do contorno visivel tem parede no mapa a ate 10 cm')

    if png_out:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.patches import Rectangle
        fig, ax = plt.subplots(figsize=(14, 10.8), dpi=110)
        # mapa em coordenadas do mundo (HOME com yaw ~0: so translacao)
        ext = [hx + origin[0], hx + origin[0] + w * res, hy + origin[1], hy + origin[1] + h * res]
        ax.imshow(grid, cmap='gray', extent=ext, origin='upper', vmin=0, vmax=255)
        for x0, y0, x1, y1 in R:
            ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec='red', lw=0.8))
        bad = d > 0.25
        ax.plot(wx[bad], wy[bad], 'o', ms=2, color='magenta', label='fantasma (> 25 cm)')
        ax.set_xlim(-gm.XMAX - 0.5, gm.XMAX + 0.5)
        ax.set_ylim(-gm.YMAX - 0.5, gm.YMAX + 0.5)
        ax.set_aspect('equal')
        ax.set_title(f'Mapa do SLAM (cinza) x planta real (vermelho) - precisao {100 * (d <= 0.10).mean():.0f}%, '
                     f'cobertura {100 * covered / len(bx):.0f}%')
        if bad.any():
            ax.legend(loc='lower left')
        fig.tight_layout()
        fig.savefig(png_out)
        print(f'imagem salva em {png_out}')


if __name__ == '__main__':
    main()
