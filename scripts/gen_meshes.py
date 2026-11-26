#!/usr/bin/env python3
"""Gera as malhas visuais (COLLADA .dae, cores embutidas) da empilhadeira AGV.

So o VISUAL muda: colisao, massas e juntas continuam no URDF. Cada malha esta no frame do seu link:
  base.dae      base_link   (x frente, eixo dianteiro em x=0, eixo das rodas em z=0, chao em z=-0.18)
  wheel_l/r.dae roda        (eixo da roda = z local; lado de fora +z na esquerda, -z na direita)
  caster.dae    caster      (centro da roda boba)
  mast.dae      mast        (base do mastro, chao em z=-0.06)
  carriage.dae  carriage    (face do carro em x=0.02, centro dos garfos em z=0)
  lidar.dae     lidar_link  (centro do cilindro)
  camera.dae    fork_camera (x = eixo optico)
Restricoes: nada passa do footprint do Nav2 (x -1.30..1.46, y +-0.505); topo/fundo dos garfos = colisao.

Uso: python3 gen_meshes.py <pasta_saida> [--preview pasta_png]
"""
import math
import os
import sys

import numpy as np

# ---------------- cores (difusa rgb, emissao rgb, especular) ----------------
MATS = {
    'orange': ((0.93, 0.42, 0.05), (0, 0, 0), 0.25),
    'grey': ((0.22, 0.23, 0.25), (0, 0, 0), 0.15),
    'lgrey': ((0.55, 0.56, 0.58), (0, 0, 0), 0.3),
    'black': ((0.05, 0.05, 0.05), (0, 0, 0), 0.05),
    'tire': ((0.09, 0.09, 0.09), (0, 0, 0), 0.02),
    'chrome': ((0.78, 0.80, 0.83), (0, 0, 0), 0.9),
    'yellow': ((0.97, 0.80, 0.05), (0, 0, 0), 0.2),
    'red': ((0.80, 0.04, 0.04), (0, 0, 0), 0.4),
    'amber': ((1.0, 0.55, 0.0), (0.8, 0.35, 0.0), 0.5),
    'blue': ((0.15, 0.45, 1.0), (0.1, 0.35, 0.9), 0.5),
    'glass': ((0.04, 0.06, 0.10), (0, 0, 0), 0.9),
    'screen': ((0.05, 0.15, 0.25), (0.03, 0.12, 0.22), 0.6),
    'fork': ((0.12, 0.12, 0.13), (0, 0, 0), 0.2),
}


class Mesh:
    def __init__(self):
        self.parts = {}   # material -> lista de (V, N, F)

    def add(self, mat, V, N, F):
        V, N, F = np.asarray(V, float), np.asarray(N, float), np.asarray(F, int)
        N = N / np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)
        # orienta cada triangulo pela normal media dos vertices (as normais sao a fonte da verdade)
        a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
        fn = np.cross(b - a, c - a)
        flip = np.einsum('ij,ij->i', fn, N[F[:, 0]] + N[F[:, 1]] + N[F[:, 2]]) < 0
        F = F.copy()
        F[flip] = F[flip][:, [0, 2, 1]]
        self.parts.setdefault(mat, []).append((V, N, F))

    def extend(self, other, R=np.eye(3), t=(0, 0, 0)):
        for mat, lst in other.parts.items():
            for V, N, F in lst:
                self.add(mat, V @ R.T + t, N @ R.T, F)

    def tris(self):
        return sum(len(F) for lst in self.parts.values() for _, _, F in lst)


def rot(rx=0.0, ry=0.0, rz=0.0):
    cx, sx, cy, sy, cz, sz = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry), math.cos(rz), math.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def place(m, mat, V, N, F, R=None, t=(0, 0, 0)):
    V, N = np.asarray(V, float), np.asarray(N, float)
    if R is not None:
        V, N = V @ R.T, N @ R.T
    m.add(mat, V + np.asarray(t, float), N, F)


# ---------------- primitivas ----------------
def rbox(size, r, k=4):
    """Caixa com arestas arredondadas (raio r), centrada na origem."""
    h = np.asarray(size, float) / 2
    r = min(r, *(h * 0.999))
    axes = []
    for hi in h:
        inner = hi - r
        arc = [inner + r * math.sin(math.pi / 2 * i / k) for i in range(1, k + 1)]
        axes.append(np.array(sorted({-a for a in arc} | {inner, -inner} | set(arc))))
    V, N, F = [], [], []
    for ax in range(3):
        for sgn in (-1, 1):
            u, w = [i for i in range(3) if i != ax]
            base = len(V)
            gu, gw = axes[u], axes[w]
            for a in gu:
                for b in gw:
                    p = np.zeros(3)
                    p[ax], p[u], p[w] = sgn * h[ax], a, b
                    c = np.clip(p, -(h - r), h - r)
                    d = p - c
                    n = d / np.linalg.norm(d)
                    V.append(c + r * n)
                    N.append(n)
            nw = len(gw)
            for i in range(len(gu) - 1):
                for j in range(nw - 1):
                    q = base + i * nw + j
                    F += [[q, q + nw, q + nw + 1], [q, q + nw + 1, q + 1]]
    return np.array(V), np.array(N), np.array(F)


def box(size):
    """Caixa de quinas vivas: 24 vertices, 12 triangulos."""
    h = np.asarray(size, float) / 2
    V, N, F = [], [], []
    for ax in range(3):
        u, w = [i for i in range(3) if i != ax]
        for sgn in (-1, 1):
            base = len(V)
            for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                p = np.zeros(3)
                p[ax], p[u], p[w] = sgn * h[ax], a * h[u], b * h[w]
                n = np.zeros(3)
                n[ax] = sgn
                V.append(p)
                N.append(n)
            F += [[base, base + 1, base + 2], [base, base + 2, base + 3]]
    return np.array(V), np.array(N), np.array(F)


def triangulate(P):
    """Ear clipping de um poligono simples (lista 2D). Retorna triangulos em indices."""
    P = [tuple(p) for p in P]
    area = sum(P[i][0] * P[(i + 1) % len(P)][1] - P[(i + 1) % len(P)][0] * P[i][1] for i in range(len(P)))
    idx = list(range(len(P))) if area > 0 else list(range(len(P)))[::-1]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    def inside(p, a, b, c):
        return cross(a, b, p) >= -1e-12 and cross(b, c, p) >= -1e-12 and cross(c, a, p) >= -1e-12

    tris, guard = [], 0
    while len(idx) > 3 and guard < 10000:
        guard += 1
        for k in range(len(idx)):
            i0, i1, i2 = idx[k - 1], idx[k], idx[(k + 1) % len(idx)]
            a, b, c = P[i0], P[i1], P[i2]
            if cross(a, b, c) <= 1e-12:
                continue
            if any(inside(P[j], a, b, c) for j in idx if j not in (i0, i1, i2)):
                continue
            tris.append((i0, i1, i2))
            idx.pop(k)
            break
        else:
            break
    if len(idx) == 3:
        tris.append(tuple(idx))
    return tris


def extrude(P, w0, w1, axes='xyz', smooth_deg=35):
    """Extruda o poligono 2D P (coordenadas u,v) de w0 a w1. axes: quais eixos sao u, v, w."""
    P = np.asarray(P, float)
    n = len(P)
    area = np.sum(P[:, 0] * np.roll(P[:, 1], -1) - np.roll(P[:, 0], -1) * P[:, 1])
    if area < 0:
        P = P[::-1]
    E = np.roll(P, -1, axis=0) - P
    en = np.stack([E[:, 1], -E[:, 0]], 1)               # normal para fora (poligono anti-horario)
    en /= np.linalg.norm(en, axis=1, keepdims=True)
    cos_s = math.cos(math.radians(smooth_deg))
    V, N, F = [], [], []

    def emit(u, v, w, nu, nv, nw):
        out = [0, 0, 0]
        nn = [0, 0, 0]
        for comp, val, nval in zip(axes, (u, v, w), (nu, nv, nw)):
            i = 'xyz'.index(comp)
            out[i], nn[i] = val, nval
        V.append(out)
        N.append(nn)
        return len(V) - 1

    for i in range(n):
        j = (i + 1) % n
        ends = []
        for vtx, nb in ((i, i - 1), (j, j)):
            # vertice 'vtx' da aresta i; vizinha e a aresta nb (anterior p/ i, seguinte p/ j)
            other = en[nb % n] if vtx == i else en[(i + 1) % n]
            nrm = en[i] + other if np.dot(en[i], other) > cos_s else en[i]
            ends.append(nrm / np.linalg.norm(nrm))
        a0 = emit(P[i, 0], P[i, 1], w0, *ends[0], 0)
        a1 = emit(P[i, 0], P[i, 1], w1, *ends[0], 0)
        b0 = emit(P[j, 0], P[j, 1], w0, *ends[1], 0)
        b1 = emit(P[j, 0], P[j, 1], w1, *ends[1], 0)
        F += [[a0, b0, b1], [a0, b1, a1]]
    for w, s in ((w0, -1 if w1 > w0 else 1), (w1, 1 if w1 > w0 else -1)):
        base = len(V)
        for p in P:
            emit(p[0], p[1], w, 0, 0, s)
        F += [[base + a, base + b, base + c] for a, b, c in triangulate(P)]
    return np.array(V), np.array(N), np.array(F)


def arc(cx, cy, r, a0, a1, k=8):
    return [(cx + r * math.cos(a0 + (a1 - a0) * i / k), cy + r * math.sin(a0 + (a1 - a0) * i / k)) for i in range(k + 1)]


def rrect(x0, x1, y0, y1, r, k=8):
    """Retangulo de cantos arredondados; r = raio (ou 4 raios: (x1,y1),(x0,y1),(x0,y0),(x1,y0))."""
    rs = r if isinstance(r, (tuple, list)) else (r,) * 4
    pts = []
    for (cx, cy, a0), rr in zip(((x1, y1, 0), (x0, y1, math.pi / 2), (x0, y0, math.pi), (x1, y0, 1.5 * math.pi)), rs):
        sx = -1 if cx == x1 else 1
        sy = -1 if cy == y1 else 1
        if rr < 1e-6:
            pts.append((cx, cy))
        else:
            pts += arc(cx + sx * rr, cy + sy * rr, rr, a0, a0 + math.pi / 2, k)
    return pts


def lathe(polys, n=40):
    """Superficie de revolucao em torno de z. polys: lista de polilinhas [(r, z), ...]; cada polilinha e suave
    por dentro e tem quina nas pontas. Normal = tangente girada 90 graus anti-horario (perfil percorrido do
    eixo de cima para fora e para baixo)."""
    V, N, F = [], [], []
    th = np.linspace(0, 2 * math.pi, n + 1)
    for poly in polys:
        Q = np.asarray(poly, float)
        T = np.diff(Q, axis=0)
        T /= np.maximum(np.linalg.norm(T, axis=1, keepdims=True), 1e-12)
        segn = np.stack([-T[:, 1], T[:, 0]], 1)
        vn = np.zeros_like(Q)
        vn[0], vn[-1] = segn[0], segn[-1]
        for i in range(1, len(Q) - 1):
            vn[i] = segn[i - 1] + segn[i]
        base = len(V)
        for (r, z), (nr, nz) in zip(Q, vn):
            for t in th:
                V.append((r * math.cos(t), r * math.sin(t), z))
                N.append((nr * math.cos(t), nr * math.sin(t), nz))
        m = n + 1
        for i in range(len(Q) - 1):
            for j in range(n):
                a = base + i * m + j
                F += [[a, a + m, a + m + 1], [a, a + m + 1, a + 1]]
    return np.array(V), np.array(N), np.array(F)


def cyl(r, z0, z1, n=24):
    return lathe([[(0, z1), (r, z1)], [(r, z1), (r, z0)], [(r, z0), (0, z0)]], n)


def rod(m, mat, p0, p1, r, n=20):
    """Cilindro entre dois pontos."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    L = np.linalg.norm(d)
    z = d / L
    x = np.cross(z, [0, 0, 1] if abs(z[2]) < 0.9 else [1, 0, 0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.stack([x, y, z], 1)
    place(m, mat, *cyl(r, 0, L, n), R=R, t=p0)


def band(m, mats, path, z0, z1, seg=0.07):
    """Faixa vertical (so a face externa) ao longo de uma polilinha 2D, cores alternadas a cada 'seg' m."""
    path = np.asarray(path, float)
    L = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])
    cuts = np.unique(np.concatenate([L, np.arange(0, L[-1], seg)]))
    pts = np.stack([np.interp(cuts, L, path[:, 0]), np.interp(cuts, L, path[:, 1])], 1)
    for i in range(len(pts) - 1):
        a, b = pts[i], pts[i + 1]
        if np.linalg.norm(b - a) < 1e-6:
            continue
        e = b - a
        nrm = np.array([-e[1], e[0], 0]) / np.linalg.norm(e)   # caminho da direita p/ esquerda por tras: normal p/ fora
        V = [(a[0], a[1], z0), (b[0], b[1], z0), (b[0], b[1], z1), (a[0], a[1], z1)]
        mat = mats[int(((cuts[i] + cuts[i + 1]) / 2) // seg) % len(mats)]
        m.add(mat, V, [nrm] * 4, [[0, 1, 2], [0, 2, 3]])


# ---------------- pecas ----------------
G = -0.18   # chao no frame base_link


def make_base():
    m = Mesh()
    # chassi inferior (cinza), entre as rodas
    place(m, 'grey', *rbox((1.40, 0.68, 0.20), 0.03), t=(-0.55, 0, G + 0.16))
    # corpo (laranja), cantos arredondados
    place(m, 'orange', *rbox((1.08, 0.70, 0.62), 0.06), t=(-0.38, 0, G + 0.24 + 0.31))
    # tampa superior inset (cinza escuro), linha de painel
    place(m, 'grey', *rbox((0.80, 0.56, 0.02), 0.01), t=(-0.38, 0, G + 0.86 + 0.005))
    # contrapeso (cinza), traseira arredondada vista de cima, um pouco mais alto que o corpo
    cw = rrect(-1.285, -0.84, -0.35, 0.35, (0.0, 0.24, 0.24, 0.0), k=10)
    place(m, 'grey', *extrude(cw, G + 0.06, G + 0.88))
    # chanfro do topo do contrapeso
    cw2 = rrect(-1.26, -0.86, -0.33, 0.33, (0.0, 0.22, 0.22, 0.0), k=10)
    place(m, 'grey', *extrude(cw2, G + 0.88, G + 0.90))
    # para-choque zebrado na traseira (preto/amarelo), por fora do contrapeso
    bump = [p for p in rrect(-1.30, -0.80, -0.355, 0.355, (0.0, 0.255, 0.255, 0.0), k=12) if p[0] < -0.80]
    bump = [(-0.86, -0.355)] + sorted(bump, key=lambda p: math.atan2(p[1], -(p[0] + 1.05))) + [(-0.86, 0.355)]
    band(m, ['yellow', 'black'], bump, G + 0.10, G + 0.22, seg=0.08)
    # paralamas sobre as rodas dianteiras (laranja)
    for s in (1, -1):
        prof = arc(0, 0, 0.225, math.radians(10), math.radians(170), 16) + arc(0, 0, 0.195, math.radians(170), math.radians(10), 16)
        V, N, F = extrude(prof, 0.345 if s > 0 else -0.505, 0.505 if s > 0 else -0.345, axes='xzy')
        place(m, 'orange', V, N, F)
        # faixa de luz azul de status ao longo do corpo
        place(m, 'blue', *box((0.70, 0.006, 0.018)), t=(-0.45, s * 0.352, G + 0.70))
        # grade de ventilacao lateral
        for i in range(6):
            place(m, 'black', *box((0.025, 0.006, 0.20)), t=(-0.78 + 0.05 * i, s * 0.352, G + 0.45))
        # cilindros de inclinacao do mastro (corpo -> mastro), por fora do mastro
        rod(m, 'grey', (0.10, s * 0.435, G + 0.62), (0.215, s * 0.435, G + 0.86), 0.035)
        rod(m, 'chrome', (0.18, s * 0.435, G + 0.78), (0.26, s * 0.435, G + 1.00), 0.018)
        # parada de emergencia (base amarela + cogumelo vermelho) no topo do contrapeso
        place(m, 'yellow', *rbox((0.08, 0.08, 0.05), 0.008), t=(-1.17, s * 0.22, G + 0.925))
        place(m, 'red', *lathe([[(0, 0.035), (0.03, 0.033), (0.04, 0.02), (0.04, 0.012)],
                                [(0.04, 0.012), (0.018, 0.010), (0.018, 0.0)]], 24), t=(-1.17, s * 0.22, G + 0.95))
        # scanners de seguranca nos cantos traseiros arredondados do contrapeso (a 45 graus)
        a = math.atan2(s * 1.0, -1.0)
        cx, cy = -1.045 + 0.24 * math.cos(a), s * 0.11 + 0.24 * math.sin(a)
        R = rot(rz=a)
        place(m, 'yellow', *rbox((0.07, 0.12, 0.10), 0.015), R=R, t=(cx - 0.02 * math.cos(a), cy - 0.02 * math.sin(a), G + 0.32))
        place(m, 'glass', *box((0.012, 0.10, 0.035)), R=R, t=(cx + 0.016 * math.cos(a), cy + 0.016 * math.sin(a), G + 0.31))
    # console traseiro inclinado com tela
    R = rot(ry=0.45)      # face -x (tela) olha para tras e para cima
    place(m, 'grey', *rbox((0.10, 0.36, 0.16), 0.015), R=R, t=(-0.80, 0.10, G + 0.93))
    place(m, 'screen', *box((0.006, 0.26, 0.11)), R=R, t=(-0.80 - 0.052 * math.cos(0.45), 0.10, G + 0.93 + 0.052 * math.sin(0.45)))
    # sinaleiro giroflex num poste no contrapeso
    place(m, 'black', *cyl(0.018, G + 0.90, G + 1.22, 16), t=(-1.05, -0.20, 0))
    place(m, 'black', *cyl(0.05, G + 1.22, G + 1.25, 24), t=(-1.05, -0.20, 0))
    place(m, 'amber', *lathe([[(0, 0.10), (0.03, 0.095), (0.045, 0.07), (0.045, 0.0)]], 24), t=(-1.05, -0.20, G + 1.25))
    return m


def make_wheel(side):
    m = Mesh()
    tread = [(0.115, 0.066), (0.15, 0.072)] + arc(0.15, 0.042, 0.03, math.pi / 2, 0, 6)[1:] + \
        [(0.18, 0.022), (0.172, 0.019), (0.172, 0.009), (0.18, 0.006), (0.18, -0.006), (0.172, -0.009),
         (0.172, -0.019), (0.18, -0.022)] + arc(0.15, -0.042, 0.03, 0, -math.pi / 2, 6) + [(0.115, -0.066)]
    place(m, 'tire', *lathe([tread], 48))
    rim_out = [[(0.0, 0.07), (0.045, 0.068)], [(0.045, 0.068), (0.05, 0.05)], [(0.05, 0.05), (0.095, 0.045), (0.112, 0.055)],
               [(0.112, 0.055), (0.115, 0.066)]]
    rim_in = [[(0.115, -0.066), (0.11, -0.05)], [(0.11, -0.05), (0.0, -0.05)]]
    place(m, 'lgrey', *lathe(rim_out + rim_in, 40))
    for i in range(5):   # porcas (mostram a rotacao)
        t = 2 * math.pi * i / 5
        place(m, 'black', *cyl(0.008, 0.045, 0.058, 6), t=(0.068 * math.cos(t), 0.068 * math.sin(t), 0))
    for i in range(6):   # furos do aro (discos escuros)
        t = 2 * math.pi * (i + 0.5) / 6
        place(m, 'black', *cyl(0.012, 0.047, 0.0505, 12), t=(0.090 * math.cos(t), 0.090 * math.sin(t), 0.0))
    if side == 'r':      # lado de fora da roda direita e -z
        out = Mesh()
        out.extend(m, R=rot(rx=math.pi))
        return out
    return m


def make_caster():
    m = Mesh()
    w = Mesh()
    place(w, 'tire', *lathe([[(0.06, 0.025), (0.09, 0.025), (0.10, 0.012), (0.10, -0.012), (0.09, -0.025), (0.06, -0.025)]], 32))
    place(w, 'lgrey', *cyl(0.06, -0.023, 0.023, 24))
    m.extend(w, R=rot(rx=math.pi / 2))
    for s in (1, -1):    # garfo do rodizio
        place(m, 'grey', *box((0.06, 0.012, 0.14)), t=(0.015, s * 0.045, 0.06))
    place(m, 'grey', *box((0.08, 0.10, 0.02)), t=(0.03, 0, 0.13))
    place(m, 'grey', *cyl(0.025, 0.14, 0.20, 16), t=(0.03, 0, 0))
    return m


def make_mast():
    m = Mesh()
    for s in (1, -1):
        # trilho externo em C (aberto para dentro)
        c = [(-0.05, 0.40), (-0.05, 0.32), (-0.038, 0.32), (-0.038, 0.388), (0.038, 0.388), (0.038, 0.32), (0.05, 0.32), (0.05, 0.40)]
        c = [(x, s * y) for x, y in c]
        place(m, 'grey', *extrude(c, 0.0, 2.0, smooth_deg=5))
        # trilho interno em I
        i_ = [(-0.035, 0.325), (-0.035, 0.275), (-0.025, 0.275), (-0.025, 0.294), (0.025, 0.294), (0.025, 0.275),
              (0.035, 0.275), (0.035, 0.325), (0.025, 0.325), (0.025, 0.306), (-0.025, 0.306), (-0.025, 0.325)]
        i_ = [(x, s * y) for x, y in i_]
        place(m, 'lgrey', *extrude(i_, 0.05, 1.95, smooth_deg=5))
        # corrente de elevacao (elos)
        for k in range(42):
            z = 0.66 + 0.03 * k
            place(m, 'black', *box((0.010, 0.036 if k % 2 else 0.026, 0.026)), t=(0.044, s * 0.12, z))
        # polia no cabecote do cilindro
        place(m, 'grey', *cyl(0.04, -0.012, 0.012, 24), R=rot(rx=math.pi / 2), t=(0.03, s * 0.12, 1.88))
    # travessas
    place(m, 'grey', *rbox((0.10, 0.80, 0.08), 0.01), t=(0.0, 0, 1.96))
    place(m, 'grey', *rbox((0.05, 0.80, 0.12), 0.01), t=(-0.025, 0, 0.06))
    place(m, 'grey', *rbox((0.03, 0.66, 0.08), 0.01), t=(-0.035, 0, 1.0))
    # cilindro de elevacao central + haste cromada + cabecote
    place(m, 'grey', *cyl(0.045, 0.12, 1.45, 24))
    place(m, 'chrome', *cyl(0.025, 1.45, 1.86, 20))
    place(m, 'grey', *rbox((0.07, 0.30, 0.05), 0.008), t=(0.0, 0, 1.88))
    # suporte da camera (da travessa superior ate atras da camera)
    place(m, 'grey', *box((0.03, 0.03, 0.03)), t=(0.062, 0, 1.955))
    # suporte do lidar
    place(m, 'grey', *cyl(0.06, 2.0 - 0.006, 2.0, 24))
    return m


def make_carriage():
    m = Mesh()
    # placa do carro: barras porta-garfos + chapa traseira + laterais
    place(m, 'grey', *rbox((0.03, 0.90, 0.10), 0.008), t=(-0.005, 0, 0.50))
    place(m, 'grey', *rbox((0.03, 0.90, 0.10), 0.008), t=(-0.005, 0, 0.12))
    place(m, 'grey', *box((0.012, 0.86, 0.48)), t=(-0.014, 0, 0.31))
    for s in (1, -1):
        place(m, 'grey', *box((0.04, 0.02, 0.58)), t=(0.0, s * 0.44, 0.30))
    # garfos em L: haste vertical na frente da placa + lamina (topo/fundo = colisao, z +-0.0225) + ponta afinada
    prof = [(0.0, 0.56), (0.035, 0.56), (0.035, 0.0525)] + arc(0.065, 0.0525, 0.03, math.pi, 1.5 * math.pi, 6)[1:] + \
           [(0.96, 0.0225), (1.12, -0.006), (1.12, -0.0225)] + arc(0.05, 0.0275, 0.05, 1.5 * math.pi, math.pi, 8)
    for s in (1, -1):
        V, N, F = extrude(prof, s * 0.225 - 0.06, s * 0.225 + 0.06, axes='xzy', smooth_deg=25)
        place(m, 'fork', V, N, F)
        # pino/trava do garfo na barra superior
        place(m, 'red', *box((0.012, 0.04, 0.03)), t=(0.04, s * 0.225, 0.50))
    return m


def make_lidar():
    m = Mesh()
    place(m, 'black', *lathe([[(0.046, -0.005), (0.05, -0.005)], [(0.05, -0.005), (0.05, -0.035)], [(0.05, -0.035), (0, -0.035)]], 32))
    place(m, 'glass', *lathe([[(0.046, 0.022), (0.046, -0.005)]], 32))
    place(m, 'black', *lathe([[(0.046, 0.022), (0.05, 0.022)], [(0.05, 0.022), (0.05, 0.03)], [(0.05, 0.03), (0.045, 0.035), (0, 0.035)]], 32))
    return m


def make_camera():
    m = Mesh()
    place(m, 'grey', *rbox((0.06, 0.10, 0.04), 0.008))
    place(m, 'black', *cyl(0.017, 0.0, 0.012, 20), R=rot(ry=math.pi / 2), t=(0.03, 0, 0))
    place(m, 'glass', *cyl(0.012, 0.012, 0.014, 20), R=rot(ry=math.pi / 2), t=(0.03, 0, 0))
    return m


PARTS = {'base': make_base, 'wheel_l': lambda: make_wheel('l'), 'wheel_r': lambda: make_wheel('r'),
         'caster': make_caster, 'mast': make_mast, 'carriage': make_carriage, 'lidar': make_lidar,
         'camera': make_camera}


# ---------------- COLLADA ----------------
def f(a):
    return ' '.join(f'{v:.5f}'.rstrip('0').rstrip('.') if v != 0 else '0' for v in np.ravel(a))


def write_dae(m, path):
    effects, materials, geoms, binds = [], [], [], []
    tris_xml = []
    allV, allN = [], []
    off = 0
    for mat, lst in m.parts.items():
        F_all = []
        for V, N, F in lst:
            allV.append(V)
            allN.append(N)
            F_all.append(F + off)
            off += len(V)
        F = np.concatenate(F_all)
        p = np.repeat(F.reshape(-1, 1), 2, axis=1)
        tris_xml.append(f'<triangles material="{mat}" count="{len(F)}"><input semantic="VERTEX" source="#v" offset="0"/>'
                        f'<input semantic="NORMAL" source="#n-a" offset="1"/><p>{" ".join(map(str, p.ravel()))}</p></triangles>')
        d, e, sp = MATS[mat]
        amb = tuple(0.8 * c for c in d)
        effects.append(f'<effect id="{mat}-fx"><profile_COMMON><technique sid="common"><phong>'
                       f'<emission><color>{f(e)} 1</color></emission><ambient><color>{f(amb)} 1</color></ambient>'
                       f'<diffuse><color>{f(d)} 1</color></diffuse><specular><color>{f((sp,) * 3)} 1</color></specular>'
                       f'<shininess><float>{20 + 60 * sp:.0f}</float></shininess></phong></technique></profile_COMMON></effect>')
        materials.append(f'<material id="{mat}" name="{mat}"><instance_effect url="#{mat}-fx"/></material>')
        binds.append(f'<instance_material symbol="{mat}" target="#{mat}"/>')
    V, N = np.concatenate(allV), np.concatenate(allN)
    xml = f'''<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<asset><contributor><authoring_tool>forklift_bot gen_meshes.py</authoring_tool></contributor><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
<library_effects>{"".join(effects)}</library_effects>
<library_materials>{"".join(materials)}</library_materials>
<library_geometries><geometry id="g" name="g"><mesh>
<source id="p"><float_array id="p-a" count="{V.size}">{f(V)}</float_array><technique_common><accessor source="#p-a" count="{len(V)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<source id="n-a"><float_array id="n-arr" count="{N.size}">{f(N)}</float_array><technique_common><accessor source="#n-arr" count="{len(N)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
{"".join(tris_xml)}
</mesh></geometry></library_geometries>
<library_visual_scenes><visual_scene id="s"><node id="n" name="n"><instance_geometry url="#g"><bind_material><technique_common>{"".join(binds)}</technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes>
<scene><instance_visual_scene url="#s"/></scene>
</COLLADA>
'''
    with open(path, 'w') as fh:
        fh.write(xml)


# ---------------- previa (matplotlib) ----------------
def assembly():
    """Robo montado no frame base_footprint (garfo embaixo), para conferir proporcoes e footprint."""
    A = Mesh()
    up = np.array([0, 0, 0.18])
    A.extend(PARTS['base'](), t=up)
    A.extend(PARTS['wheel_l'](), R=rot(rx=-math.pi / 2), t=up + [0, 0.43, 0])
    A.extend(PARTS['wheel_r'](), R=rot(rx=-math.pi / 2), t=up + [0, -0.43, 0])
    A.extend(PARTS['caster'](), t=up + [-1.10, 0, -0.08])
    mast_o = up + [0.27, 0, -0.12]
    A.extend(PARTS['mast'](), t=mast_o)
    A.extend(PARTS['lidar'](), t=mast_o + [0, 0, 2.035])
    A.extend(PARTS['camera'](), R=rot(ry=0.52), t=mast_o + [0.08, 0, 1.95])
    A.extend(PARTS['carriage'](), t=up + [0.34, 0, -0.1475])
    return A


def preview(m, path, views=((22, -60), (22, -130), (10, 180), (70, -90))):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    tri, col = [], []
    light = np.array([0.4, -0.5, 0.8])
    light /= np.linalg.norm(light)
    for mat, lst in m.parts.items():
        d, e, _ = MATS[mat]
        for V, N, F in lst:
            T = V[F]
            fn = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
            fn /= np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-12)
            sh = 0.45 + 0.55 * np.abs(fn @ light)
            c = np.clip(np.outer(sh, d) + np.asarray(e), 0, 1)
            tri.append(T)
            col.append(c)
    T, C = np.concatenate(tri), np.concatenate(col)
    lo, hi = T.reshape(-1, 3).min(0), T.reshape(-1, 3).max(0)
    ctr, span = (lo + hi) / 2, (hi - lo).max() / 2
    fig = plt.figure(figsize=(16, 12))
    for k, (el, az) in enumerate(views):
        ax = fig.add_subplot(2, 2, k + 1, projection='3d')
        ax.add_collection3d(Poly3DCollection(T, facecolors=C, edgecolors='none'))
        for i, s in enumerate('xyz'):
            getattr(ax, f'set_{s}lim')(ctr[i] - span, ctr[i] + span)
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(el, az)
        ax.set_title(f'elev {el} azim {az}')
    fig.suptitle(f'limites x {lo[0]:.3f}..{hi[0]:.3f}  y {lo[1]:.3f}..{hi[1]:.3f}  z {lo[2]:.3f}..{hi[2]:.3f}')
    fig.tight_layout()
    fig.savefig(path, dpi=70)
    plt.close(fig)
    return lo, hi


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'meshes')
    os.makedirs(out, exist_ok=True)
    for name, fn in PARTS.items():
        m = fn()
        write_dae(m, os.path.join(out, f'{name}.dae'))
        print(f'{name}.dae: {m.tris()} triangulos')
    if '--preview' in sys.argv:
        pdir = sys.argv[sys.argv.index('--preview') + 1]
        os.makedirs(pdir, exist_ok=True)
        lo, hi = preview(assembly(), os.path.join(pdir, 'assembly.png'))
        print(f'montado: x {lo[0]:.3f}..{hi[0]:.3f} y {lo[1]:.3f}..{hi[1]:.3f} z {lo[2]:.3f}..{hi[2]:.3f}')
        print('footprint Nav2: x -1.30..1.60, y -0.505..0.505 ->',
              'OK' if lo[0] >= -1.3001 and abs(lo[1]) <= 0.5051 and hi[1] <= 0.5051 else 'PASSOU')
        for name in ('base', 'wheel_l', 'mast', 'carriage'):
            preview(PARTS[name](), os.path.join(pdir, f'{name}.png'))


if __name__ == '__main__':
    main()
