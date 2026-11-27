#!/usr/bin/env python3
"""Pose da face de entrada do palete a partir dos 4 cantos detectados (BL, BR, TR, TL vistos de fora).

Sem ArUco: cada canto visivel define um raio da camera; os de baixo estao no chao (z = 0) e os de cima no
tampo (z = 0.14 m). A intersecao raio x plano da o canto em 3D (chao plano, camera com pose conhecida pelo URDF).
Um ajuste rigido 2D (Procrustes) do modelo da face (1.00 m de largura) a esses pontos da centro e rumo.
Com a camera a 1.95 m olhando 30 graus para baixo, 1 px no canto de baixo vale ~5 mm a 2.5 m (mais preciso que
solvePnP numa face de 1.00 x 0.14 m, que e quase uma linha).

So numpy: usado pelo no do detector (venv de ML) e pela avaliacao.
"""
import math

import numpy as np

FACE_W = 1.00
FACE_H = 0.14
# (posicao ao longo da face, da esquerda p/ direita de quem olha de fora; altura) de BL, BR, TR, TL
MODEL = [(-FACE_W / 2, 0.0), (FACE_W / 2, 0.0), (FACE_W / 2, FACE_H), (-FACE_W / 2, FACE_H)]


def rays(uv, K):
    """Direcoes dos raios no frame otico da camera para pixels uv (N x 2)."""
    uv = np.asarray(uv, float)
    return np.stack([(uv[:, 0] - K[0, 2]) / K[0, 0], (uv[:, 1] - K[1, 2]) / K[1, 1], np.ones(len(uv))], 1)


def face_pose(kp, conf, K, T_fc, min_conf=0.5, max_range=8.0):
    """kp: 4 x 2 pixels; conf: 4 confiancas; T_fc: 4x4 camera otica -> frame F com z para cima e chao em z = 0
    (base_footprint, ou mundo na avaliacao). Retorna dict com centro (x, y) da face no chao, 'yaw' da normal da
    face apontando PARA FORA (para quem olha), largura medida e cantos usados -- ou None."""
    R, t = T_fc[:3, :3], T_fc[:3, 3]
    pts, mod = [], []
    for i in range(4):
        if conf[i] < min_conf:
            continue
        d = R @ rays([kp[i]], K)[0]
        h = MODEL[i][1]
        if d[2] >= -1e-6:                 # raio nao desce ate o plano
            continue
        lam = (h - t[2]) / d[2]
        p = t + lam * d
        if lam <= 0 or math.hypot(p[0] - t[0], p[1] - t[1]) > max_range:
            continue
        pts.append(p[:2])
        mod.append(MODEL[i][0])
    if len(set(mod)) < 2:                 # precisa dos dois lados da face para ter rumo
        return None
    P = np.array(pts)
    m = np.array(mod)
    # ajuste 2D: p = c + m * u  (u = direcao ao longo da face, unitario) -> minimos quadrados em c e u
    A = np.zeros((2 * len(m), 4))
    A[0::2, 0], A[1::2, 1] = 1.0, 1.0
    A[0::2, 2], A[1::2, 3] = m, m
    sol, *_ = np.linalg.lstsq(A, P.reshape(-1), rcond=None)
    c, u = sol[:2], sol[2:]
    width = FACE_W * float(np.linalg.norm(u))
    u = u / np.linalg.norm(u)
    n = np.array([u[1], -u[0]])           # normal para fora (u = esquerda -> direita de quem olha de fora)
    res = float(np.sqrt(np.mean((P - (c + np.outer(m, u))) ** 2))) if len(m) > 2 else 0.0
    return {'x': float(c[0]), 'y': float(c[1]), 'yaw': math.atan2(n[1], n[0]), 'width': width,
            'n_kp': len(m), 'resid': res}


def gt_face(px, py, pyaw, s):
    """Face s (+1/-1) de um palete em (px, py, pyaw): centro no chao e yaw da normal para fora."""
    nyaw = pyaw + (0.0 if s > 0 else math.pi)
    return px + 0.60 * math.cos(nyaw), py + 0.60 * math.sin(nyaw), math.atan2(math.sin(nyaw), math.cos(nyaw))
