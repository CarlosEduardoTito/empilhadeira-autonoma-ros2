#!/usr/bin/env python3
"""Avalia o detector de pose de palete em imagens rotuladas (gen_pallet_dataset.py), no venv de ML:
  ~/ml_venv/bin/python eval_pallet_pose.py PESOS.pt DATASET [--split val] [--conf 0.5]

Para cada face rotulada: achou? (caixa com IoU >= 0.5) -> erro dos cantos em pixels -> pose pelo pallet_pose
(cantos detectados + pose da camera) contra a pose real da face: erro de profundidade (ao longo da normal),
lateral (ao longo da face) e de rumo, por faixa de distancia camera-face. Tambem conta deteccoes falsas.
"""
import argparse
import json
import math
import os
import sys

import numpy as np
from ultralytics import YOLO

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pallet_pose as pp  # noqa: E402

BINS = [(0, 2.0), (2.0, 3.0), (3.0, 4.0), (4.0, 6.0), (6.0, 99)]


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    i = ix * iy
    return i / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i + 1e-9)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('weights')
    ap.add_argument('dataset')
    ap.add_argument('--split', default='val')
    ap.add_argument('--conf', type=float, default=0.5)
    ap.add_argument('--kconf', type=float, default=0.5)
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    model = YOLO(a.weights)
    metas = [json.loads(l) for l in open(os.path.join(a.dataset, 'meta.jsonl'))]
    metas = [m for m in metas if m['img'].startswith(a.split + '/')]
    rows, fp, n_gt, ms = [], 0, 0, []
    for m in metas:
        res = model.predict(os.path.join(a.dataset, 'images', m['img']), imgsz=800, conf=a.conf, verbose=False)[0]
        boxes = res.boxes.xyxy.cpu().numpy() if len(res.boxes) else np.zeros((0, 4))
        kps = res.keypoints.data.cpu().numpy() if len(res.boxes) else np.zeros((0, 4, 3))
        ms.append(float(sum(res.speed.values())))
        T, K = np.array(m['T_wc']), np.array(m['K'])
        used = set()
        for L in m['labels']:
            n_gt += 1
            best, bi = 0.0, -1
            for j, b in enumerate(boxes):
                if j not in used and iou(L['box'], b) > best:
                    best, bi = iou(L['box'], b), j
            row = {'img': m['img'], 'dist': L['dist'], 'n_gt_kp': sum(1 for k in L['kp'] if k[2]), 'found': best >= 0.5}
            if row['found']:
                used.add(bi)
                kp, cf = kps[bi][:, :2], kps[bi][:, 2]
                px = [math.hypot(kp[i][0] - L['kp'][i][0], kp[i][1] - L['kp'][i][1])
                      for i in range(4) if L['kp'][i][2] and cf[i] >= a.kconf]
                row['kp_px'] = px
                est = pp.face_pose(kp, cf, K, T, min_conf=a.kconf)
                gx, gy, gyaw = pp.gt_face(*m['pallets'][L['pallet']], L['face'])
                if est is not None:
                    dx, dy = est['x'] - gx, est['y'] - gy
                    row['depth'] = dx * math.cos(gyaw) + dy * math.sin(gyaw)
                    row['lat'] = -dx * math.sin(gyaw) + dy * math.cos(gyaw)
                    row['yaw'] = math.degrees(wrap(est['yaw'] - gyaw))
                    row['width'] = est['width']
            rows.append(row)
        fp += len(boxes) - len(used)

    def pct(v, q):
        return float(np.percentile(np.abs(v), q)) if len(v) else float('nan')

    print(f'{len(metas)} imagens, {n_gt} faces rotuladas, inferencia {np.median(ms):.1f} ms/imagem (mediana)')
    found = [r for r in rows if r['found']]
    print(f'achadas {len(found)}/{n_gt} ({100 * len(found) / max(1, n_gt):.1f}%), deteccoes falsas {fp}')
    kpx = [p for r in found for p in r['kp_px']]
    print(f'erro dos cantos: mediana {pct(kpx, 50):.2f} px, p95 {pct(kpx, 95):.2f} px')
    print('faixa (m)   faces achadas  com pose | profundidade p50/p95 (cm) | lateral p50/p95 (cm) | rumo p50/p95 (graus)')
    summary = []
    for lo, hi in BINS:
        rb = [r for r in rows if lo <= r['dist'] < hi]
        fb = [r for r in rb if r['found']]
        pb = [r for r in fb if 'depth' in r]
        d = [r['depth'] * 100 for r in pb]
        la = [r['lat'] * 100 for r in pb]
        y = [r['yaw'] for r in pb]
        s = {'bin': f'{lo}-{hi}', 'faces': len(rb), 'found': len(fb), 'pose': len(pb),
             'depth_p50': pct(d, 50), 'depth_p95': pct(d, 95), 'lat_p50': pct(la, 50), 'lat_p95': pct(la, 95),
             'yaw_p50': pct(y, 50), 'yaw_p95': pct(y, 95)}
        summary.append(s)
        print(f"{s['bin']:>9} {len(rb):6d} {len(fb):6d} {len(pb):8d}   | {s['depth_p50']:6.1f} / {s['depth_p95']:6.1f}"
              f"            | {s['lat_p50']:5.1f} / {s['lat_p95']:5.1f}        | {s['yaw_p50']:5.2f} / {s['yaw_p95']:5.2f}")
    if a.out:
        json.dump({'rows': rows, 'summary': summary, 'fp': fp, 'n_gt': n_gt}, open(a.out, 'w'),
                  default=lambda o: o.item() if hasattr(o, 'item') else str(o))   # tipos do numpy


if __name__ == '__main__':
    main()
