#!/usr/bin/env python3
"""Treina o detector de pose de palete: YOLO-pose com 1 classe (face de entrada) e 4 cantos.

Roda no venv de ML (separado do Python do ROS):
  ~/ml_venv/bin/python train_pallet_pose.py ~/forklift_out/pallet_ds/data.yaml [--epochs 120]
Saida: ~/forklift_out/pallet_train/<nome>/weights/best.pt (copiar para ml/pallet_pose.pt no pacote).

Aumentos de dados: espelhamento horizontal (os cantos trocam esquerda <-> direita pelo flip_idx do data.yaml),
escala, translacao, cor (HSV) e mosaico. Sem rotacao: a camera e fixa no mastro, o chao e sempre horizontal.
"""
import argparse
import os

from ultralytics import YOLO


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('data')
    ap.add_argument('--model', default='yolo11n-pose.pt', help='pesos pre-treinados (COCO pose)')
    ap.add_argument('--epochs', type=int, default=120)
    ap.add_argument('--imgsz', type=int, default=800)
    ap.add_argument('--batch', type=int, default=16)
    ap.add_argument('--project', default=os.path.expanduser('~/forklift_out/pallet_train'))
    ap.add_argument('--name', default='v1')
    a = ap.parse_args()
    model = YOLO(a.model)
    model.train(data=a.data, epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, device=0, workers=4,
                project=a.project, name=a.name, exist_ok=True, seed=0, patience=40, cos_lr=True,
                fliplr=0.5, degrees=0.0, translate=0.1, scale=0.3, mosaic=1.0, close_mosaic=15,
                hsv_h=0.015, hsv_s=0.6, hsv_v=0.4, plots=True)


if __name__ == '__main__':
    main()
