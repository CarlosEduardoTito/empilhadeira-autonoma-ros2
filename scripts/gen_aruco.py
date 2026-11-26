#!/usr/bin/env python3
"""Gera as texturas dos marcadores ArUco e o script de material do Gazebo.

Uso: python3 gen_aruco.py <pasta models do pacote> [ids...]
Saida: models/forklift_markers/materials/{textures/aruco_<id>.png, scripts/aruco.material}
No mundo: <material><script><uri>model://forklift_markers/materials/scripts</uri>
          <uri>model://forklift_markers/materials/textures</uri><name>ArucoMarker/<id></name></script></material>

Dicionario DICT_4X4_250. Cada placa = marcador (4x4 bits + borda preta = 6 modulos) + margem branca de 1 modulo
de cada lado = 8 modulos. Lado preto = 6/8 do lado da placa.
"""
import os
import sys

import cv2
import numpy as np

DICT = cv2.aruco.DICT_4X4_250
MODULE_PX = 64
BLACK_FRACTION = 6.0 / 8.0


def marker_png(marker_id):
    d = cv2.aruco.Dictionary_get(DICT)
    m = cv2.aruco.drawMarker(d, marker_id, 6 * MODULE_PX)
    return cv2.copyMakeBorder(m, MODULE_PX, MODULE_PX, MODULE_PX, MODULE_PX, cv2.BORDER_CONSTANT, value=255)


def material(marker_id):
    return f"""material ArucoMarker/{marker_id}
{{
  receive_shadows off
  technique
  {{
    pass
    {{
      lighting off
      texture_unit
      {{
        texture aruco_{marker_id}.png
        filtering none
      }}
    }}
  }}
}}
"""


def main():
    root = os.path.join(sys.argv[1], 'forklift_markers', 'materials')
    ids = [int(a) for a in sys.argv[2:]] or list(range(250))
    os.makedirs(os.path.join(root, 'textures'), exist_ok=True)
    os.makedirs(os.path.join(root, 'scripts'), exist_ok=True)
    for i in ids:
        cv2.imwrite(os.path.join(root, 'textures', f'aruco_{i}.png'), marker_png(i))
    with open(os.path.join(root, 'scripts', 'aruco.material'), 'w') as f:
        f.write(''.join(material(i) for i in ids))
    with open(os.path.join(sys.argv[1], 'forklift_markers', 'model.config'), 'w') as f:
        f.write('<?xml version="1.0"?>\n<model><name>forklift_markers</name><version>1.0</version>'
                '<sdf version="1.6">model.sdf</sdf><description>Texturas ArUco (so materiais)</description></model>\n')
    with open(os.path.join(sys.argv[1], 'forklift_markers', 'model.sdf'), 'w') as f:
        f.write('<?xml version="1.0"?>\n<sdf version="1.6"><model name="forklift_markers"><static>true</static>'
                '<link name="l"/></model></sdf>\n')
    print(f'{len(ids)} marcadores gerados em {root}')


if __name__ == '__main__':
    main()
