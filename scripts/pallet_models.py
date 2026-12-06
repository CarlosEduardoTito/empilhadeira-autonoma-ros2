#!/usr/bin/env python3
"""Modelos SDF de palete PBR e carga paletizada, em tamanho real. Fonte unica para todos os mundos.

Palete PBR (padrao brasileiro): 1.20 x 1.00 m, ~0.14 m de altura, ~25 kg.
Simplificacao: tampo inteiro + 3 longarinas ao longo do eixo x local (os garfos entram por x,
pelos dois vaos entre as longarinas). Vao: 0.35 m de largura x 0.10 m de altura;
garfo de 0.12 x 0.045 m -> folga de ~11.5 cm de cada lado e ~5 cm na altura.

Todo palete tem allow_auto_disable=false: sem isso o ODE "congela" o corpo parado e ele
passa a escorregar/flutuar sobre o garfo (descoberto no teste de fisica original).

Carga paletizada = PARTE DO MESMO CORPO do palete (como carga envolta em filme stretch). Como dois corpos,
a carga deslizava sozinha sobre o tampo (ate 4.6 cm em 5 min parada, ruido de contato do ODE), e o marcador
ArUco, que fica na carga, deixava de indicar onde o palete esta. A elevacao continua por fisica: o garfo
empurra o tampo e levanta palete + carga (massa e inercia combinadas).
"""

PALLET_X = 1.20      # comprimento ao longo da entrada dos garfos
PALLET_Y = 1.00      # largura da face de entrada
RUNNER_W = 0.10      # largura de cada longarina
RUNNER_H = 0.10      # altura do vao (longarina)
DECK_T = 0.04        # espessura do tampo
PALLET_H = RUNNER_H + DECK_T
PALLET_MASS = 25.0
RUNNER_Y = (PALLET_Y - RUNNER_W) / 2   # centro das longarinas externas
POCKET_Y = (RUNNER_Y) / 2              # centro de cada vao (onde os garfos devem entrar)

LOAD_X, LOAD_Y, LOAD_H = 1.18, 0.98, 1.00   # carga paletizada (fardos/caixas) como um bloco
LOAD_Z = PALLET_H + LOAD_H / 2               # centro da carga acima da base do palete

MAT = '<material><script><uri>file://media/materials/scripts/gazebo.material</uri><name>{}</name></script></material>'
CONTACT = ('<contact><ode><kp>100000000</kp><kd>10000</kd><min_depth>0.001</min_depth>'
           '<max_vel>0.1</max_vel></ode></contact>')


def _surface(mu):
    return f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction>{CONTACT}</surface>'


def _box_inertia(m, x, y, z):
    return (f'<ixx>{m / 12 * (y * y + z * z):.4f}</ixx><iyy>{m / 12 * (x * x + z * z):.4f}</iyy>'
            f'<izz>{m / 12 * (x * x + y * y):.4f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>')


def pallet(name, x, y, yaw, load_mass=0.0, material='Gazebo/Blue', marker_id=None, z=0.0):
    """Palete PBR; com load_mass > 0, a carga paletizada vai no MESMO corpo (placas ArUco nas faces +-x).
    z: altura da base (nivel elevado da estante); ids de placa pequena (ver marker_black_size) vao embaixo na carga."""
    wood = MAT.format('Gazebo/Wood')
    base_z = z
    parts =[('deck', 0.0, RUNNER_H + DECK_T / 2, f'{PALLET_X} {PALLET_Y} {DECK_T}')] + [
        (f'runner_{k}', dy, RUNNER_H / 2, f'{PALLET_X} {RUNNER_W} {RUNNER_H}')
        for k, dy in (('l', RUNNER_Y), ('c', 0.0), ('r', -RUNNER_Y))]
    geo = ''
    for pname, dy, z, size in parts:
        geo += (f'\n        <collision name="{pname}"><pose>0 {dy} {z} 0 0 0</pose>'
                f'<geometry><box><size>{size}</size></box></geometry>{_surface(0.5)}</collision>'
                f'\n        <visual name="{pname}"><pose>0 {dy} {z} 0 0 0</pose>'
                f'<geometry><box><size>{size}</size></box></geometry>{wood}</visual>')
    zp, m, zc = PALLET_H / 2, PALLET_MASS, PALLET_H / 2
    ixx = PALLET_MASS / 12 * (PALLET_Y ** 2 + PALLET_H ** 2)
    iyy = PALLET_MASS / 12 * (PALLET_X ** 2 + PALLET_H ** 2)
    izz = PALLET_MASS / 12 * (PALLET_X ** 2 + PALLET_Y ** 2)
    if load_mass > 0:
        zl = LOAD_Z
        m = PALLET_MASS + load_mass
        zc = (PALLET_MASS * zp + load_mass * zl) / m
        ixx += PALLET_MASS * (zp - zc) ** 2 + load_mass / 12 * (LOAD_Y ** 2 + LOAD_H ** 2) + load_mass * (zl - zc) ** 2
        iyy += PALLET_MASS * (zp - zc) ** 2 + load_mass / 12 * (LOAD_X ** 2 + LOAD_H ** 2) + load_mass * (zl - zc) ** 2
        izz += load_mass / 12 * (LOAD_X ** 2 + LOAD_Y ** 2)
        size = f'{LOAD_X} {LOAD_Y} {LOAD_H}'
        geo += (f'\n        <collision name="load"><pose>0 0 {zl} 0 0 0</pose><geometry><box><size>{size}</size></box>'
                f'</geometry>{_surface(0.6)}</collision>'
                f'\n        <visual name="load"><pose>0 0 {zl} 0 0 0</pose><geometry><box><size>{size}</size></box>'
                f'</geometry>{MAT.format(material)}</visual>')
        if marker_id is not None:
            small = SMALL_IDS[0] <= marker_id <= SMALL_IDS[1]
            side = SMALL_SIDE if small else MARKER_SIDE
            zm = PALLET_H + SMALL_Z if small else zl + MARKER_Z
            for k, (sx, ang) in enumerate(((1, 0.0), (-1, 3.141593))):
                geo += aruco_plate(f'aruco_{k}', sx * (LOAD_X / 2 + 0.0015), 0.0, zm, ang, side, marker_id)
    return f"""
    <model name="{name}">
      <allow_auto_disable>false</allow_auto_disable>
      <pose>{x} {y} {base_z} 0 0 {yaw:.6f}</pose>
      <link name="link">
        <inertial>
          <pose>0 0 {zc:.4f} 0 0 0</pose>
          <mass>{m}</mass>
          <inertia><ixx>{ixx:.4f}</ixx><iyy>{iyy:.4f}</iyy><izz>{izz:.4f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>{geo}
      </link>
    </model>"""


def aruco_mat(marker_id):
    return ('<material><script><uri>model://forklift_markers/materials/scripts</uri>'
            '<uri>model://forklift_markers/materials/textures</uri>'
            f'<name>ArucoMarker/{marker_id}</name></script></material>')


def aruco_plate(name, x, y, z, yaw, side, marker_id):
    """Visual (sem colisao) de uma placa ArUco quadrada de lado 'side', de frente para +x local rodado de 'yaw'."""
    return (f'\n        <visual name="{name}"><pose>{x} {y} {z} 0 0 {yaw:.6f}</pose>'
            f'<geometry><box><size>0.002 {side} {side}</size></box></geometry>{aruco_mat(marker_id)}'
            '<cast_shadows>false</cast_shadows></visual>')


MARKER_SIDE = 0.40          # placa na carga; lado preto do marcador = 0.30 m (ids 1-19)
MARKER_Z = 0.0              # centro da placa = centro da carga (LOAD_Z = 0.64 m do chao)
LABEL_SIDE = 0.32           # etiqueta de endereco na longarina; lado preto = 0.24 m (ids >= 20)
BLACK = 6.0 / 8.0           # fracao preta da placa (ver gen_aruco.py)
# placa pequena e baixa (ids 7-19), para palete no nivel de 1.5 m: a camera (1.95 m, 30 graus para baixo, topo do
# quadro ~2.6 graus abaixo da horizontal) so ve ate ~1.85 m de altura a 2.2 m de distancia. A placa grande, no meio
# da carga (2.14 m), ficaria fora do quadro; esta vai de 1.655 a 1.815 m (base da carga em 1.64)
SMALL_IDS = (7, 19)
SMALL_SIDE = 0.16           # lado preto 0.12 m
SMALL_Z = 0.095             # centro da placa acima da base da carga


def marker_black_size(marker_id):
    if marker_id >= 20:
        return LABEL_SIDE * BLACK
    return (SMALL_SIDE if SMALL_IDS[0] <= marker_id <= SMALL_IDS[1] else MARKER_SIDE) * BLACK
