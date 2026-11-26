#!/usr/bin/env python3
"""Modelos SDF de palete PBR e carga paletizada, em tamanho real. Fonte unica para todos os mundos.

Palete PBR (padrao brasileiro): 1.20 x 1.00 m, ~0.14 m de altura, ~25 kg.
Simplificacao: tampo inteiro + 3 longarinas ao longo do eixo x local (os garfos entram por x,
pelos dois vaos entre as longarinas). Vao: 0.35 m de largura x 0.10 m de altura;
garfo de 0.12 x 0.045 m -> folga de ~11.5 cm de cada lado e ~5 cm na altura.

Todo palete/carga tem allow_auto_disable=false: sem isso o ODE "congela" o corpo parado e ele
passa a escorregar/flutuar sobre o garfo (descoberto no teste de fisica original).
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

MAT = '<material><script><uri>file://media/materials/scripts/gazebo.material</uri><name>{}</name></script></material>'
CONTACT = ('<contact><ode><kp>100000000</kp><kd>10000</kd><min_depth>0.001</min_depth>'
           '<max_vel>0.1</max_vel></ode></contact>')


def _surface(mu):
    return f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction>{CONTACT}</surface>'


def _box_inertia(m, x, y, z):
    return (f'<ixx>{m / 12 * (y * y + z * z):.4f}</ixx><iyy>{m / 12 * (x * x + z * z):.4f}</iyy>'
            f'<izz>{m / 12 * (x * x + y * y):.4f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>')


def pallet(name, x, y, yaw):
    wood = MAT.format('Gazebo/Wood')
    parts = [('deck', 0.0, RUNNER_H + DECK_T / 2, f'{PALLET_X} {PALLET_Y} {DECK_T}')] + [
        (f'runner_{k}', dy, RUNNER_H / 2, f'{PALLET_X} {RUNNER_W} {RUNNER_H}')
        for k, dy in (('l', RUNNER_Y), ('c', 0.0), ('r', -RUNNER_Y))]
    geo = ''
    for pname, dy, z, size in parts:
        geo += (f'\n        <collision name="{pname}"><pose>0 {dy} {z} 0 0 0</pose>'
                f'<geometry><box><size>{size}</size></box></geometry>{_surface(0.5)}</collision>'
                f'\n        <visual name="{pname}"><pose>0 {dy} {z} 0 0 0</pose>'
                f'<geometry><box><size>{size}</size></box></geometry>{wood}</visual>')
    return f"""
    <model name="{name}">
      <allow_auto_disable>false</allow_auto_disable>
      <pose>{x} {y} 0 0 0 {yaw:.6f}</pose>
      <link name="link">
        <inertial>
          <pose>0 0 {PALLET_H / 2} 0 0 0</pose>
          <mass>{PALLET_MASS}</mass>
          <inertia>{_box_inertia(PALLET_MASS, PALLET_X, PALLET_Y, PALLET_H)}</inertia>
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
MARKER_Z = 0.0              # centro da placa = centro da carga (0.64 m do chao)
LABEL_SIDE = 0.32           # etiqueta de endereco na longarina; lado preto = 0.24 m (ids >= 20)
BLACK = 6.0 / 8.0           # fracao preta da placa (ver gen_aruco.py)


def marker_black_size(marker_id):
    return (MARKER_SIDE if marker_id < 20 else LABEL_SIDE) * BLACK


def load(name, x, y, yaw, material, mass=500.0, marker_id=None):
    """Carga paletizada. Com marker_id: placa ArUco nas DUAS faces por onde os garfos entram (+-x local)."""
    z = PALLET_H + LOAD_H / 2 + 0.002
    size = f'{LOAD_X} {LOAD_Y} {LOAD_H}'
    plates = ''
    if marker_id is not None:
        for k, (sx, ang) in enumerate(((1, 0.0), (-1, 3.141593))):
            plates += aruco_plate(f'aruco_{k}', sx * (LOAD_X / 2 + 0.0015), 0.0, MARKER_Z, ang, MARKER_SIDE, marker_id)
    return f"""
    <model name="{name}">
      <allow_auto_disable>false</allow_auto_disable>
      <pose>{x} {y} {z} 0 0 {yaw:.6f}</pose>
      <link name="link">
        <inertial>
          <mass>{mass}</mass>
          <inertia>{_box_inertia(mass, LOAD_X, LOAD_Y, LOAD_H)}</inertia>
        </inertial>
        <collision name="c"><geometry><box><size>{size}</size></box></geometry>{_surface(0.6)}</collision>
        <visual name="v"><geometry><box><size>{size}</size></box></geometry>{MAT.format(material)}</visual>{plates}
      </link>
    </model>"""
