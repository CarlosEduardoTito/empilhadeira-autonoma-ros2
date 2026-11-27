#!/usr/bin/env python3
"""Gera o dataset do detector de pose de palete (YOLO-pose) no proprio Gazebo, com rotulos automaticos.

Precisa do sim com a camera de profundidade (so para o dataset):
  ros2 launch forklift_bot sim.launch.py gui:=false dataset:=true
  python3 gen_pallet_dataset.py SAIDA [--n 3000] [--val 0.15] [--seed 1] [--world]

Cada amostra: paletes ESTATICOS de um "estoque" de modelos (cargas de cores e alturas variadas, com ou sem
ArUco, ou vazios) em vaos de estante ou soltos no chao, e o robo num ponto aleatorio de frente (ou nao) para um
deles. --world: usa os 6 paletes do atacarejo onde estao (conjunto de teste parecido com a operacao).

Rotulo por FACE DE ENTRADA (faces +-x do palete, por onde os garfos entram): caixa + 4 cantos da face,
vistos de fora: inferior esquerdo, inferior direito, superior direito, superior esquerdo (1.00 x 0.14 m).
Os cantos vem da geometria conhecida projetada na camera (pose real do robo + TF da camera); a camera de
profundidade diz quais estao escondidos (outro palete, montante, fora do quadro) -> visibilidade 0.
A pose real e usada SO para rotular; o robo em operacao nao a usa.
"""
import argparse
import json
import math
import os
import random
import sys

import cv2
import numpy as np
import rclpy
import tf2_ros
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import DeleteEntity, GetEntityState, SetEntityState, SpawnEntity
from geometry_msgs.msg import Quaternion
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_keepout as gk  # noqa: E402
import gen_market as gm  # noqa: E402
import pallet_models as pm  # noqa: E402

PI = math.pi
W, H = 800, 600
HALF_X, HALF_Y = pm.PALLET_X / 2, pm.PALLET_Y / 2
FACE_H = pm.PALLET_H
COLORS = ['Gazebo/Red', 'Gazebo/Purple', 'Gazebo/Orange', 'Gazebo/Turquoise', 'Gazebo/Green', 'Gazebo/Blue',
          'Gazebo/Yellow', 'Gazebo/White', 'Gazebo/Grey', 'Gazebo/DarkGrey', 'Gazebo/Black', 'Gazebo/Wood',
          'Gazebo/Indigo', 'Gazebo/SkyBlue']
SETTLE = 0.6          # s simulados entre reposicionar e capturar
HIDE = (60.0, 60.0)   # paletes fora de uso: fora do predio (as paredes de 6 m escondem)
ORIG = [p[0] for p in gm.PALLETS]


def quat(yaw):
    return Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def mat_of(pose):
    """geometry_msgs/Pose -> 4x4."""
    q, t = pose.orientation, pose.position
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, (t.x, t.y, t.z)
    return T


def tf_mat(tr):
    from geometry_msgs.msg import Point, Pose
    t = tr.transform.translation
    return mat_of(Pose(position=Point(x=t.x, y=t.y, z=t.z), orientation=tr.transform.rotation))


def hide_pos(i):
    return HIDE[0] + 3.0 * i, HIDE[1], 0.0


def pallet_aabb(name, x, y, yaw):
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
    hx, hy = c * HALF_X + s * HALF_Y, s * HALF_X + c * HALF_Y
    return (name, x - hx, y - hy, x + hx, y + hy)


def rect_gap(a, b):
    return math.hypot(max(a[1] - b[3], b[1] - a[3], 0.0), max(a[2] - b[4], b[2] - a[4], 0.0))


def face_points(s):
    """Cantos (BL, BR, TR, TL vistos de fora) e pontos solidos da face s (+1/-1) no frame do palete."""
    x = s * HALF_X
    yl = -s * HALF_Y                        # esquerda de quem olha a face de fora
    corners = [(x, yl, 0.0), (x, -yl, 0.0), (x, -yl, FACE_H), (x, yl, FACE_H)]
    solid = [(x, y, z) for y in np.linspace(-0.47, 0.47, 24) for z in (pm.RUNNER_H + 0.01, FACE_H - 0.01)]
    for yc in (pm.RUNNER_Y, 0.0, -pm.RUNNER_Y):          # pontas das 3 longarinas
        solid += [(x, yc + dy, z) for dy in (-0.03, 0.03) for z in (0.02, 0.05, 0.08)]
    return np.array(corners), np.array(solid)


class DatasetNode:
    def __init__(self, out, args):
        self.n = rclpy.create_node('pallet_dataset', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.out, self.args = out, args
        self.rgb = self.depth = self.K = None
        self.n.create_subscription(Image, '/fork_camera/image_raw', self._on_rgb, qos_profile_sensor_data)
        self.n.create_subscription(Image, '/fork_depth/depth/image_raw', self._on_depth, qos_profile_sensor_data)
        self.n.create_subscription(CameraInfo, '/fork_camera/camera_info', self._on_info, 10)
        self.get = self.n.create_client(GetEntityState, '/gazebo/get_entity_state')
        self.put = self.n.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.spawn = self.n.create_client(SpawnEntity, '/spawn_entity')
        self.delete = self.n.create_client(DeleteEntity, '/delete_entity')
        self.buf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.buf, self.n)

    # ---------- ROS ----------
    def _stamp(self, m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def _on_rgb(self, m):
        self.rgb = (self._stamp(m), np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3))

    def _on_depth(self, m):
        assert m.encoding == '32FC1', m.encoding
        self.depth = (self._stamp(m), np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.width))

    def _on_info(self, m):
        self.K = np.array(m.k).reshape(3, 3)

    def now(self):
        return self.n.get_clock().now().nanoseconds * 1e-9

    def call(self, cli, req, timeout=10.0):
        assert cli.wait_for_service(timeout_sec=30.0), cli.srv_name
        f = cli.call_async(req)
        rclpy.spin_until_future_complete(self.n, f, timeout_sec=timeout)
        if not f.done():
            raise RuntimeError(f'sem resposta de {cli.srv_name}')
        return f.result()

    def spin_for(self, secs):
        t0 = self.now()
        while self.now() - t0 < secs:
            rclpy.spin_once(self.n, timeout_sec=0.02)

    def pose_of(self, name):
        r = self.call(self.get, GetEntityState.Request(name=name, reference_frame='world'))
        assert r.success, name
        return r.state.pose

    def set_pose(self, name, x, y, z, yaw):
        es = EntityState(name=name, reference_frame='world')
        es.pose.position.x, es.pose.position.y, es.pose.position.z = float(x), float(y), float(z)
        es.pose.orientation = quat(yaw)
        assert self.call(self.put, SetEntityState.Request(state=es)).success, name

    # ---------- cena ----------
    def make_pool(self, rng):
        pool = []
        heights = [0.0, 0.0, 0.5, 0.8, 1.0, 1.0, 1.0, 1.2, 1.4, 1.0, 0.8, 1.2]
        for i, h in enumerate(heights):
            marker = (1 + i % 6) if (h >= 0.8 and i % 2 == 0) else None   # metade das cargas altas com ArUco
            pool.append({'name': f'ds_pallet_{i}', 'h': h, 'color': COLORS[i % len(COLORS)], 'marker': marker})
        saved = pm.LOAD_H, pm.LOAD_Z
        for i, p in enumerate(pool):
            pm.LOAD_H = p['h'] if p['h'] > 0 else 1.0
            pm.LOAD_Z = pm.PALLET_H + pm.LOAD_H / 2
            hx, hy, _ = hide_pos(i)
            sdf = pm.pallet(p['name'], hx, hy, 0.0, 300.0 if p['h'] > 0 else 0.0, p['color'], p['marker'])
            sdf = sdf.replace('<allow_auto_disable>false</allow_auto_disable>', '<static>true</static>', 1)
            req = SpawnEntity.Request(name=p['name'], xml=f'<?xml version="1.0"?><sdf version="1.6">{sdf}</sdf>')
            r = self.call(self.spawn, req, 30.0)
            assert r.success, r.status_message
        pm.LOAD_H, pm.LOAD_Z = saved
        return pool

    def place_scene(self, rng, names, static):
        """Escolhe onde ficam os paletes 'names' (lista na ordem de uso). Retorna (colocados, alvo, modo)."""
        mode = rng.choices(['slot', 'floor', 'random'], [0.45, 0.40, 0.15])[0]
        placed = {}           # nome -> (x, y, yaw)
        keep = gk.keepout_rects()

        def ok_rect(r, extra=0.2):
            if any(rect_gap(r, o) < 0.3 for o in static):
                return False
            return all(rect_gap(r, pallet_aabb('', *v)) >= extra for v in placed.values())

        def floor_spot(cx=None, cy=None, rad=6.0):
            for _ in range(200):
                if cx is None:
                    x, y = rng.uniform(-19.0, 19.0), rng.uniform(-14.0, 14.0)
                else:
                    a, d = rng.uniform(-PI, PI), rng.uniform(1.6, rad)
                    x, y = cx + d * math.cos(a), cy + d * math.sin(a)
                yaw = rng.uniform(-PI, PI)
                r = pallet_aabb('', x, y, yaw)
                if ok_rect(r) and all(rect_gap(r, k) >= 0.1 for k in keep):
                    return x, y, yaw
            return None

        def slot_spot(sn):
            """Vao com folga aleatoria: so para o lado do corredor (para dentro o palete entrava no painel)."""
            x, y, yaw = gm.SLOTS[sn]
            if sn in gm.LABELS:
                ny = gm.LABELS[sn][3]                  # normal virada para o corredor
                out, lat = rng.uniform(0.0, 0.06), rng.uniform(-0.05, 0.05)
                x += out * math.cos(ny) - lat * math.sin(ny)
                y += out * math.sin(ny) + lat * math.cos(ny)
            return x, y, yaw + math.radians(rng.uniform(-3, 3))

        it = iter(names)
        target = None
        if mode == 'slot':
            sn = rng.choice(sorted(gm.SLOTS))
            target = next(it)
            placed[target] = slot_spot(sn)
            tx, ty = gm.SLOTS[sn][:2]
            near = [k for k, v in gm.SLOTS.items() if k != sn and math.hypot(v[0] - tx, v[1] - ty) < 7.0]
            for k in near:
                if rng.random() < 0.45:
                    nm = next(it, None)
                    if nm is None:
                        break
                    placed[nm] = slot_spot(k)
        else:
            if mode == 'floor':
                sp = floor_spot()
                if sp is None:
                    return self.place_scene(rng, names, static)
                target = next(it)
                placed[target] = sp
                cx, cy = sp[:2]
            else:
                cx, cy = rng.uniform(-18.0, 18.0), rng.uniform(-13.0, 13.0)
            for _ in range(rng.randint(0, 3)):
                sp = floor_spot(cx, cy)
                nm = next(it, None) if sp else None
                if nm:
                    placed[nm] = sp
            near = [k for k, v in gm.SLOTS.items() if math.hypot(v[0] - cx, v[1] - cy) < 8.0]
            for k in near:
                if rng.random() < 0.25:
                    r = pallet_aabb('', *gm.SLOTS[k])
                    nm = next(it, None)
                    if nm is None:
                        break
                    if all(rect_gap(r, pallet_aabb('', *v)) >= 0.05 for v in placed.values()):
                        placed[nm] = slot_spot(k)
        return placed, target, mode

    def robot_pose(self, rng, placed, target, static):
        rects_all = static + [pallet_aabb(k, *v) for k, v in placed.items()]
        for attempt in range(300):
            if target is None or attempt >= 200:
                x, y, th = rng.uniform(-19.0, 19.0), rng.uniform(-14.0, 14.0), rng.uniform(-PI, PI)
            else:
                px, py, pyaw = placed[target]
                s = rng.choice((1, -1))
                nyaw = pyaw + (0.0 if s > 0 else PI)
                n = (math.cos(nyaw), math.sin(nyaw))
                t = (-n[1], n[0])
                g = rng.uniform(0.1, 3.0) if rng.random() < 0.7 else rng.uniform(3.0, 5.0)
                lat = max(-0.8, min(0.8, rng.gauss(0.0, 0.25)))
                dth = math.radians(rng.gauss(0.0, 6.0) if rng.random() < 0.6 else rng.uniform(-35.0, 35.0))
                fcx, fcy = px + HALF_X * n[0], py + HALF_X * n[1]
                k = g + gm.FOOT[1]
                x, y = fcx + k * n[0] + lat * t[0], fcy + k * n[1] + lat * t[1]
                th = nyaw + PI + dth
            near = [r for r in rects_all if gm.dist_rect(x, y, r) < 4.0]
            if not near or gk.footprint_gap(x, y, th, near, gm.FOOT[1])[0] > 0.08:
                if -19.5 < x < 19.5 and -14.5 < y < 14.5:
                    return x, y, th
        return None

    # ---------- rotulos ----------
    def labels(self, T_wc, placed, depth, static):
        K = self.K
        blockers = static + [pallet_aabb(k, *v) for k, v in placed.items()]
        T_cw = np.linalg.inv(T_wc)
        cam = T_wc[:3, 3]
        out = []

        def proj(P):
            pc = (T_cw[:3, :3] @ P.T).T + T_cw[:3, 3]
            z = pc[:, 2]
            zs = np.where(z > 0.05, z, np.nan)
            u = K[0, 0] * pc[:, 0] / zs + K[0, 2]
            v = K[1, 1] * pc[:, 1] / zs + K[1, 2]
            return u, v, z

        def seen(u, v, z, win):
            if not (np.isfinite(u) and np.isfinite(v)) or z <= 0.05:
                return False
            ui, vi = int(round(u)), int(round(v))
            if not (0 <= ui < W and 0 <= vi < H):
                return False
            # tolerancia pequena: a face de tras de um palete encostado no painel da estante fica so 5-15 cm atras
            # do painel; com 8 cm ela "aparecia" atraves do painel (rotulo falso no piloto)
            tol = 0.015 + 0.005 * z
            patch = depth[max(0, vi - win):vi + win + 1, max(0, ui - win):ui + win + 1]
            patch = np.where(np.isfinite(patch), patch, 1e3)
            if win == 0:
                return abs(float(patch[0, 0]) - z) < tol
            return float(patch.max()) >= z - tol

        for name, (px, py, pyaw) in placed.items():
            c, s_ = math.cos(pyaw), math.sin(pyaw)
            Rp = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1.0]])
            for s in (1, -1):
                n = Rp @ np.array([s, 0.0, 0.0])
                fc = np.array([px, py, FACE_H / 2]) + Rp @ np.array([s * HALF_X, 0, 0])
                view = cam - fc
                dist = np.linalg.norm(view)
                if dist > 14.0 or n @ view / dist < math.cos(math.radians(80)):
                    continue
                # face encostada em painel/parede/outro palete nao e face de entrada (e a profundidade nao separa
                # bem uma face 5 cm atras do painel): pula
                qx, qy = fc[0] + 0.15 * n[0], fc[1] + 0.15 * n[1]
                if any(gm.dist_rect(qx, qy, r) == 0.0 for r in blockers if r[0] != name):
                    continue
                corners, solid = face_points(s)
                cw = (Rp @ corners.T).T + [px, py, 0.0]
                sw = (Rp @ solid.T).T + [px, py, 0.0]
                su, sv, sz = proj(sw)
                vis = [(u, v) for u, v, z in zip(su, sv, sz) if seen(u, v, z, 0)]
                if len(vis) < 6:
                    continue
                cu, cv_, cz = proj(cw)
                kp = []
                for u, v, z in zip(cu, cv_, cz):
                    if seen(u, v, z, 2):
                        kp.append((float(u), float(v), 2))
                        vis.append((u, v))
                    else:
                        kp.append((0.0, 0.0, 0))
                us, vs = [p[0] for p in vis], [p[1] for p in vis]
                x0, x1 = max(0.0, min(us) - 2), min(W - 1.0, max(us) + 2)
                y0, y1 = max(0.0, min(vs) - 2), min(H - 1.0, max(vs) + 2)
                if x1 - x0 < 4 or y1 - y0 < 4:
                    continue
                out.append({'pallet': name, 'face': s, 'box': (x0, y0, x1, y1), 'kp': kp,
                            'n_vis': len(vis), 'dist': round(float(dist), 3)})
        return out

    # ---------- laco ----------
    def run(self):
        a, rng = self.args, random.Random(self.args.seed)
        for d in ('images/train', 'images/val', 'labels/train', 'labels/val', 'debug'):
            os.makedirs(os.path.join(self.out, d), exist_ok=True)
        while self.K is None or self.rgb is None or self.depth is None:
            rclpy.spin_once(self.n, timeout_sec=0.1)
        T_bc = None
        while T_bc is None:
            try:
                T_bc = tf_mat(self.buf.lookup_transform('base_footprint', 'fork_camera_optical', rclpy.time.Time()))
            except tf2_ros.TransformException:
                rclpy.spin_once(self.n, timeout_sec=0.1)
        if a.world:
            names = list(ORIG)
            fixed = {}
            for nm in names:
                p = self.pose_of(nm)
                fixed[nm] = (p.position.x, p.position.y,
                             math.atan2(2 * p.orientation.w * p.orientation.z, 1 - 2 * p.orientation.z ** 2))
            static = gm.obstacle_rects(skip=ORIG)
        else:
            for nm in ORIG:
                self.call(self.delete, DeleteEntity.Request(name=nm))
            pool = self.make_pool(rng)
            names = [p['name'] for p in pool]
            static = gm.obstacle_rects(skip=ORIG)
        z0 = self.pose_of('forklift').position.z
        where = {}
        meta = open(os.path.join(self.out, 'meta.jsonl'), 'a')
        k_val = max(1, round(1.0 / a.val)) if a.val > 0 else 0
        done = skipped = 0
        idx = a.start
        while done < a.n:
            if a.world:
                placed = dict(fixed)
                target = rng.choice(names) if rng.random() < 0.9 else None
                mode = 'world'
            else:
                order = names[:]
                rng.shuffle(order)
                placed, target, mode = self.place_scene(rng, order, static)
                for nm in names:
                    want = placed.get(nm, hide_pos(names.index(nm)))
                    if where.get(nm) != want:
                        self.set_pose(nm, want[0], want[1], 0.0, want[2])
                        where[nm] = want
            rp = self.robot_pose(rng, placed, target, static)
            if rp is None:
                skipped += 1
                continue
            self.set_pose('forklift', rp[0], rp[1], z0, rp[2])
            t_set = self.now()
            self.spin_for(SETTLE)
            p0 = self.pose_of('forklift')
            while self.rgb[0] < t_set + SETTLE - 0.01 or self.depth[0] < t_set + SETTLE - 0.01:
                rclpy.spin_once(self.n, timeout_sec=0.02)
            rgb, depth = self.rgb[1].copy(), self.depth[1].copy()
            p1 = self.pose_of('forklift')
            moved = math.hypot(p1.position.x - p0.position.x, p1.position.y - p0.position.y)
            if moved > 0.01:
                skipped += 1
                continue
            T_wc = mat_of(p1) @ T_bc
            labs = self.labels(T_wc, placed, depth, static)
            split = 'val' if k_val and idx % k_val == 0 else 'train'
            stem = f'{a.prefix}{idx:05d}'
            cv2.imwrite(os.path.join(self.out, 'images', split, stem + '.jpg'),
                        cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 95])
            with open(os.path.join(self.out, 'labels', split, stem + '.txt'), 'w') as f:
                for L in labs:
                    x0, y0, x1, y1 = L['box']
                    row = [0, (x0 + x1) / 2 / W, (y0 + y1) / 2 / H, (x1 - x0) / W, (y1 - y0) / H]
                    for u, v, vis in L['kp']:
                        row += [u / W, v / H, vis]
                    f.write(' '.join(f'{x:.6f}' if isinstance(x, float) else str(x) for x in row) + '\n')
            meta.write(json.dumps({'img': f'{split}/{stem}.jpg', 'mode': mode, 'target': target,
                                   'T_wc': np.round(T_wc, 6).tolist(), 'K': self.K.tolist(),
                                   'robot': [round(v, 4) for v in rp], 'moved': round(moved, 4),
                                   'pallets': {k: [round(c, 4) for c in v] for k, v in placed.items()},
                                   'labels': labs}) + '\n')
            meta.flush()
            if done < a.debug:
                dbg = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
                for L in labs:
                    x0, y0, x1, y1 = map(int, L['box'])
                    cv2.rectangle(dbg, (x0, y0), (x1, y1), (0, 255, 0), 1)
                    for j, (u, v, vis) in enumerate(L['kp']):
                        if vis:
                            cv2.circle(dbg, (int(u), int(v)), 4, [(0, 0, 255), (0, 255, 255), (255, 0, 0),
                                                                  (255, 0, 255)][j], -1)
                    cv2.putText(dbg, f"{L['pallet']} {L['face']:+d}", (x0, max(10, y0 - 4)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
                cv2.imwrite(os.path.join(self.out, 'debug', stem + '.jpg'), dbg)
                np.save(os.path.join(self.out, 'debug', stem + '_depth.npy'), depth)
            done += 1
            idx += 1
            if done % 50 == 0:
                print(f'{done}/{a.n} amostras (descartadas {skipped})', flush=True)
        with open(os.path.join(self.out, 'data.yaml'), 'w') as f:
            f.write(f'path: {os.path.abspath(self.out)}\ntrain: images/train\nval: images/val\n'
                    'kpt_shape: [4, 3]\nflip_idx: [1, 0, 3, 2]\nnames:\n  0: pallet_face\n')
        print(f'FIM: {done} amostras, {skipped} descartadas -> {self.out}', flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--n', type=int, default=3000)
    ap.add_argument('--val', type=float, default=0.15)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--start', type=int, default=0, help='indice da primeira imagem (para continuar um dataset)')
    ap.add_argument('--prefix', default='s')
    ap.add_argument('--debug', type=int, default=30, help='quantas imagens com os rotulos desenhados')
    ap.add_argument('--world', action='store_true', help='usa os paletes do atacarejo (teste)')
    a = ap.parse_args()
    rclpy.init()
    d = DatasetNode(a.out, a)
    try:
        d.run()
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
