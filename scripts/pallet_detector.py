#!/usr/bin/env python3
"""No do detector de palete por ML: imagem da camera -> YOLO-pose (4 cantos da face de entrada) -> pose da face
no frame odom (pallet_pose: raios dos cantos x chao/tampo). Publica geometry_msgs/PoseArray em /pallet_faces
(posicao = centro da face no chao; orientacao = rumo da normal da face apontando para fora, para o robo).

Roda no venv de ML (PyTorch/Ultralytics na GPU), com o ROS carregado:
  source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
  ~/ml_venv/bin/python pallet_detector.py [--weights ml/pallet_pose.pt] [--debug]
Usa SO imagem, camera_info e TF (odometria). Nada de posicao real.
"""
import argparse
import math
import os
import sys
import time

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import Pose, PoseArray
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pallet_pose as pp  # noqa: E402


def tf_to_mat(tr):
    t, q = tr.transform.translation, tr.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = (t.x, t.y, t.z)
    return T


class PalletDetector:
    def __init__(self, a):
        import torch
        from ultralytics import YOLO
        if a.device is None:   # GPU NVIDIA se houver; senao CPU (mais lento, mas a missao funciona)
            a.device = '0' if torch.cuda.is_available() else 'cpu'
        if a.device == 'cpu':
            torch.set_num_threads(max(1, min(4, (os.cpu_count() or 2) // 2)))   # deixa nucleos para o Gazebo
        self.a = a
        self.model = YOLO(a.weights)
        self.n = rclpy.create_node('pallet_detector', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.K = None
        self.img = None
        # TF num no e thread proprios: o /tf chega a ~100 Hz e o laco principal (spin_once + inferencia de ~25 ms)
        # trata uma mensagem por volta -- a fila de TF ficava ~1 s atrasada e a busca no instante da imagem falhava
        self.tf_node = rclpy.create_node('pallet_detector_tf', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.buf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.buf, self.tf_node, spin_thread=True)
        self.n.create_subscription(CameraInfo, '/fork_camera/camera_info', self._on_info, 10)
        self.n.create_subscription(Image, '/fork_camera/image_raw', self._on_img, qos_profile_sensor_data)
        self.pub = self.n.create_publisher(PoseArray, '/pallet_faces', 10)
        self.dbg = self.n.create_publisher(Image, '/pallet_detector/debug', 1) if a.debug else None
        self.times = []
        self.tf_miss = 0
        # aquece a GPU (a 1a inferencia demora segundos)
        self.model.predict(np.zeros((600, 800, 3), np.uint8), imgsz=a.imgsz, verbose=False, device=a.device)

    def _on_info(self, m):
        self.K = np.array(m.k).reshape(3, 3)

    def _on_img(self, m):
        self.img = m          # so a mais recente: se a inferencia atrasar, descarta as velhas

    def step(self):
        m, self.img = self.img, None
        if m is None or self.K is None:
            return
        stamp = rclpy.time.Time.from_msg(m.header.stamp)
        try:
            T = tf_to_mat(self.buf.lookup_transform('odom', m.header.frame_id, stamp,
                                                    timeout=rclpy.duration.Duration(seconds=0.2)))
        except tf2_ros.TransformException:
            self.tf_miss += 1
            return
        rgb = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
        t0 = time.perf_counter()
        res = self.model.predict(rgb[:, :, ::-1], imgsz=self.a.imgsz, conf=self.a.conf, verbose=False,
                                 device=self.a.device)[0]
        self.times.append((time.perf_counter() - t0) * 1000)
        out = PoseArray()
        out.header.stamp, out.header.frame_id = m.header.stamp, 'odom'
        kps = res.keypoints.data.cpu().numpy() if len(res.boxes) else []
        for k in kps:
            est = pp.face_pose(k[:, :2], k[:, 2], self.K, T, min_conf=self.a.kconf)
            if est is None or abs(est['width'] - pp.FACE_W) > 0.15:     # largura absurda: canto errado
                continue
            p = Pose()
            p.position.x, p.position.y = est['x'], est['y']
            p.orientation.z, p.orientation.w = math.sin(est['yaw'] / 2), math.cos(est['yaw'] / 2)
            out.poses.append(p)
        self.pub.publish(out)
        if self.dbg is not None:
            im = res.plot()[:, :, ::-1].copy()
            d = Image(header=m.header, height=im.shape[0], width=im.shape[1], encoding='rgb8', step=im.shape[1] * 3,
                      data=im.tobytes())
            self.dbg.publish(d)
        if len(self.times) % 100 == 0:
            self.n.get_logger().info(f'inferencia: mediana {np.median(self.times[-100:]):.1f} ms, sem TF: {self.tf_miss}')

    def run(self):
        self.n.get_logger().info(f'detector de palete pronto (dispositivo: {"GPU" if self.a.device != "cpu" else "CPU"})')
        while rclpy.ok():
            rclpy.spin_once(self.n, timeout_sec=0.05)
            self.step()


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument('--weights', default=os.path.join(here, '..', 'ml', 'pallet_pose.pt'))
    ap.add_argument('--conf', type=float, default=0.5)
    ap.add_argument('--kconf', type=float, default=0.5)
    ap.add_argument('--imgsz', type=int, default=800)
    ap.add_argument('--device', default=None, help="'0' (GPU), 'cpu'; sem valor: GPU se houver, senao CPU")
    ap.add_argument('--debug', action='store_true', help='publica a imagem com as deteccoes')
    a, _ = ap.parse_known_args()
    rclpy.init()
    d = PalletDetector(a)
    try:
        d.run()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
