#!/usr/bin/env python3
"""Detector ArUco da camera do mastro: publica a pose de cada marcador visto como TF e em JSON.

- TF: <frame da camera> -> aruco_<id>  (z do marcador saindo da placa, na direcao da camera)
- /aruco/detections (std_msgs/String, JSON): [{id, x, y, z, dist, px}] no frame da camera
Ids < 20: marcador na carga do palete (lado preto 0.30 m); ids >= 20: etiqueta de endereco do vao (0.24 m).
So usa a imagem e o camera_info (sem posicao real).

Uso: ros2 run forklift_bot aruco_detector.py   (ou python3 aruco_detector.py)
"""
import json
import math
import os
import sys

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pallet_models import marker_black_size  # noqa: E402


def rot_to_quat(R):
    w = math.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1.0 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1.0 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


class ArucoDetector(Node):
    def __init__(self):
        super().__init__('aruco_detector')
        self.declare_parameter('image_topic', '/fork_camera/image_raw')
        self.declare_parameter('info_topic', '/fork_camera/camera_info')
        self.bridge = CvBridge()
        self.K = self.D = None
        self.dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_250)
        self.params = cv2.aruco.DetectorParameters_create()
        self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.tf = TransformBroadcaster(self)
        self.pub = self.create_publisher(String, '/aruco/detections', 10)
        self.create_subscription(CameraInfo, self.get_parameter('info_topic').value, self.on_info, 10)
        self.create_subscription(Image, self.get_parameter('image_topic').value, self.on_image, qos_profile_sensor_data)

    def on_info(self, m):
        self.K = np.array(m.k, dtype=float).reshape(3, 3)
        self.D = np.array(m.d, dtype=float) if len(m.d) else np.zeros(5)

    def on_image(self, m):
        if self.K is None:
            return
        gray = cv2.cvtColor(self.bridge.imgmsg_to_cv2(m, 'bgr8'), cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dict, parameters=self.params)
        out = []
        if ids is not None:
            for c, i in zip(corners, ids.flatten()):
                size = marker_black_size(int(i))
                rv, tv, _ = cv2.aruco.estimatePoseSingleMarkers([c], size, self.K, self.D)
                R, _ = cv2.Rodrigues(rv[0][0])
                t = tv[0][0]
                tr = TransformStamped()
                tr.header = m.header
                tr.child_frame_id = f'aruco_{int(i)}'
                tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = map(float, t)
                q = rot_to_quat(R)
                tr.transform.rotation.x, tr.transform.rotation.y, tr.transform.rotation.z, tr.transform.rotation.w = q
                self.tf.sendTransform(tr)
                side_px = float(np.mean([np.linalg.norm(c[0][k] - c[0][(k + 1) % 4]) for k in range(4)]))
                out.append({'id': int(i), 'x': round(float(t[0]), 3), 'y': round(float(t[1]), 3),
                            'z': round(float(t[2]), 3), 'dist': round(float(np.linalg.norm(t)), 3),
                            'px': round(side_px, 1)})
        self.pub.publish(String(data=json.dumps(out)))


def main():
    rclpy.init()
    rclpy.spin(ArucoDetector())


if __name__ == '__main__':
    main()
