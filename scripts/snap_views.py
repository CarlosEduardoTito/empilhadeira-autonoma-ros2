#!/usr/bin/env python3
"""Fotos do mundo por pontos de vista fixos: poe uma camera estatica no Gazebo, move e salva PNG.
Uso (com a simulacao rodando): python3 snap_views.py SAIDA [nome ...]   (fotos do README: docs/img/market_*.jpg)"""
import math
import os
import sys
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState, SpawnEntity
from geometry_msgs.msg import Quaternion
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

VIEWS = {   # nome: (x, y, z, pitch para baixo, rumo) em graus
    'geral': (19.5, -14.5, 9.0, 28, 142),
    'geral_no': (-19.5, 14.5, 10.0, 30, -38),
    'salao_alto': (17.5, 9.0, 8.0, 32, -150),
    'bebidas': (3.95, -10.0, 1.7, 4, 90),
    'caixas': (7.25, -8.8, 3.0, 25, -90),
    'estoque': (-8.0, -11.3, 2.0, 10, 180),
    'docas': (-9.0, 9.5, 3.0, 15, 170),
    'robo': (-6.8, 10.2, 2.6, 18, 143),
    'limpeza': (10.95, 5.5, 2.2, 8, -90),
}
SDF = """<sdf version="1.6"><model name="preview_cam"><static>true</static><link name="l">
<sensor name="cam" type="camera"><update_rate>5</update_rate><camera><horizontal_fov>1.3</horizontal_fov>
<image><width>1600</width><height>900</height></image><clip><near>0.1</near><far>120</far></clip></camera>
<plugin name="p" filename="libgazebo_ros_camera.so"><ros><namespace>/preview</namespace></ros>
<camera_name>cam</camera_name><frame_name>preview_cam</frame_name></plugin></sensor></link></model></sdf>"""


def quat(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2),
                              math.cos(yaw / 2), math.sin(yaw / 2))
    return Quaternion(w=cr * cp * cy + sr * sp * sy, x=sr * cp * cy - cr * sp * sy,
                      y=cr * sp * cy + sr * cp * sy, z=cr * cp * sy - sr * sp * cy)


def main():
    out = sys.argv[1]
    names = sys.argv[2:] or list(VIEWS)
    os.makedirs(out, exist_ok=True)
    rclpy.init()
    n = rclpy.create_node('view_snap', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    st = {'img': None}
    n.create_subscription(Image, '/preview/cam/image_raw', lambda m: st.__setitem__('img', m), qos_profile_sensor_data)
    spawn = n.create_client(SpawnEntity, '/spawn_entity')
    put = n.create_client(SetEntityState, '/gazebo/set_entity_state')
    spawn.wait_for_service(timeout_sec=20)
    put.wait_for_service(timeout_sec=20)

    def call(cli, req):
        f = cli.call_async(req)
        rclpy.spin_until_future_complete(n, f, timeout_sec=10)
        return f.result()

    print(call(spawn, SpawnEntity.Request(name='preview_cam', xml=SDF)).status_message)
    while n.get_clock().now().nanoseconds == 0:     # espera o /clock (senao a 1a foto sai da pose de nascimento)
        rclpy.spin_once(n, timeout_sec=0.1)
    br = CvBridge()
    for name in [names[0]] + names:   # a 1a foto apos o spawn sai da pose de nascimento: repete a 1a vista
        x, y, z, pitch, yaw = VIEWS[name]
        es = EntityState(name='preview_cam', reference_frame='world')
        es.pose.position.x, es.pose.position.y, es.pose.position.z = x, y, z
        es.pose.orientation = quat(0.0, math.radians(pitch), math.radians(yaw))
        for _ in range(20):   # logo apos o spawn o set_entity_state pode falhar: repete ate pegar
            r = call(put, SetEntityState.Request(state=es))
            if r is not None and r.success:
                break
            time.sleep(0.5)
        t0 = n.get_clock().now().nanoseconds * 1e-9
        st['img'] = None
        deadline = time.time() + 20
        while time.time() < deadline:
            rclpy.spin_once(n, timeout_sec=0.1)
            m = st['img']
            if m is not None and m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 > t0 + 0.6:
                cv2.imwrite(os.path.join(out, f'{name}.png'), br.imgmsg_to_cv2(m, 'bgr8'))
                print('salvo', name, flush=True)
                break
        else:
            print('sem imagem', name, flush=True)
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
