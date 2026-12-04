#!/usr/bin/env python3
"""Mede a empilhadeira no meio das pessoas (mundo gerado com gen_market.py --pessoas), pela posicao REAL do simulador.

Roda junto com a missao (so observa, nao comanda nada) e, ao receber SIGINT/SIGTERM, grava o resumo:
  - por pessoa: menor folga ate o robo (corpo + garfos/carga) e a velocidade do robo naquele instante
    (folga < 0 com o robo parado = a pessoa, que segue um roteiro fixo, entrou nele; com o robo andando = falha);
  - por pessoa, durante o contato (folga < 0): maior velocidade linear/angular do robo e tempo de contato com o
    robo andando (> 5 cm/s ou > 0.05 rad/s) -- a menor folga sozinha nao diz se o robo estava andando no resto;
  - encontros: vezes que alguem ficou a menos de 1.5 m do robo;
  - camada de seguranca: tempo em 'reduzindo' e 'parado' e quantas paradas.
Uso: python3 eval_people.py SAIDA.json
"""
import json
import math
import signal
import sys
import time

import rclpy
from rclpy.parameter import Parameter
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import String

BODY_BACK, BODY_HALF = -1.30, 0.505
FRONT_EMPTY, FRONT_LOADED = 1.46, 1.57     # pontas dos garfos / frente do palete carregado
LOADED_HALF = 0.50                          # meia largura do palete (1.0 m) quando carregado
R_PERSON = 0.17                             # pernas: centros a +-0.10 m, raio 0.07
NEAR = 1.5


class Eval:
    def __init__(self, out):
        self.out = out
        self.n = rclpy.create_node('eval_people', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.gt = None
        self.v = 0.0
        self.fork = 0.0
        self.people = {}
        self.min = {}          # nome -> (folga, v do robo, t, x, y)
        self.near = {}         # nome -> em encontro?
        self.encounters = 0
        self.contact = {}      # nome -> [v max, w max, s em contato, s em contato com o robo andando]
        self.t_last = None
        self.w = 0.0
        self.state, self.t_state = None, None
        self.time_in = {'reduzindo': 0.0, 'parado': 0.0}
        self.stops = 0
        self.t0 = None
        self.n.create_subscription(Odometry, '/ground_truth', self._on_gt, 10)
        self.n.create_subscription(ModelStates, '/gazebo/model_states', self._on_ms, 10)
        self.n.create_subscription(JointState, '/joint_states', self._on_js, 10)
        self.n.create_subscription(String, '/safety/state', self._on_state, 10)
        self.n.create_timer(0.05, self._tick)

    def now(self):
        return self.n.get_clock().now().nanoseconds * 1e-9

    def _on_gt(self, m):
        q = m.pose.pose.orientation
        th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.gt = (m.pose.pose.position.x, m.pose.pose.position.y, th)
        self.v = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)
        self.w = abs(m.twist.twist.angular.z)

    def _on_ms(self, m):
        for name, p in zip(m.name, m.pose):
            if name.startswith('pessoa_') and name.endswith('_corpo'):
                self.people[name[:-6]] = (p.position.x, p.position.y)

    def _on_js(self, m):
        if 'fork_joint' in m.name:
            self.fork = m.position[m.name.index('fork_joint')]

    def _on_state(self, m):
        t = self.now()
        if self.state in self.time_in and self.t_state is not None:
            self.time_in[self.state] += t - self.t_state
        if m.data == 'parado' and self.state != 'parado':
            self.stops += 1
        self.state, self.t_state = m.data, t

    def clearance(self, px, py):
        x, y, th = self.gt
        dx, dy = px - x, py - y
        lx, ly = math.cos(th) * dx + math.sin(th) * dy, -math.sin(th) * dx + math.cos(th) * dy
        loaded = self.fork > 0.05
        d_body = math.hypot(max(BODY_BACK - lx, 0.0, lx - 0.42), max(abs(ly) - BODY_HALF, 0.0))
        front, half = (FRONT_LOADED, LOADED_HALF) if loaded else (FRONT_EMPTY, 0.35)
        d_front = math.hypot(max(0.42 - lx, 0.0, lx - front), max(abs(ly) - half, 0.0))
        return min(d_body, d_front) - R_PERSON

    def _tick(self):
        if self.gt is None or not self.people:
            return
        t = self.now()
        if self.t0 is None:
            self.t0 = t
        dt = 0.0 if self.t_last is None else min(t - self.t_last, 0.2)
        self.t_last = t
        for name, (px, py) in self.people.items():
            c = self.clearance(px, py)
            if name not in self.min or c < self.min[name][0]:
                self.min[name] = (round(c, 3), round(self.v, 2), round(t - self.t0, 1), round(px, 2), round(py, 2))
            if c < 0.0:
                k = self.contact.setdefault(name, [0.0, 0.0, 0.0, 0.0])
                k[0], k[1] = max(k[0], self.v), max(k[1], self.w)
                k[2] += dt
                if self.v > 0.05 or self.w > 0.05:
                    k[3] += dt
            was = self.near.get(name, False)
            if c < NEAR and not was:
                self.encounters += 1
            self.near[name] = c < NEAR if not was else c < NEAR + 0.3

    def summary(self):
        if self.state in self.time_in and self.t_state is not None:
            self.time_in[self.state] += self.now() - self.t_state
            self.t_state = self.now()
        out = {}
        for k, v in sorted(self.min.items()):
            out[k] = dict(zip(('folga_min_m', 'v_robo_ms', 't_s', 'x', 'y'), v))
            if k in self.contact:
                c = self.contact[k]
                out[k].update({'contato_s': round(c[2], 1), 'contato_robo_andando_s': round(c[3], 1),
                               'contato_v_max_ms': round(c[0], 2), 'contato_w_max_rads': round(c[1], 2)})
        return {'pessoas': out,
                'contato_robo_andando_s': round(sum(c[3] for c in self.contact.values()), 1),
                'encontros_menos_de_1_5m': self.encounters,
                'paradas_seguranca': self.stops,
                'tempo_reduzindo_s': round(self.time_in['reduzindo'], 1),
                'tempo_parado_s': round(self.time_in['parado'], 1),
                'duracao_s': round(self.now() - self.t0, 1) if self.t0 else 0.0}


def main():
    rclpy.init()
    e = Eval(sys.argv[1] if len(sys.argv) > 1 else 'eval_people.json')
    stop = {'v': False}
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__('v', True))
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__('v', True))
    last = time.time()
    while not stop['v']:
        rclpy.spin_once(e.n, timeout_sec=0.05)
        if time.time() - last > 10:
            json.dump(e.summary(), open(e.out, 'w'), indent=1)
            last = time.time()
    s = e.summary()
    json.dump(s, open(e.out, 'w'), indent=1)
    print(json.dumps(s, indent=1))


if __name__ == '__main__':
    main()
