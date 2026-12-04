#!/usr/bin/env python3
"""Teste da camada de seguranca com uma "pessoa" (cilindro de 1.7 m com colisao) no caminho da empilhadeira.

Cenarios (com sim.launch.py rodando; a posicao real serve SO para medir e para mover a pessoa):
  parada     pessoa parada no corredor; robo vem a 0.6 m/s -> deve reduzir, parar antes e seguir quando ela sai
  travessia  pessoa cruza o caminho a 1.2 m/s quando as pontas dos garfos estao a 1.6 m da linha dela
  encaixe    pegar o pallet_6: a pessoa entra entre as pontas dos garfos e o palete; depois fica atras na re
  silencio   o comando para de chegar com o robo a 0.6 m/s (como o Nav2 sem localizacao) -> deve parar sozinho
  lento      comandos so a cada 0.4 s ate uma pessoa parada -> o monitor reavalia com os scans e para antes
  lateral:D  pessoa anda 4.2 m de lado (1.2 m/s, perpendicular) ate a faixa do robo, cronometrada para chegar com a
             origem do robo D metros alem da linha dela se ele seguisse a 0.6 m/s (D -1.5 = bateria na frente;
             0.5 = meio da lateral; 1.3 = perto da traseira; -2.5 = passaria livre a frente) -- como as pessoas do
             mercado, que atravessam sem olhar
Mede: menor folga pessoa x robo (corpo + garfos/carga) e a velocidade do robo nesse instante, paradas da
seguranca, se o robo retomou e terminou.
Uso: python3 safety_test.py [cenario ...]   (ex.: lateral:-1.5 lateral:0.5)
"""
import math
import os
import sys
import time

import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState, SpawnEntity
from geometry_msgs.msg import Quaternion, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import docking as dk  # noqa: E402
import gen_market as gm  # noqa: E402

R_PERSON = 0.20
PERSON = f"""<sdf version="1.6"><model name="pessoa"><static>true</static><link name="l">
<collision name="c"><pose>0 0 0.85 0 0 0</pose><geometry><cylinder><radius>{R_PERSON}</radius><length>1.7</length></cylinder></geometry></collision>
<visual name="corpo"><pose>0 0 0.75 0 0 0</pose><geometry><cylinder><radius>{R_PERSON}</radius><length>1.5</length></cylinder></geometry>
<material><ambient>1 0.45 0 1</ambient><diffuse>1 0.45 0 1</diffuse></material></visual>
<visual name="cabeca"><pose>0 0 1.62 0 0 0</pose><geometry><sphere><radius>0.12</radius></sphere></geometry>
<material><ambient>0.9 0.75 0.6 1</ambient><diffuse>0.9 0.75 0.6 1</diffuse></material></visual>
</link></model></sdf>"""
FAR = (0.0, -40.0)          # fora do galpao
BODY_BACK, BODY_HALF = -1.30, 0.505
FRONT_EMPTY, FRONT_LOADED = 1.46, 1.57    # pontas dos garfos / frente do palete carregado


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Test:
    def __init__(self):
        rclpy.init()
        self.n = rclpy.create_node('safety_test', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.gt = None
        self.state, self.stops = None, 0
        self.n.create_subscription(Odometry, '/ground_truth', self._on_gt, 10)
        self.n.create_subscription(String, '/safety/state', self._on_state, 10)
        self.cmd = self.n.create_publisher(Twist, '/cmd_vel', 10)
        self.put = self.n.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.spawn = self.n.create_client(SpawnEntity, '/spawn_entity')
        self.put.wait_for_service(timeout_sec=30)
        self.spawn.wait_for_service(timeout_sec=30)
        self.person = FAR
        self.front = FRONT_EMPTY
        self.min_clear = 1e9
        self.dk = dk.Docker(self.n)
        self.dk.wait_ready()
        r = self.call(self.spawn, SpawnEntity.Request(name='pessoa', xml=PERSON))
        print(r.status_message, flush=True)
        self.move_person(*FAR)

    def _on_gt(self, m):
        p = m.pose.pose
        self.gt = (p.position.x, p.position.y, yaw_of(p.orientation), m.twist.twist.linear.x)

    def _on_state(self, m):
        if m.data == 'parado' and self.state != 'parado':
            self.stops += 1
        self.state = m.data

    def call(self, cli, req):
        f = cli.call_async(req)
        rclpy.spin_until_future_complete(self.n, f, timeout_sec=10)
        return f.result()

    def now(self):
        return self.n.get_clock().now().nanoseconds * 1e-9

    def place(self, name, x, y, yaw, z=0.0, wait=True):
        es = EntityState(name=name, reference_frame='world')
        es.pose.position.x, es.pose.position.y, es.pose.position.z = x, y, z
        es.pose.orientation = Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2))
        req = SetEntityState.Request(state=es)
        if wait:
            self.call(self.put, req)
        else:
            self.put.call_async(req)      # dentro de callback: nao pode girar o executor de novo

    def move_person(self, x, y, wait=False):
        self.person = (x, y)
        self.place('pessoa', x, y, 0.0, wait=wait)

    def clearance(self):
        """Folga entre a pessoa (circulo) e o robo (retangulo corpo + garfos/carga), pela posicao real."""
        if self.gt is None or self.person == FAR:
            return None
        x, y, th = self.gt[:3]
        dx, dy = self.person[0] - x, self.person[1] - y
        lx, ly = math.cos(th) * dx + math.sin(th) * dy, -math.sin(th) * dx + math.cos(th) * dy
        ex = max(BODY_BACK - lx, 0.0, lx - self.front)
        ey = max(abs(ly) - BODY_HALF, 0.0)
        return math.hypot(ex, ey) - R_PERSON

    def track(self):
        c = self.clearance()
        if c is not None and c < self.min_clear:
            self.min_clear = c
            self.v_at_min = abs(self.gt[3])

    def spin(self, sec):
        t0 = self.now()
        while self.now() - t0 < sec:
            rclpy.spin_once(self.n, timeout_sec=0.02)
            self.track()

    def reset(self, x, y, yaw):
        self.move_person(*FAR)
        self.dk.fork_to(0.0)
        self.place('forklift', x, y, yaw, 0.02)
        self.spin(2.0)
        self.min_clear, self.stops, self.front, self.v_at_min = 1e9, 0, FRONT_EMPTY, 0.0

    def drive(self, x_end, v=0.6, events=None, timeout=60.0, period=0.05):
        """Anda para +x (rumo 0) a v ate a frente passar x_end; events(t, robo) move a pessoa.
        period: intervalo entre comandos (0.05 = 20 Hz como o Nav2)."""
        t0 = self.now()
        stopped_t, resumed = 0.0, False
        t_pub = -1e9
        while self.gt is None or self.gt[0] + self.front < x_end:
            th = self.gt[2]
            if self.now() - t_pub >= period - 1e-3:
                t = Twist()
                t.linear.x, t.angular.z = v, max(-0.3, min(0.3, -2.0 * th - 1.0 * (self.gt[1] - self.y_line)))
                self.cmd.publish(t)
                t_pub = self.now()
            self.spin(0.05)
            if events:
                events(self.now() - t0, self.gt)
            if abs(self.gt[3]) < 0.02:
                stopped_t += 0.05
            if self.now() - t0 > timeout:
                self.cmd.publish(Twist())
                return False, stopped_t
        self.cmd.publish(Twist())
        self.spin(1.0)
        return True, stopped_t

    # ---------------- cenarios ----------------
    def parada(self):
        self.y_line = 10.5
        self.reset(-16.0, self.y_line, 0.0)
        self.move_person(-11.0, self.y_line)
        st = {'gone': None, 'stop_front': None}

        def ev(t, g):
            if st['gone'] is None and abs(g[3]) < 0.01 and t > 2.0:     # robo parou diante da pessoa
                st['stop_front'] = (-11.0 - R_PERSON) - (g[0] + self.front)
                st['gone'] = t + 3.0
            if st['gone'] is not None and t > st['gone'] and self.person != FAR:
                self.move_person(*FAR)                                 # a pessoa sai do caminho
        ok, stopped = self.drive(-7.5, events=ev)
        return {'cenario': 'parada', 'chegou': ok, 'folga_min_cm': self.min_clear * 100,
                'parou_a_cm': None if st['stop_front'] is None else st['stop_front'] * 100,
                'paradas': self.stops, 'tempo_parado_s': stopped}

    def travessia(self):
        self.y_line = 10.5
        self.reset(-16.0, self.y_line, 0.0)
        xc, st = -11.5, {'t': None}

        def ev(t, g):
            if st['t'] is None and g[0] + self.front > xc - 1.6:
                st['t'] = t
            if st['t'] is not None:
                y = 12.5 - 1.2 * (t - st['t'])
                self.move_person(xc, y) if y > 8.0 else (self.person != FAR and self.move_person(*FAR))
        ok, stopped = self.drive(-7.5, events=ev)
        return {'cenario': 'travessia', 'chegou': ok, 'folga_min_cm': self.min_clear * 100,
                'paradas': self.stops, 'tempo_parado_s': stopped}

    def encaixe(self):
        name = 'pallet_6'
        hx, hy, hyaw = next(p for p in gm.PALLETS if p[0] == name)[2:5]
        self.place(name, hx, hy, hyaw)
        px, py, ay = gm.pre_pick(hx, hy, hyaw)
        self.reset(px - 1.0 * math.cos(ay), py - 1.0 * math.sin(ay), ay)
        c, s = math.cos(ay), math.sin(ay)
        face = (hx - 0.60 * c, hy - 0.60 * s)          # face de entrada do palete (centro - meio comprimento)
        st = {'phase': 0, 't': None}

        def tick():
            g = self.gt
            if g is None:
                return
            tip = (g[0] + self.front * math.cos(g[2]), g[1] + self.front * math.sin(g[2]))
            gap = (face[0] - tip[0]) * c + (face[1] - tip[1]) * s
            if st['phase'] == 0 and gap < 0.75:          # entra no vao entre as pontas e o palete
                self.move_person(face[0] - 0.33 * c, face[1] - 0.33 * s)
                st['phase'], st['t'] = 1, self.now()
            elif st['phase'] == 1 and self.now() - st['t'] > 5.0:
                self.move_person(*FAR)
                st['phase'] = 2
            self.track()
        tmr = self.n.create_timer(0.05, tick)
        res = {'cenario': 'encaixe', 'pegou': False}
        try:
            r = self.dk.follow(gm.MARKER_ID[name], 'pick')
            res['pegou'] = True
            res['erro_lateral_cm'] = r['e_lat'] * 100
            res['paradas_ao_entrar'] = self.stops
            res['folga_min_entrada_cm'] = self.min_clear * 100
            res['pessoa_entrou'] = st['phase'] >= 1
        except dk.DockError as e:
            res['erro'] = str(e)
        finally:
            self.n.destroy_timer(tmr)
        if res['pegou']:
            self.dk.fork_to(dk.LIFT_H)
            self.front, self.min_clear, s0 = FRONT_LOADED, 1e9, self.stops
            g = self.gt
            # na re: pessoa 0.8 m atras da traseira, por 4 s, depois de 0.4 m de re
            bx, by = g[0] - (abs(BODY_BACK) + 0.8 + 0.4 + R_PERSON) * math.cos(g[2]), \
                g[1] - (abs(BODY_BACK) + 0.8 + 0.4 + R_PERSON) * math.sin(g[2])
            st2 = {'t': None, 'stop_t': None}
            x0, y0 = g[0], g[1]

            def tick2():
                gg = self.gt
                if st2['t'] is None and math.hypot(gg[0] - x0, gg[1] - y0) > 0.4:
                    self.move_person(bx, by)
                    st2['t'] = self.now()
                elif st2['t'] is not None and self.person != FAR:
                    if abs(gg[3]) < 0.01 and st2['stop_t'] is None and self.now() - st2['t'] > 1.0:
                        st2['stop_t'] = self.now()                    # robo parou diante da pessoa
                    if (st2['stop_t'] is not None and self.now() - st2['stop_t'] > 3.0) or self.now() - st2['t'] > 15.0:
                        self.move_person(*FAR)                         # ela sai 3 s depois da parada (ou em 15 s)
                self.track()
            tmr2 = self.n.create_timer(0.05, tick2)
            try:
                self.dk.drive_straight(-2.2, dk.V_DOCK)
                res['re_ok'] = True
            except dk.DockError as e:
                res['re_ok'] = False
                res['erro_re'] = str(e)
            finally:
                self.n.destroy_timer(tmr2)
            res['paradas_na_re'] = self.stops - s0
            res['folga_min_re_cm'] = self.min_clear * 100
            self.dk.fork_to(0.0)
            self.place(name, hx, hy, hyaw)
        self.move_person(*FAR)
        return res


    def silencio(self):
        """Comando a 0.6 m/s por 4 s e depois nenhum: mede quanto o robo anda depois do ultimo comando."""
        self.y_line = 10.5
        self.reset(-16.0, self.y_line, 0.0)
        t0 = self.now()
        while self.now() - t0 < 4.0:
            c = Twist()
            c.linear.x, c.angular.z = 0.6, max(-0.3, min(0.3, -2.0 * self.gt[2] - 1.0 * (self.gt[1] - self.y_line)))
            self.cmd.publish(c)
            self.spin(0.05)
        x_last, v_last, t_last = self.gt[0], self.gt[3], self.now()
        t_stop = None
        while self.now() - t_last < 6.0:
            self.spin(0.05)
            if t_stop is None and abs(self.gt[3]) < 0.02:
                t_stop = self.now() - t_last
        return {'cenario': 'silencio', 'v_no_ultimo_comando': v_last, 'parou_apos_s': t_stop,
                'andou_depois_cm': (self.gt[0] - x_last) * 100, 'parou': t_stop is not None}

    def lento(self):
        """Como 'parada', mas com comandos so a cada 0.4 s (abaixo do timeout): quem para e a reavaliacao."""
        self.y_line = 10.5
        self.reset(-16.0, self.y_line, 0.0)
        self.move_person(-11.0, self.y_line)
        st = {'stop_front': None}

        def ev(t, g):
            if st['stop_front'] is None and abs(g[3]) < 0.01 and t > 2.0:
                st['stop_front'] = (-11.0 - R_PERSON) - (g[0] + self.front)
        ok, stopped = self.drive(-7.5, events=ev, timeout=15.0, period=0.4)
        return {'cenario': 'lento', 'folga_min_cm': self.min_clear * 100,
                'parou_a_cm': None if st['stop_front'] is None else st['stop_front'] * 100,
                'paradas': self.stops, 'tempo_parado_s': stopped}

    def lateral(self, delta):
        self.y_line = 10.5
        self.reset(-16.0, self.y_line, 0.0)
        xc, v_p, y0 = -10.5, 1.2, 5.6
        y_edge = self.y_line - BODY_HALF - R_PERSON
        t_arr = (y_edge - y0) / v_p
        x_trig = xc + delta - 0.6 * t_arr + FRONT_EMPTY      # frente do robo quando a pessoa comeca a andar
        st = {'t': None}

        def ev(t, g):
            if st['t'] is None and g[0] + self.front >= x_trig:
                st['t'] = t
            if st['t'] is not None:
                y = y0 + v_p * (t - st['t'])
                self.move_person(xc, y) if y < 12.5 else (self.person != FAR and self.move_person(*FAR))
        ok, stopped = self.drive(-7.5, events=ev, timeout=40.0)
        return {'cenario': f'lateral {delta:+.1f}', 'chegou': ok, 'folga_min_cm': self.min_clear * 100,
                'v_robo_na_menor_folga': self.v_at_min, 'paradas': self.stops, 'tempo_parado_s': stopped}


def main():
    t = Test()
    names = sys.argv[1:] or ['parada', 'travessia', 'encaixe']
    out = []
    for nm in names:
        nm, _, arg = nm.partition(':')
        r = getattr(t, nm)(*([float(arg)] if arg else []))
        out.append(r)
        print(' | '.join(f'{k} {v:.1f}' if isinstance(v, float) else f'{k} {v}' for k, v in r.items()), flush=True)
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
