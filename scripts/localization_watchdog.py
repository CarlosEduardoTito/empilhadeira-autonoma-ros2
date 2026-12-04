#!/usr/bin/env python3
"""Vigia da localizacao: sobe o AMCL e, se ele parar de publicar map->odom com o lidar chegando, mata e relanca.

Por que: com o simulador carregado o AMCL do Humble as vezes para de publicar map->odom (o processo nao cai e o
lidar continua chegando; causa exata nao encontrada). A primeira versao deste vigia pedia RESET + STARTUP ao
gerenciador de ciclo de vida, mas o AMCL podia travar no "Cleaning up" do RESET; como o gerenciador espera a
resposta sem prazo, ele travava junto e a localizacao nunca voltava (missao com pessoas, 30/11: 2 de 3 ordens
perdidas, 13 tentativas sem resposta). Por isso o AMCL agora roda num processo proprio (respawn no launch, fora
do gerenciador) e este no cuida dele sozinho, so com chamadas assincronas com prazo:

  - subida: get_state / configure / activate em /amcl (na 1a vez com a pose inicial do yaml);
  - a cada 0.5 s guarda a ultima map->odom boa;
  - se /scan esta em dia (< 1 s) e a map->odom esta parada ha mais de STALE s (ou uma chamada passa do prazo):
    SIGKILL no processo do AMCL (irmao deste no, mesmo launch); o launch relanca em 1 s; antes do configure grava
    em initial_pose.* a pose = ultima map->odom boa x odometria atual (a deriva da odometria em poucos segundos e
    de milimetros), entao o AMCL ja volta no lugar certo;
  - confere: a nova map->odom deve dar a mesma pose (< 0.3 m, < 10 graus); se nao, publica /initialpose;
  - publica a contagem de recuperacoes em /localization/recoveries (a missao tenta de novo o trecho do Nav2).
"""
import math
import os
import signal
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32
from tf2_msgs.msg import TFMessage

STALE = 3.0          # s (simulados) sem map->odom novo (o AMCL carimba ~1 s a frente)
COOLDOWN = 20.0      # s (simulados) entre recuperacoes
CALL_TIMEOUT = 15.0  # s (relogio) de prazo para cada chamada ao AMCL
SEED_TIMEOUT = 30.0  # s (relogio) para a nova map->odom confirmar a pose semeada
MAX_RECOVERIES = 20


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(s):
    return s.sec + s.nanosec * 1e-9


def compose(m2o, odom):
    _, mx, my, myaw = m2o
    ox, oy, oyaw = odom
    c, s = math.cos(myaw), math.sin(myaw)
    return mx + c * ox - s * oy, my + s * ox + c * oy, math.atan2(math.sin(myaw + oyaw), math.cos(myaw + oyaw))


def amcl_pids():
    """Processos do AMCL lancados pelo mesmo launch que este no (nao mexe em outras simulacoes)."""
    me, out = os.getppid(), []
    for d in os.listdir('/proc'):
        if not d.isdigit():
            continue
        try:
            with open(f'/proc/{d}/stat') as f:
                ppid = int(f.read().rsplit(')', 1)[1].split()[1])
            if ppid != me:
                continue
            with open(f'/proc/{d}/cmdline', 'rb') as f:
                cmd = f.read().split(b'\0')
            if cmd and cmd[0].endswith(b'nav2_amcl/amcl'):
                out.append(int(d))
        except (OSError, IndexError, ValueError):
            pass
    return out


class Watchdog(Node):
    def __init__(self):
        super().__init__('localization_watchdog')
        self.m2o = None          # (stamp, x, y, yaw) da ultima map->odom
        self.good = None         # ultima map->odom boa (congelada durante a recuperacao)
        self.odom = None         # (x, y, yaw)
        self.scan_t = -1.0
        self.count = 0
        self.state = 'bringup'   # bringup -> (seed) -> ok -> bringup ...
        self.recovering = False  # bringup apos um SIGKILL (com pose semeada)
        self.pending = None      # (future, prazo, descricao)
        self.t_kill = -1e9       # tempo simulado do ultimo SIGKILL
        self.last_recovery = -1e9
        self.seed_deadline = 0.0
        self.seed_pub_t = 0.0
        self.params_set = False
        self.wait_until = 0.0
        self.create_subscription(TFMessage, '/tf', self._on_tf, QoSProfile(depth=100))
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan_t', stamp(m.header.stamp)),
                                 qos_profile_sensor_data)
        self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.pub_count = self.create_publisher(Int32, '/localization/recoveries', 10)
        self.cli_get = self.create_client(GetState, '/amcl/get_state')
        self.cli_change = self.create_client(ChangeState, '/amcl/change_state')
        self.cli_params = self.create_client(SetParameters, '/amcl/set_parameters')
        self.create_timer(0.5, self._tick)
        self.get_logger().info('vigia da localizacao pronto')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                r = t.transform
                self.m2o = (stamp(t.header.stamp), r.translation.x, r.translation.y, yaw_of(r.rotation))
                if self.state == 'ok':
                    self.good = self.m2o

    def _on_odom(self, m):
        p = m.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))

    # ---------- chamadas assincronas com prazo ----------
    def _call(self, cli, req, what):
        self.pending = (cli.call_async(req), time.monotonic() + CALL_TIMEOUT, what)

    def _result(self):
        """None = sem chamada pendente ou ainda esperando; senao o resultado. Prazo estourado -> mata o AMCL."""
        if self.pending is None:
            return None
        fut, deadline, what = self.pending
        if fut.done():
            self.pending = None
            return fut.result()
        if time.monotonic() > deadline:
            self.pending = None
            self._kill(f'AMCL nao respondeu a {what} em {CALL_TIMEOUT:.0f} s')
        return None

    # ---------- maquina de estados ----------
    def _tick(self):
        self.pub_count.publish(Int32(data=self.count))
        if self.state == 'bringup':
            self._bringup()
        elif self.state == 'seed':
            self._check_seed()
        else:
            self._check_stall()

    def _bringup(self):
        if self.pending is not None:
            res = self._result()
            if res is None:
                return
            if isinstance(res, GetState.Response):
                sid = res.current_state.id
                if sid == State.PRIMARY_STATE_UNCONFIGURED:
                    if self.recovering and not self.params_set:
                        self._set_seed_params()
                    else:
                        self._call(self.cli_change, ChangeState.Request(
                            transition=Transition(id=Transition.TRANSITION_CONFIGURE)), 'configure')
                elif sid == State.PRIMARY_STATE_INACTIVE:
                    self._call(self.cli_change, ChangeState.Request(
                        transition=Transition(id=Transition.TRANSITION_ACTIVATE)), 'activate')
                elif sid == State.PRIMARY_STATE_ACTIVE:
                    self._activated()
                # estados de transicao: pergunta de novo no proximo tick
            elif isinstance(res, SetParameters.Response):
                self.params_set = True
            elif isinstance(res, ChangeState.Response) and not res.success:
                self.get_logger().warn('AMCL recusou a transicao; tentando de novo')
            return
        if time.monotonic() > self.wait_until and self.cli_get.service_is_ready():
            self._call(self.cli_get, GetState.Request(), 'get_state')

    def _seed_pose(self):
        return compose(self.good, self.odom) if self.good is not None and self.odom is not None else None

    def _set_seed_params(self):
        pose = self._seed_pose()
        if pose is None:
            self.params_set = True
            return
        def p(name, v, kind=ParameterType.PARAMETER_DOUBLE):
            val = ParameterValue(type=kind)
            if kind == ParameterType.PARAMETER_BOOL:
                val.bool_value = v
            else:
                val.double_value = float(v)
            return Parameter(name=name, value=val)
        self._call(self.cli_params, SetParameters.Request(parameters=[
            p('initial_pose.x', pose[0]), p('initial_pose.y', pose[1]), p('initial_pose.yaw', pose[2]),
            p('set_initial_pose', True, ParameterType.PARAMETER_BOOL)]), 'set_parameters')

    def _activated(self):
        if not self.recovering:
            self.get_logger().info('AMCL ativo')
            self.state = 'ok'
            return
        self.state = 'seed'
        self.seed_deadline = time.monotonic() + SEED_TIMEOUT
        self.seed_pub_t = time.monotonic() + 3.0   # da 3 s para a pose do initial_pose.* aparecer
        self.get_logger().info('AMCL relancado e ativo: conferindo a pose')

    def _check_seed(self):
        seed = self._seed_pose()
        # o AMCL carimba a map->odom ~1 s a frente: so vale a que veio depois do relancamento
        if self.m2o is not None and self.m2o[0] > self.t_kill + 1.5 and seed is not None and self.odom is not None:
            got = compose(self.m2o, self.odom)
            dyaw = abs(math.atan2(math.sin(got[2] - seed[2]), math.cos(got[2] - seed[2])))
            if math.hypot(got[0] - seed[0], got[1] - seed[1]) < 0.3 and dyaw < math.radians(10):
                self.count += 1
                self.state, self.recovering = 'ok', False
                self.good = self.m2o
                self.get_logger().warn(f'localizacao recuperada em ({got[0]:.2f}, {got[1]:.2f}, '
                                       f'{math.degrees(got[2]):.0f} graus), recuperacao {self.count}')
                return
        if time.monotonic() > self.seed_deadline:
            self._kill('a pose do AMCL relancado nao conferiu')
            return
        if seed is not None and time.monotonic() > self.seed_pub_t:
            self._publish_initialpose(seed)
            self.seed_pub_t = time.monotonic() + 1.0

    def _check_stall(self):
        t = self.now()
        if self.m2o is None or self.odom is None or t < 10.0 or self.count >= MAX_RECOVERIES:
            return
        if t - self.scan_t > 1.0 or t - self.m2o[0] < STALE or t - self.last_recovery < COOLDOWN:
            return
        self._kill(f'map->odom parada ha {t - self.m2o[0]:.1f} s com o lidar em dia')

    def _kill(self, why):
        pose = self._seed_pose()
        where = f'({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.0f} graus)' if pose else '(sem pose boa)'
        pids = amcl_pids()
        self.get_logger().warn(f'{why}: matando o AMCL {pids} para o launch relancar; pose a semear {where}')
        for pid in pids:
            try:
                os.kill(pid, signal.SIGKILL)
            except OSError:
                pass
        self.pending = None
        self.wait_until = time.monotonic() + 3.0   # respawn (1 s) + subida do processo novo
        self.state, self.recovering, self.params_set = 'bringup', True, False
        self.t_kill = self.last_recovery = self.now()

    def _publish_initialpose(self, pose):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose[0], pose[1]
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.05 ** 2
        msg.pose.covariance[35] = math.radians(3) ** 2
        self.pub_pose.publish(msg)


def main():
    rclpy.init()
    n = Watchdog()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
