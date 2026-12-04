# Empilhadeira autônoma para atacarejo (ROS 2 + Gazebo)

Empilhadeira elétrica contrabalançada de 1 t, sem cabine (AGV), em tamanho real, que atende ordens do tipo
"leve o palete A para o vão B" dentro de um atacarejo simulado de 40 x 30 m. Ela navega com Nav2 e AMCL, acha o
palete pela câmera do mastro (marcador ArUco ou rede neural), encaixa os garfos e levanta a carga por física real.
Três lidars a 8 cm do chão fazem a camada de segurança para pessoas.

![atacarejo](docs/img/market_geral.jpg)

| | |
|---|---|
| ![empilhadeira](docs/img/forklift_agv.jpg) | ![planta](docs/img/market_plan.png) |

Projeto acadêmico (UTFPR). Tudo roda em simulação; nada aqui é certificado para uso real (ver
[Limitações](#limitações)).

## O que ela faz

1. **Localização e navegação**: mapa feito com SLAM (`slam_toolbox`), AMCL e Nav2 com contorno de 2.9 x 1.0 m,
   máscara que impede o planejador de entrar nos vãos das estantes e pontos de aproximação escolhidos para o giro
   no lugar ter folga.
2. **Encaixe pela câmera** (`scripts/docking.py`): da aproximação até o palete usa só a câmera e a odometria.
   - **Pegar**: pelo marcador ArUco na carga ou, sem marcador, por um detector YOLO-pose que acha os 4 cantos da face
     de entrada do palete (`scripts/pallet_detector.py`).
   - **Guardar**: pela etiqueta ArUco de endereço na longarina do vão.
3. **Elevação por física**: o garfo é comandado por força (PID do `ros2_control`). A carga sobe por contato, sem
   teleporte nem junta fixa.
4. **Segurança de pessoas** (`scripts/safety_monitor.py`): todo comando de velocidade passa pelo monitor antes de
   chegar às rodas.
   - Ele prevê a trajetória por 2 s com o contorno real do robô (corpo + garfos ou carga). Para pela distância
     de frenagem, reduz a velocidade e limita a 0.3 m/s quando há alguém até 2.5 m à frente.
   - Se um lidar parar de mandar dados, o robô para.
   - Durante o encaixe, só a área do palete-alvo é ignorada.
5. **Vigia da localização** (`scripts/localization_watchdog.py`): reinicia o AMCL se ele travar.

## Resultados medidos (simulação, mundo decorado, 2026-11-28)

| teste | resultado |
|---|---|
| encaixe por ArUco (3 paletes x 3 erros iniciais) | 9/9; palete x garfos <= 0.5 cm; erro ao guardar <= 0.8 cm |
| encaixe por ML, paletes sem marcador | 9/9; palete x garfos <= 0.7 cm; erro ao guardar <= 0.7 cm |
| missão completa (3 ordens + volta à base, ~203 m) | 7/7 rodadas com 3/3 ordens (4 por ML, 3 por ArUco), rodando sozinha |
| pessoa parada / cruzando / no encaixe / atrás na ré | parou com folga de 72 / 58 / 19 / 20 cm e retomou |
| detector de ML (300 imagens fora do treino) | 209/209 faces, 0 falsos; pose a 2-6 m com p95 <= 0.8 cm e 1.3° |

A posição real do simulador serve só para medir; o robô não a usa. Os detalhes, os bugs encontrados e as
decisões de projeto estão em [docs/design.md](docs/design.md).

## Requisitos

Testado em Windows 11 + WSL2, Ubuntu 22.04 e RTX 5060. Gazebo e RViz rodam na GPU via WSLg; não force
renderização por software.

- ROS 2 Humble e Gazebo Classic 11
- Pacotes: `ros-humble-gazebo-ros-pkgs`, `ros-humble-gazebo-ros2-control`, `ros-humble-ros2-controllers`,
  `ros-humble-navigation2`, `ros-humble-nav2-bringup`, `ros-humble-slam-toolbox`, `ros-humble-xacro`,
  `ros-humble-cv-bridge`, `python3-opencv` (4.5, com `cv2.aruco`)
- **`ros-humble-tf2` e `ros-humble-tf2-ros` 0.25.24 ou mais novos.** A 0.25.23 tem um deadlock
  ([ros2/geometry2#992](https://github.com/ros2/geometry2/issues/992)) que trava o listener de TF do costmap
  local e derrubava cerca de metade das missões. Confira com
  `dpkg-query -W ros-humble-tf2 ros-humble-tf2-ros` e, se preciso, atualize com
  `sudo apt install --only-upgrade ros-humble-tf2 ros-humble-tf2-ros`
- **Só para o detector de ML**, um venv separado, para não mexer no Python do ROS:

  ```bash
  python3 -m venv ~/ml_venv
  ~/ml_venv/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128
  ~/ml_venv/bin/pip install ultralytics opencv-python numpy
  ```

  Testado com torch 2.11 + CUDA 12.8 e ultralytics 8.4.

## Instalação

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/CarlosEduardoTito/empilhadeira-autonoma-ros2.git forklift_bot
cd ~/ros2_ws && colcon build --packages-select forklift_bot
source install/setup.bash
```

## Como rodar

Demonstração com interface (Gazebo + RViz). No RViz, o botão "Nav2 Goal" manda a empilhadeira ao ponto clicado:

```bash
ros2 launch forklift_bot nav.launch.py
```

Missão completa: 3 ordens palete → vão e volta à base, ~12 min simulados. Rode em outro terminal, com o
`nav.launch.py` acima já ativo:

```bash
python3 ~/ros2_ws/src/forklift_bot/scripts/mission.py           # pega pelo ArUco
python3 ~/ros2_ws/src/forklift_bot/scripts/mission.py --check   # só confere as poses na planta, sem ROS
```

A mesma missão pegando os paletes pelo ML, num mundo sem marcadores nos paletes:

```bash
ros2 launch forklift_bot nav.launch.py ml:=true world:=market_ml.world
python3 ~/ros2_ws/src/forklift_bot/scripts/mission.py --ml
```

Outros launches:

| launch | para quê |
|---|---|
| `sim.launch.py` | só o simulador (robô + atacarejo + monitor de segurança); args `world`, `gui`, `x`, `y`, `yaw` |
| `nav.launch.py` | simulador + mapa + AMCL + Nav2 + RViz; args `gui`, `rviz`, `map`, `world`, `ml` |
| `slam.launch.py` | refazer o mapa com o `slam_toolbox` |
| `lift_test.launch.py` | bancada do teste de elevação |

Use `gui:=false rviz:=false` para rodar sem janelas (mais rápido).

## Testes

Cada teste mede contra a posição real do simulador e imprime um resumo.

| comando (com o launch indicado rodando) | o que mede |
|---|---|
| `python3 scripts/eval_docking.py` (`sim.launch.py`) | pegar e guardar 3 paletes com erros iniciais de propósito; `PICK_SOURCE=ml` para o detector |
| `python3 scripts/safety_test.py [parada travessia encaixe]` (`sim.launch.py`) | pessoa simulada na frente, cruzando, no encaixe e atrás na ré |
| `python3 scripts/eval_nav.py` (`nav.launch.py`) | precisão de chegada do Nav2 e erro do AMCL |
| `python3 scripts/eval_lift.py` (`lift_test.launch.py`) | elevação de 500/1000 kg: altura, escorregamento, inclinação |
| `~/ml_venv/bin/python scripts/eval_pallet_pose.py ml/pallet_pose.pt DATASET` | detector de ML em imagens fora do treino (dataset do `gen_pallet_dataset.py`) |
| `bash scripts/par_tests.sh` | bateria inteira sem janelas: encaixes em simulações paralelas, missões sozinhas depois |

O `par_tests.sh` sobe cada simulação isolada (porta do Gazebo e `ROS_DOMAIN_ID` próprios) enquanto a memória
estimada couber em `MEM_MB`, que por padrão vale 6500. As saídas ficam em `~/forklift_out/`.

## Estrutura

```
urdf/       empilhadeira (xacro): rodas, mastro, garfo por força, câmera, lidar do mapa e 3 lidars de segurança
worlds/     market.world (com ArUco), market_ml.world (paletes sem marcador), lift_test.world
maps/       mapa do SLAM + máscara dos vãos (keepout)
config/     Nav2, SLAM e controladores
launch/     sim, nav, slam, lift_test
scripts/    nós (docking, mission, safety_monitor, localization_watchdog, aruco_detector, pallet_detector),
            geradores (gen_market, gen_decor, gen_meshes, gen_keepout, gen_nav2_params, gen_pallet_dataset)
            e testes (eval_*, safety_test, par_tests.sh)
ml/         pesos do detector (YOLO11n-pose, 5.7 MB)
meshes/     malhas do robô e do cenário (geradas por script)
docs/       design.md (decisões, medições, bugs encontrados) e imagens
```

Os mundos e as malhas são gerados por script. Para recriá-los, use `python3 scripts/gen_market.py` (com a opção
`--sem-aruco-paletes` para o `market_ml.world`) e `python3 scripts/gen_meshes.py`. A decoração do atacarejo é só
visual e não tem colisão, então não muda o lidar, o mapa nem o Nav2.

## Limitações

- **Não é certificado.** A ISO 3691-4 exige:
  - scanners de segurança certificados;
  - um controlador de segurança separado (PL d);
  - botão de emergência, para-choques e sinalização.

  Aqui o monitor é Python no mesmo computador que o resto. O plano de 8 cm não vê o que está suspenso entre
  0.1 e 2.1 m, e não há campo lateral.
- **Missões em paralelo**: a missão só é confiável rodando sozinha. Junto de outras simulações, o AMCL trava e a ré
  carregada é parada várias vezes (causa não isolada). O vigia reduz o problema, mas não resolve.
- **Detector de ML**: treinado e testado só em imagens sintéticas do Gazebo. Numa câmera real precisaria de imagens
  reais ou de randomização de domínio. Só reconhece paletes no chão.
- **Ordens**: só no nível do chão. Guardar sempre depende da etiqueta ArUco da longarina.
- **Nav2 com alguém parado no caminho**: não testado. O robô fica parado, o que é seguro, mas o trecho pode falhar
  por falta de progresso.

## Licença

MIT
