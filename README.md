# Empilhadeira autônoma para atacarejo (ROS 2 + Gazebo)

Empilhadeira elétrica contrabalançada de 1 t, sem cabine (AGV), em tamanho real, que atende ordens do tipo
"leve o palete A para o vão B" dentro de um atacarejo simulado de 40 x 30 m. Ela navega com Nav2 e AMCL, acha o
palete pela câmera do mastro (marcador ArUco ou rede neural), encaixa os garfos e levanta a carga por física real.
Três lidars a 8 cm do chão fazem a camada de segurança para pessoas.

![atacarejo](docs/img/market_geral.jpg)

| | |
|---|---|
| ![empilhadeira](docs/img/forklift_agv.jpg) | ![planta](docs/img/market_plan.png) |

**Vídeo da missão da mercearia** (2 min, 1080p no YouTube; clique na imagem para abrir): pega o pallet_4 no chão do estoque pelo
detector de ML e guarda no 2º nível da mercearia (longarina a 1.5 m), com sete pessoas andando e uma cruzando o
corredor na frente do robô. Os trajetos passam acelerados (até 6x) e os encaixes e os trechos com pessoa perto em
tempo real. Na reprodução do vídeo as pessoas aparecem como bonecos simples que repetem os movimentos gravados.

[![video da missao](docs/img/video_capa.jpg)](https://youtu.be/M2EEJw7iivQ)

Cópia em 720p no repositório: [docs/video/missao_mercearia.mp4](docs/video/missao_mercearia.mp4).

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
   - **Velocidade**: começa rápido (até 0.25 m/s) e vai freando até 0.06 m/s perto do palete. Assim o encaixe é
     rápido e continua preciso.
3. **Elevação por física**: o garfo é comandado por força (PID do `ros2_control`). A carga sobe por contato, sem
   teleporte nem junta fixa. O garfo sobe até 1.70 m.
   - **Pegar no nível de 1.5 m** (2º nível da estante): a câmera não enxerga tão alto, então o palete tem uma
     placa ArUco pequena embaixo da carga. O robô segue a placa com o garfo baixo, para a 1.3 m do fim, sobe o
     garfo até a altura do palete e termina a entrada só pela odometria, porque o garfo erguido tapa a câmera.
     Depois sobe mais 15 cm, dá ré e baixa a carga antes de andar.
   - **Guardar no nível de 1.5 m**: o robô segue a etiqueta do vão com a carga a 15 cm do chão, para a 1.3 m do
     fim, sobe a carga até 1.65 m e termina a entrada pela odometria. Depois baixa o garfo até o palete apoiar na
     longarina (1.50 m), dá ré e baixa o garfo vazio.
   - **Depois de pegar ou guardar**, a ré é só o necessário para o giro no lugar ter folga (1.6 m).
4. **Segurança de pessoas** (`scripts/safety_monitor.py`): todo comando de velocidade passa pelo monitor antes de
   chegar às rodas.
   - Ele prevê a trajetória por 2 s com o contorno real do robô (corpo + garfos ou carga). Para pela distância
     de frenagem, reduz a velocidade e limita a 0.3 m/s quando há alguém até 2.5 m à frente.
   - Se um lidar parar de mandar dados, o robô para.
   - Durante o encaixe, só a área do palete-alvo é ignorada.
5. **Vigia da localização** (`scripts/localization_watchdog.py`): reinicia o AMCL se ele travar.
6. **Pessoas andando** (`src/people_bodies.cpp`): seis pessoas animadas cruzam os corredores por onde a
   empilhadeira passa. Os lidars enxergam essas pessoas. Há dois tipos de mundo:
   - **pessoas que cedem**: param quando o robô está no caminho e saem da frente dele se ele ficar parado;
   - **pessoas que não cedem**: seguem o caminho delas sem olhar o robô. É o pior caso, usado para testar a
     segurança.

## Resultados medidos (simulação)

Encaixe e missão sem pessoas:

| teste | resultado |
|---|---|
| encaixe por ArUco (3 paletes x 3 erros iniciais) | 9/9 certos; erro ao pegar <= 0.5 cm; erro ao guardar <= 1.0 cm |
| encaixe por ML, paletes sem marcador | 9/9 certos; erro ao pegar <= 0.6 cm; erro ao guardar <= 0.9 cm |
| missão completa (3 ordens + volta à base, ~203 m) | 7/7 rodadas completas (4 por ML, 3 por ArUco), antes do encaixe novo |
| pessoa parada / cruzando / no encaixe / atrás na ré | parou com folga de 72 / 58 / 19 / 20 cm e voltou a andar |
| detector de ML (300 imagens fora do treino) | achou 209/209 paletes, 0 alarmes falsos; erro p95 <= 0.8 cm e 1.3° |

Missão completa por ML com seis pessoas andando (dezembro de 2026):

| | pessoas que não cedem (3 missões) | pessoas que cedem (2 missões) |
|---|---|---|
| missões completas | 3 de 3 | 2 de 2 |
| duração da missão | 12.7 a 12.8 min | 11.3 a 11.6 min |
| tempo parado por segurança | 90 a 97 s | 9 a 25 s |
| erro ao pegar / ao guardar | <= 0.5 cm / <= 0.6 cm | <= 0.3 cm / <= 1.0 cm |
| toque entre pessoa e robô | só com o robô parado ou quase parado (a pessoa anda até ele) | nenhum; menor folga 14 cm |

Depois de encurtar a ré e incluir o nível de 1.5 m, com pessoas que cedem (dezembro de 2026):

| missão | resultado |
|---|---|
| curta: 2 ordens, uma no chão e uma pegando no nível de 1.5 m (2 rodadas) | 2/2 nas duas; 4.1 e 4.3 min; palete x garfos no nível 2 <= 0.7 cm; sem toque |
| completa: 3 ordens + volta à base, 204 m | 3/3 em 10.1 min (antes 11.3 a 11.6); sem toque |
| mercearia: pallet_4 do estoque até o nível de 1.5 m da mercearia, com uma pessoa cruzando o corredor (2 rodadas) | 1/1 nas duas; 3.2 e 3.3 min; palete na longarina a 1.50 m, erro lateral +3.3 e -0.8 cm; sem toque com o robô andando |

Os erros e folgas são medidos com a posição real do simulador. O robô não usa essa posição. Detalhes, bugs
encontrados e decisões de projeto estão em [docs/design.md](docs/design.md).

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

  Testado com torch 2.11 + CUDA 12.8 e ultralytics 8.4. Sem GPU NVIDIA, use o índice
  `https://download.pytorch.org/whl/cpu`: o detector percebe e roda na CPU (cerca de 140 ms por imagem contra
  25 ms na GPU; a missão da mercearia deu o mesmo resultado nos dois casos).

## Instalação

Numa máquina já com tudo dos Requisitos:

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/CarlosEduardoTito/empilhadeira-autonoma-ros2.git forklift_bot
cd ~/ros2_ws && colcon build --packages-select forklift_bot
source install/setup.bash
```

### Máquina nova (Windows + WSL2 ou Ubuntu 22.04)

O script `scripts/instalar.sh` instala tudo dos Requisitos, compila o pacote e cria o venv do ML (com CUDA se
houver GPU NVIDIA, senão para CPU). Baixa uns 3-4 GB e leva de 30 a 60 min.

1. **Só no Windows**: no PowerShell como administrador, `wsl --install -d Ubuntu-22.04`, reinicie e crie o
   usuário do Ubuntu quando ele abrir. Precisa da virtualização ligada na BIOS. Atualize o driver de vídeo do
   Windows: o Gazebo usa a GPU do notebook pelo WSLg, inclusive Intel e AMD.
2. **Pouca memória**: o WSL usa no máximo metade da RAM do Windows. Com 8 GB, crie
   `%UserProfile%\.wslconfig` com as linhas `[wsl2]` e `memory=6GB` e rode `wsl --shutdown` no PowerShell.
   Com 16 GB ou mais, não precisa.
3. No terminal do Ubuntu:

   ```bash
   sudo apt-get update && sudo apt-get install -y git
   mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
   git clone https://github.com/CarlosEduardoTito/empilhadeira-autonoma-ros2.git forklift_bot
   bash ~/ros2_ws/src/forklift_bot/scripts/instalar.sh
   ```

   No fim ele confere a planta e mostra se o PyTorch achou GPU. Abra um terminal novo e siga em "Como rodar".

## Como rodar

Demonstração com interface (Gazebo + RViz). No RViz, o botão "Nav2 Goal" manda a empilhadeira ao ponto clicado:

```bash
ros2 launch forklift_bot nav.launch.py
```

Missão completa: 3 ordens palete → vão e volta à base, ~10 min simulados. Rode em outro terminal, com o
`nav.launch.py` acima já ativo:

```bash
python3 ~/ros2_ws/src/forklift_bot/scripts/mission.py           # pega pelo ArUco
python3 ~/ros2_ws/src/forklift_bot/scripts/mission.py --curta   # 2 ordens perto da base, uma no nível de 1.5 m (~4 min)
python3 ~/ros2_ws/src/forklift_bot/scripts/mission.py --check   # só confere as poses na planta, sem ROS
```

O `--curta` pode ser combinado com `--ml` (os resultados acima foram medidos assim, no mundo com pessoas).

Guardar no nível de 1.5 m da mercearia, com uma sétima pessoa cruzando a frente do robô (~3 min):

```bash
ros2 launch forklift_bot nav.launch.py ml:=true world:=market_ml_mercearia.world
python3 ~/ros2_ws/src/forklift_bot/scripts/mission.py --ml --mercearia
```

A mesma missão pegando os paletes pelo ML, num mundo sem marcadores nos paletes:

```bash
ros2 launch forklift_bot nav.launch.py ml:=true world:=market_ml.world
python3 ~/ros2_ws/src/forklift_bot/scripts/mission.py --ml
```

A mesma missão com seis pessoas andando. Troque o mundo por `market_ml_pessoas_sem_ceder.world` para pessoas
que não cedem:

```bash
ros2 launch forklift_bot nav.launch.py ml:=true world:=market_ml_pessoas.world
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
| `python3 scripts/eval_people.py SAIDA.json` (junto com a missão num mundo com pessoas) | menor folga até cada pessoa, toques e tempo parado; grava ao receber Ctrl+C |
| `python3 scripts/eval_lift.py` (`lift_test.launch.py`) | elevação de 500/1000 kg: altura, escorregamento, inclinação |
| `~/ml_venv/bin/python scripts/eval_pallet_pose.py ml/pallet_pose.pt DATASET` | detector de ML em imagens fora do treino (dataset do `gen_pallet_dataset.py`) |
| `bash scripts/par_tests.sh` | bateria inteira sem janelas: encaixes em simulações paralelas, missões sozinhas depois |

O `par_tests.sh` sobe cada simulação isolada (porta do Gazebo e `ROS_DOMAIN_ID` próprios) enquanto a memória
estimada couber em `MEM_MB`, que por padrão vale 6500. As saídas ficam em `~/forklift_out/`.

## Estrutura

```
urdf/       empilhadeira (xacro): rodas, mastro, garfo por força, câmera, lidar do mapa e 3 lidars de segurança
worlds/     market.world (com ArUco), market_ml.world (paletes sem marcador), lift_test.world,
            market_ml_pessoas.world, market_ml_pessoas_sem_ceder.world e market_ml_mercearia.world (com pessoas)
src/        plugin do Gazebo que faz as pessoas andarem (people_bodies.cpp)
maps/       mapa do SLAM + máscara dos vãos (keepout)
config/     Nav2, SLAM e controladores
launch/     sim, nav, slam, lift_test
scripts/    nós (docking, mission, safety_monitor, localization_watchdog, aruco_detector, pallet_detector),
            geradores (gen_market, gen_decor, gen_meshes, gen_keepout, gen_nav2_params, gen_pallet_dataset)
            e testes (eval_*, safety_test, par_tests.sh)
ml/         pesos do detector (YOLO11n-pose, 5.7 MB, AGPL-3.0)
meshes/     malhas do robô e do cenário (geradas por script)
docs/       design.md (decisões, medições, bugs encontrados) e imagens
```

Os mundos e as malhas são gerados por script. Para recriar um mundo, entre na pasta `worlds/` e rode:

| para gerar | comando |
|---|---|
| `market.world` | `python3 ../scripts/gen_market.py` |
| `market_ml.world` | `python3 ../scripts/gen_market.py market_ml.world --sem-aruco-paletes` |
| `market_ml_pessoas.world` | `python3 ../scripts/gen_market.py market_ml_pessoas.world --sem-aruco-paletes --pessoas` |
| `market_ml_pessoas_sem_ceder.world` | `python3 ../scripts/gen_market.py market_ml_pessoas_sem_ceder.world --sem-aruco-paletes --pessoas-sem-ceder` |
| `market_ml_mercearia.world` | `python3 ../scripts/gen_market.py market_ml_mercearia.world --sem-aruco-paletes --pessoas --pessoa-mercearia` |

As malhas são recriadas com `python3 scripts/gen_meshes.py`.

A decoração do atacarejo é só visual e não tem colisão. Ela não muda o lidar, o mapa nem o Nav2.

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
  reais ou de randomização de domínio. Só reconhece paletes no chão; o palete do nível de 1.5 m usa a placa ArUco
  pequena mesmo nos mundos sem marcador.
- **Ordens**: pegar e guardar funcionam no chão e no nível de 1.5 m (guardar no alto só está configurado para um
  vão da mercearia). Guardar sempre depende da etiqueta ArUco da longarina.
- **Visual do mastro**: com o garfo no alto, o carro passa uns 25 cm acima do topo do mastro desenhado (2 m). É só
  aparência; a física do garfo não depende disso.
- **Pessoa parada no caminho por muito tempo**: o robô espera parado, o que é seguro. Nas 5 missões com pessoas
  todos os trechos terminaram, mas uma espera longa pode fazer o Nav2 desistir do trecho.
- **Pessoas simuladas**: andam por rotas fixas. Pessoas reais são menos previsíveis.

## Licença

Código, malhas, mundos e documentação: MIT (ver [LICENSE](LICENSE)).

Exceção: os pesos do detector em `ml/pallet_pose.pt` foram treinados a partir do YOLO11n-pose da
[Ultralytics](https://github.com/ultralytics/ultralytics), que é distribuído sob AGPL-3.0. Esses pesos
seguem a licença AGPL-3.0, não a MIT.
