# Decisoes de projeto do URDF (forklift_bot)

Os comentarios ficam aqui, nao no URDF: o gazebo_ros2_control repassa o URDF como argumento
de linha de comando e comentarios XML quebram esse parse (erro "Couldnt parse parameter override rule").

- base_link fica no eixo das rodas motrizes (frente). x+ = frente, onde ficam os garfos.
- ===== Chassi (contrapeso) =====
- vai de x=-0.30 a x=+0.10
- centro de massa recuado = contrapeso
- ===== Rodas =====
- ===== Mastro e garfo =====
- folga do garfo ao chao, abaixado
- ===== Inercia =====
- Rodas motrizes (frente)
- UMA roda boba atras: 3 apoios (2 rodas + boba), sem a divisao de peso arbitraria de 4 apoios
- Mastro (fixo)
- Carro + garfos (sobe e desce). Frame do carro = altura do centro dos garfos.
- ===== ros2_control: garfo comandado por FORCA (PID no controlador), nao por teleporte =====
- Mastro inclinado ~3 graus para tras (mast_tilt=0.05 rad), como empilhadeiras reais: a gravidade empurra a carga contra o encosto (placa do carro) em vez da ponta do garfo.

## Teste de fisica do levantamento - APROVADO
Resultado final (mu=0.5 garfo/palete, carga 2 kg solta): palete sobe 7.2 cm (garfo 10 cm - 2.7 cm de folga ate o tampo),
escorregamento no transporte (re 0.5 m + giro 90 + frente 0.5 m) = 0.2 cm, carga nao cai, inclinacao max do robo 0.1 grau.

Causa do escorregamento inicial: AUTO-DISABLE do ODE. Corpos parados alguns segundos sao "congelados" e nao acompanham
o garfo (o palete chegou a ficar flutuando no ar). Correcao: <allow_auto_disable>false</allow_auto_disable> no palete e na carga.
Descartados por medicao: vibracao do garfo (0.55 mm), atrito baixo (mu 2.0 nao resolvia), inclinacao do garfo (0.01 grau).
Motor DART: o robo nao andou (causa nao investigada). Mastro inclinado: mast_tilt existe no URDF, hoje 0.0.
Toda carga/palete em mundos futuros precisa de allow_auto_disable=false.


## Armazem de testes + lidar - VERIFICADO

**Lidar** (`lidar_link`, filho do `mast`): 360 raios, 10 Hz, 0.12-8.0 m, ruido 1 cm, a ~0.59 m do chao (topo do mastro).
- Por que no alto: a carga levantada (topo ate ~0.50 m com garfo no maximo) e o carro do garfo nao bloqueiam a visao 360.
- Consequencia (ponto cego): paletes e cargas no chao (~0.25 m) sao INVISIVEIS ao lidar.
  Bom para o mapa (objetos moveis nao entram no mapa estatico); ruim para desvio de obstaculos.
  A aproximacao final do palete vai precisar de outro sensor (camera/ArUco ou lidar baixo).

**Mundo** `worlds/warehouse.world`, GERADO por `scripts/gen_warehouse.py` (editar o script):
- 8 x 6 m, paredes e estantes com 1.0 m de altura; 3 estantes como blocos solidos (x de -1.0 a 2.6).
- Corredores de 1.35 a 1.8 m: girando no lugar com palete a empilhadeira varre raio ~0.5 m.
- 2 pilares (quebram simetria para o AMCL), docas A e B como marcas no chao (so visual).
- 3 paletes com carga (vermelha, roxa, laranja) encostados nas estantes, garfos entram na direcao y.
- Folga lateral garfo/longarina: ~2.5 cm de cada lado -> a aproximacao precisa ser precisa.

**Launch**: `ros2 launch forklift_bot warehouse.launch.py [gui:=false] [x:= y:= yaw:=]` (padrao -2.6, 0, 0).

**Verificacao** (`scripts/check_warehouse.py`, sem janela):
- lidar vs geometria do mundo: erro maximo 1.0 cm (4 direcoes, 2 posicoes)
- andando 1 m: desvio de rumo 0.04 graus; odometria 1.005 m para 1.011 m reais (-0.5%)
- paletes/cargas parados: maior deslocamento 2.2 mm (acomodacao inicial)
- fator de tempo real 1.00 (medido via /clock), scan 10 Hz
- teste de levantamento repetido depois do lidar: escorregamento 0.3 cm, carga ficou (2a repeticao)
