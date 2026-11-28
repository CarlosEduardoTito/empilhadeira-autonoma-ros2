# Decisoes de projeto (forklift_bot)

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

## Migracao para tamanho real - robo, palete PBR e teste de elevacao - APROVADO

Motivo: o prototipo original era um robo de ~0.8 m levando paletes de 30 cm (escala ~1:4) dentro de
um atacarejo em tamanho real. Escala misturada nao e crivel; tudo passa a ser em tamanho real.
As secoes marcadas "escala reduzida" ficam como historico do prototipo.

Robo (empilhadeira eletrica contrabalancada de 1 t, sem cabine - AGV):
| item | valor |
|---|---|
| comprimento sem garfos / com garfos | 1.66 m / 2.76 m (garfos ate 1.46 m a frente do eixo) |
| largura (rodas) | 1.01 m |
| massa total | ~2.56 t (chassi/contrapeso 2200 kg, CM 0.65 m atras do eixo dianteiro) |
| rodas motrizes | r = 0.18 m, bitola 0.86 m; roda boba traseira a 1.10 m |
| garfos | 1.10 x 0.12 x 0.045 m, centros a +-0.225 m |
| elevacao | 0-1.50 m, ate 20 kN (PID do JTC: p=2e5, i=2e5, d=8e3, i_clamp=18 kN) |
| lidar | topo do mastro, ~2.1 m do chao, 720 raios, 15 m |

Palete PBR (`scripts/pallet_models.py`, fonte unica para todos os mundos): 1.20 x 1.00 x 0.14 m, 25 kg;
tampo + 3 longarinas; vaos de 0.35 x 0.10 m -> folga garfo/vao ~11.5 cm por lado (era 2.5 cm).
Carga paletizada: bloco 1.18 x 0.98 x 1.00 m, massa configuravel.

Teste (`gen_lift_test.py` + `eval_lift.py`): encaixar, subir garfo 15 cm, re 1.5 m, giro 90, frente 1.5 m, baixar, recuar.
| carga | palete subiu | escorregamento | inclinacao max | RTF |
|---|---|---|---|---|
| 500 kg | 10.6 cm (esperado 10.5) | 0.0 cm | 0.0 grau | 1.00 |
| 1000 kg (nominal), contrapeso 1800 kg | 10.6 cm | 0.0 cm | **2.8 graus** (traseira levantou ~5 cm na re) | 1.00 |
| 1000 kg (nominal), contrapeso 2200 kg | 10.6 cm | 0.0 cm | 0.1 grau | 1.00 |

Problemas encontrados:
- Robo andava para tras sozinho (~1.5 cm/s, rodas girando com comando zero). Variantes medidas (deslocamento
  parado em 10 s): base -14.9 cm; solver 300 iteracoes -14.9 cm; rodas 150 kg -14.2 cm; contato das rodas no
  padrao do Gazebo +0.17 cm. Causa: kp=1e8/kd=1e4 que eu tinha posto nas rodas e na roda boba. Rodas usam o
  contato padrao; paletes/cargas/garfo mantem kp=1e8/kd=1e4 (sem efeito colateral medido).
- Margem de tombamento com 1 t: com contrapeso de 1800 kg a arrancada em re levantava a traseira.
  2200 kg (total ~2.56 t, dentro da faixa de empilhadeiras reais de 1 t) resolveu.

## Atacarejo 40 x 30 m em tamanho real - VERIFICADO

`scripts/gen_market.py` gera `worlds/market.world` e a planta `docs/img/market_plan.png`; `--check` faz uma
verificacao geometrica sem simulador. Robo nasce na base (-10.5, 13.0), que sera a origem do mapa.

![planta](img/market_plan.png)

Regras de projeto:
- 20 x 15 m nao comportava uma empilhadeira de 2.76 m (cabiam ~2 corredores): area passou para 40 x 30 m.
- Corredores de trabalho de 4.5 m: pegar palete no chao exige 1.2 (palete) + 0.15 + 2.76 (robo) = 4.1 m.
  Girando no lugar o robo varre 1.49 m de raio vazio e ~1.70 m carregado.
- Estante porta-palete (estoque e salao, estilo atacarejo): montantes a cada 2.55 m, 2 paletes PBR por vao
  no chao (folga de 15 cm), painel de fundo de 4 m, longarinas a 1.5 m e 3.0 m (fora do plano do lidar).
- Lidar a 2.1 m: tudo que deve entrar no mapa passa dessa altura (paredes 6 m, painel 4 m, pilares, camara
  fria 3 m, postes de 2.4 m nos caixas, cujos balcoes tem 0.9 m). Paletes com carga (1.14 m) ficam
  invisiveis ao lidar, como antes.
- 6 paletes (2 nas docas, 3 no estoque, 1 no salao; 350-800 kg) e 3 vaos vazios de entrega no salao.

Verificacao geometrica (`--check`): para cada palete e entrega, a pose de frente para o palete tem folga
>= 21 cm do contorno e, apos 0.1 m de re, o robo gira carregado. Pegou um erro: o 1o vao do estoque ficava a
1.0 m da parede oeste e o robo nao conseguia girar para alcanca-lo; as estantes foram afastadas 0.8 m.

Verificacao no Gazebo (`scripts/check_market.py`, robo reposicionado em 6 poses SO para medir):
3852 raios do lidar comparados com ray casting da planta: 100% dentro de 5 cm (mediana 0.7 cm, pior 3.8 cm),
0 sem retorno, 1 retorno fantasma (provavel raio rasante numa quina; nao investigado). Paletes parados
se acomodaram ate 2 mm. Fator de tempo real 0.94.

## Mapa SLAM do atacarejo em tamanho real - VERIFICADO

`slam.launch.py` + `scripts/map_route.py` (operador simulado, rota de 226 m em 22 pontos, 0.5 m/s, giros a
0.3 rad/s; `--check` confere a rota contra a planta sem simulador: folga minima de 39 cm girando e 48 cm andando).
slam_params: lidar 15 m, mapa atualizado a cada 5 s; `loop_search_maximum_distance` continua 1.5 m (corredores
iguais agora a 7 m).

Resultado (`maps/market.{pgm,yaml}`, 40 x 30 m a 5 cm):
- `eval_map.py`: 100% das celulas ocupadas a ate 10 cm da planta (p95 3.5 cm, pior 8.5 cm), 0 fantasmas,
  cobertura 97.3% (as paredes externas aparecem tracejadas: o lidar so as ve de longe e de raspao)
- erro do SLAM contra a posicao real: 1-5 cm em 21 dos 22 pontos; nenhum palete empurrado
- nos ultimos 10 s a medicao subiu ate 2.35 m: o slam_toolbox estava otimizando o grafo (fechamento de laco,
  Ceres as 04:59:24 e 04:59:35 = t 618-628 s) e parou de publicar map->odom e de aceitar scans ("queue is full");
  o lookup "mais recente" devolvia uma pose antiga. Nao e erro do mapa (precisao 100%) nem da odometria.
  Na navegacao quem localiza e o AMCL, entao isso nao afeta o Nav2.
- rodada anterior identica (mapa perdido por estar em /tmp): 99.0% / cobertura 95.2%, erro do SLAM max 5 cm

![mapa x planta](img/market_map_vs_plan.png)

Problema encontrado na 1a tentativa: mapa girado 9 graus (precisao 9%). Causa medida: a odometria. Em reta ela
acertava (0.9%), mas girando no lugar a roda CILINDRICA (15 cm de largura, >1 t em cada) patinava: pedido 180 graus,
real 154.7, odometria 180.7. Com colisao ESFERICA na roda (contato em um ponto; o visual continua cilindro):
real 180.6, odometria 180.6. Teste de elevacao repetido com a roda esferica: igual (500 e 1000 kg, 0.0 cm, 0.1 grau).

## Nav2 + AMCL em tamanho real - VERIFICADO

`ros2 launch forklift_bot nav.launch.py` (sim + mapa salvo + AMCL + Nav2 + RViz; `gui:=false rviz:=false` para teste).
`scripts/gen_nav2_params.py` (padrao do Nav2 Humble + ajustes):
- contorno -1.30..+1.60 x +-0.505 m (frente = palete PBR carregado; o pior caso serve vazio e carregado)
- 0.6 m/s e 0.4 rad/s; aceleracao 0.4 m/s2 e 0.8 rad/s2 (abaixo do que as rodas entregam)
- inflacao 2.0 m (> raio circunscrito de 1.68 m): o planejador prefere o meio dos corredores, onde da para girar
- AMCL com lidar de 15 m; Regulated Pure Pursuit sem re; tolerancia de chegada 10 cm / 0.10 rad

Teste `scripts/eval_nav.py`: destinos calculados pela planta (`gen_market.pre_pick`: robo de frente para o
palete/vao, ponta do garfo a 15 cm), medidos contra a posicao real:

| destino | tempo | percurso | chegada (real) | erro AMCL |
|---|---|---|---|---|
| doca 1, frente do P1 | 22 s | 6.1 m | 13 cm, +3 graus | 10.6 cm |
| estoque, frente do P3 | 65 s | 32.8 m | 4 cm, -3 graus | 5.3 cm |
| salao, vao de entrega drop_2 | 71 s | 35.8 m | 11 cm, +2 graus | 3.0 cm |
| salao, frente do P6 | 36 s | 14.2 m | 14 cm, -2 graus | 6.1 cm |
| corredor leste (4.2 m), vao drop_3 | 54 s | 21.2 m | 6 cm, +2 graus | 7.5 cm |
| volta para a base | 79 s | 38.7 m | 6 cm, +2 graus | 10.4 cm |

- 6/6 destinos, 149 m em 5.5 min; nenhum palete empurrado
- maior erro do AMCL nas rotas 22.9 cm; rumo do AMCL erra < 1 grau (antes 2-4 graus, com a roda cilindrica)
- menor folga real contorno-obstaculo 7.9 cm, na pose de frente para o P1 (garfo para a 15 cm do palete, menos
  13 cm de erro de chegada) - por projeto
- chegada ate 14 cm do destino: o Nav2 confere a chegada pela pose do AMCL, entao o erro do AMCL soma a tolerancia.
  Suficiente para navegar; o encaixe no palete fica com a camera + ArUco (proxima etapa)
- avisos: "planner loop missed rate" (11x, mapa 4x maior; inofensivo)

## Camera + marcadores ArUco para o encaixe - VERIFICADO

Por que: o AMCL erra ate ~23 cm; para encaixar o garfo e preciso medir o palete (ou o vao) direto.

- Camera `fork_camera` no topo do mastro (~2.0 m do chao), inclinada 30 graus para baixo, 800x600, 69 graus de
  abertura, 10 Hz (`/fork_camera/image_raw`). No alto ela enxerga por cima da carga levantada (uma camera na altura
  do garfo ficaria tapada pela propria carga ao guardar o palete).
- Marcadores DICT_4X4_250 (`scripts/gen_aruco.py` gera as texturas em `models/forklift_markers`):
  - carga de cada palete: placa de 0.40 m (marcador 0.30 m) nas duas faces de entrada dos garfos, id = numero do palete
  - etiqueta de endereco em cada vao de estante: placa de 0.32 m (marcador 0.24 m) na longarina de 1.5 m, ids 20-111
    (`gen_market.LABELS` / `MARKER_ID`), como as etiquetas de localizacao de armazens reais
- `scripts/aruco_detector.py` (iniciado pelo `sim.launch.py`): publica TF camera -> `aruco_<id>` e `/aruco/detections`
  (JSON). Usa so imagem + camera_info.

![camera](img/camera_pallet.png)

Teste (`scripts/eval_aruco.py`): robo em 6 poses por alvo (pre-encaixe, recuado 1 e 2 m, deslocado 0.3 m, rumo
+-10 graus) diante de P1, P3, P6 e das etiquetas de drop_2 e drop_3; pose medida x pose real do marcador:

| distancia | poses | erro de posicao medio (pior) | erro lateral pior | erro de rumo medio (pior) |
|---|---|---|---|---|
| ate 2.5 m | 10 | 0.5 cm (1.7) | 0.4 cm | 0.2 graus (0.6) |
| 2.5-3.7 m | 20 | 1.9 cm (5.2) | 0.9 cm | 0.4 graus (1.4) |

- 30/30 detectados, nenhum id falso. O erro maior e na profundidade; lateral e rumo (o que importa para o garfo
  entrar no vao, folga de 11.5 cm por lado) ficam abaixo de 1 cm e 1.5 graus.
- Com a camera a 35 graus as etiquetas dos vaos (1.56 m de altura) saiam do quadro a 3.7 m (28/30); a 30 graus, 30/30.
- Primeira rodada: 0/30 porque o plugin publicava em /fork_camera/fork_camera/image_raw (namespace + nome).
- Custo: fator de tempo real 0.94 -> 0.72 com a camera renderizando. Lidar e paletes sem mudanca (check_market).

## Encaixe guiado por ArUco: pegar e guardar - VERIFICADO

`scripts/docking.py` (classe `Docker`, usa SO camera + odometria + estado do garfo):
1. parte da pose de aproximacao (pre-encaixe recuado 1 m, onde o Nav2 deixa o robo; erro de ate ~14 cm)
2. parado, faz a media de 8 deteccoes do marcador -> linha de entrada no frame odom
   - pegar: alvo = carro do garfo a 3 cm da face da carga
   - guardar: alvo = centro do palete carregado no centro do vao (pela etiqueta da longarina)
3. segue a linha a 0.12 m/s (0.06 no fim) com w = -1.6*rumo - 8.0*erro_lateral (erro lateral se comporta como
   s^2 + 1.6 s + v*8, wn ~1 rad/s): corrige 15 cm em ~1 m, antes dos garfos entrarem. A linha e atualizada
   pela camera ate o eixo ficar a 1.15 m do marcador; dali em diante (~70 cm) so odometria (erro 0.9%)
4. garfo sobe 15 cm (pegar) ou desce (guardar); re de 2.2 m (eixo volta a ~2.6 m da face: da para girar carregado)

Teste `scripts/eval_docking.py`: robo posto na aproximacao com erro proposital; pega o palete, vai ao vao vizinho
(giro + 1.15 m de lado, so no teste), guarda pela etiqueta. Medido pela posicao real:

| cenario | erros iniciais | ciclos | palete empurrado | desalinhamento no garfo | erro ao guardar (lateral / prof. / rumo) |
|---|---|---|---|---|---|
| P6, salao (row3) | 0; +15 cm +5 graus; -15 cm -5 graus | 3/3 | 0.0 cm | <= 0.4 cm, 0.1 graus | <= 0.8 / 1.1 cm / 0.4 graus |
| P3, estoque junto a parede | idem | 3/3 | 0.0 cm | <= 0.4 cm, 0.2 graus | <= 0.8 / 0.6 cm / 0.5 graus |
| P4, estante dupla | idem | 3/3 | 0.0 cm | <= 0.4 cm, 0.1 graus | <= 0.6 / 1.1 cm / 0.5 graus |

- 9/9 ciclos; palete no chao e carga em cima 9/9; folga do vao e 15 cm por lado, o erro maximo foi 0.8 cm
- o palete sobe 10.5-10.6 cm (garfo 15 cm menos 4.5 cm de folga ate o tampo), como no teste de elevacao
- limitacao: o desvio lateral foi so pela pose inicial; Nav2 + encaixe juntos sao testados na missao completa (ver secao "Missao completa")

## Visual de AGV industrial (malhas) - VERIFICADO

![empilhadeira AGV no Gazebo](img/forklift_agv.jpg)

So o VISUAL mudou: colisao, massas, juntas, atrito e contato continuam os mesmos, entao fisica, Nav2 e
encaixe valem como antes. `scripts/gen_meshes.py` gera as malhas por codigo (numpy, sem Blender) e grava
COLLADA (`meshes/*.dae`) com as cores embutidas; cada malha esta no frame do seu link:

| malha | link | conteudo |
|---|---|---|
| base.dae | base_link | corpo laranja arredondado, contrapeso cinza com traseira curva, para-choque zebrado, paralamas, faixa de LED azul, grade lateral, console com tela, giroflex, 2 botoes de emergencia, 2 scanners de seguranca, cilindros de inclinacao |
| wheel_l/r.dae | rodas | pneu com sulcos, aro com furos e porcas (mostram a rotacao); lado de fora espelhado |
| mast.dae | mast | trilhos em C e em I, travessas, cilindro de elevacao com haste cromada, correntes, polias, suporte da camera |
| carriage.dae | carriage | barras porta-garfos, garfos em L (haste + curva + lamina com ponta afinada), travas |
| caster/lidar/camera.dae | idem | rodizio com garfo, lidar com janela, camera com lente |

- restricoes do gerador: o robo montado cabe no footprint do Nav2 (x -1.30..1.46, y +-0.505, conferido pelo
  `--preview`); topo e fundo da lamina do garfo = colisao (z +-0.0225), senao o palete pareceria flutuar
- nada de `<material>` do Gazebo nesses links: ele sobrescreveria as cores do .dae
- `package://forklift_bot/meshes/...`: o Gazebo resolve pelo GAZEBO_MODEL_PATH, entao `sim.launch.py` acrescenta a
  pasta `share` do ws (o RViz resolve pelo ament_index)
- ~27 mil triangulos no total; FPS do gzclient ~58 com o robo novo (~62 antes; medida unica, mesma ordem)
- regerar: `python3 scripts/gen_meshes.py meshes [--preview pasta]` (a previa e um PNG em matplotlib)

Revalidado com o visual novo (a camera ve os garfos novos):

| teste | antes | com o visual novo |
|---|---|---|
| ArUco (30 poses) | 30/30, lateral < 1 cm, rumo < 1.5 graus | 30/30, lateral <= 0.9 cm, rumo <= 1.4 graus, 0 falsos positivos |
| encaixe (9 ciclos pegar + guardar) | 9/9, guardar <= 0.8 / 1.1 cm | 9/9, guardar <= 0.6 / 1.3 cm / 0.3 graus, palete empurrado 0.0 cm |

- limitacao ja existente (nao causada pelo visual): com o garfo acima de ~1.38 m o carro passa pela altura da camera
  do mastro; hoje so se usa o garfo a 15 cm, mas guardar nas longarinas (1.45/2.95 m) vai exigir mudar a camera

## Desempenho: solver ODE com 50 iteracoes - VERIFICADO

Sintoma: simulacao lenta (RTF 0.67 com a interface; 0.5-0.6 com RViz + Nav2). Medido pelo /clock:

| configuracao | 100 iteracoes | 50 iteracoes |
|---|---|---|
| mercado, sem interface | 0.83 | 0.98 |
| mercado, com interface (gzclient) | 0.67 | 0.89 |
| mundo de teste pequeno | 0.96 | - |

- causa: a thread de fisica do gzserver saturava um nucleo (94%). Passo de 1 ms (1000 passos/s) x 100 iteracoes do
  solver, com 6 paletes + 6 cargas sempre ativos (allow_auto_disable=false) e contato rigido. O detector ArUco pesa
  pouco (0.83 -> 0.87 sem ele); a interface custa um nucleo e ~0.1-0.2 de RTF
- mudanca: `<iters>` 100 -> 50 (padrao do Gazebo) em gen_market.py e gen_lift_test.py; passo de 1 ms mantido
- revalidado com 50 iteracoes: elevacao 1000 kg (subiu 10.6 cm, escorregou 0.1 cm, inclinacao 0.0 graus) e 500 kg
  (10.6 / 0.0 cm / 0.0 graus); encaixe 9/9 (empurrado 0.0 cm, guardar <= 0.8 / 0.6 cm / 0.5 graus)
- nao retestado: SLAM e Nav2 (nao dependem do solver de contato dos paletes; refazer na missao completa)
- o robo tambem anda devagar de proposito no encaixe (0.12 m/s, 0.06 no fim); acelerar re e giros fica para depois

## Missao completa: Nav2 + encaixe por ArUco - VERIFICADO

`scripts/mission.py`: ordens "palete -> vao" de ponta a ponta. Por ordem: Nav2 ate a aproximacao do palete ->
encaixe pela camera (pega, sobe 15 cm, re) -> Nav2 CARREGADO ate a aproximacao do vao -> encaixe pela etiqueta
(guarda, re). No fim volta para a base. O robo usa so Nav2/AMCL, camera e odometria; a posicao real serve so
para medir (folga real do contorno, erro do AMCL no mesmo instante da TF, trajetoria a 5 Hz em CSV).
`python3 mission.py --check` confere tudo na planta antes (folgas, vao vazio, giro).

Ordens do teste: P3 estoque junto a parede -> drop_2 (salao); P1 doca -> drop_1; P6 salao -> drop_3 (corredor leste).

| rodada | ordens | Nav2 | chegada | AMCL pior | menor folga real | pegar (palete x garfos) | guardar (lateral / prof.) |
|---|---|---|---|---|---|---|---|
| A | 3/3 + base | 7/7, 203 m | <= 11 cm | 19.8 cm | 23 cm | <= 0.4 cm, empurrado 0.0 | <= 0.3 / 0.7 cm |
| B | 3/3 + base | 7/7, 203 m | <= 13 cm | 18.4 cm | 26 cm | <= 0.1 cm, empurrado 0.0 | <= 0.2 / 0.7 cm |

Tempo: ~12.7 min simulados por missao (3 ordens + volta); RTF ~0.95 com Nav2 + camera, sem interface.

Problemas achados pela missao (os testes isolados nao pegavam) e correcoes:

1. **Carga deslizando sozinha sobre o palete** (ate 4.6 cm em 5 min parada; 2.9 cm mesmo com 100 iteracoes). O ArUco
   fica na carga, entao o robo alinhava com a carga e nao com o palete: desalinhamento de 3.2 e 6.5 cm na pegada,
   e um palete "empurrado" sem ninguem encostar. Correcao: palete + carga = um corpo (carga envolta em filme
   stretch), `pallet_models.pallet(..., load_mass, material, marker_id)`; a elevacao continua por fisica. Deriva
   parada: < 0.3 mm em 5 min. Revalidado: elevacao 1000/500 kg (10.6 cm, escorregou 0.0, inclinacao 0.0),
   ArUco 30/30 (lateral <= 0.9 cm), encaixe 9/9 (palete x garfos <= 0.5 cm, guardar <= 0.7 cm).
2. **Vaos de estante livres no mapa.** O lidar (2.1 m) passa entre as longarinas (1.45 e 2.95 m): no mapa a estante
   e so montantes + painel central. Numa rodada o Nav2 passou por dentro da gondola 1 e o robo encalhou no painel.
   Correcao: `scripts/gen_keepout.py` gera `maps/keepout.{pgm,yaml}` (vaos e docas, margem 5 cm, mesma grade do
   mapa) e os costmaps a leem como uma segunda StaticLayer ANTES da inflacao (vira "parede" inflada). O mapa do
   AMCL continua o do SLAM. Duas armadilhas do Nav2 Humble:
   - o KeepoutFilter roda depois da inflacao: a area nao e inflada e o planejador cola o caminho na borda;
   - StaticLayer sobrescreve todas as celulas, inclusive as livres: a mascara APAGOU as paredes do costmap e o
     robo foi planejado contra a divisoria (bateu, as rodas patinaram e o AMCL seguiu a odometria ate 15 m de erro).
     `use_maximum: true` resolve, mas e parametro do COSTMAP (dentro da camada e ignorado). Conferido sondando o
     costmap: paredes 100, vaos 100, corredores livres.
3. **Giro perto da parede.** A aproximacao fixa (1 m) deixava o robo carregado girando a 5 cm da parede no corredor
   leste (4.2 m). Agora a aproximacao (0.3-1.6 m) e a re (1.6-3.0 m) sao escolhidas por alvo para o circulo de giro
   (1.49 m vazio / 1.70 m carregado) ter >= 15 cm de folga contra paredes, montantes e vaos (aviso abaixo disso;
   o P3 junto a parede oeste fica em 10 cm pelo circulo de 360 graus, 21-55 cm medidos). Folga minima: 5 -> 25 cm.
4. **Laco do encaixe** girava a cada mensagem recebida: com mais inscricoes no no, publicava /cmd_vel a centenas de
   Hz e a odometria ficava atrasada na fila. Agora roda a 50 Hz fixos processando toda a fila entre comandos.
5. Medida do AMCL: comparar a TF mais recente com a posicao real mais recente dava ate 1 m de "erro" (a TF pode ter
   ~1 s de atraso). Agora compara com a posicao real do mesmo instante.
6. **Guardar com o robo chegando 16-17 cm fora da linha** (tolerancia do Nav2 10 cm + AMCL): erro de 7 e 13 cm no vao.
   O registro do encaixe mostrou a causa: a lei w = -1.6*rumo - 8*e manda virar ~5x o erro lateral (43 graus para
   17 cm), a etiqueta da longarina sai do quadro (camera +-34 graus), e a linha congela faltando 1.9 m na estimativa
   de longe (15 deteccoes em vez de ~110). Correcao: rumo de referencia limitado a +-17 graus
   (w = -1.6*(rumo - sat(-5*e))); com |e| < 6 cm a lei e a mesma de antes. Estresse (`eval_docking` com erro
   proposital de +-17/20 cm tambem antes de guardar), P6 e P4, 8 ciclos:

   | | antes | rumo limitado |
   |---|---|---|
   | guardar com 17 cm de erro inicial | 10.6 cm (linha congelou faltando 1.90 m, 15 deteccoes) | <= 0.5 cm (congela faltando 0.70 m, 106-119 deteccoes) |
   | pegar com 20 cm de erro inicial | -0.2 cm (rumo ate 37 graus) | <= 0.5 cm (rumo ate 17 graus) |

- limitacoes: so ordens no nivel do chao (garfo a 15 cm); o carro passa pela camera com o garfo acima de ~1.38 m;
  paletes no chao continuam invisiveis ao lidar (a mascara cobre vaos e docas, nao um palete largado no corredor)

## Pegar palete sem ArUco: detector de ML (YOLO-pose) - VERIFICADO

O encaixe por ArUco exige um marcador em cada palete. Para pegar paletes sem marcador, uma rede neural acha os
4 cantos da face de entrada do palete (a face com os vaos dos garfos) e a geometria transforma os cantos em pose.
Guardar continua pela etiqueta ArUco da longarina (endereco do vao, fixo na estante, como em armazens reais).

Pipeline (`scripts/`):

1. **Dataset sintetico** (`gen_pallet_dataset.py`, sobe `sim.launch.py dataset:=true`): 12 paletes estaticos em
   14 cores de carga e 0-1.4 m de altura de carga, em vaos de estante (45%), no chao (40%) ou soltos (15%); robo
   posto a 0.1-5 m da face, lateral N(0, 25 cm), rumo N(0, 6 graus) ou ate +-35 graus. Rotulos pela geometria
   conhecida projetada com a pose real (so no gerador). Visibilidade por uma camera de profundidade
   (`fork_depth`, mesma pose/FOV, so com `dataset:=true`): canto ou trecho da face so conta se a profundidade
   bate (tolerancia 1.5 cm + 0.5%/m). Faces encostadas em painel ou atras de outro palete nao sao rotuladas.
   4000 imagens 800x600 (3428 treino / 572 validacao, 1005 sem palete), 5844 faces; ~0.8 s por imagem.
2. **Treino** (`train_pallet_pose.py`): YOLO11n-pose (2.7 M parametros, pre-treinado no COCO), 1 classe
   `pallet_face`, 4 pontos (BL, BR, TR, TL vistos de fora; espelhamento troca BL<->BR, TL<->TR), 120 epocas,
   imagem 800, ~45 s/epoca na RTX 5060 (8 GB). Pesos: `ml/pallet_pose.pt` (5.7 MB). Validacao: pose mAP50-95 0.989.
3. **Pose pelos cantos** (`pallet_pose.face_pose`): raio de cada canto cruzado com o plano do chao (cantos de
   baixo) ou do tampo a 14 cm (cantos de cima), ajuste 2D por minimos quadrados da reta da face -> centro, rumo da
   normal e largura (checagem: |largura - 1.00 m| <= 15 cm). Precisa de cantos dos dois lados da face.
4. **No ROS** (`pallet_detector.py`, roda no venv `~/ml_venv` com PyTorch/CUDA; o python do ROS fica intacto):
   imagem + TF no instante da imagem -> `/pallet_faces` (PoseArray no odom). Sobe com
   `nav.launch.py ml:=true world:=market_ml.world`.
5. **Encaixe** (`docking.Docker(node, pick_source='ml')`, `mission.py --ml`, `PICK_SOURCE=ml eval_docking.py`):
   mesma lei de controle; a 1a medida escolhe a face a frente do robo virada para ele, as seguintes a deteccao
   mais perto da estimativa (ate 40 cm). A linha congela a 1.30 m da face (os cantos de baixo saem do quadro).
   `market_ml.world` = atacarejo sem marcador nos paletes (`gen_market.py --sem-aruco-paletes`).

Avaliacao do detector (`eval_pallet_pose.py`, imagens fora do treino; erro = estimativa x pose real):

| conjunto | faces achadas | falsas | erro dos cantos p50/p95 | inferencia |
|---|---|---|---|---|
| validacao sintetica (572 imagens) | 847/858 (98.7%) | 15 | 1.0 / 3.2 px | 17 ms |
| paletes originais do atacarejo (300 imagens; cores roxas fora do treino) | 209/209 (100%) | 0 | 0.9 / 2.9 px | 17 ms |

Erro da pose nos paletes originais (p50 / p95):

| distancia | profundidade | lateral | rumo |
|---|---|---|---|
| 2-3 m | 0.2 / 0.6 cm | 0.2 / 0.8 cm | 0.22 / 1.09 graus |
| 3-4 m | 0.2 / 0.5 cm | 0.1 / 0.4 cm | 0.20 / 0.74 graus |
| 4-6 m | 0.2 / 0.7 cm | 0.2 / 0.6 cm | 0.28 / 1.28 graus |
| > 6 m | 0.8 / 1.5 cm | 0.7 / 2.0 cm | 1.01 / 1.84 graus |

186 das 209 faces deram pose (as outras so com um lado da face no quadro). Nada abaixo de 2 m: a camera fica no
mastro, a face mais perto aparece a ~2 m.

No simulador, pegando pelo ML no `market_ml.world`:

| teste | ArUco (market.world) | ML (market_ml.world) |
|---|---|---|
| `eval_docking` (3 paletes x 3 erros iniciais) | 9/9 | 9/9; palete x garfos <= 0.5 cm, empurrado 0.0; guardar <= 1.0 / 0.4 cm |
| missao (3 ordens + base) | 3/3 (rodadas A e B) | 3/3; Nav2 7/7, 203 m; palete x garfos <= 0.3 cm; guardar <= 0.4 cm; 12.3 min |

Detector ao vivo: 8.8 Hz (camera 9.6 Hz), inferencia 26-35 ms com Gazebo + Nav2 na mesma GPU.

Problema achado no teste ao vivo: na 1a rodada o encaixe deu 7/9 (`pallet_4` com +-15 cm: "palete nao visto,
1 e 5 deteccoes"). O modelo achava a face (confianca 0.97) mas o no descartava o quadro: o `/tf` chega a
~100 Hz e o laco principal (`spin_once` + inferencia) tratava UMA mensagem por volta, a fila de TF ficava ~1 s
atrasada e a busca no instante da imagem falhava. Correcao: TF num no e thread proprios. Depois: 120/120 quadros
com face valida nas poses que falhavam, e 9/9 (quadros sem TF: 7 no eval_docking inteiro, 17 na missao).

- limitacoes: treinado e testado SO em imagens sinteticas do Gazebo (iluminacao, textura e ruido de camera real
  nao estao no dataset; numa camera real precisaria de imagens reais ou randomizacao de dominio); so a face de
  entrada (+-x) do palete PBR 1.2 x 1.0 m; so palete apoiado no chao (a pose cruza os raios com z = 0 e z = 14 cm;
  palete num nivel elevado da estante precisaria da altura do nivel); guardar continua dependendo da etiqueta ArUco da longarina.

## Visual do atacarejo (so visual) e testes em paralelo - VERIFICADO

O mundo era caixas cinzas. `scripts/gen_decor.py` (chamado pelo `gen_market.py`; `--sem-decor` gera o mundo antigo
byte a byte) acrescenta uma camada SO VISUAL, sem colisao: piso de concreto polido (textura gerada), faixas
amarelas dos corredores e faixa de pedestres, paredes pintadas, produtos nas estantes por setor (niveis de 1.5 e
3.0 m em todos os vaos, recuados 10 cm para a etiqueta ArUco ficar na frente; no chao so nos vaos que a missao e o
`eval_docking` nao usam), placas com texto (corredores, CAIXAS, ATACAREJO, RECEBIMENTO, ESTOQUE, DOCA 1/2),
caixas de supermercado com operadores e clientes, portas de enrolar e niveladoras nas docas, luminarias.
~103 mil triangulos em `meshes/market/` (malhas COLLADA geradas com as primitivas do `gen_meshes.py`; texturas com
PIL). Fotos: `docs/img/market_*.jpg` (`scripts/snap_views.py` poe uma camera no mundo e fotografa pontos fixos).

Por que nada muda na navegacao: o lidar e do tipo `ray` (usa a COLISAO, nao o visual). Conferido: de lado no
corredor de bebidas ele mede 3.5 m (painel do fundo), nao os ~2.3 m dos produtos. O chao virou um modelo proprio
com a mesma colisao e atrito do `ground_plane` (mu 100 / mu2 50).

Problema achado: **sombras derrubavam o AMCL.** Com `<shadows>true</shadows>` a missao por ML ficou 0/3: o AMCL
parou de publicar `map -> odom` por volta de 40 s simulados e o Nav2 ficou sem localizacao (o robo andou 18 m e
parou). Bissecao com simulacoes em paralelo:

| variante | AMCL |
|---|---|
| mundo sem decoracao, missao ML | 3/3, saudavel |
| decorado com sombras, missao ArUco (sem o detector) | parou (o detector de ML nao era a causa) |
| decorado sem sombras, missao ML | saudavel |

Com sombras a camera do robo renderiza o mapa de sombras dos ~100 mil triangulos a cada quadro; o `gzserver`
engasga e a odometria/TF chega com buracos (o detector de ML tambem perdia TF so nesse mundo; o filtro de mensagens
do AMCL descartava scans "anteriores a todo o cache de TF"). Correcao: `<shadows>false</shadows>` e luz ambiente
0.60. Dentro do galpao a diferenca visual e minima.

Testes em paralelo (`eval_docking` com `DOCK_SCENARIOS` / `DOCK_JSON` + `dock_merge.py`): cada simulacao roda
isolada (porta do Gazebo `GAZEBO_MASTER_URI` e `ROS_DOMAIN_ID` proprios, encerrada so pela propria sessao). O
passo de fisica de 1 ms (validado no levantamento) deixa cada simulacao em ~1x tempo real usando 1 nucleo; com 12
nucleos o ganho vem de rodar varias juntas. Memoria medida: gzserver ~1 GB, detector de ML ~1.6 GB (WSL com 7.9 GB).

Revalidacao no mundo decorado (sem sombras):

| teste | resultado |
|---|---|
| detector de ML nos paletes originais (300 imagens novas) | 209/209 faces; pose p95 <= 0.9 cm e <= 1.6 graus ate 6 m |
| `eval_docking` por ML (3 simulacoes em paralelo) | 9/9; palete x garfos <= 0.8 cm; guardar <= 0.9 / 1.1 cm |
| `eval_docking` por ArUco (3 em paralelo) | 9/9; palete x garfos <= 0.6 cm; guardar <= 0.7 / 1.2 cm |
| missao por ML (sozinha) | 3/3 + base; Nav2 7/7, 203 m; palete x garfos <= 0.1 cm; guardar <= 0.4 cm; 12.4 min |
| missao por ArUco (sozinha) | 3/3 + base; Nav2 7/7; palete x garfos <= 0.3 cm; guardar <= 0.2 cm; 12.7 min |
| RTF sem interface | 0.98 (ArUco), 0.93 (com o detector); camera do garfo 7.3 Hz (era 9.6) |
| bateria: 18 encaixes + 2 missoes | 36 min com `par_tests.sh` (sequencial ~75 min) |

Os detectores (ArUco e ML) tambem enxergam os paletes de decoracao: os das prateleiras de 1.5 m viram "faces" de
>4 m a 10 m quando projetadas no chao e o filtro de largura (1.00 +- 0.15 m) descarta; os de 3.0 m ficam acima da
camera (raio nao cruza o chao); os do chao de vaos vizinhos estao a >= 1.15 m de lado e o encaixe escolhe a face
mais perto do eixo do robo.

- **AMCL fragil sob carga (aberto):** com 3 missoes em paralelo (ou com sombras) o AMCL do Humble passa a descartar
  scans ("anteriores a todo o cache de TF") e, a partir de um ponto, para de vez de publicar `map -> odom`; o lidar e
  a odometria continuam chegando em dia e o processo nao cai (uma thread do container fica em ~75% de CPU). Causa
  exata nao encontrada (sem gdb/perf no WSL). Mitigacao: `par_tests.sh` roda no maximo 1 missao por vez. No robo
  real o computador e dedicado, mas um vigia que reinicializa a localizacao seria o proximo passo.
- **1 batida no `drop_3` (aberto):** numa missao por ML rodando junto com 2 encaixes, o robo carregado passou ~4 m do
  destino no corredor leste (4.2 m) e encostou num montante da `row3` (o erro do AMCL era < 10 cm antes da batida;
  o laco de controle nao perdeu taxa). Nao se repetiu sozinho (3/3). Investigar exige registrar o `/plan`.
- limitacoes: sem sombras; produtos e pessoas sao blocos simples (low-poly); o gerador de dataset do ML ainda nao
  evita os vaos com produto no chao (`gen_decor.GROUND_FILLED`) -- retreinar no mundo decorado exige isso.

## Seguranca de pessoas: lidars baixos + monitor de seguranca - VERIFICADO

Antes nada protegia pessoas: o lidar do mapa fica a 2.1 m (ve paredes, nao pernas) e o encaixe andava sem olhar
obstaculos. Agora:

- **3 lidars de seguranca a 8 cm do chao** (`urdf`, macro `safety_lidar`, 360 raios, 10 Hz, ate 8 m): dois nos
  cantos da frente (x 0.42, y +-0.52; 270 graus cada) e um atras (x -1.33; 180 graus). A 8 cm o plano passa ACIMA
  dos garfos abaixados (topo 5.5 cm) e ABAIXO do palete carregado (fundo 10.6 cm): veem pes e pernas, paletes no
  chao e montantes, inclusive por baixo da carga. Os da frente ficam a frente da placa do carro porta-garfos.
- **`scripts/safety_monitor.py`** entre TODO comando de velocidade e as rodas (`/cmd_vel` -> `/cmd_vel_safe`;
  o acionamento das rodas so ouve `/cmd_vel_safe`). Campos que mudam com a velocidade, como num scanner de
  seguranca industrial:
  - simula a trajetoria do comando (frente, re ou giro) por ate 2 s e acha quando o contorno encostaria num ponto;
    andando para frente so contam pontos a frente do eixo, de re so os de tras;
  - para se a distancia ate o contato <= v^2/(2a) + v*t + 10 cm (a = 0.4 m/s^2, t = 0.35 s), reduz abaixo do
    dobro disso; giro no lugar para se o contato e em menos de 1 s;
  - campo de alerta: alguem ate 2.5 m a frente na faixa do robo (+-0.8 m) -> no maximo 0.3 m/s;
  - lidar sem dados ha 0.5 s -> para (falha segura); publica `/safety/state` (livre/reduzindo/parado/sem_sensor).
- **Muting no encaixe**: os garfos entram NO palete e o painel da estante fica logo atras; o `docking.py` publica
  em `/safety/mute` a area do palete-alvo (pegar) ou do vao (guardar) e so ela e ignorada (expira em 30 s se o
  encaixe morrer). O encaixe desconta dos prazos o tempo segurado e desiste depois de 60 s seguidos parado.
- Descartado: `nav2_collision_monitor` (Humble) usa zonas fixas: pararia na aproximacao final do palete (alvos a
  0.3 m), no proprio palete do encaixe e no proprio chassi que os lidars veem dos lados.

Teste com uma "pessoa" (cilindro de 1.7 m com colisao, `scripts/safety_test.py`; folga = pessoa x corpo+garfos):

| cenario | folga minima | comportamento |
|---|---|---|
| pessoa parada no corredor, robo a 0.6 m/s | 87.3 cm | reduziu, parou, retomou quando ela saiu |
| pessoa cruzando a 1.2 m/s (garfos a 1.6 m da linha dela) | 64.5 cm | parou 0.5 s e seguiu |
| pessoa entre as pontas dos garfos e o palete no encaixe | 19.0 cm | parou a 0.12 m/s, retomou, pegou com erro 0.0 cm |
| pessoa 0.8 m atras durante a re | 20.4 cm | parou, retomou quando ela saiu |

Erros que os testes pegaram (sem eles a "seguranca" so existia no papel):

1. **O robo ignorava o monitor.** O plugin de rodas do ROS 2 (`gazebo_ros_diff_drive`) ignora `<command_topic>`
   (e do ROS 1); o topico se troca com `<ros><remapping>cmd_vel:=cmd_vel_safe</remapping></ros>`. Os primeiros
   testes rodaram sem seguranca (contato de -8.7 cm, identico em dois cenarios: a geometria exata da pessoa
   encostando nas pontas dos garfos). Conferido com `ros2 topic info -v`: so o monitor le `/cmd_vel`, so as rodas
   leem `/cmd_vel_safe`.
2. **Ponto cego nos garfos.** O filtro "pontos do proprio robo" usava o contorno inteiro (ate 1.60 m): uma pessoa
   na regiao dos garfos era tratada como robo. Agora so a regiao do chassi/rodas/mastro (x -1.36 a 0.44).
3. **Sombra da placa do carro.** Com os lidars em x 0.24 (atras da placa de 0.90 m), a placa abaixada bloqueava o
   centro a frente: a pessoa sumia a menos de ~2.5 m. Lidars movidos para x 0.42, a frente da placa.
4. **Re bloqueada para sempre** depois de pegar: o contorno (ate 1.60 m) ja tocava o painel da estante; o teste de
   contato agora e direcional e o encaixe desiste depois de 60 s parado.
5. **Paradas falsas na regressao** (encaixe 8/9, missao ML 0/3): o retangulo do Nav2 (ate 1.60 m, largura toda)
   "batia" nos montantes do vao ao corrigir o rumo e num palete logo a frente das pontas ao girar. Agora o contorno
   e o real -- corpo + garfos (ate 1.46 m, +-0.35) ou, com garfo > 5 cm, a carga (ate 1.57 m, +-0.55), que passa a
   contar como parte do robo -- e o muting ao guardar cobre os montantes (+-0.80 m). Depois de uma falha de encaixe
   a missao recua 1.5 m antes da proxima ordem (nao gira com os garfos no palete).
6. **Guardar com 4-11 cm de erro sob carga**: com a maquina carregada (cena decorada + lidars + simulacoes em
   paralelo) o laco do encaixe rodava a ~14 Hz e a etiqueta tinha buracos de > 1 s entre deteccoes; a regra "1 s
   sem deteccao congela a linha" congelava a 1.5-2 m na estimativa de longe. Agora 3 s (sem deteccao a linha nao
   muda de qualquer jeito; congelar cedo so impedia as correcoes de perto). O monitor tambem ficou mais leve
   (reusa a decisao por 50 ms com o mesmo comando; simula so os pontos ao alcance).
7. **AMCL parando de vez com a missao sozinha** (mais 3 lidars simulados = mais carga): `localization_watchdog.py`
   ve map->odom parada ha > 3 s com o lidar em dia, faz RESET + STARTUP na localizacao e publica /initialpose com a
   ultima map->odom boa x odometria atual; a missao repete o trecho do Nav2 se ele falhou durante uma recuperacao.
   Testado derrubando o AMCL de proposito (PAUSE): detectou em 3.4 s, reiniciou e o map->odom voltou.

Validacao com a camada de seguranca (mundo decorado, sem sombras, 2026-11-28):

| teste | resultado |
|---|---|
| `eval_docking` por ML (3 simulacoes em paralelo) | 9/9; palete x garfos <= 0.7 cm; guardar <= 0.7 / 0.6 cm |
| `eval_docking` por ArUco (3 em paralelo) | 9/9; palete x garfos <= 0.5 cm; guardar <= 0.4 / 0.8 cm |
| pessoa (parada / travessia / encaixe / re) | folga 72 / 58 / 19 / 20 cm, sempre parou e retomou |
| missoes SOZINHAS (4 por ML, 3 por ArUco) | 7/7 com 3/3 + base; 0 paradas da seguranca; 0 acoes do vigia |
| missoes dentro do `par_tests` (junto de outras simulacoes ou do `health_probe`) | 1 de 4 com 3/3 |

As falhas so apareceram com outras simulacoes ou o `health_probe` (assinante Python de todo o /tf) rodando junto:
o AMCL travou (o vigia reiniciou 6 vezes numa rodada, mas o erro chegou a 164 cm e a missao falhou) e a re
carregada depois de pegar o `pallet_3` parou centenas de vezes por pontos ~20 cm atras do canto traseiro (trecho com
folga de giro de 10 cm). Nao consegui separar as duas causas. Por isso o `par_tests.sh` agora roda as missoes
SOZINHAS, depois dos encaixes, e o `health_probe` so com `HEALTH=1`. Um bug do vigia apareceu nessas rodadas
(a resposta do RESET nao chegou e ele ficou "ocupado" para sempre): agora libera em 20 s e tenta de novo.

- limitacoes (o que falta para uso real): nada aqui e certificado. A ISO 3691-4 (veiculos industriais sem
  condutor) exige scanners de seguranca certificados, controlador de seguranca separado do software (PL d),
  botao de emergencia, para-choques e sinalizacao; o monitor roda em Python no mesmo computador que o resto.
  O plano de 8 cm nao ve o que esta suspenso entre 0.1 e 2.1 m (ex.: carga saindo de uma prateleira); nao ha
  campo lateral para pessoas encostando no robo parado. NAO testado com o Nav2: com alguem parado no caminho o
  robo fica parado (seguro), mas o verificador de progresso do Nav2 (10 s) deve acionar as recuperacoes e o
  trecho pode falhar; os testes com pessoa usaram comandos diretos e o encaixe.

## Teste de fisica do levantamento (escala reduzida, substituido pela secao acima)
Resultado final (mu=0.5 garfo/palete, carga 2 kg solta): palete sobe 7.2 cm (garfo 10 cm - 2.7 cm de folga ate o tampo),
escorregamento no transporte (re 0.5 m + giro 90 + frente 0.5 m) = 0.2 cm, carga nao cai, inclinacao max do robo 0.1 grau.

Causa do escorregamento inicial: AUTO-DISABLE do ODE. Corpos parados alguns segundos sao "congelados" e nao acompanham
o garfo (o palete chegou a ficar flutuando no ar). Correcao: <allow_auto_disable>false</allow_auto_disable> no palete e na carga.
Descartados por medicao: vibracao do garfo (0.55 mm), atrito baixo (mu 2.0 nao resolvia), inclinacao do garfo (0.01 grau).
Motor DART: o robo nao andou (causa nao investigada). Mastro inclinado: mast_tilt existe no URDF, hoje 0.0.
Toda carga/palete em mundos futuros precisa de allow_auto_disable=false.


## Armazem de testes + lidar (escala reduzida, substituido)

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

## Atacarejo 20 x 15 m (escala reduzida, substituido)

Mundo principal da demonstracao: `worlds/market.world`, GERADO por `scripts/gen_market.py`
(planta em `docs/img/market_plan.png`, gerada pelo mesmo script com `--png`).
- Zonas: recebimento (2 docas, base da empilhadeira), estoque (4 estantes), salao de vendas
  (gondolas com cortes em posicoes diferentes, 4 caixas, camara fria, estante porta-palete).
- Divisoria em x = -2.5 com 2 passagens de ~1.85 m.
- 5 paletes com carga: P1/P2 nas docas, P3/P4 no estoque, P5 na estante do salao.
  Pontos de entrega drop_1..3 nas pontas das gondolas.
- Escala ~1:3.5 -> corredores largos (1.6 a 2.4 m) para a empilhadeira girar com palete.
- Regra do lidar: obstaculo fixo precisa ter >= 0.8 m (lidar a 0.59 m). Os caixas tem altura
  exagerada por isso. Paletes continuam invisiveis (fora do mapa estatico, de proposito).
- Gondolas com cortes diferentes para evitar corredores identicos (aliasing do SLAM).

Launch generico: `ros2 launch forklift_bot sim.launch.py [world:=market.world] [gui:=false] [x:= y:= yaw:=]`
(padrao: atacarejo, base em (-5.0, 5.5)). `warehouse.launch.py` virou atalho para o armazem pequeno.

Verificacao (`scripts/check_market.py`: compara cada raio do lidar com ray casting 2D da planta):
- 335 raios comparados, 100% dentro de 5 cm (mediana 0.6 cm, pior 3.4 cm), 0 faltando, 0 fantasmas
- paletes/cargas parados: 1.1 mm; fator de tempo real 1.00 (/clock); controladores do garfo ativos

## Mapa do atacarejo com SLAM (escala reduzida, substituido)

Arquivos: `maps/market.pgm` + `maps/market.yaml` (5 cm/celula, 20.0 x 15.0 m).
Comparacao com a planta: `docs/img/market_map_vs_plan.png`.

Como foi feito:
- `ros2 launch forklift_bot slam.launch.py gui:=false` (sim + slam_toolbox online async, `config/slam_params.yaml`)
- `scripts/map_route.py`: faz o papel do OPERADOR que dirige durante o mapeamento (26 pontos, 123 m,
  0.2 m/s, giros a 0.4 rad/s). Usa a posicao real SO para dirigir; o mapa vem so de /scan + /odom.
  Rota conferida antes contra a planta: folga minima 16 cm, inclusive girando.
- `ros2 run nav2_map_server map_saver_cli -f maps/market --ros-args -p use_sim_time:=true`
- `scripts/eval_map.py maps/market.yaml saida.png`: compara cada celula ocupada com a planta real.

Problema encontrado e corrigido (bom para o relatorio):
- 1a tentativa (loop_search_maximum_distance = 4.0 m): mapa ERRADO, estantes duplicadas ~6 m ao norte,
  precisao 28%, mapa com 22.6 x 21.2 m. O log mostrou otimizacoes do grafo justamente quando o robo
  entrava em corredores do estoque que nunca tinha visitado: FECHAMENTO DE LACO FALSO. Os corredores
  sao identicos e ficam a 2.2 m um do outro, dentro do raio de busca de 4 m (aliasing perceptivo).
- Correcao (um unico parametro): loop_search_maximum_distance = 1.5 m (< 2.2 m entre corredores).
  Justificativa: a odometria erra so ~0.5%, entao nao e preciso procurar laco tao longe.
- 2a tentativa: erro do SLAM vs posicao real <= 4 cm na rota inteira (medio 1 cm), sem saltos;
  5 otimizacoes de laco (todas legitimas); 0 paletes empurrados.

Resultado (2a tentativa):
- precisao: 100% das celulas ocupadas a ate 10 cm de obstaculo real (mediana 0 cm, p95 5.5 cm, pior 8 cm)
- fantasmas (> 25 cm): 0 celulas
- cobertura: 91% do contorno visivel aparece no mapa (faltam faces pouco vistas, p.ex. atras dos caixas)
- Limitacao: uma unica rodada; paletes nao aparecem no mapa (abaixo do lidar), como planejado.

## Nav2 + AMCL no mapa salvo (escala reduzida, substituido)

`ros2 launch forklift_bot nav.launch.py [gui:=false]` = sim + nav2_bringup (map_server + AMCL + navegacao).
Parametros: `config/nav2_params.yaml`, GERADO por `scripts/gen_nav2_params.py` a partir do padrao do
Nav2 Humble; o script lista cada ajuste e o motivo. Principais:
- contorno retangular -0.31..+0.48 m (garfos incluidos) x +-0.18 m, no lugar de robot_radius
- base_footprint como frame do robo (o padrao usa base_link)
- Regulated Pure Pursuit no lugar do DWB: gira no lugar e segue suave; sem re (re so no encaixe)
- 0.22 m/s, 0.6 rad/s; tolerancia de chegada 10 cm / 0.15 rad
- AMCL: lidar 8 m, alphas 0.1 (odometria boa), pose inicial na base (= origem do mapa)
- inflacao 0.6 m, fator 4: prefere o meio do corredor

Teste `scripts/eval_nav.py` (5 destinos da operacao, medidos contra a posicao real):

| destino | tempo | percurso | chegada (real) | erro AMCL |
|---|---|---|---|---|
| doca 1, frente do P1 | 28 s | 3.5 m | 4 cm, -6 graus | 11.0 cm |
| estoque, frente do P3 | 58 s | 9.7 m | 11 cm, +8 graus | 3.9 cm |
| ponta da gondola 2 | 66 s | 11.2 m | 7 cm, -11 graus | 3.8 cm |
| estante leste, frente do P5 | 66 s | 11.7 m | 5 cm, +8 graus | 9.8 cm |
| volta para a base | 88 s | 15.4 m | 5 cm, +7 graus | 8.3 cm |

- 5/5 destinos; maior erro do AMCL nas rotas 12.8 cm; rumo do AMCL erra 2-4 graus
- menor folga real contorno-obstaculo 10 cm (na propria pose de pre-encaixe do P3, como planejado)
- 0 paletes empurrados
- CONCLUSAO: suficiente para navegar; INSUFICIENTE para encaixar o garfo (folga ~2.5 cm/lado;
  4 graus de rumo = ~3 cm na ponta do garfo). O encaixe precisa de sensor proprio (proxima etapa).
- Limitacoes: uma rodada; sem janela; aviso "planner loop missed rate" (CPU), inofensivo.

## Demo ao vivo com interface (Gazebo + RViz) - VERIFICADO (numeros da escala reduzida; GPU continua valendo)

`ros2 launch forklift_bot nav.launch.py` agora abre tambem o RViz (config padrao do Nav2, sim time);
`rviz:=false` para testes sem janela. No RViz, "Nav2 Goal" manda a empilhadeira para o ponto clicado.
- Volta de 5 destinos com janelas: 5/5, chegada 3-9 cm (mesmo resultado do teste sem janelas).
- GPU: o WSL usa a RTX 5060 via D3D12 (OpenGL 4.2). Gazebo na GPU = 41 FPS e ~50-90% de CPU;
  forcando software (LIBGL_ALWAYS_SOFTWARE=1) eram 3-4 FPS e ~450% de CPU. Nao forcar software.
- Erro do RViz "indexed_8bit_image ... GLSL link" aparece tambem na GPU, mas mapa e costmap
  sao desenhados normalmente: inofensivo.
- EM ABERTO: com Gazebo + RViz + Nav2 o fator de tempo real cai para ~0.5 (thread de fisica ~90%
  de um nucleo); sem janelas era 1.00. Causa nao verificada. Nao afeta os resultados (tudo em
  tempo simulado), so deixa a demo em camera lenta. Nao aumentar o passo da fisica (1 ms validado
  no teste de levantamento).
