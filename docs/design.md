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

## Atacarejo 20 x 15 m - VERIFICADO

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

## Mapa do atacarejo com SLAM - VERIFICADO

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
