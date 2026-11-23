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

