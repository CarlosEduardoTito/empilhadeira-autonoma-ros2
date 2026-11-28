#!/bin/bash
# Bateria de validacao em paralelo: cada item e uma simulacao isolada (run_shard.sh), com porta do Gazebo e
# ROS_DOMAIN_ID proprios. Sobe uma nova simulacao enquanto a memoria estimada couber em MEM_MB (padrao 6500).
# Uso: par_tests.sh [itens...]   itens: dock:aruco dock:ml mission:aruco mission:ml   (padrao: os 4)
#   dock:X vira 3 simulacoes (1 palete cada); o resumo do encaixe e juntado com dock_merge.py
# Missao (Nav2 + AMCL) roda SOZINHA, depois de todos os encaixes: junto com outras simulacoes o AMCL travou e a re
# carregada parou varias vezes; sozinhas, 7/7 missoes 3/3 (ver design.md). Encaixes rodam em paralelo.
S=$(dirname "$(readlink -f "$0")")
OUT=~/forklift_out/par_$(date +%Y%m%d_%H%M%S); mkdir -p $OUT; echo "saida em $OUT"
ITEMS=${*:-dock:ml dock:aruco mission:ml mission:aruco}
BUDGET=${MEM_MB:-6500}
declare -A MEM=([dock:aruco]=1300 [dock:ml]=2900 [mission:aruco]=1700 [mission:ml]=3200)   # medido (RSS)
JOBS=()   # "kind src arg mem"
for it in $ITEMS; do
  kind=${it%%:*}; src=${it#*:}
  if [ "$kind" = dock ]; then
    for pal in pallet_6 pallet_3 pallet_4; do JOBS+=("dock $src $pal ${MEM[$it]}"); done
  else
    JOBS+=("mission $src - ${MEM[$it]}")
  fi
done
declare -A RUN    # pid -> mem
declare -A KINDOF # pid -> dock|mission
K=0; used=0; T0=$(date +%s)
for job in "${JOBS[@]}"; do
  read kind src arg mem <<< "$job"
  while true; do   # espera caber na memoria (e no maximo 1 missao por vez)
    nmis=0
    for p in "${!RUN[@]}"; do
      if kill -0 $p 2>/dev/null; then [ "${KINDOF[$p]}" = mission ] && nmis=$((nmis + 1))
      else used=$((used - RUN[$p])); unset RUN[$p] KINDOF[$p]; fi
    done
    { [ $((used + mem)) -le $BUDGET ] || [ ${#RUN[@]} -eq 0 ]; } && { [ "$kind" = dock ] || [ ${#RUN[@]} -eq 0 ]; } && break
    sleep 5
  done
  if [ "$kind" = dock ]; then setsid bash $S/run_shard.sh $K dock $OUT $src $arg &
  else setsid bash $S/run_shard.sh $K mission $OUT $src & fi
  RUN[$!]=$mem; KINDOF[$!]=$kind; used=$((used + mem)); K=$((K + 1))
  echo "subiu #$K $kind $src $arg (memoria estimada em uso $used MB) $(date +%T)"
  sleep 8
done
wait
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash
python3 - $OUT $S <<'PY'
import glob, os, re, subprocess, sys
out, scripts = sys.argv[1], sys.argv[2]
groups = {}
for log in sorted(glob.glob(f'{out}/sim_dock_*.log')):
    k = re.search(r'sim_dock_(\d+)', log).group(1)
    src = open(f'{out}/src_dock_{k}').read().strip() if os.path.exists(f'{out}/src_dock_{k}') else '?'
    j = f'{out}/dock_{k}.json'
    groups.setdefault(src, []).append(j if os.path.exists(j) else None)
for src, js in groups.items():
    ok = [j for j in js if j]
    print(f'\n######## ENCAIXE {src.upper()}: {len(ok)}/{len(js)} partes terminaram ########', flush=True)
    if ok:
        subprocess.run(['python3', os.path.join(scripts, 'dock_merge.py'), *ok])
for m in sorted(glob.glob(f'{out}/mission_mission_*.txt')):
    txt = open(m, errors='ignore').read()
    src = 'ML' if 'pegar por: ml' in txt else 'ARUCO'
    print(f'\n######## MISSAO {src} ########')
    print(txt[txt.find('===== RESUMO'):] if 'RESUMO' in txt else txt[-1500:])
PY
echo "BATERIA FIM $(date +%T) ($(( ($(date +%s) - T0) / 60 )) min)"
