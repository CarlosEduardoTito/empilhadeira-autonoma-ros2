#!/bin/bash
# Uma simulacao isolada (rode com setsid): porta do Gazebo e ROS_DOMAIN_ID proprios; no fim encerra so a propria sessao.
# Uso: setsid bash run_shard.sh K TIPO SAIDA [args]   (normalmente chamado por par_tests.sh)
#   TIPO dock  : sim.launch + eval_docking  (args: aruco|ml PALETES)
#   TIPO mission: nav.launch + mission.py   (args: aruco|ml)
K=$1; KIND=$2; OUT=$3; shift 3
SID=$$
export GAZEBO_MASTER_URI=http://localhost:$((11400 + K)) ROS_DOMAIN_ID=$((60 + K))
source /usr/share/gazebo/setup.sh; export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MASTER_URI=http://localhost:$((11400 + K))
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash
P=~/ros2_ws/src/forklift_bot
mkdir -p $OUT
tag=${KIND}_$K
cleanup() {
  pkill -INT -s $SID -f "ros2 launch" 2>/dev/null; sleep 5
  pkill -9 -s $SID -x gzserver 2>/dev/null
  # o nome do processo e cortado em 15 caracteres (robot_state_pub...): mata por argumento, so na propria sessao
  pkill -9 -s $SID -f "ros-args|aruco_detector|pallet_detector|safety_monitor|health_probe|ros2 launch" 2>/dev/null
}
trap cleanup EXIT
if [ "$KIND" = dock ]; then
  SRC=$1; PALS=$2
  echo $SRC > $OUT/src_$tag
  WORLD=market.world; [ "$SRC" = ml ] && WORLD=market_ml.world
  [ -n "$SHARD_WORLD" ] && WORLD=$SHARD_WORLD
  ros2 launch forklift_bot sim.launch.py gui:=false world:=$WORLD > $OUT/sim_$tag.log 2>&1 &
  for i in $(seq 1 120); do grep -q "activated.*fork_controller" $OUT/sim_$tag.log && break; sleep 2; done
  if [ "$SRC" = ml ]; then
    ~/ml_venv/bin/python ~/ros2_ws/install/forklift_bot/lib/forklift_bot/pallet_detector.py \
      --weights ~/ros2_ws/install/forklift_bot/share/forklift_bot/ml/pallet_pose.pt > $OUT/detector_$tag.log 2>&1 &
    for i in $(seq 1 90); do grep -q "pronto" $OUT/detector_$tag.log && break; sleep 2; done
  fi
  sleep 5
  echo "[$tag] encaixe $SRC $PALS comecou $(date +%T)"
  PICK_SOURCE=$SRC DOCK_SCENARIOS=$PALS DOCK_JSON=$OUT/$tag.json timeout 3000 python3 $P/scripts/eval_docking.py \
    > $OUT/eval_$tag.txt 2>&1
  grep -E "^\[" $OUT/eval_$tag.txt | sed "s/^/[$tag] /"
elif [ "$KIND" = mission ]; then
  SRC=$1
  WORLD=market.world; ML=false; FLAG=; [ "$SRC" = ml ] && { WORLD=market_ml.world; ML=true; FLAG=--ml; }
  [ -n "$SHARD_WORLD" ] && WORLD=$SHARD_WORLD
  ros2 launch forklift_bot nav.launch.py gui:=false rviz:=false ml:=$ML world:=$WORLD > $OUT/nav_$tag.log 2>&1 &
  for i in $(seq 1 150); do
    grep -q "Managed nodes are active" $OUT/nav_$tag.log && grep -q "activated.*fork_controller" $OUT/nav_$tag.log && \
      { [ "$ML" = false ] || grep -q "detector de palete pronto" $OUT/nav_$tag.log; } && break
    sleep 2
  done
  sleep 5
  mkdir -p $OUT/trace_$tag
  [ -n "$HEALTH" ] && python3 $P/scripts/health_probe.py > $OUT/health_$tag.log 2>&1 &   # so com HEALTH=1
  echo "[$tag] missao $SRC ($WORLD) comecou $(date +%T) mission_$K"
  MISSION_TRACE=$OUT/trace_$tag timeout 4000 python3 $P/scripts/mission.py $FLAG > $OUT/mission_$tag.txt 2>&1
  grep -A5 "RESUMO" $OUT/mission_$tag.txt | sed "s/^/[$tag] /"
fi
echo "[$tag] fim $(date +%T)"
