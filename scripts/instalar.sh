#!/bin/bash
# Instala tudo do zero num Ubuntu 22.04 (nativo ou WSL2): ROS 2 Humble, Gazebo 11, Nav2, ros2_control,
# compila este pacote e cria o venv do detector de ML (PyTorch para GPU NVIDIA se houver, senao para CPU).
# Uso (o repositorio ja clonado em ~/ros2_ws/src/forklift_bot):
#   bash ~/ros2_ws/src/forklift_bot/scripts/instalar.sh
# Pede a senha do sudo. Baixa uns 3-4 GB. Pode rodar de novo: o que ja estiver instalado e pulado.
set -e
WS=~/ros2_ws
PKG=$WS/src/forklift_bot
passo() { echo; echo "===== $* ====="; }

[ "$(. /etc/os-release && echo "$VERSION_CODENAME")" = jammy ] || { echo "Precisa de Ubuntu 22.04 (jammy)."; exit 1; }
[ -f $PKG/package.xml ] || { echo "Clone o repositorio em $PKG antes (ver README)."; exit 1; }

passo "1/6 repositorio do ROS 2"
sudo apt-get update
sudo apt-get install -y software-properties-common curl git
sudo add-apt-repository -y universe
if ! ls /etc/apt/sources.list.d/ | grep -q ros2; then
  # metodo oficial atual (pacote ros2-apt-source); se falhar, chave + lista como antes
  V=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F tag_name | awk -F'"' '{print $4}')
  if [ -n "$V" ] && curl -fL -o /tmp/ros2-apt-source.deb \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$V/ros2-apt-source_$V.jammy_all.deb"; then
    sudo dpkg -i /tmp/ros2-apt-source.deb
  else
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
      | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
  fi
fi

passo "2/6 ROS 2 Humble, Gazebo 11, Nav2, ros2_control (a parte mais demorada)"
sudo apt-get update
sudo apt-get upgrade -y    # inclui tf2/tf2_ros novos (a 0.25.23 tem um deadlock, ver README)
sudo apt-get install -y \
  ros-humble-desktop ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control ros-humble-ros2-controllers \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox ros-humble-xacro ros-humble-cv-bridge \
  ros-humble-teleop-twist-keyboard python3-opencv python3-yaml python3-colcon-common-extensions python3-venv python3-pip
dpkg-query -W ros-humble-tf2 ros-humble-tf2-ros

passo "3/6 compila o pacote"
source /opt/ros/humble/setup.bash
cd $WS && colcon build --packages-select forklift_bot

passo "4/6 venv do detector de ML"
[ -x ~/ml_venv/bin/python ] || python3 -m venv ~/ml_venv
~/ml_venv/bin/pip install --upgrade pip
if command -v nvidia-smi > /dev/null && nvidia-smi > /dev/null 2>&1; then
  echo "GPU NVIDIA encontrada: PyTorch com CUDA"; IDX=https://download.pytorch.org/whl/cu128
else
  echo "Sem GPU NVIDIA: PyTorch para CPU (o detector fica mais lento, mas funciona)"; IDX=https://download.pytorch.org/whl/cpu
fi
~/ml_venv/bin/pip install torch==2.11.0 torchvision==0.26.0 --index-url $IDX
~/ml_venv/bin/pip install ultralytics==8.4.220 numpy==2.2.6

passo "5/6 terminal ja com o ROS carregado"
for L in "source /opt/ros/humble/setup.bash" "source $WS/install/setup.bash"; do
  grep -qxF "$L" ~/.bashrc || echo "$L" >> ~/.bashrc
done

passo "6/6 conferencia"
source $WS/install/setup.bash
python3 $PKG/scripts/mission.py --check 2>&1 | tail -2
~/ml_venv/bin/python -c "import torch, ultralytics; print('torch', torch.__version__, '| GPU:', torch.cuda.is_available(), '| ultralytics', ultralytics.__version__)"
echo
echo "Pronto. Abra um terminal novo e rode:"
echo "  ros2 launch forklift_bot nav.launch.py ml:=true world:=market_ml_mercearia.world"
echo "e, em outro terminal, depois que o Gazebo e o RViz abrirem:"
echo "  python3 $PKG/scripts/mission.py --ml --mercearia"
