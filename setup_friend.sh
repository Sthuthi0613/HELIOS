#!/bin/bash
set -e
sudo apt update && sudo apt install -y software-properties-common curl mesa-utils
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-tf2-ros python3-colcon-common-extensions python3-numpy
tar xzf ~/HELIOS_share.tar.gz -C ~
source /opt/ros/jazzy/setup.bash
cd ~/helios_ws && colcon build
grep -q helios_ws ~/.bashrc || echo 'source /opt/ros/jazzy/setup.bash; source ~/helios_ws/install/setup.bash' >> ~/.bashrc
grep -q MESA_D3D12 ~/.bashrc || echo 'export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA' >> ~/.bashrc
chmod +x ~/run_all.sh ~/run_fast.sh ~/run_helios.sh 2>/dev/null || true
echo "SETUP DONE. Close and reopen the terminal, then run: ~/run_all.sh"
