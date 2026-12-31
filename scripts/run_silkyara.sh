#!/bin/bash
pkill -9 -f "[g]z sim|[r]uby.*gz|[r]os_gz_bridge|[r]os2 launch|[s]warm_node|[s]tatic_transform|[r]viz2"
source /opt/ros/jazzy/setup.bash
ros2 daemon stop; sleep 2; ros2 daemon start; sleep 2
source ~/helios_ws/install/setup.bash
export GZ_SIM_RESOURCE_PATH=~/HELIOS/models
[ -f ~/HELIOS/alerts.log ] && mv ~/HELIOS/alerts.log ~/HELIOS/alerts_old_$(date +%H%M).log
ros2 launch ~/HELIOS/swarm_silkyara.launch.py > ~/helios_run5.log 2>&1 &
echo "Gazebo + 4 robots starting... RViz opens in 30 s. Live alerts below (Ctrl+C stops everything)."
sleep 30
rviz2 -d ~/HELIOS/helios_swarm.rviz > /dev/null 2>&1 &
trap 'pkill -9 -f "[g]z sim|[r]uby.*gz|[r]os_gz_bridge|[r]os2 launch|[s]warm_node|[s]tatic_transform|[r]viz2"' EXIT
tail -F ~/HELIOS/alerts.log
