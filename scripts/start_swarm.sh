#!/usr/bin/env bash
set -e
pkill -9 -f "usv_mappo_swarm|swarm_dashboard_bridge|mappo_node|debris_vision_node|pickup_node|network_filter|swarm_master_node" 2>/dev/null || true
fuser -k 8080/tcp 2>/dev/null || true
sleep 1

source /opt/ros/humble/setup.bash
source /home/shahid/lotusim_ws/install/setup.bash
source /home/shahid/LOTUSim-generic-scenario/install/setup.bash

exec ros2 launch usv_mappo_swarm swarm_launch.py \
  packet_loss_rate:=0.15 delay_min_ms:=100.0 delay_max_ms:=600.0 max_capacity_items:=4
