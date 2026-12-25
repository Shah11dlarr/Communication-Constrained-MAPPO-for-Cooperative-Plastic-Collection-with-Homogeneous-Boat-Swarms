#!/usr/bin/env bash
set -e

echo "=== 1. Cleaning all old WSL & Unity processes ==="
pkill -9 -f "gz sim" 2>/dev/null || true
pkill -9 -f "default_server_endpoint" 2>/dev/null || true
pkill -9 -f "usv_mappo_swarm|swarm_dashboard_bridge|mappo_node|debris_vision_node|pickup_node|network_filter|swarm_master_node" 2>/dev/null || true
fuser -k 8080/tcp 10000/tcp 2>/dev/null || true
taskkill.exe /IM lotusim_scenario.exe /F 2>/dev/null || true
sleep 2

echo "=== 2. Loading LOTUSim + ROS 2 Environment ==="
export LOTUSIM_SCENARIOS_PATH="/home/shahid/lotusim_ws/src/LOTUSim/assets/scenarios"
export LOTUSIM_MODELS_PATH="/home/shahid/lotusim_ws/src/LOTUSim/assets/models"
export GZ_SIM_SYSTEM_PLUGIN_PATH="/home/shahid/lotusim_ws/install/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH}"
export LD_LIBRARY_PATH="/home/shahid/lotusim_ws/install/lib:${LD_LIBRARY_PATH}"
export GZ_SIM_RESOURCE_PATH="/home/shahid/lotusim_ws/src/LOTUSim/assets:/home/shahid/lotusim_ws/src/LOTUSim/assets/models:/home/shahid/lotusim_ws/src/LOTUSim/assets/worlds:${GZ_SIM_RESOURCE_PATH}"

source /opt/ros/humble/setup.bash
source /home/shahid/lotusim_ws/install/setup.bash
source /home/shahid/LOTUSim-generic-scenario/install/setup.bash

echo "=== 3. Starting ROS-TCP Endpoint (port 10000) ==="
rm -f /tmp/ros_tcp_endpoint.log
nohup ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=0.0.0.0 > /tmp/ros_tcp_endpoint.log 2>&1 &
sleep 2

echo "=== 4. Launching Unity Renderer ==="
/mnt/c/lotusim_scenario_windows/lotusim_scenario.exe >/dev/null 2>&1 &

echo ">>> Waiting for Unity to connect (Unity window khulne do)..."
for i in $(seq 1 60); do
    if grep -q "renderer_cmd" /tmp/ros_tcp_endpoint.log 2>/dev/null; then
        echo ">>> Unity CONNECTED!"
        sleep 2
        break
    fi
    sleep 1
done

echo "=== 5. Auto-spawner waiting for Gazebo RenderPlugin + ScenarioManager ==="
(
    for i in $(seq 1 90); do
        if ros2 service list 2>/dev/null | grep -q "/defenseScenario/launch_scenario" \
           && ros2 topic list 2>/dev/null | grep -q "/defenseScenario/renderer_poses"; then
            sleep 3
            echo ">>> RenderPlugin READY! Spawning defense_wamv3.yaml..."
            ros2 service call /defenseScenario/launch_scenario lotusim_msgs/srv/String "{data: 'defense_wamv3.yaml'}"
            sleep 2
            LOGDIR=$(ls -td /tmp/lotus_logs/* 2>/dev/null | head -n 1)
            echo "=== Spawn Verification (Physics & Render) ==="
            grep -E "registered as Surface|Creation detected" "$LOGDIR"/*.txt 2>/dev/null || true
            break
        fi
        sleep 1
    done
) &

echo "=== 6. Starting Gazebo (defenseScenario.world) ==="
exec gz sim -s -r -v 3 /home/shahid/lotusim_ws/src/LOTUSim/assets/worlds/defenseScenario.world
