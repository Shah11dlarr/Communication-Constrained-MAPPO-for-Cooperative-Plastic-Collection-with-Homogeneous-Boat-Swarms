# Communication-Constrained MAPPO for Cooperative Plastic Collection with Homogeneous Boat Swarms — IUB ROBOTICS

An end-to-end autonomous **3-agent Unmanned Surface Vehicle (WAM-V)** swarm system developed by **IUB ROBOTICS** for marine plastic debris detection, decentralized task coordination, collision-free navigation, and dock offloading.

The system integrates **ROS 2 Humble**, **Gazebo Sim v8**, a **Unity 3D Maritime Renderer** (`127.0.0.1:10000`), a **PyTorch MAPPO (CTDE)** multi-agent policy, a fine-tuned **YOLOv8n** onboard marine vision pipeline, a **constrained maritime communication filter**, and the **IUB ROBOTICS Live Command Dashboard** with a bilingual (English/Urdu) Master Agent interface.

---

## Key Features

- **Multi-Agent Swarm Coordination (PyTorch MAPPO CTDE + A\* + APF):**
  - Decentralized execution across 3 WAM-V vessels (`wamv0`, `wamv1`, `wamv2`) using `mappo_actor.pt`.
  - Hybrid navigation: **A\* global path planning**, **Artificial Potential Field (APF)** obstacle avoidance, and **Dead-Reckoning**.
  - Inter-boat protocol: `CLAIM`, `TIE-BREAK`, capacity-full `HANDOFF_REQ` / `HANDOFF_ACK`, and `UNLOAD_DONE`.
- **Onboard YOLOv8n Marine Vision (`marine_debris_yolov8n.pt`):**
  - Plastic (`plastic_bottle`, `plastic_bag`, `plastic_wrapper`) -> `COLLECT`
  - Rocks / Obstacles -> `AVOID`
  - Marine Life / Fish -> `PROTECT`
- **Constrained Maritime Network (`network_filter_node`):**
  - Simulates realistic maritime packet loss (`15%`) and variable delay (`100-600 ms`).
- **Bilingual Master Agent (`swarm_master_node`):**
  - Natural-language mission control in **English and Urdu** on Master Vessel `wamv0`.
- **Real-Time 3D Co-Simulation & Live Command Dashboard:**
  - Gazebo Sim v8 + Unity 3D synced over TCP (`127.0.0.1:10000`).
  - Live Web Dashboard at `http://localhost:8080` with 2D tactical map, vessel telemetry, non-blocking `/snap/<boat>` live bow camera feeds, and Master Chat.

---

## Prerequisites

- **OS:** Ubuntu 22.04 LTS (Native Linux or Windows 10/11 with **WSL2**)
- **ROS 2:** ROS 2 Humble Hawksbill
- **Simulator:** Gazebo Sim v8 + Maritime Simulation Workspace (`~/lotusim_ws`) + Unity 3D Renderer (`lotusim_scenario.exe`)
- **Python:** Python 3.10+

---

## One-Command Installation

Run **one single command** to install all required ROS 2 system packages and Python libraries:

```bash
bash install_requirements.sh
```

Or install Python libraries only:

```bash
pip install -r requirements.txt
```

---

## Workspace Build & Setup

```bash
cp config/defense_wamv3.yaml ~/lotusim_ws/src/LOTUSim/assets/scenarios/defense_wamv3.yaml
source /opt/ros/humble/setup.bash
source ~/lotusim_ws/install/setup.bash
colcon build --packages-select ros_tcp_endpoint usv_mappo_swarm --symlink-install
source install/setup.bash
chmod +x scripts/start_sim.sh scripts/start_swarm.sh
```

---

## Unity 3D Connection Settings (Required)

| Setting | Value |
| :--- | :--- |
| **Unity ROS IP Address** | `127.0.0.1` |
| **Unity ROS Port** | `10000` |
| **WSL2 ROS-TCP Endpoint Bind** | `0.0.0.0:10000` |

---

## How to Start the Project

### Option A: Automated 2-Command Launch (Recommended)

1. **Terminal 1 — Start ROS-TCP (`0.0.0.0:10000`), Unity 3D (`127.0.0.1:10000`), Gazebo & Auto-Spawn 3 WAM-V Boats:**
```bash
./scripts/start_sim.sh
```
Wait ~15-20 seconds until `=== Spawn Verification (Physics & Render) ===` confirms `wamv0`, `wamv1`, and `wamv2` are registered and Unity displays `Vessels: 3`.

2. **Terminal 2 — Start AI Swarm & Live Dashboard:**
```bash
./scripts/start_swarm.sh
```

3. **Open the IUB ROBOTICS Dashboard in Browser:**
`http://localhost:8080` *(Press `Ctrl + Shift + R` for a clean load)*

---

### Option B: Manual Step-by-Step Launch

1. **Terminal 1 — Start ROS-TCP Endpoint (Port `10000`):**
```bash
source /opt/ros/humble/setup.bash
source ~/lotusim_ws/install/setup.bash
source ~/LOTUSim-generic-scenario/install/setup.bash
ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=0.0.0.0
```

2. **Launch Unity 3D Renderer (`lotusim_scenario.exe`):**
Ensure Unity connects to **`127.0.0.1`** on port **`10000`**.

3. **Terminal 2 — Start Gazebo Sim v8:**
```bash
export LOTUSIM_SCENARIOS_PATH="$HOME/lotusim_ws/src/LOTUSim/assets/scenarios"
export LOTUSIM_MODELS_PATH="$HOME/lotusim_ws/src/LOTUSim/assets/models"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$HOME/lotusim_ws/install/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH}"
export LD_LIBRARY_PATH="$HOME/lotusim_ws/install/lib:${LD_LIBRARY_PATH}"
export GZ_SIM_RESOURCE_PATH="$HOME/lotusim_ws/src/LOTUSim/assets:$HOME/lotusim_ws/src/LOTUSim/assets/models:$HOME/lotusim_ws/src/LOTUSim/assets/worlds:${GZ_SIM_RESOURCE_PATH}"
source /opt/ros/humble/setup.bash
source ~/lotusim_ws/install/setup.bash
gz sim -s -r -v 3 ~/lotusim_ws/src/LOTUSim/assets/worlds/defenseScenario.world
```

4. **Terminal 3 — Spawn 3 WAM-V Vessels (`wamv0`, `wamv1`, `wamv2`):**
```bash
source /opt/ros/humble/setup.bash
source ~/lotusim_ws/install/setup.bash
ros2 service call /defenseScenario/launch_scenario lotusim_msgs/srv/String "{data: 'defense_wamv3.yaml'}"
```

5. **Terminal 4 — Launch AI Swarm & Dashboard:**
```bash
source /opt/ros/humble/setup.bash
source ~/lotusim_ws/install/setup.bash
source ~/LOTUSim-generic-scenario/install/setup.bash
ros2 launch usv_mappo_swarm swarm_launch.py \
  packet_loss_rate:=0.15 delay_min_ms:=100.0 delay_max_ms:=600.0 max_capacity_items:=4
```

---

## Launch Parameters

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `packet_loss_rate` | `0.15` | Simulated maritime packet drop rate (`0.0`-`1.0`) |
| `delay_min_ms` | `100.0` | Minimum inter-boat communication latency (ms) |
| `delay_max_ms` | `600.0` | Maximum inter-boat communication latency (ms) |
| `max_capacity_items` | `4` | Max plastic items per WAM-V before handoff & dock return |

---

## Credits

Developed by **IUB ROBOTICS** — Department of Robotics & Intelligent Systems, The Islamia University of Bahawalpur.
