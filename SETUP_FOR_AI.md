---
doc_type: ai_agent_setup_specification
project: AirSim + ROS2 Humble + PX4 SITL Co-Simulation
workspace_root: <REPO_ROOT>
target_audience: autonomous_coding_agents
last_verified: 2026-12-30
---

# AirSim + ROS2 (Humble) + PX4 SITL Co-Simulation — AI Agent Setup & Execution Spec

> **Purpose**: Deterministic, machine-actionable specification for deploying, building, configuring, launching, and troubleshooting the migrated AirSim + ROS2 + PX4 co-simulation stack in this repository.
> **Human-readable guide**: See `SETUP_GUIDE.html`.

---

## 1. System Topology & Version Pins

This stack is designed for a **dual-host LAN architecture** (also adaptable to single-host Windows + WSL2 mirrored networking):

| Role | OS / Runtime | Exact Version Pins | Key Components |
| --- | --- | --- | --- |
| **Sim Host (Host A)** | Windows 10/11 x64 | Unreal Engine `4.27`, Microsoft AirSim (patched with `airsim_patches/`), Visual Studio 2019/2022 C++ toolchain | `UE4Editor.exe` + `CityParkEnvironmentCollec.uproject` (or `AirSimInspection.exe`), `Documents\AirSim\settings.json` |
| **Autonomy Host (Host B)** | Ubuntu `22.04 LTS` x64 | ROS 2 `Humble`, Python `3.10`, PX4-Autopilot `v1.16.1`, `Micro-XRCE-DDS-Agent` (v2.4.x compatible with PX4 v1.16) | `PX4 SITL (none_iris)`, `MicroXRCEAgent`, `ros2_px4_ws` (`px4_msgs`, `px4_ros_com`, `ros2_airsim_bridge`), optional `QGroundControl` |

### Repository Artifact Mapping (`<REPO_ROOT>`)

| Local Path | Target Host | Deployment Destination |
| --- | --- | --- |
| `ros2_px4_ws/src/` | Host B (Ubuntu) | `~/sim_ws/uav_airsim_ws/src/` |
| `ros2_px4_ws/scripts/start_sim.sh` | Host B (Ubuntu) | `~/sim_ws/start_sim.sh` (fix PX4 path before use; see Trap #7) |
| `airsim_ue_config/CityParkEnvironmentCollec/settings.json` | Host A (Windows) | `%USERPROFILE%\Documents\AirSim\settings.json` |
| `airsim_ue_config/CityParkEnvironmentCollec/Config/*.ini` | Host A (Windows) | `<UE_PROJECT_DIR>\Config\` |
| `airsim_ue_config/CityParkEnvironmentCollec/CityParkEnvironmentCollec.uproject` | Host A (Windows) | `<UE_PROJECT_DIR>\` |
| `airsim_ue_config/CityParkEnvironmentCollec/start_project.bat` | Host A (Windows) | `<UE_PROJECT_DIR>\` (update UE4Editor & uproject paths) |
| `airsim_ue_config/airsim_patches/EarthUtils.hpp` | Host A (Windows) | `<AIRSIM_REPO>\AirLib\include\common\EarthUtils.hpp` AND `<UE_PROJECT>\Plugins\AirSim\Source\AirLib\include\common\EarthUtils.hpp` |
| `airsim_ue_config/airsim_patches/XYZgeomag.hpp` | Host A (Windows) | `<AIRSIM_REPO>\AirLib\include\common\XYZgeomag.hpp` AND `<UE_PROJECT>\Plugins\AirSim\Source\AirLib\include\common\XYZgeomag.hpp` |
| `airsim_ue_config/airsim_patches/geomag/geomag.hpp` | Host A (Windows) | `<AIRSIM_REPO>\AirLib\include\common\geomag\geomag.hpp` AND `<UE_PROJECT>\Plugins\AirSim\Source\AirLib\include\common\geomag\geomag.hpp` |

---

## 2. Network & Port Contract (Single Source of Truth)

Define two placeholders before modifying any file:
- `<WIN_IP>`: IPv4 of Host A (Windows AirSim machine; previously `192.168.3.4`).
- `<LINUX_IP>`: IPv4 of Host B (Ubuntu ROS2/PX4 machine on the same LAN subnet, e.g., `192.168.3.10`).

| Protocol / Port | Direction | Purpose | Configured In |
| --- | --- | --- | --- |
| `TCP 41451` | Host B → Host A | AirSim MsgPack-RPC API (sensor fetch, `simPause`, kinematics) | Host B: `collect_data_by_px4.yaml` (`host_ip`, `host_port`), `drone_airsim_cfg.yaml` |
| `TCP 4560` | Host A ↔ Host B | PX4 SITL Lockstep Simulator link (`none_iris` ↔ AirSim) | Host A: `settings.json` (`UseTcp: true`, `TcpPort: 4560`, `LockStep: true`, `LocalHostIp`) |
| `UDP 14540` / `14580` | Host A ↔ Host B | MAVLink Offboard / Control ports | Host A: `settings.json` (`ControlPortLocal: 14540`, `ControlPortRemote: 14580`, `ControlIp: "remote"`) |
| `UDP 8888` | Host B local | PX4 `uxrce_dds_client` ↔ `MicroXRCEAgent` ↔ ROS 2 DDS | Host B: `MicroXRCEAgent udp4 -p 8888` |
| `UDP 14550` | Host B local | PX4 SITL ↔ QGroundControl | Default PX4 SITL MAVLink GCS port |

### Synchronization Invariants (MUST ALL MATCH)
1. `vehicle_name`: Must be `"uav01"` in ALL of:
   - `settings.json` → `Vehicles.uav01`
   - `ros2_px4_ws/src/ros2_airsim_bridge/config/collect_data_by_px4.yaml` → `vehicle_name`
   - `ros2_px4_ws/src/ros2_airsim_bridge/config/drone_airsim_cfg.yaml` → `vehicle_name`
2. `host_ip` / `LocalHostIp`:
   - `settings.json` → `"LocalHostIp": "<WIN_IP>"`
   - `collect_data_by_px4.yaml` & `drone_airsim_cfg.yaml` → `host_ip: "<WIN_IP>"`, `host_port: 41451`
   - If Host A and Host B are separate machines and PX4 connects to AirSim TCP 4560, set `export PX4_SIM_HOSTNAME=<WIN_IP>` before running `make px4_sitl_default none_iris` (or set `"SitlIp": "<LINUX_IP>"` in `settings.json` depending on AirSim/PX4 server-client role; verify with `ss -tulpn | grep 4560`).
3. Camera & LiDAR names in `settings.json`:
   - Camera key MUST be `"0"` (hardcoded in `get_dataset.py`: `airsim.ImageRequest("0", airsim.ImageType.Scene, False, False)`).
   - LiDAR sensor MUST be enabled (`"SensorType": 6`, `"Enabled": true`) under `Vehicles.uav01.Sensors`.

---

## 3. Host A Setup Procedure (Windows: UE 4.27 + AirSim)

### Step A1: Apply Mandatory AirLib Geomagnetic Patch (2025/2026 Fix)
**Why**: Upstream AirSim's legacy WMM geomagnetic model fails/produces invalid magnetometer readings in 2025–2026, causing PX4 EKF2 preflight failure and blocking arming.

Copy the 3 patched headers from `airsim_ue_config/airsim_patches/` before compiling AirSim:
```powershell
$RepoRoot = "<REPO_ROOT>"   # e.g. path where this repository is cloned
$AirSimRoot = "E:\pj_scripts\AirSim\AirSim"
Copy-Item "$RepoRoot\airsim_ue_config\airsim_patches\EarthUtils.hpp" "$AirSimRoot\AirLib\include\common\EarthUtils.hpp" -Force
Copy-Item "$RepoRoot\airsim_ue_config\airsim_patches\XYZgeomag.hpp" "$AirSimRoot\AirLib\include\common\XYZgeomag.hpp" -Force
New-Item -ItemType Directory -Force "$AirSimRoot\AirLib\include\common\geomag" | Out-Null
Copy-Item "$RepoRoot\airsim_ue_config\airsim_patches\geomag\geomag.hpp" "$AirSimRoot\AirLib\include\common\geomag\geomag.hpp" -Force
```
Then build AirSim from **x64 Native Tools Command Prompt for VS 2019/2022**:
```cmd
cd /d E:\pj_scripts\AirSim\AirSim
build.cmd
```
Copy `Unreal\Plugins\AirSim` into `<UE_PROJECT_DIR>\Plugins\AirSim` (and re-sync the 3 headers into `<UE_PROJECT_DIR>\Plugins\AirSim\Source\AirLib\include\common\`).

### Step A2: Deploy `settings.json`
```powershell
New-Item -ItemType Directory -Force "$env:USERPROFILE\Documents\AirSim" | Out-Null
Copy-Item "<REPO_ROOT>\airsim_ue_config\CityParkEnvironmentCollec\settings.json" "$env:USERPROFILE\Documents\AirSim\settings.json" -Force
```
Edit `"LocalHostIp"` in `%USERPROFILE%\Documents\AirSim\settings.json` to `<WIN_IP>`.

### Step A3: Open Windows Firewall Ports (Run as Administrator)
```powershell
New-NetFirewallRule -DisplayName "AirSim RPC 41451" -Direction Inbound -Protocol TCP -LocalPort 41451 -Action Allow
New-NetFirewallRule -DisplayName "AirSim PX4 TCP 4560" -Direction Inbound -Protocol TCP -LocalPort 4560 -Action Allow
New-NetFirewallRule -DisplayName "AirSim PX4 MAVLink UDP" -Direction Inbound -Protocol UDP -LocalPort 14540,14580 -Action Allow
```

### Step A4: Verify Host A
Launch UE project (via `start_project.bat` or packaged `AirSimInspection\run.bat`) and verify RPC port is listening:
```powershell
netstat -ano | findstr ":41451"
```
**Assertion**: Output contains `0.0.0.0:41451 ... LISTENING` or `<WIN_IP>:41451 ... LISTENING`.

---

## 4. Host B Setup Procedure (Ubuntu 22.04: ROS 2 Humble + PX4 + Micro-XRCE-DDS)

### Step B1: Install ROS 2 Humble & System Dependencies
```bash
sudo apt update && sudo apt install -y \
  ros-humble-desktop \
  ros-humble-cv-bridge \
  ros-humble-tf2-ros \
  ros-humble-robot-state-publisher \
  ros-humble-rviz2 \
  python3-colcon-common-extensions \
  python3-pip \
  git cmake build-essential xterm
```
> **IMPORTANT**: `xterm` is mandatory unless you remove `prefix='xterm -fa "Symbola" -fs 12 -hold -e'` from `launch/*.py`.

### Step B2: Install Python Dependencies (System Python 3.10 used by ROS 2 Humble)
Do **NOT** mix a Conda Python with ROS 2 Humble's `/usr/bin/python3` unless you rebuild `rclpy` for that environment. Install into the same Python 3.10 interpreter that runs `ros2`:
```bash
python3 -m pip install --upgrade pip
python3 -m pip install \
  numpy scipy shapely pyyaml opencv-python pillow \
  tornado==4.5.3 msgpack-rpc-python airsim
```
**Assertion**:
```bash
python3 -c "import rclpy, airsim, shapely, scipy, cv2, PIL, yaml; print('ALL_IMPORTS_OK')"
```

### Step B3: Build PX4-Autopilot (`v1.16.1`)
```bash
mkdir -p ~/sim_ws/PX4 && cd ~/sim_ws/PX4
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
cd PX4-Autopilot
git checkout v1.16.1
git submodule update --init --recursive
bash ./Tools/setup/ubuntu.sh
# Build SITL binary for external simulator (AirSim)
DONT_RUN=1 make px4_sitl_default none_iris
```
**Assertion**: File `~/sim_ws/PX4/PX4-Autopilot/build/px4_sitl_default/bin/px4` exists.

### Step B4: Build Micro-XRCE-DDS-Agent
```bash
mkdir -p ~/sim_ws/tools && cd ~/sim_ws/tools
git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent
mkdir build && cd build
cmake ..
make -j$(nproc)
sudo make install
sudo ldconfig /usr/local/lib/
```
**Assertion**: `which MicroXRCEAgent` returns `/usr/local/bin/MicroXRCEAgent`.

### Step B5: Build `ros2_px4_ws`
Copy `ros2_px4_ws/src` from this repository to `~/sim_ws/uav_airsim_ws/src`:
```bash
cd ~/sim_ws/uav_airsim_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select px4_msgs px4_ros_com ros2_airsim_bridge
source install/setup.bash
```
**Assertion**:
```bash
ros2 pkg list | grep -E "px4_msgs|px4_ros_com|ros2_airsim_bridge"
```
Expected: all 3 package names printed.

### Step B6: Update Configs & Pre-create Dataset Directories
1. Edit `~/sim_ws/uav_airsim_ws/src/ros2_airsim_bridge/config/collect_data_by_px4.yaml` (and `drone_airsim_cfg.yaml`):
   - Set `host_ip: "<WIN_IP>"`
   - Set `save_root` to a writable directory (e.g., `/home/$USER/sim_ws/view_data/UAVFormer/sunny/PARK_v2`), OR set `start_save: False` if only testing flight.
2. **Pre-create required subdirectories** if `start_save: True` (see Trap #3):
   ```bash
   SAVE_ROOT="/home/$USER/sim_ws/view_data/UAVFormer/sunny/PARK_v2"
   mkdir -p "$SAVE_ROOT"/{camera,orin_lidar,odoms,configs}
   ```
3. Rebuild `ros2_airsim_bridge` after editing YAML/launch files (unless built with `--symlink-install`):
   ```bash
   cd ~/sim_ws/uav_airsim_ws && colcon build --symlink-install --packages-select ros2_airsim_bridge
   ```

---

## 5. Deterministic Startup Sequence & Health Assertions

Start components in **exact order**:

| Order | Host | Command | Ready Assertion |
| --- | --- | --- | --- |
| **1** | Host A (Win) | Run `start_project.bat` (or `AirSimInspection\run.bat`) and press Play (if in Editor) | Window renders scene; `nc -zv <WIN_IP> 41451` succeeds from Host B |
| **2** | Host B (Ubuntu) | `MicroXRCEAgent udp4 -p 8888` | Prints `UDP4 Agent init...` |
| **3** | Host B (Ubuntu) | `cd ~/sim_ws/PX4/PX4-Autopilot && PX4_SIM_HOSTNAME=<WIN_IP> make px4_sitl_default none_iris` | PX4 shell prints `Simulator connected on TCP port 4560` and `Ready for takeoff!`; MicroXRCEAgent logs topic creation |
| **4** | Host B (Ubuntu) | `source /opt/ros/humble/setup.bash && source ~/sim_ws/uav_airsim_ws/install/setup.bash && ros2 launch ros2_airsim_bridge px4_control.launch.py` | 4 xterm windows + RViz2 open; `ros2 topic hz /drone/pose` > 0 Hz; drone arms and switches to Offboard |

### Optional Mode B (Pure AirSim + ROS 2 without PX4)
Use when testing AirSim API perception/decision/execution without PX4 SITL:
```bash
ros2 launch ros2_airsim_bridge airsim_bridge.launch.py get_dataset:=false
```
Note: In Mode B, `execution_in_airsim.py` calls `client.enableApiControl(True)` + `moveToPositionAsync(...)`, which works best when `settings.json` uses `SimpleFlight` (or `PX4Multirotor` with `AllowAPIAlways: true`).

### Runtime Topic & Node Interface Contract (`px4_control.launch.py`)

| Node (`executable`) | Subscribes | Publishes |
| --- | --- | --- |
| `perception_core` (`single_perception`) | AirSim RPC `getMultirotorState` | `/drone/odom` (`Odometry`, BEST_EFFORT), `/drone/pose` (`PoseStamped`, BEST_EFFORT), TF `odom -> base_link` |
| `virtual_localizer` (`map_local`) | — | TF `map -> odom` (10 Hz, `z=0.5`) |
| `waypoint_follower` (`px4_control`) | `/drone/pose` (BEST_EFFORT), `/drone/twist` (BEST_EFFORT), `/add_waypoint` (`PointStamped`), `/fmu/out/vehicle_status_v1` (BEST_EFFORT) | `/fmu/in/offboard_control_mode`, `/fmu/in/trajectory_setpoint`, `/fmu/in/vehicle_command`, `/drone/fly_status` (`Bool`), `/drone/inspection` (`Bool`) |
| `uavformer_dataset` (`get_dataset`) | `/drone/inspection` (`Bool`), `/drone/fly_status` (`Bool`); AirSim RPC `simPause`, `simGetImages`, `getLidarData`, `simGetGroundTruthKinematics` | `/drone/camera/image_raw` (`Image`), `/drone/lidar/points` (`PointCloud2`, frame `lidar_link`) |
| `robot_state_publisher` | `urdf/uav01.urdf` | `/robot_description`, static TF |
| `rviz2` | `rviz/uavformer.rviz` | Visualization GUI |

Dynamic waypoint injection at runtime:
```bash
ros2 topic pub /add_waypoint geometry_msgs/msg/PointStamped "{point: {x: 5.0, y: 5.0, z: 3.0}}" -1
```

---

## 6. Critical Codebase Quirks & Known Traps (DO NOT OVERLOOK)

1. **Trap #1 — AirSim Geomagnetic Model Expiration (2025/2026)**:
   - Without `airsim_patches/{EarthUtils.hpp, XYZgeomag.hpp, geomag/geomag.hpp}`, AirSim magnetometer outputs fail PX4 EKF2 checks. Always verify `EarthUtils.hpp` includes `"geomag/geomag.hpp"` and uses `2025.0` / `geomag::WMM2020`.
2. **Trap #2 — `xterm` & GUI Requirement in Launch Files**:
   - Both `launch/px4_control.launch.py` and `launch/airsim_bridge.launch.py` spawn nodes with `prefix='xterm -fa "Symbola" -fs 12 -hold -e'` and launch `rviz2`.
   - For headless / SSH-only execution, strip `prefix=...` from node definitions and remove `rviz_node` from `LaunchDescription`.
3. **Trap #3 — `get_dataset.py` Does Not Auto-Create `save_root` Subfolders**:
   - `get_dataset.py` writes directly to `save_root/{camera,orin_lidar,odoms,configs}` without calling `mkdir(parents=True, exist_ok=True)`. Missing folders raise `FileNotFoundError`. Always pre-create them when `start_save: True`.
4. **Trap #4 — PX4 v1.16 Topic Name `/fmu/out/vehicle_status_v1`**:
   - `waypoint_follower.py` subscribes specifically to `/fmu/out/vehicle_status_v1` (introduced in PX4 v1.16 message versioning). Using PX4 v1.14/v1.15 or mismatched `px4_msgs` causes `arming_state` to stay `DISARMED` forever (never transitions to Offboard).
   - Verify with `ros2 topic echo /fmu/out/vehicle_status_v1 --once`.
5. **Trap #5 — Coordinate Convention Consistency (Z-Flip Only, No X/Y Swap)**:
   - `perception_from_airsim.py` publishes `position = (x_ned, y_ned, -z_ned)` without swapping X and Y.
   - `waypoint_follower.py::enu_to_ned` computes `(x_ned, y_ned, z_ned) = (x_enu, y_enu, -z_enu)`.
   - These two match each other internally. **Do NOT "fix" one without updating the other** (and `generate_coverage_path_ned_relative`), or position feedback and setpoints will diverge by 90°.
6. **Trap #6 — `/drone/twist` Not Published → 5s Stability Timeout Is Expected**:
   - `waypoint_follower.py` subscribes to `/drone/twist` for `check_stability()`, while `perception_from_airsim.py` publishes `/drone/odom` and `/drone/pose`. Because `self.current_velocity` remains `None`, each waypoint waits 5.0s (`elapsed_stability_time > 5.0`), logs `Timeout waiting for stability, proceeding with hover`, publishes `/drone/fly_status = True`, and proceeds normally to capture data. This is expected in the migrated code.
7. **Trap #7 — Legacy Path in `start_sim.sh`**:
   - `ros2_px4_ws/scripts/start_sim.sh` contains a hardcoded path `cd /home/speaker/sim_ws/PX4-Autopilot`; update it to your actual PX4-Autopilot path (e.g., `~/sim_ws/PX4/PX4-Autopilot`) before running.
8. **Trap #8 — `tornado` / `msgpack-rpc-python` on Python 3.10+**:
   - `airsim` depends on `msgpack-rpc-python` which expects `tornado==4.5.3` (or patched `msgpack-rpc-python`). If `import airsim` fails with `AttributeError: module 'tornado.ioloop' has no attribute ...` or `backports.ssl_match_hostname`, pin `tornado==4.5.3` or use a Python 3.10-compatible `msgpack-rpc-python` fork.

---

## 7. Automated Troubleshooting Decision Tree

| Symptom | Diagnostic Command | Root Cause | Action |
| --- | --- | --- | --- |
| `连接 AirSim 失败` / RPC timeout | `nc -zv <WIN_IP> 41451` from Host B | UE not in Play mode, wrong `host_ip`, or Windows Firewall blocking 41451 | Verify UE is running; check `collect_data_by_px4.yaml` `host_ip`; allow TCP 41451 in Windows Firewall |
| PX4 hangs at `Waiting for simulator to accept connection on TCP port 4560` | `nc -zv <WIN_IP> 4560` from Host B | `PX4_SIM_HOSTNAME` unset, `UseTcp` false, or Firewall blocking 4560 | Run `PX4_SIM_HOSTNAME=<WIN_IP> make px4_sitl_default none_iris`; confirm `settings.json` has `UseTcp: true, TcpPort: 4560` |
| PX4 refuses to arm (`Preflight Fail: Mag ...`) | Check PX4 console `commander check` | Unpatched AirSim geomagnetic model (2025/2026) | Apply `airsim_patches/` and rebuild AirSim plugin |
| `waypoint_follower` stuck sending ARM, never enters Offboard | `ros2 topic list \| grep vehicle_status` | MicroXRCEAgent not running, or PX4 version != v1.16 (`vehicle_status` vs `vehicle_status_v1`) | Start `MicroXRCEAgent udp4 -p 8888`; verify `/fmu/out/vehicle_status_v1` publishes data |
| `ros2 launch` immediately fails with `FileNotFoundError: 'xterm'` | `which xterm && echo $DISPLAY` | `xterm` missing or headless SSH session | Install `xterm` + enable X11, or remove `prefix='xterm ...'` in `launch/*.py` |
| `get_dataset` crashes on frame 1 with `FileNotFoundError` | `ls -la <save_root>` | Subfolders `camera`, `orin_lidar`, `odoms`, `configs` missing | Run `mkdir -p <save_root>/{camera,orin_lidar,odoms,configs}` |
| `colcon build` fails on `px4_ros_com` / `px4_msgs` | `echo $ROS_DISTRO` | ROS 2 Humble not sourced or wrong Python in PATH (e.g. Conda active) | `conda deactivate`; `source /opt/ros/humble/setup.bash`; retry `colcon build` |
