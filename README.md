# UAV Co-Simulation: AirSim + ROS 2 (Humble) + PX4 SITL

基于 **Unreal Engine 4.27 + AirSim + ROS 2 Humble + PX4 SITL (`v1.16.1`)** 的跨机无人机联合仿真框架，支持 PX4 Offboard 动态航点飞行、矩形区域覆盖巡检、AirSim 实时感知（位姿/里程计/相机/256线激光雷达）以及悬停同步数据采集（`simPause` 时间戳对齐）。

> **配置与联调教程**：
> - **给人看**（离线交互式 HTML 教程，支持动态替换 IP 一键复制命令、架构图与勾选清单）：[SETUP_GUIDE.html](./SETUP_GUIDE.html)
> - **给 AI Agent 看**（结构化部署规范、验证断言与排错决策树）：[SETUP_FOR_AI.md](./SETUP_FOR_AI.md)

---

## 系统角色划分

- **Windows 渲染端（Host A）**：UE 4.27 + AirSim 仿真场景、传感器配置（`settings.json`）与 AirLib 2025/2026 地磁补丁
- **Ubuntu 飞控与算法端（Host B）**：Ubuntu 22.04 + ROS 2 Humble + PX4 SITL (`none_iris`) + Micro-XRCE-DDS-Agent + `ros2_airsim_bridge`

---

## 目录结构

```text
uav_sim/
├── README.md
├── SETUP_GUIDE.html                            # 交互式中文配置与联调教程（给人看）
├── SETUP_FOR_AI.md                             # 机器友好部署规范与排错树（给 AI 看）
├── ros2_px4_ws/                                # Ubuntu ROS 2 Humble + PX4 桥接工作空间源码
│   ├── src/
│   │   ├── ros2_airsim_bridge/                 # 核心包：AirSim 桥接、PX4 Offboard 巡检控制、感知与数采
│   │   │   ├── config/
│   │   │   │   ├── collect_data_by_px4.yaml    # PX4 联调数采配置（host_ip/port/vehicle_name/save_root 等）
│   │   │   │   ├── drone_airsim_cfg.yaml       # AirSim 桥接基础配置
│   │   │   │   └── waypoints.yaml              # 航点及 AirSim 矩形巡检区域配置
│   │   │   ├── launch/
│   │   │   │   ├── px4_control.launch.py       # PX4 控制 + 感知 + 数采 + RViz2 联合启动
│   │   │   │   └── airsim_bridge.launch.py     # 通用 AirSim 桥接启动（感知/决策/执行/数采/RViz2）
│   │   │   ├── ros2_airsim_bridge/
│   │   │   │   ├── airsim_client_wrapper.py    # AirSim RPC 客户端封装（自动重连、心跳检测）
│   │   │   │   ├── px4_control/
│   │   │   │   │   └── waypoint_follower.py    # 基于 px4_msgs 的动态航点跟随与矩形覆盖巡检控制
│   │   │   │   ├── perception/
│   │   │   │   │   ├── perception_from_airsim.py # AirSim 传感器/里程计发布
│   │   │   │   │   └── map_loc.py              # 全局定位 TF 发布
│   │   │   │   ├── dataset/
│   │   │   │   │   ├── get_dataset.py          # 悬停暂停仿真并采集对齐的多传感器数据集
│   │   │   │   │   └── get_data_no_ros.py      # 无 ROS 依赖的数据采集脚本
│   │   │   │   ├── decision/decision.py        # 决策节点
│   │   │   │   ├── execution/execution_in_airsim.py # AirSim 直接执行节点
│   │   │   │   └── bin/                        # 辅助脚本（天气切换、绘图、帧率测试、直接控制等）
│   │   │   ├── urdf/uav01.urdf                 # 无人机 URDF 模型
│   │   │   └── rviz/uavformer.rviz             # RViz2 视图配置
│   │   ├── px4_msgs/                           # PX4 ROS 2 消息定义（适配 PX4 v1.16）
│   │   ├── px4_ros_com/                        # PX4-ROS 2 通信与坐标变换工具包
│   │   ├── env.yaml                            # 2D 仿真环境参数配置
│   │   └── planner.yaml                        # MPC/规划器参数配置
│   ├── scripts/
│   │   └── start_sim.sh                        # PX4 SITL + QGC 启动脚本参考
│   └── docs/
│       ├── frames_2025-11-20_14.48.33.gv       # ROS 2 TF 树快照
│       └── frames_2025-11-20_14.48.33.pdf
└── airsim_ue_config/                           # Windows AirSim + UE 4.27 端配置与补丁
    ├── CityParkEnvironmentCollec/
    │   ├── CityParkEnvironmentCollec.uproject  # UE 4.27 工程描述符（启用 AirSim 插件）
    │   ├── start_project.bat                   # UE 4.27 启动脚本示例
    │   ├── settings.json                       # 主联调配置（uav01, PX4Multirotor, TCP 4560, LockStep, 256线 Lidar + 下视相机）
    │   ├── settings_origin_geopoint.json       # 带 OriginGeopoint 的备份配置
    │   └── Config/                             # UE 4.27 工程配置文件（DefaultEngine.ini 等）
    ├── AirSimInspection/
    │   └── run.bat                             # 打包版 AirSim 可执行程序启动脚本示例
    ├── Documents_AirSim/
    │   └── settings.json                       # 基础版 PX4Multirotor 配置参考
    └── airsim_patches/                         # AirLib 2025/2026 地磁模型修复补丁
        ├── EarthUtils.hpp                      # 替换 AirLib/include/common/EarthUtils.hpp
        ├── XYZgeomag.hpp                       # 替换 AirLib/include/common/XYZgeomag.hpp
        └── geomag/geomag.hpp                   # 替换 AirLib/include/common/geomag/geomag.hpp
```

---

## 外部依赖（需自行拉取/安装）

本仓库仅包含核心桥接代码、配置文件与补丁，以下上游项目与大型资产请按教程分别获取：

| 组件 | 推荐版本 | 说明 |
| --- | --- | --- |
| Unreal Engine | `4.27` | Windows 端运行 AirSim 场景 |
| Microsoft AirSim | 源码编译 + `airsim_patches/` | 编译前请覆盖 `airsim_ue_config/airsim_patches/` 修复 2025/2026 地磁失效问题 |
| PX4-Autopilot | `v1.16.1`（纯净上游） | `make px4_sitl_default none_iris` |
| Micro-XRCE-DDS-Agent | v2.4.x | PX4 uXRCE-DDS 与 ROS 2 Humble 通信代理（UDP 8888） |
| ROS 2 | `Humble`（Ubuntu 22.04） | 搭配系统 Python 3.10 与 `colcon` |
| QGroundControl（可选） | AppImage | 地面站监控与参数调试（UDP 14550） |

---

## 快速开始

详细步骤请直接用浏览器打开 [SETUP_GUIDE.html](./SETUP_GUIDE.html) 或让 AI 助手阅读 [SETUP_FOR_AI.md](./SETUP_FOR_AI.md)。

1. **对齐 IP 配置**：将 `airsim_ue_config/CityParkEnvironmentCollec/settings.json` 中的 `LocalHostIp` 与 `ros2_px4_ws/src/ros2_airsim_bridge/config/collect_data_by_px4.yaml` 中的 `host_ip` 修改为你的 Windows 渲染端局域网 IP。
2. **编译 ROS 2 工作空间**（Ubuntu 22.04 + ROS 2 Humble）：
   ```bash
   cd ros2_px4_ws
   source /opt/ros/humble/setup.bash
   colcon build --packages-select px4_msgs px4_ros_com
   colcon build --symlink-install --packages-select ros2_airsim_bridge
   source install/setup.bash
   ```
3. **四步启动顺序**：
   - Windows 启动 UE 4.27 + AirSim 场景
   - Ubuntu 终端 1：`MicroXRCEAgent udp4 -p 8888`
   - Ubuntu 终端 2：`PX4_SIM_HOSTNAME=<WIN_IP> make px4_sitl_default none_iris`
   - Ubuntu 终端 3：`ros2 launch ros2_airsim_bridge px4_control.launch.py`
