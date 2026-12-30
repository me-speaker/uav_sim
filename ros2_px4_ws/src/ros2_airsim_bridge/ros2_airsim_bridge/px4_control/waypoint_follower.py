#!/usr/bin/env python3

"""
动态航点跟随器（Dynamic Waypoint Follower）- 改进版

功能说明：
- 启动时可从 YAML 文件加载初始航点（ENU 坐标系）
- 运行时可通过 /add_waypoint 话题动态追加新航点（无需等待全部输入）
- 自动按顺序执行航点队列（FIFO）
- 将巡检路线按0.2m分段细化，每0.2m停一次
- 判断无人机到达目标点后是否位置姿态收敛，悬停完全稳定后发送静止话题
- 发送话题后继续悬停几秒再继续执行
- 从地面起飞到达巡检点时发送开始巡检话题
- 巡检完成后发送结束话题
- 使用位置飞行模式

消息接口：
- 订阅：
  - /drone/pose (geometry_msgs/PoseStamped)：无人机当前位姿（ENU）
  - /drone/twist (geometry_msgs/TwistStamped)：无人机当前速度（ENU）
  - /add_waypoint (geometry_msgs/PointStamped)：用户新增航点（ENU）
- 发布：
  - /fmu/in/offboard_control_mode
  - /fmu/in/trajectory_setpoint
  - /fmu/in/vehicle_command
  - /drone/fly_status (Bool)：飞行状态话题
  - /drone/inspection_start (Bool)：开始巡检话题
  - /drone/inspection_end (Bool)：结束巡检话题

启动示例：
ros2 run your_package dynamic_waypoint_follower --ros-args \
  -p waypoints_file:=mission.yaml \
  -p acceptance_radius:=0.4 \
  -p hover_after_reach:=5.0

动态添加航点示例：
ros2 topic pub /add_waypoint geometry_msgs/msg/PointStamped "{
  point: {x: 10.0, y: 5.0, z: 2.0}
}" -1
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import math
import yaml
from collections import deque  # 使用双端队列实现 FIFO 航点队列
import numpy as np
from shapely.geometry import Polygon, LineString
from shapely.affinity import rotate

# 导入 PX4 和 ROS 2 消息类型
from std_msgs.msg import Bool
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand
from geometry_msgs.msg import PoseStamped, PointStamped, TwistStamped
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleStatus


def generate_coverage_path_ned_relative(
    quad_vertices_ned,
    start_point_ned,
    flight_heigt,
    spacing=5.0,
    scan_angle_deg=0.0
):
    """
    在 NED 坐标系下规划覆盖路径，并输出相对于起始点的坐标，
    且交换 x<->y（输出格式：[ΔEast, ΔNorth, ΔDown]）。

    参数:
        quad_vertices_ned: list of [n, e, d]，四边形四个顶点（d 可任意，仅用 n,e）
        start_point_ned: [n0, e0, d0]，起始点（NED）
        flight_heigt: float，巡检时的 Down 坐标（NED 中的 z 值）
        spacing: 扫描间距（米，在 NE 平面上）
        scan_angle_deg: 扫描方向（0° = 沿 North 方向扫描？注意！见下方说明）

    返回:
        path_out: list of [x_out, y_out, z_out]，
                  其中 x_out = ΔEast, y_out = ΔNorth, z_out = ΔDown
    """
    # 提取 North-East 平面上的二维点（忽略 Down）
    ne_vertices = [(v[1], v[0]) for v in quad_vertices_ned]  # (east, north)

    poly = Polygon(ne_vertices)
    if not poly.is_valid or poly.area == 0:
        raise ValueError("四边形无效")

    # 注意：scan_angle_deg 定义为从 East 轴逆时针旋转的角度（数学标准）
    # 0° → 沿 East 方向飞行（扫描线为 constant-north）
    # 90° → 沿 North 方向飞行（扫描线为 constant-east）
    if abs(scan_angle_deg) > 1e-6:
        rotated_poly = rotate(poly, -scan_angle_deg, origin=(0, 0))
    else:
        rotated_poly = poly

    min_e, min_n, max_e, max_n = rotated_poly.bounds

    # 生成扫描线（沿旋转后的 n 方向）
    n_vals = np.arange(min_n, max_n + spacing / 2, spacing)
    segments = []

    for n_val in n_vals:
        line = LineString([(min_e - 10, n_val), (max_e + 10, n_val)])
        inter = rotated_poly.intersection(line)
        if inter.is_empty:
            continue
        elif inter.geom_type == 'LineString':
            segments.append(list(inter.coords))
        elif inter.geom_type == 'MultiLineString':
            segs = [list(seg.coords) for seg in inter.geoms]
            segs.sort(key=lambda s: s[0][0])  # 按 east 排序
            segments.extend(segs)

    # 蛇形连接
    path_rotated_en = []
    for i, seg in enumerate(segments):
        if i % 2 == 1:
            seg = seg[::-1]
        path_rotated_en.extend(seg)

    # 旋转回原始 EN 坐标
    if abs(scan_angle_deg) > 1e-6:
        path_en = [
            rotate(LineString([pt]), scan_angle_deg, origin=(0, 0)).coords[0]
            for pt in path_rotated_en
        ]
    else:
        path_en = path_rotated_en

    # 转为 NED 巡检点：[north, east, flight_heigt]
    inspection_ned = [[n, e, flight_heigt] for (e, n) in path_en]

    # 起飞逻辑：从 start_point_ned 到 [n0, e0, flight_heigt]
    n0, e0, d0 = start_point_ned
    climb_point_ned = [n0, e0, flight_heigt]

    full_path_ned = [start_point_ned, climb_point_ned] + inspection_ned

    # 转换为相对坐标，并交换 x<->y：输出 [Δe, Δn, Δd]
    path_out = []
    for n, e, d in full_path_ned:
        dx = n - n0      # ΔEast → output x
        dy = e - e0      # ΔNorth → output y
        dz = flight_heigt      # ΔDown → output z
        path_out.append({'x':round(dx,1),'y':round(dy,1),'z':float(dz),'yaw':0.0})

    return path_out


def interpolate_path(path, segment_distance=0.2):
    """
    将路径按指定距离进行细化分段
    
    参数:
        path: list of dict, 包含 'x', 'y', 'z' 的路径点列表
        segment_distance: float, 分段距离（米）
    
    返回:
        interpolated_path: list of dict, 细化的路径点列表
    """
    if len(path) < 2:
        return path

    interpolated_path = [path[0]]
    
    for i in range(len(path) - 1):
        start_point = path[i]
        end_point = path[i + 1]
        
        # 计算两点间距离
        dx = end_point['x'] - start_point['x']
        dy = end_point['y'] - start_point['y']
        dz = end_point['z'] - start_point['z']
        distance = math.sqrt(dx*dx + dy*dy + dz*dz)
        
        # 如果距离大于分段距离，则插入中间点
        if distance > segment_distance:
            num_segments = int(distance / segment_distance)
            
            for j in range(1, num_segments + 1):
                ratio = j / num_segments
                new_x = start_point['x'] + ratio * dx
                new_y = start_point['y'] + ratio * dy
                new_z = start_point['z'] + ratio * dz
                
                interpolated_path.append({
                    'x': round(new_x, 2),
                    'y': round(new_y, 2),
                    'z': round(new_z, 2),
                    'yaw': start_point.get('yaw', 0.0)
                })
        else:
            # 如果距离小于等于分段距离，直接添加终点
            interpolated_path.append(end_point)
    
    return interpolated_path


class DynamicWaypointFollower(Node):
    """动态航点跟随节点类"""

    def __init__(self):
        super().__init__('waypoint_follower')

        # === 1. 声明 ROS 2 参数 ===
        # 支持通过命令行或 launch 文件配置
        self.declare_parameter('waypoints_file', '')          # YAML 文件路径（可选）
        self.declare_parameter('acceptance_radius', 0.2)      # 到达判定半径（米）
        self.declare_parameter('hover_after_reach', 200.0)      # 到达后悬停时间（秒）
        self.declare_parameter('activate_patrol', False)
        self.declare_parameter('position_tolerance', 0.1)     # 位置收敛容差（米）
        self.declare_parameter('velocity_tolerance', 0.05)    # 速度收敛容差（米/秒）
        self.declare_parameter('segment_distance', 0.2)       # 路径细分距离（米）
        self.declare_parameter('post_arrival_hover', 1.0)     # 到达后发送信号后的额外悬停时间（秒）

        # 获取参数值
        wp_file = self.get_parameter('waypoints_file').value
        self.acceptance_radius = self.get_parameter('acceptance_radius').value
        self.hover_duration = self.get_parameter('hover_after_reach').value
        activate_patrol = self.get_parameter('activate_patrol').value
        self.position_tolerance = self.get_parameter('position_tolerance').value
        self.velocity_tolerance = self.get_parameter('velocity_tolerance').value
        self.segment_distance = self.get_parameter('segment_distance').value
        self.post_arrival_hover = self.get_parameter('post_arrival_hover').value

        # === 2. 初始化动态航点队列（存储 ENU 坐标）===
        # 使用 deque 实现高效队首弹出、队尾追加
        self.waypoint_queue = deque()

        # 如果指定了 YAML 文件，则加载初始航点
        if wp_file:
            if not activate_patrol:
                try:
                    self.get_logger().info("当前模式为自由飞行模式")
                    with open(wp_file, 'r') as f:
                        data = yaml.safe_load(f)
                        initial_wps = data.get('waypoints', [])
                        for wp in initial_wps:
                            # 确保每个航点包含 x, y, z
                            if all(k in wp for k in ['x', 'y', 'z']):
                                self.waypoint_queue.append(wp)
                            else:
                                self.get_logger().warn(f"Invalid waypoint in YAML: {wp}")
                        
                        # 对路径进行细化分段
                        self.waypoint_queue = deque(interpolate_path(list(self.waypoint_queue), self.segment_distance))
                        self.get_logger().info(f'Loaded {len(initial_wps)} initial waypoints from {wp_file}, '
                                              f'interpolated to {len(self.waypoint_queue)} waypoints.')
                except Exception as e:
                    self.get_logger().error(f"Failed to load waypoints file: {e}")
            else:
                try:
                    self.get_logger().info("当前模式为巡检模式")
                    quad_ned = []
                    with open(wp_file, 'r') as f:
                        data = yaml.safe_load(f)
                        initial_wps = data.get('patrol_rectangle', [])
                        for wp in initial_wps:
                            if all(k in wp for k in ['x', 'y', 'z']):
                                quad_ned.append([wp['x'],wp['y'],wp['z']])
                        self.get_logger().info(f'loaded patrol rectangle points from {wp_file}')   
                        sp =  data.get('start_position', []) 
                        start_point = [sp['x'],sp['y'],sp['z']]
                        flight_d = data.get('fly_depth', [])
                        spacing = data.get('spacing', [])
                        scan_angle_deg = data.get('scan_angle_deg', [])
                    self.get_logger().info(f'loaded all params: \n start_point:{start_point} \n flight_d:{flight_d} \n spacing:{spacing} \n scan_angle_deg:{scan_angle_deg}')
                    path = generate_coverage_path_ned_relative(
                        quad_vertices_ned=quad_ned,
                        start_point_ned=start_point,
                        flight_heigt=flight_d,
                        spacing=spacing,
                        scan_angle_deg=scan_angle_deg   # 沿 East 方向飞行（扫描线南北等距）
                    )
                    
                    # 对巡检路径进行细化分段
                    interpolated_path = interpolate_path(path, self.segment_distance)
                    for points in interpolated_path:
                        self.waypoint_queue.append(points)
                        
                    self.get_logger().info(f'Generated patrol path with {len(interpolated_path)} waypoints after interpolation.')
                except Exception as e:
                    self.get_logger().error(f"Failed to plan patrol path: {e}")
        self.get_logger().info(f'Final waypoint queue has {len(self.waypoint_queue)} points.')
                    
        # === 3. 初始化状态变量 ===
        self.is_hovering = False           # 是否处于"到达后悬停"阶段
        self.hover_start_time = None       # 悬停开始时刻（用于计时）
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        self.in_offboard = False
        self.arrive_num = 0
        self.current_pose = None
        self.current_velocity = None
        self.waiting_for_stability = False  # 是否正在等待稳定
        self.stability_check_start_time = None  # 开始检查稳定性的时间
        self.has_started_inspection = False  # 是否已经开始巡检
        self.is_first_takeoff = True  # 是否是首次起飞
        self.takeoff_completed = False  # 起飞是否完成
        self.continue_hover_start_time = None  # 继续悬停开始时间
        self.continue_hover_duration = 0.0     # 继续悬停持续时间
        self.should_continue_hover = False     # 是否需要继续悬停

        # === 4. 创建发布器（发送控制指令给 PX4）===
        # 注意：PX4 的 /fmu/in/* 主题要求 BEST_EFFORT QoS
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10
        )
        
        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10
        )
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10
        )
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', 10
        )
        self.fly_status_pub = self.create_publisher(
            Bool, '/drone/fly_status', 10
        )
        self.inspection_pub = self.create_publisher(
            Bool, '/drone/inspection', 10
        )
        
        # === 5. 创建订阅器 ===
        # 5.1 订阅无人机当前位姿（ENU 坐标系）
        self.pose_sub = self.create_subscription(
            PoseStamped,
            '/drone/pose',
            self.pose_callback,
            qos  # 默认 Reliable QoS，适用于大多数 pose 主题
        )

        # 5.2 订阅无人机当前速度（ENU 坐标系）
        self.twist_sub = self.create_subscription(
            TwistStamped,
            '/drone/twist',
            self.twist_callback,
            qos
        )

        # 5.3 订阅用户新增航点（ENU 坐标系）
        # 消息类型：PointStamped，仅使用 .point 字段（x, y, z）
        self.add_wp_sub = self.create_subscription(
            PointStamped,
            '/add_waypoint',
            self.add_waypoint_callback,
            10
        )

        # Subscribers
        self.status_sub = self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1', self.status_callback, qos_profile)
        
        # === 6. 创建定时器（50 Hz）===
        # 定时发送 Offboard 控制信号和目标点
        self.timer = self.create_timer(0.02, self.timer_callback)

        self.get_logger().info(
            f"Dynamic waypoint follower started with:\n"
            f"- Acceptance radius: {self.acceptance_radius}m\n"
            f"- Hover duration: {self.hover_duration}s\n"
            f"- Position tolerance: {self.position_tolerance}m\n"
            f"- Velocity tolerance: {self.velocity_tolerance}m/s\n"
            f"- Segment distance: {self.segment_distance}m\n"
            f"- Post arrival hover: {self.post_arrival_hover}s\n"
            "Send new waypoints via: ros2 topic pub /add_waypoint geometry_msgs/msg/PointStamped '{point: {x: ..., y: ..., z: ...}}'"
        )

    # -------------------------------------------------------------------------
    # 工具函数
    # -------------------------------------------------------------------------

    def enu_to_ned(self, x_enu, y_enu, z_enu):
        """
        将 ENU 坐标 (x=east, y=north, z=up) 转换为 PX4 使用的 NED 坐标 (x=north, y=east, z=down)

        参数:
            x_enu, y_enu, z_enu (float): ENU 坐标

        返回:
            tuple: (x_ned, y_ned, z_ned)
        """
        x_ned = x_enu      # north
        y_ned = y_enu      # east
        z_ned = -z_enu     # down
        return x_ned, y_ned, z_ned
    
    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.param1 = param1
        msg.param2 = param2
        msg.command = command
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.vehicle_command_pub.publish(msg)
        
    def check_stability(self):
        """
        检查无人机是否达到稳定状态
        """
        if self.current_pose is None or self.current_velocity is None:
            return False
            
        if not self.waypoint_queue:
            return False
            
        target = self.waypoint_queue[0]
        
        # 检查位置是否在容差范围内
        pos_error = math.sqrt(
            (self.current_pose.position.x - target['x'])**2 +
            (self.current_pose.position.y - target['y'])**2 +
            (self.current_pose.position.z - target['z'])**2
        )
        
        # 检查速度是否在容差范围内
        vel_magnitude = math.sqrt(
            self.current_velocity.linear.x**2 +
            self.current_velocity.linear.y**2 +
            self.current_velocity.linear.z**2
        )
        
        return pos_error <= self.position_tolerance and vel_magnitude <= self.velocity_tolerance

    # -------------------------------------------------------------------------
    # 回调函数
    # -------------------------------------------------------------------------
    def status_callback(self, msg):
        self.nav_state = msg.nav_state
        self.arming_state = msg.arming_state
        
    def twist_callback(self, msg):
        """
        处理无人机当前速度反馈
        """
        self.current_velocity = msg.twist
        
    def add_waypoint_callback(self, msg):
        """
        接收用户通过 /add_waypoint 发送的新航点，并加入队列尾部

        消息格式: geometry_msgs/PointStamped
        - 只使用 msg.point.x, .y, .z（ENU 坐标）
        - header 可忽略
        """
        wp = {
            'x': float(msg.point.x),
            'y': float(msg.point.y),
            'z': float(msg.point.z)
        }
        
        # 对新添加的航点进行插值细化
        if self.waypoint_queue:
            last_wp = self.waypoint_queue[-1]
            new_path_segment = [{'x': last_wp['x'], 'y': last_wp['y'], 'z': last_wp['z']},
                               {'x': wp['x'], 'y': wp['y'], 'z': wp['z']}]
            interpolated_segment = interpolate_path(new_path_segment, self.segment_distance)
            # 移除第一个点（因为它和上一个点相同）
            for point in interpolated_segment[1:]:
                self.waypoint_queue.append(point)
        else:
            self.waypoint_queue.append(wp)
            
        self.get_logger().info(
            f"Added new waypoint (ENU): x={wp['x']:.2f}, y={wp['y']:.2f}, z={wp['z']:.2f} | "
            f"Queue size: {len(self.waypoint_queue)}"
        )

    def pose_callback(self, msg):
        """
        处理无人机当前位置反馈，判断是否到达当前目标点

        逻辑：
        - 若队列为空 或 正在悬停 → 不做处理
        - 否则计算当前位置与队首目标点的距离
        - 若距离 ≤ acceptance_radius → 触发悬停状态
        """
        # 更新当前位置
        self.current_pose = msg.pose
        
        # 提前返回条件
        if not self.waypoint_queue or self.is_hovering:
            return

        # 获取当前位置（ENU）
        current = msg.pose.position
        # 获取队首目标点（ENU）
        target = self.waypoint_queue[0]

        # 计算欧氏距离（ENU 空间内）
        dx = current.x - target['x']
        dy = current.y - target['y']
        dz = current.z - target['z']
        distance = math.sqrt(dx*dx + dy*dy + dz*dz)

        # 判断是否到达
        if distance <= self.acceptance_radius:
            self.is_hovering = True
            self.hover_start_time = self.get_clock().now()
            self.waiting_for_stability = True
            self.stability_check_start_time = self.get_clock().now()
            self.get_logger().info(
                f"✅ Reached waypoint! Position error: {distance:.2f} m. "
                f"Checking stability and will hover for {self.hover_duration} seconds..."
            )

    # -------------------------------------------------------------------------
    # 控制指令发送函数
    # -------------------------------------------------------------------------

    def send_trajectory_setpoint(self, x_enu, y_enu, z_enu):
        """
        向 PX4 发送目标位置（自动完成 ENU → NED 转换）

        参数:
            x_enu, y_enu, z_enu (float): 目标点 ENU 坐标
        """
        x_ned, y_ned, z_ned = self.enu_to_ned(x_enu, y_enu, z_enu)

        msg = TrajectorySetpoint()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)  # 微秒时间戳
        msg.position = [x_ned, y_ned, z_ned]
        msg.yaw = float('nan')  # 保持当前偏航角（PX4 会忽略 NaN）
        self.trajectory_pub.publish(msg)

    def publish_offboard_control_mode(self):
        """定期发送 Offboard 控制模式信号（必须以 >2Hz 频率发送）"""
        msg = OffboardControlMode()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.position = True  # 启用位置控制
        # 其他字段（velocity, acceleration 等）默认为 False
        self.offboard_mode_pub.publish(msg)

    def arm(self):
        """发送解锁（ARM）命令"""
        cmd = VehicleCommand()
        cmd.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        cmd.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
        cmd.param1 = 1.0  # 1 = arm, 0 = disarm
        # 目标系统设置（通常为 1）
        cmd.target_system = 1
        cmd.target_component = 1
        cmd.source_system = 1
        cmd.source_component = 1
        cmd.from_external = True
        self.vehicle_command_pub.publish(cmd)

    def set_offboard_mode(self):
        """发送切换至 Offboard 模式的命令"""
        cmd = VehicleCommand()
        cmd.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        cmd.command = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
        cmd.param1 = 1.0  # base mode: custom
        cmd.param2 = 6.0  # custom mode: offboard
        cmd.target_system = 1
        cmd.target_component = 1
        cmd.source_system = 1
        cmd.source_component = 1
        cmd.from_external = True
        self.vehicle_command_pub.publish(cmd)

    # -------------------------------------------------------------------------
    # 主循环回调
    # -------------------------------------------------------------------------

    def timer_callback(self):
        """
        定时器主回调（50 Hz）
        负责：
        1. 发送 Offboard 控制模式心跳
        2. 初始化：ARM + 切换 Offboard 模式（仅一次）
        3. 执行航点队列逻辑
        """
        # 必须持续发送 Offboard 控制模式信号
        self.publish_offboard_control_mode()

        # Arm and switch to Offboard if not already
        if self.arming_state == VehicleStatus.ARMING_STATE_DISARMED:
            self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            return

        if not self.in_offboard:
            if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            else:
                self.in_offboard = True
            return

        # 若无航点，直接返回
        if not self.waypoint_queue:
            # 如果没有航点了，让无人机悬停
            if self.current_pose:
                self.send_trajectory_setpoint(
                    self.current_pose.position.x,
                    self.current_pose.position.y,
                    self.current_pose.position.z
                )
                
            # 发送巡检结束话题
            if not self.takeoff_completed:
                self.takeoff_completed = True

        # 获取当前目标点（队首）
        current_wp = self.waypoint_queue[0]
        
        if self.is_hovering:
            # 悬停阶段：继续发送当前点以维持位置
            self.send_trajectory_setpoint(current_wp['x'], current_wp['y'], current_wp['z'])
            
            # 检查是否达到稳定状态
            if self.waiting_for_stability:
                if self.check_stability():
                    # 达到稳定状态，发送通知
                    msg = Bool()
                    msg.data = True
                    self.fly_status_pub.publish(msg)
                    self.get_logger().info("✅ Drone reached stable state at waypoint")
                    
                    self.waiting_for_stability = False
                    # 添加悬停计时器，让无人机在发送信号后继续悬停几秒钟
                    self.continue_hover_start_time = self.get_clock().now()  # 记录继续悬停开始时间
                    self.continue_hover_duration = self.post_arrival_hover  # 继续悬停几秒（可根据需要调整）
                    self.should_continue_hover = True  # 标记需要继续悬停
                    
                else:
                    # 继续检查稳定性
                    elapsed_stability_time = (self.get_clock().now() - self.stability_check_start_time).nanoseconds / 1e9
                    if elapsed_stability_time > 5.0:  # 超过5秒仍未稳定，强制进入悬停
                        msg = Bool()
                        msg.data = True
                        self.fly_status_pub.publish(msg)
                        self.get_logger().info("⚠️ Timeout waiting for stability, proceeding with hover")
                            
                        self.waiting_for_stability = False
                        # 添加悬停计时器，让无人机在发送信号后继续悬停几秒钟
                        self.continue_hover_start_time = self.get_clock().now()  # 记录继续悬停开始时间
                        self.continue_hover_duration = self.post_arrival_hover  # 继续悬停几秒（可根据需要调整）
                        self.should_continue_hover = True  # 标记需要继续悬停
            
            # 检查是否需要继续悬停
            elif hasattr(self, 'should_continue_hover') and self.should_continue_hover:
                continue_hover_elapsed = (self.get_clock().now() - self.continue_hover_start_time).nanoseconds / 1e9
                if continue_hover_elapsed >= self.continue_hover_duration:
                    # 继续悬停时间结束，开始正常的悬停计时
                    self.should_continue_hover = False
                    # 重新开始正常的悬停计时
                    self.hover_start_time = self.get_clock().now()
                else:
                    # 继续悬停
                    pass
            
            # 检查悬停时间是否结束
            elif not (hasattr(self, 'should_continue_hover') and self.should_continue_hover):
                elapsed_sec = (self.get_clock().now() - self.hover_start_time).nanoseconds / 1e9
                if elapsed_sec >= self.hover_duration:
                    # 弹出已完成的航点
                    self.arrive_num += 1
                    if self.arrive_num > 0:
                        start_msg = Bool()
                        start_msg.data = True
                        self.inspection_pub.publish(start_msg)
                    finished_wp = self.waypoint_queue.popleft()
                    self.is_hovering = False
                    self.waiting_for_stability = False
                    if hasattr(self, 'should_continue_hover'):
                        delattr(self, 'should_continue_hover')  # 清除继续悬停标志
                    self.get_logger().info(
                        f"Finished waypoint: ({finished_wp['x']:.2f}, {finished_wp['y']:.2f}, {finished_wp['z']:.2f}). "
                        f"Already arrived {self.arrive_num} points, Remaining queue size: {len(self.waypoint_queue)}"
                    )
                    # 检查是否全部完成
                    if not self.waypoint_queue:
                        msg = Bool()
                        msg.data = False
                        self.fly_status_pub.publish(msg)
                        end_msg = Bool()
                        end_msg.data = False
                        self.inspection_pub.publish(end_msg)
                        self.get_logger().info("🎉 All waypoints completed!")
        else:
            # 正常飞行阶段：飞往当前目标点
            self.get_logger().info(f"flying to {current_wp}")
            self.send_trajectory_setpoint(current_wp['x'], current_wp['y'], current_wp['z'])


# -------------------------------------------------------------------------
# 主函数
# -------------------------------------------------------------------------

def main(args=None):
    """ROS 2 节点入口"""
    rclpy.init(args=args)
    node = DynamicWaypointFollower()
    try:
        rclpy.spin(node)  
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()