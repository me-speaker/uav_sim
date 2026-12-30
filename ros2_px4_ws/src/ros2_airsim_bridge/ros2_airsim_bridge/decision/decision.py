#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from geometry_msgs.msg import PoseStamped
import math
import os
import yaml
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

class SingleDecision(Node):
    def __init__(self):
        super().__init__('single_decision')

        # === 声明参数 ===
        self.declare_parameter('arrival_tolerance', 0.5)
        self.declare_parameter('waypoints_file', '')  # 可选，若未提供则禁用 YAML 模式
        self.declare_parameter('vehicle_frame_id', 'Drone1/base_link')

        self.tolerance = self.get_parameter('arrival_tolerance').value
        self.waypoints_file = self.get_parameter('waypoints_file').value
        self.vehicle_frame = self.get_parameter('vehicle_frame_id').value

        # === 状态变量 ===
        self.current_pose = None
        self.target_queue = []
        self.is_moving = False
        self.waypoints_from_yaml = []

        # === 加载 YAML 航点（如果指定了文件）===
        if self.waypoints_file:
            if os.path.exists(self.waypoints_file):
                self.waypoints_from_yaml = self._load_waypoints_from_yaml(self.waypoints_file)
                if self.waypoints_from_yaml:
                    self.get_logger().info(f"加载{len(self.waypoints_from_yaml)}个YAML 航点")
                else:
                    self.get_logger().warn("YAML航点为空或无效")
            else:
                self.get_logger().warn(f"航点文件不存在:{self.waypoints_file}")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        # === 订阅器 ===
        self.create_subscription(PoseStamped, '/drone/pose', self.pose_callback, qos)
        self.create_subscription(PoseStamped, '/drone/goal', self.manual_goal_callback, 10)      
        self.create_subscription(Bool, '/drone/start_waypoints', self.start_waypoints_callback, 10)  

        # === 发布器 ===
        self.target_pub = self.create_publisher(PoseStamped, '/drone/target_pose', 10)
        self.status_pub = self.create_publisher(String, '/drone/decision_status', 10)

        self.get_logger().info("决策节点启动完成（支持手动目标或YAML航点）")

    def _load_waypoints_from_yaml(self, file_path):
        try:
            with open(file_path, 'r') as f:
                data = yaml.safe_load(f)
            waypoints = []
            for wp in data.get('waypoints', []):
                waypoints.append((float(wp['x']), float(wp['y']), float(wp['z'])))
            return waypoints
        except Exception as e:
            self.get_logger().error(f"解析 YAML 失败: {e}")
            return []

    def pose_callback(self, msg: PoseStamped):
        """接收当前位姿，检查是否到达目标"""
        self.current_pose = msg.pose

        if self.is_moving and self.target_queue:
            current_target = self.target_queue[0]
            if self._is_at_position(current_target):
                self.get_logger().info(f"到达航点: ({current_target[0]:.2f}, {current_target[1]:.2f}, {current_target[2]:.2f})")
                self.target_queue.pop(0)
                self._publish_next_target()

    def _is_at_position(self, target):
        if self.current_pose is None:
            return False
        dx = self.current_pose.position.x - target[0]
        dy = self.current_pose.position.y - target[1]
        dz = self.current_pose.position.z - target[2]
        dist = math.sqrt(dx*dx + dy*dy + dz*dz)
        return dist < self.tolerance

    def _publish_next_target(self):
        if self.target_queue:
            x, y, z = self.target_queue[0]
            target_msg = PoseStamped()
            target_msg.header.stamp = self.get_clock().now().to_msg()
            target_msg.header.frame_id = "map"
            target_msg.pose.position.x = x
            target_msg.pose.position.y = y
            target_msg.pose.position.z = z
            target_msg.pose.orientation.w = 1.0
            self.target_pub.publish(target_msg)
            self.is_moving = True
            self.status_pub.publish(String(data="MOVING"))
            self.get_logger().info(f"飞往目标: ({x:.2f}, {y:.2f}, {z:.2f})")
        else:
            self.is_moving = False
            self.status_pub.publish(String(data="IDLE"))
            self.get_logger().info("任务完成")

    # ===== 回调函数 =====

    def manual_goal_callback(self, msg: PoseStamped):
        """手动目标：抢占式执行单点"""
        x = msg.pose.position.x
        y = msg.pose.position.y
        z = msg.pose.position.z
        self.get_logger().info(f"收到手动目标: ({x:.2f}, {y:.2f}, {z:.2f})")
        self.target_queue = [(x, y, z)]
        self._publish_next_target()

    def start_waypoints_callback(self, msg: Bool):
        """触发 YAML 航点任务（仅当 data=True 且有有效航点）"""
        if not msg.data:
            return
        if not self.waypoints_from_yaml:
            self.get_logger().warn("无有效 YAML 航点，无法启动任务")
            return
        self.get_logger().info("启动 YAML 航点任务")
        self.target_queue = list(self.waypoints_from_yaml)  # 深拷贝
        self._publish_next_target()


def main(args=None):
    rclpy.init(args=args)
    node = SingleDecision()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()