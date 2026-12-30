#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
import time
import airsim

class AirSimExecutorNode(Node):
    def __init__(self):
        super().__init__('airsim_executor')

        # === 声明参数 ===
        self.declare_parameter('host_ip', '127.0.0.1')
        self.declare_parameter('host_port', 41451)
        self.declare_parameter('vehicle_name', 'Drone1')
        self.declare_parameter('default_speed', 3.0)
        self.declare_parameter('reconnect_interval_sec', 2.0)

        host_ip = self.get_parameter('host_ip').value
        host_port = self.get_parameter('host_port').value
        vehicle_name = self.get_parameter('vehicle_name').value
        self.default_speed = self.get_parameter('default_speed').value
        reconnect_interval = self.get_parameter('reconnect_interval_sec').value

        # === 初始化复用的 AirSim 客户端 ===
        try:
            from ros2_airsim_bridge.airsim_client_wrapper import AirSimClient
        except ImportError as e:
            self.get_logger().fatal(f"无法导入 AirSimClient: {e}")
            raise

        self.airsim_client = AirSimClient(
            host_ip=host_ip,
            host_port=host_port,
            vehicle_name=vehicle_name,
            reconnect_interval_sec=reconnect_interval,
            logger=self.get_logger()
        )
        self.vehicle_name = vehicle_name

        # === 状态变量 ===
        self.is_moving = False

        # === ROS2 接口 ===
        self.subscription = self.create_subscription(
            PoseStamped, '/drone/target_pose', self.target_callback, 10
        )
        self.status_pub = self.create_publisher(String, '/drone/execution_status', 10)

        self.get_logger().info("执行节点启动完成")

    def target_callback(self, msg: PoseStamped):
        """接收目标位姿并执行移动"""
        x = msg.pose.position.x
        y = msg.pose.position.y
        z = msg.pose.position.z

        self.get_logger().info(f"收到目标: ({x:.2f}, {y:.2f}, {z:.2f})")

        # 获取客户端（阻塞直到连接成功，因为这是关键控制指令）
        client = self.airsim_client.get_client()
        if client is None:
            self.get_logger().error("无法获取 AirSim 客户端")
            self.status_pub.publish(String(data="ERROR"))
            return

        # 确保控制权
        try:
            client.enableApiControl(True, vehicle_name=self.vehicle_name)
            client.armDisarm(True, vehicle_name=self.vehicle_name)
        except Exception as e:
            self.get_logger().error(f"无法获取控制权: {e}")
            self.status_pub.publish(String(data="ERROR"))
            return

        # 执行移动
        self._execute_move(client, x, y, z)

    def _execute_move(self, client, x, y, z):
        """执行移动指令"""
        self.is_moving = True
        self.status_pub.publish(String(data="MOVING"))

        try:
            self.get_logger().info(f"飞往 ({x:.2f}, {y:.2f}, {z:.2f}) @ {self.default_speed} m/s")

            # 注意：AirSim 默认使用 NED 坐标系（Z 向下为正）
            future = client.moveToPositionAsync(
                x, y, z,
                velocity=self.default_speed,
                vehicle_name=self.vehicle_name,
                drivetrain=airsim.DrivetrainType.MaxDegreeOfFreedom,
                yaw_mode=airsim.YawMode(is_rate=False, yaw_or_rate=0),
                timeout_sec=60
            )

            # 等待完成
            result = future.join()
            if result:
                self.get_logger().info("到达目标")
                self.status_pub.publish(String(data="REACHED"))
            else:
                self.get_logger().warn("移动超时（可能仍在飞行）")
                self.status_pub.publish(String(data="TIMEOUT"))

        except Exception as e:
            self.get_logger().error(f"执行失败: {e}")
            self.status_pub.publish(String(data="ERROR"))
        finally:
            self.is_moving = False

    def destroy_node(self):
        """清理资源"""
        try:
            client = self.airsim_client.client
            if client and self.airsim_client.connected:
                client.armDisarm(False, vehicle_name=self.vehicle_name)
                client.enableApiControl(False, vehicle_name=self.vehicle_name)
        except Exception as e:
            self.get_logger().warn(f"清理时出错: {e}")
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AirSimExecutorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()