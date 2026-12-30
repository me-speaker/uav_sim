#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import airsim
import threading
import time
from typing import Optional
from std_msgs.msg import Empty

class HighFreqStatePublisher(Node):
    def __init__(self):
        super().__init__('test_node')

        self.declare_parameter('host_ip', '192.168.3.4')
        self.declare_parameter('host_port', 41451)
        self.declare_parameter('vehicle_name', 'uav01')
        self.declare_parameter('publish_rate_hz', 500.0)      # ROS 发布频率
        self.declare_parameter('capture_rate_hz', 100.0)      # 内部采集频率

        host_ip = self.get_parameter('host_ip').value
        host_port = self.get_parameter('host_port').value
        self.vehicle_name = self.get_parameter('vehicle_name').value
        self.publish_rate = self.get_parameter('publish_rate_hz').value
        self.capture_interval = 1.0 / self.get_parameter('capture_rate_hz').value

        # Connect to AirSim
        try:
            from ros2_airsim_bridge.airsim_client_wrapper import AirSimClient
        except ImportError as e:
            self.get_logger().fatal(f"无法导入 RobustAirSimClient: {e}")
            raise

        airsim_client = AirSimClient(
            host_ip=host_ip,
            host_port=host_port,
            vehicle_name=self.vehicle_name,
            reconnect_interval_sec=2,
            logger=self.get_logger()
        )
        self.client = airsim_client.get_client()
    
        self._running = True

        # ROS publisher and timer (keep fixed publish rate, e.g., 100 Hz)
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.odom_pub = self.create_publisher(Odometry, 'drone/odom', qos)
        self.pose_pub = self.create_publisher(PoseStamped, 'drone/pose', qos)
        
        self.get_logger().info(
            f"State publisher: capture @ {1/self.capture_interval:.0f} Hz, publish @ {self.publish_rate} Hz"
        )
        
        # Start high-frequency capture thread
        self.capture_thread = threading.Thread(target=self._capture_loop)
        self.capture_thread.daemon = True
        self.capture_thread.start()

    def _capture_loop(self):
        """High-frequency state capture with precise timing"""
        # next_capture_time = time.perf_counter()
        # interval = self.capture_interval  
        self.get_logger().info("开始采集")
        while rclpy.ok() and self._running:
            try:
                # 执行采集
                state = self.client.getMultirotorState(vehicle_name=self.vehicle_name)
                
                pose , odom = self._state_to_msgs(state)
                self.odom_pub.publish(odom)
                self.pose_pub.publish(pose)
                self.get_logger().info("里程计发布正常")
                
            except Exception as e:
                self.get_logger().debug(f"Capture error: {e}")

    def _state_to_msgs(self,state):
        '''unpack state'''
        
        kinematics = state.kinematics_estimated
        now = self.get_clock().now().to_msg()
        frame_id = self.vehicle_name
        
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = "map"
        odom.child_frame_id = frame_id + "/base_link"
        odom.pose.pose.position.x = kinematics.position.x_val
        odom.pose.pose.position.y = kinematics.position.y_val
        odom.pose.pose.position.z = kinematics.position.z_val
        odom.pose.pose.orientation.w = kinematics.orientation.w_val
        odom.pose.pose.orientation.x = kinematics.orientation.x_val
        odom.pose.pose.orientation.y = kinematics.orientation.y_val
        odom.pose.pose.orientation.z = kinematics.orientation.z_val
        odom.twist.twist.linear.x = kinematics.linear_velocity.x_val
        odom.twist.twist.linear.y = kinematics.linear_velocity.y_val
        odom.twist.twist.linear.z = kinematics.linear_velocity.z_val
        odom.twist.twist.angular.x = kinematics.angular_velocity.x_val
        odom.twist.twist.angular.y = kinematics.angular_velocity.y_val
        odom.twist.twist.angular.z = kinematics.angular_velocity.z_val

        pose = PoseStamped()
        pose.header = odom.header
        pose.pose = odom.pose.pose        
        return pose, odom
        
    def destroy_node(self):
        self._running = False
        if self.capture_thread.is_alive():
            self.capture_thread.join(timeout=0.1)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HighFreqStatePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()