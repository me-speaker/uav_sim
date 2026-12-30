#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import threading
from tf2_ros import TransformBroadcaster
from std_msgs.msg import Empty
from scipy.spatial.transform import Rotation as R
import numpy as np

class HighFreqStatePublisher(Node):
    def __init__(self):
        super().__init__('perception_core')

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
        self.tf_broadcaster = TransformBroadcaster(self)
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
                
                pose, odom, t = self._state_to_msgs(state)
                
                self.odom_pub.publish(odom)
                self.pose_pub.publish(pose)
                self.tf_broadcaster.sendTransform(t)
                self.get_logger().info("里程计发布正常")
                
            except Exception as e:
                self.get_logger().debug(f"Capture error: {e}")

    def _state_to_msgs(self,state):
        '''unpack state'''
        
        kinematics = state.kinematics_estimated # NED坐标系
        now = self.get_clock().now().to_msg()
        
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        print(kinematics)
        odom.pose.pose.position.x = kinematics.position.x_val
        odom.pose.pose.position.y = kinematics.position.y_val
        odom.pose.pose.position.z = -kinematics.position.z_val
        
        odom.pose.pose.orientation.x = kinematics.orientation.x_val
        odom.pose.pose.orientation.y = kinematics.orientation.y_val
        odom.pose.pose.orientation.z = kinematics.orientation.z_val
        odom.pose.pose.orientation.w = kinematics.orientation.w_val
        
        # # Orientation: NED → ENU
        # q_ned = [kinematics.orientation.x_val,
        #         kinematics.orientation.y_val,
        #         kinematics.orientation.z_val,
        #         kinematics.orientation.w_val]  # [x, y, z, w] for scipy

        # # 构建 NED 到 ENU 的旋转矩阵
        # R_NED_to_ENU = np.array([
        #     [0.0, 1.0, 0.0],
        #     [1.0, 0.0, 0.0],
        #     [0.0, 0.0, -1.0]
        # ])

        # # 将 AirSim 的 NED 四元数转为旋转矩阵
        # rot_ned = R.from_quat(q_ned)
        # rot_matrix_ned = rot_ned.as_matrix()

        # # 应用坐标系变换: R_enu = R_NED_to_ENU @ R_ned
        # rot_matrix_enu = R_NED_to_ENU @ rot_matrix_ned
        # rot_enu = R.from_matrix(rot_matrix_enu)

        # # 转回四元数 [x, y, z, w]
        # q_enu = rot_enu.as_quat()

        # odom.pose.pose.orientation.x = q_enu[0]
        # odom.pose.pose.orientation.y = q_enu[1]
        # odom.pose.pose.orientation.z = q_enu[2]
        # odom.pose.pose.orientation.w = q_enu[3]

        # Linear velocity: NED → ENU
        odom.twist.twist.linear.x = kinematics.linear_velocity.y_val   # East
        odom.twist.twist.linear.y = kinematics.linear_velocity.x_val   # North
        odom.twist.twist.linear.z = -kinematics.linear_velocity.z_val  # Up

        # Angular velocity: NED → ENU
        odom.twist.twist.angular.x = -kinematics.angular_velocity.y_val
        odom.twist.twist.angular.y = -kinematics.angular_velocity.x_val
        odom.twist.twist.angular.z = kinematics.angular_velocity.z_val
        
        t = TransformStamped()
        
        t.header.stamp = now
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        
        t.transform.translation.x = odom.pose.pose.position.x
        t.transform.translation.y = odom.pose.pose.position.y
        t.transform.translation.z = odom.pose.pose.position.z
        t.transform.rotation.x = odom.pose.pose.orientation.x
        t.transform.rotation.y = odom.pose.pose.orientation.y
        t.transform.rotation.z = odom.pose.pose.orientation.z
        t.transform.rotation.w = odom.pose.pose.orientation.w
        
        pose = PoseStamped()
        pose.header = odom.header
        pose.pose = odom.pose.pose     
           
        return pose, odom, t
        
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