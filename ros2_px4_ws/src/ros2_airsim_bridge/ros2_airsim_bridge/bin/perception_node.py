import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2, Imu, NavSatFix, PointField
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, TwistStamped
import airsim
import numpy as np
import time
import cv2
from cv_bridge import CvBridge

class DroneAirSimPerception(Node):
    def __init__(self):
        super().__init__('drone_airsim_perception')
        
        # ===参数读取=== #
        self.get_paras()
        self.bridge = CvBridge() # cv图像和ros2图像转接器
        self.client = None #判断是否已连接到airsim
        self.timer = None
        self.connected = False
        
        # === ROS 2 发布器 === #
        self.odom_pub = self.create_publisher(Odometry, 'drone/odom', 10)
        self.pose_pub = self.create_publisher(PoseStamped, 'drone/pose', 10)
        self.twist_pub = self.create_publisher(TwistStamped, 'drone/twist', 10)
        self.image_pub = self.create_publisher(Image, 'drone/camera/image_raw', 10)
        self.lidar_pub = self.create_publisher(PointCloud2, 'drone/lidar/points', 10)
        self.gps_pub = self.create_publisher(NavSatFix, 'drone/gps/fix', 10)
        self.imu_pub = self.create_publisher(Imu, 'drone/imu/data', 10)
        
        # ===启动主循环=== #
        self._connect_and_run()

    def get_paras(self):
        '''读取参数'''
        # self.declare_parameter('auto_start_airsim', False)
        # self.declare_parameter('airsim_executable', '')
        # self.declare_parameter('airsim_working_dir', '')
        self.declare_parameter('host_ip', '192.168.3.4')
        self.declare_parameter('host_port', 41451)
        self.declare_parameter('vehicle_name', 'uav01')
        self.declare_parameter('update_frequency', 20.0)  # Hz
        self.declare_parameter('reconnect_interval_sec', 2.0)  # 重连间隔

        # self.auto_start = self.get_parameter('auto_start_airsim').value
        # self.airsim_exe = self.get_parameter('airsim_executable').value
        # self.working_dir = self.get_parameter('airsim_working_dir').value or (os.path.dirname(self.airsim_exe) if self.airsim_exe else '')
        self.host_ip = self.get_parameter('host_ip').value
        self.host_port = self.get_parameter('host_port').value
        self.vehicle_name = self.get_parameter('vehicle_name').value
        self.freq = self.get_parameter('update_frequency').value    
        self.reconnect_interval = self.get_parameter('reconnect_interval_sec').value
          
    def _connect_and_run(self):
        """尝试连接 AirSim，成功后启动定时器"""
        while rclpy.ok():
            try:
                if not self.client:
                    self.client = airsim.MultirotorClient(
                        ip=self.host_ip,
                        port=self.host_port,
                        timeout_value=5  # 5秒超时
                    )
                self.client.confirmConnection()
                self.get_logger().info(f"成功连接到 AirSim ({self.host_ip}:{self.host_port})")
                self.connected = True

                # 启动数据发布定时器
                if self.timer is None:
                    self.timer = self.create_timer(1.0 / self.freq, self.publish_drone_data)

                # 正常运行中：让 ROS spin 处理回调
                while rclpy.ok() and self.connected:
                    rclpy.spin_once(self, timeout_sec=0.1)
                    # 检查连接是否仍有效（可选）
                    try:
                        self.client.ping()
                    except:
                        self.get_logger().warn("AirSim 连接丢失，准备重连...")
                        self.connected = False
                        break
                    
            except Exception as e:
                self.get_logger().warn(f"连接 AirSim 失败: {e}. {self.reconnect_interval} 秒后重试...")
                self.connected = False
                if self.timer:
                    self.timer.cancel()
                    self.timer = None
                self.client = None
                time.sleep(self.reconnect_interval)

    def publish_drone_data(self):
        '''发布无人机的所有信息'''
        
        status = {
        'odometry': False,
        'pose': False,
        'camera': False,
        'lidar': False,
        'gps': False,
        'imu': False
        }
     
        if not self.connected or self.client is None:
            return
        
        now = self.get_clock().now().to_msg() # 获取时间戳
        frame_id = self.vehicle_name    # 将载具名作为frame_id
        
        try:
            kinematics = self.client.getMultirotorState(vehicle_name=self.vehicle_name).kinematics_estimated
        except Exception as e:
            self.get_logger().warn(f"⚠️ 数据获取异常: {e}")
            self.connected = False  # 触发重连
            
        # --- Odometry ---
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
        
        self.odom_pub.publish(odom)
        
        
        # --- Pose ---
        pose_msg = PoseStamped()
        pose_msg.header = odom.header
        pose_msg.pose = odom.pose.pose
        self.pose_pub.publish(pose_msg)
        
        status['odometry'] = True
        status['pose'] = True  # pose 依赖 odom 数据
        
        # --- Camera ---
        try:
            responses = self.client.simGetImage("0", airsim.ImageType.Scene)
            img_raw = np.frombuffer(responses, dtype=np.uint8)
            img_bgr = cv2.imdecode(img_raw, cv2.IMREAD_COLOR)
            if img_bgr is None:
                self.get_logger().error("❌ cv2.imdecode 失败，图像数据损坏")
                pass
            
            img_msg = self.bridge.cv2_to_imgmsg(img_bgr, encoding="bgr8")
            img_msg.header.stamp = now
            img_msg.header.frame_id = frame_id + "/camera_link"
            self.image_pub.publish(img_msg)
            status['camera'] = True
        except Exception as e:
            self.get_logger().debug(f"Camera fetch skipped: {e}")
            
        # --- LiDAR ---
        try:
            lidar_data = self.client.getLidarData(vehicle_name=self.vehicle_name)
            if lidar_data.point_cloud:
                points = np.array(lidar_data.point_cloud, dtype=np.float32).reshape(-1, 3)
                if points.size > 0:
                    cloud = PointCloud2()
                    cloud.header.stamp = now
                    cloud.header.frame_id = frame_id + "/lidar_link"
                    cloud.height = 1
                    cloud.width = points.shape[0]
                    cloud.fields = [
                        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1)
                    ]
                    cloud.is_bigendian = False
                    cloud.point_step = 12
                    cloud.row_step = cloud.point_step * cloud.width
                    cloud.is_dense = True
                    cloud.data = points.tobytes()
                    self.lidar_pub.publish(cloud)
                    status['lidar'] = True
        except Exception as e:
            self.get_logger().debug(f"LiDAR fetch skipped: {e}")
            
        # --- GPS ---
        try:
            gps_data = self.client.getGpsData(vehicle_name=self.vehicle_name)
            gps_msg = NavSatFix()
            gps_msg.header.stamp = now
            gps_msg.header.frame_id = frame_id + "/gps_link"
            gps_msg.latitude = gps_data.gnss.geo_point.latitude
            gps_msg.longitude = gps_data.gnss.geo_point.longitude
            gps_msg.altitude = gps_data.gnss.geo_point.altitude
            self.gps_pub.publish(gps_msg)
            status['gps'] = True
        except Exception as e:
            self.get_logger().debug(f"GPS fetch skipped: {e}")

        # --- IMU ---
        try:
            imu_data = self.client.getImuData(vehicle_name=self.vehicle_name)
            imu_msg = Imu()
            imu_msg.header.stamp = now
            imu_msg.header.frame_id = frame_id + "/imu_link"
            imu_msg.linear_acceleration.x = imu_data.linear_acceleration.x_val
            imu_msg.linear_acceleration.y = imu_data.linear_acceleration.y_val
            imu_msg.linear_acceleration.z = imu_data.linear_acceleration.z_val
            imu_msg.angular_velocity.x = imu_data.angular_velocity.x_val
            imu_msg.angular_velocity.y = imu_data.angular_velocity.y_val
            imu_msg.angular_velocity.z = imu_data.angular_velocity.z_val
            # 注意：AirSim 的 IMU 不直接提供 orientation（需融合）
            self.imu_pub.publish(imu_msg)
            status['imu'] = True
        except Exception as e:
            self.get_logger().debug(f"IMU fetch skipped: {e}")

        self._print_sensor_status(status)
        
    def _print_sensor_status(self, status):
        """打印传感器接收状态"""
        log_str = "📡 传感器数据接收状态: "
        for sensor, ok in status.items():
            mark = "✅" if ok else "❌"
            log_str += f"{mark} {sensor} "
        self.get_logger().info(log_str)
   
def main(args=None):
    rclpy.init(args=args)
    node = DroneAirSimPerception()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()