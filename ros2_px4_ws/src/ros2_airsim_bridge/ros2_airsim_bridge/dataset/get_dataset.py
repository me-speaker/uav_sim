#!/usr/bin/env python3
'''
uav_airsim_ws.src.ros2_airsim_bridge.ros2_airsim_bridge.dataset.get_dataset 的 Docstring

Functions:
    控制AirSim的仿真启停
    输出每一帧时间上绝对对齐的传感器数据
tips:
    保存数据集文件的目录格式应该如下：
    .
    ├── camera
    ├── configs
    ├── lidar
    └── odoms
'''
import rclpy
from rclpy.node import Node
import pickle
from std_msgs.msg import Bool
from sensor_msgs.msg import Image, PointCloud2, Imu, NavSatFix, PointField
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, TwistStamped
import airsim
import numpy as np
import time
import cv2
from cv_bridge import CvBridge
from pathlib import Path
from PIL import Image as PILImage # 重命名，避免与sensor消息类型覆盖
from collections import defaultdict

class SingleAirSimPerception(Node):
    def __init__(self):
        super().__init__('uavformer_dataset')

        # === 声明参数 ===
        self.declare_parameter('host_ip', '192.168.3.4')
        self.declare_parameter('host_port', 41451)
        self.declare_parameter('vehicle_name', 'uav01')
        self.declare_parameter('publish_rate_hz', 3.0)
        self.declare_parameter('reconnect_interval_sec', 2.0)
        self.declare_parameter('start_save', False)
        self.declare_parameter('save_root', '/mnt/disk01/datasets/UAVFormer/sunny/PARK')
        self.declare_parameter('step_time', 0.1)

        host_ip = self.get_parameter('host_ip').value
        host_port = self.get_parameter('host_port').value
        vehicle_name = self.get_parameter('vehicle_name').value
        rate_hz = self.get_parameter('publish_rate_hz').value
        reconnect_interval = self.get_parameter('reconnect_interval_sec').value
        self.start_save = self.get_parameter('start_save').value
        save_root = Path(self.get_parameter('save_root').value)
        self.step_time = self.get_parameter('step_time').value
        
        # === 导入并初始化通用 AirSim 客户端 ===
        try:
            from ros2_airsim_bridge.airsim_client_wrapper import AirSimClient
        except ImportError as e:
            self.get_logger().fatal(f"无法导入 RobustAirSimClient: {e}")
            raise

        self.airsim_client = AirSimClient(
            host_ip=host_ip,
            host_port=host_port,
            vehicle_name=vehicle_name,
            reconnect_interval_sec=reconnect_interval,
            logger=self.get_logger()
        )

        # ===变量定义=== #
        self.vehicle_name = vehicle_name
        self.bridge = CvBridge()
        self.image_request = airsim.ImageRequest("0", airsim.ImageType.Scene, False, False)
        self.sample_infos = defaultdict(dict)
        self.start_collect = [0 , 0] # onehot编码，用于表征当前任务状态, 00为尚未开始采集，11为正在采集， 01为采集结束
        self.frame_num = 0 # 计数君，记录一共进行了多少仿真帧
        if self.start_save:
            self.cam_root = save_root / str('camera')
            self.lidar_root = save_root / str('orin_lidar')
            self.odom_root = save_root / str('odoms')
            self.cfg_root = save_root / 'configs' / 'sample_infos.pkl'

        self.get_logger().info(f"数据保存路径: {self.cam_root, self.lidar_root, self.odom_root, self.cfg_root}")
        time.sleep(5.0)  # 等待AirSim服务稳定
        # 订阅器
        self.fly_status_sub = self.create_subscription(Bool,'/drone/inspection',self.fly_status_callback,10)
        self.collect_once = self.create_subscription(Bool,'/drone/fly_status',self.collect_data_callback,10)
        # === ROS2 发布器 ===
        self.image_pub = self.create_publisher(Image, 'drone/camera/image_raw', 10)
        self.lidar_pub = self.create_publisher(PointCloud2, 'drone/lidar/points', 10)

        # === 启动定时发布 ===
        self.start_time_sim = self.get_clock().now()
        self.pause_time = 0
        self.sim_time = 0
        timer_period = 1.0 / rate_hz
        self.timer = self.create_timer(timer_period, self.monitor)

        self.get_logger().info("感知节点启动完成（使用复用 AirSim 客户端）")

    def collect_data_callback(self, msg):
        """接收布尔消息并触发数据采集"""
        # 检查消息数据是否为True，决定是否执行数据采集
        if msg.data:
            self.collect_data()

    def collect_data(self):
        """获取并发布传感器数据"""  
        # 自动处理重连，返回有效 client
        self.client = self.airsim_client.get_client()
        self.client.simPause(True)    
        try:            
            status = {
            'odometry': False,
            'camera': False,
            'lidar': False,
            }
            self.frame_num += 1
            
            # 在暂停仿真下强制获取同一个时间戳下的传感器数据
            before_pause_now = self.get_clock().now() # 获取时间戳
            now = before_pause_now.to_msg()
            frame_id = self.vehicle_name    # 将载具名作为frame_id
                    
            try:
                responses = self.client.simGetImages([self.image_request], vehicle_name=self.vehicle_name)
                response = responses[0]
                # self.get_logger().info(f"{response.camera_orientation}")
                sim_time_now = response.time_stamp                                
                lidar_data = self.client.getLidarData(vehicle_name=self.vehicle_name)
                # self.get_logger().info(f"{lidar_data.time_stamp}")
                odom_state = self.client.simGetGroundTruthKinematics(vehicle_name=self.vehicle_name)
                # self.get_logger().info(f'{odom_state.timestamp}')  
            except Exception as e:
                self.get_logger().error(f"在暂停状态下获取数据失败: {e}")
            
            # 发布和储存数据
            if self.start_save:
                order = f"{self.frame_num:06d}"
                odom_pth = self.odom_root / f'{order}.txt'
                cam_pth = self.cam_root / f'{order}.png'
                lidar_pth = self.lidar_root / f'{order}.txt'
                self.sample_infos[order]['ordered_path'] = {
                    'odom_path' : odom_pth,
                    'cam_pth' : cam_pth,
                    'lidar_pth' : lidar_pth
                }
                self.sample_infos[order]['timestamp'] = before_pause_now.nanoseconds / 1e9
                self.sample_infos[order]['sim_time'] = response.time_stamp
            else:
                odom_pth = []
                cam_pth = []
                lidar_pth = []
            # --- Odometry and Pose ---
            status['odometry'] = self.get_odom_pose(odom_state,now,odom_pth)
            # --- Camera ---
            status['camera'] = self.pub_camera(response,now,cam_pth)
            # --- LiDAR ---
            status['lidar'] = self.pub_lidar(lidar_data,now,lidar_pth)
            self._print_sensor_status(status)                        
        
        except Exception as e:
            self.get_logger().error(f"感知数据获取失败: {e}")
        self.client.simPause(False)
    
    def monitor(self):
        '''监视当前任务状态，结束任务时储存数据'''
        if (not self.start_collect[0]) and self.start_collect[1] and self.start_save:
            try:
                with open(self.cfg_root, "wb") as f:
                    pickle.dump(self.sample_infos, f)
                self.get_logger().info(f"本次采集完成！")
            except Exception as e:
                self.get_logger().info(f"由于{e}，储存失败")
        elif not self.start_collect[1]: 
            if self.start_save:
                self.get_logger().info('will start collecting after the uav arrives place...')
            else:
                self.get_logger().info('no need to save')

    def one_step_sim(self, step_time):
        '''airsim simulation control, can ask airsim to simulate for one step time'''
        self.client.simPause(False) # 启动仿真
        time.sleep(step_time)
        self.client.simPause(True) # 暂停仿真  
                   
    def fly_status_callback(self,msg):
        if msg.data:
            self.start_collect = [1,1]
        else:
            self.start_collect = [0,1]

    def pub_camera(self,response,now,pth):
            if response:
                img1d = np.frombuffer(response.image_data_uint8, dtype=np.uint8)
                img_bgr = img1d.reshape(response.height, response.width, 3)
                # 注意：AirSim 返回的是BGR！
                img_rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)  # 转成BGR
                
                img_msg = self.bridge.cv2_to_imgmsg(img_rgb, encoding="rgb8")
                # self.get_logger().info(f"{img_msg.encoding}")
                img_msg.header.stamp = now
                # img_msg.header.frame_id = frame_id + "/camera_link"
                self.image_pub.publish(img_msg)
                
                if self.start_save:
                    img = PILImage.fromarray(img_rgb, mode='RGB')
                    img.save(pth)
                return True
            else:
                self.get_logger().warn(f"数据获取异常: camera")  
                return False
            
    def pub_lidar(self, lidar_data, now, pth):
        '''处理和发布点云'''
        if lidar_data:
            points = np.array(lidar_data.point_cloud, dtype=np.float32).reshape(-1, 3)
            # points[:, 1] = -points[:, 1]
            # points[:, 2] = -points[:, 2]
            # self.get_logger().info(f'当前帧点云数量为{points.shape[0]}')
            # if self.frame_num == 0:
            #     initial_height = np.mean(points[:,2])
            #     self.get_logger().info(f'初始高度为{initial_height}')
            cloud = PointCloud2()
            cloud.header.stamp = now
            cloud.header.frame_id = "lidar_link"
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
            if self.start_save:
                np.savetxt(pth,points,fmt="%.6f")
                # self.get_logger().info(f"{pth}")
            return True
        else:
            self.get_logger().debug(f"LiDAR fetch skipped: lidar")
            return False
    
    def get_odom_pose(self, odom_state, now, pth):
            # 获取状态
            if odom_state:
                odom = Odometry()

                kinematics = odom_state
                
                odom.header.stamp = now                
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
                
                pose_msg = PoseStamped()
                pose_msg.header = odom.header
                pose_msg.pose = odom.pose.pose
                
                if self.start_save:
                    with open(pth, 'w') as f:
                        line = f"{odom.pose.pose.position.x} {odom.pose.pose.position.y} {odom.pose.pose.position.z} {odom.pose.pose.orientation.w} {odom.pose.pose.orientation.x} {odom.pose.pose.orientation.y} {odom.pose.pose.orientation.z}"
                        f.write(line)
                return True
            else:
                self.get_logger().warn(f"数据获取异常: odom")      
                return False
                
    def _print_sensor_status(self, status):
        """打印传感器接收状态"""
        log_str = f"第{self.frame_num}帧传感器数据接收状态:"
        for sensor, ok in status.items():
            mark = "✅" if ok else "miss"
            log_str += f"{mark} {sensor} "
        self.get_logger().info(log_str)

def main(args=None):
    rclpy.init(args=args)
    node = SingleAirSimPerception()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()