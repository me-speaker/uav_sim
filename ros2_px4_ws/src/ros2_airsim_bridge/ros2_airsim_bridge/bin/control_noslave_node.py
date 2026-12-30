import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from std_msgs.msg import Bool, String
import airsim
import time
import math

class DroneNoSlaveControler(Node):
    def __init__(self):
        super().__init__('airsim_path_follower')

        # === 声明参数 ===
        self.get_paras()
        
        # === 状态变量 ===
        self.client = None
        self.connected = False
        self.current_goal = None
        self.path_goals = []
        self.is_moving = False
        self.last_position = None

        # === 回调组（支持多线程）===
        cb_group = ReentrantCallbackGroup()

        # === 订阅器 ===
        self.create_subscription(
            PoseStamped, '/drone/goal', self.goal_callback, 10, callback_group=cb_group
        )
        self.create_subscription(
            Path, '/drone/path', self.path_callback, 10, callback_group=cb_group
        )

        # === 发布器 ===
        self.status_pub = self.create_publisher(String, '/drone/controller_status', 10)
        self.arrived_pub = self.create_publisher(Bool, '/drone/reached_goal', 10)

        # === 启动连接与主循环 ===
        self.get_logger().info("✈️ AirSim 路径跟随控制器启动中...")
        self._connect_and_run()
    
    def get_paras(self):
        self.declare_parameter('host_ip', '192.168.3.4')
        self.declare_parameter('host_port', 41451)
        self.declare_parameter('vehicle_name', 'uav01')
        self.declare_parameter('default_speed', 4.0)          # m/s
        self.declare_parameter('arrival_tolerance', 0.5)      # 米
        self.declare_parameter('reconnect_interval_sec', 3.0)

        self.host_ip = self.get_parameter('host_ip').value
        self.host_port = self.get_parameter('host_port').value
        self.vehicle_name = self.get_parameter('vehicle_name').value
        self.default_speed = self.get_parameter('default_speed').value
        self.tolerance = self.get_parameter('arrival_tolerance').value
        self.reconnect_interval = self.get_parameter('reconnect_interval_sec').value

    def _connect_and_run(self):
        """连接 AirSim 并进入主循环"""
        while rclpy.ok():
            try:
                if not self.client:
                    self.client = airsim.MultirotorClient(ip=self.host_ip, port=self.host_port, timeout_value=5)
                self.client.confirmConnection()
                self.get_logger().info("✅ 成功连接 AirSim 控制接口")
                self.connected = True
                
                # 声明API控制权限
                self.client.enableApiControl(True, vehicle_name=self.vehicle_name)
                self.get_logger().info("已获取API控制权限")
                
                # 主运行循环
                while rclpy.ok() and self.connected:
                    self._check_arrival()
                    rclpy.spin_once(self, timeout_sec=0.01)

            except Exception as e:
                self.connected = False
                self.is_moving = False
                self.get_logger().warn(f"⚠️ AirSim 控制连接断开: {e}. {self.reconnect_interval}s 后重试...")
                if self.client:
                    self.client = None
                time.sleep(self.reconnect_interval)

    def goal_callback(self, msg: PoseStamped):
        """接收单个目标点"""
        if not self.connected:
            self.get_logger().warn("❌ AirSim 未连接，忽略目标点")
            return

        self.get_logger().info(f"🎯 接收到新目标点: ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}, {msg.pose.position.z:.2f})")
        
        # 取消当前路径
        self.path_goals = []
        self.current_goal = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)
        self._start_move_to(self.current_goal, self.default_speed)

    def path_callback(self, msg: Path):
        """接收路径（多个目标点）"""
        if not self.connected:
            self.get_logger().warn("❌ AirSim 未连接，忽略路径")
            return

        if len(msg.poses) == 0:
            self.get_logger().warn("⚠️ 空路径，忽略")
            return

        self.get_logger().info(f"🛣️ 接收到包含 {len(msg.poses)} 个航点的路径")
        self.path_goals = [
            (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z)
            for pose in msg.poses
        ]
        self._follow_path()

    def _start_move_to(self, point, speed):
        """发送移动指令到 AirSim"""
        try:
            self.is_moving = True
            self.client.moveToPositionAsync(
                x=point[0], y=point[1], z=point[2],  # 目标位置
                velocity=speed, # 期望飞行速度
                drivetrain=airsim.DrivetrainType.MaxDegreeOfFreedom, # 是否允许自由调整航向，这里设置为自由
                yaw_mode=airsim.YawMode(is_rate=False, yaw_or_rate=0) # 机头朝向北方
            ).join()  # 阻塞直到到达（AirSim 内部处理）
            self.is_moving = False
            self.get_logger().info(f"✅ 到达目标点: {point}")
            self.arrived_pub.publish(Bool(data=True))
        except Exception as e:
            self.get_logger().error(f"❌ 移动失败: {e}")
            self.is_moving = False

    def _follow_path(self):
        """依次飞往路径中的每个点"""
        if not self.path_goals:
            return

        self.get_logger().info("🛫 开始执行路径...")
        for i, point in enumerate(self.path_goals):
            self.get_logger().info(f"📍 飞往第 {i+1}/{len(self.path_goals)} 个航点: {point}")
            self._start_move_to(point, self.default_speed)
            if not self.connected:  # 中途断开则退出
                break

        if self.connected:
            self.get_logger().info("🏁 路径执行完成！")
            self.arrived_pub.publish(Bool(data=True))

    def _check_arrival(self):
        """（可选）实时检查是否接近目标（用于非阻塞模式）"""
        # 当前使用 .join() 阻塞模式，此函数可留空或用于状态发布
        if self.connected and not self.is_moving and self.current_goal is None and not self.path_goals:
            status = "IDLE"
        elif self.is_moving:
            status = "MOVING"
        else:
            status = "WAITING"
        self.status_pub.publish(String(data=status))

def main(args=None):
    rclpy.init(args=args)
    node = DroneNoSlaveControler()

    # 使用多线程执行器，避免回调阻塞
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()