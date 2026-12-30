# waypoint_controller/waypoint_controller/waypoint_follower.py

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleStatus
from geometry_msgs.msg import PointStamped
import yaml
import math
import time
from rclpy.qos import QoSProfile, ReliabilityPolicy


class WaypointFollower(Node):
    def __init__(self):
        super().__init__('waypoint_follower')

        # Callback groups for multi-threading
        self.control_cb_group = MutuallyExclusiveCallbackGroup()
        self.command_cb_group = MutuallyExclusiveCallbackGroup()

        # Parameters
        self.declare_parameter('waypoints_file', '')
        wp_file = self.get_parameter('waypoints_file').value
        if not wp_file:
            self.get_logger().error("No waypoints_file provided!")
            raise ValueError("Missing waypoints_file parameter")

        # Load waypoints
        with open(wp_file, 'r') as f:
            data = yaml.safe_load(f)
            self.waypoints = [
                (wp['x'], wp['y'], wp['z'], wp.get('yaw', 0.0))
                for wp in data['waypoints']
            ]
        self.current_wp_index = 0
        self.auto_mode = True  # True = follow list; False = wait for single goal

        # State
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        self.in_offboard = False

        # Publishers
        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', 10)
        
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10
        )
        # Subscribers
        self.status_sub = self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1', self.status_callback, qos_profile)

        # Subscriber for single goal (PointStamped: x, y, z)
        self.goal_sub = self.create_subscription(
            PointStamped, '/move_to_point', self.goal_callback, 10, 
            callback_group=self.command_cb_group)

        # Timer for control loop (100 Hz)
        self.timer = self.create_timer(0.02, self.control_loop, callback_group=self.control_cb_group)

        self.last_sent_time = time.time()
        self.reached_threshold = 0.3  # meters

    def status_callback(self, msg):
        self.nav_state = msg.nav_state
        self.arming_state = msg.arming_state

    def goal_callback(self, msg):
        """Switch to single-point mode and fly to the new goal."""
        self.get_logger().info(f"Received new goal: ({msg.point.x}, {msg.point.y}, {msg.point.z})")
        self.single_goal = (msg.point.x, msg.point.y, msg.point.z, 0.0)
        self.auto_mode = False
        self.current_wp_index = -1  # indicate single goal

    def publish_offboard_mode(self):
        msg = OffboardControlMode()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.position = True
        self.offboard_mode_pub.publish(msg)

    def publish_trajectory_setpoint(self, x, y, z, yaw=0.0):
        msg = TrajectorySetpoint()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.position = [x, y, z]
        msg.yaw = yaw
        self.trajectory_pub.publish(msg)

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

    def is_at_position(self, target):
        # Get current position from PX4 (you may also use AirSim ground truth if needed)
        # For simplicity, we assume PX4 local position is available via another topic
        # Here we skip real feedback and just use time-based or rely on PX4 internal check
        # In practice, subscribe to /fmu/vehicle_local_position/out for ENU position
        return False  # We'll use PX4's internal acceptance for now

    def control_loop(self):
        self.publish_offboard_mode()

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

        # Determine target
        if self.auto_mode and self.waypoints:
            if self.current_wp_index < len(self.waypoints):
                target = self.waypoints[self.current_wp_index]
                self.publish_trajectory_setpoint(*target)
                # Optional: add logic to advance waypoint when reached
                # For demo, auto-advance every 5 seconds
                if time.time() - self.last_sent_time > 5.0:
                    self.current_wp_index += 1
                    self.last_sent_time = time.time()
                    if self.current_wp_index < len(self.waypoints):
                        self.get_logger().info(f"Flying to waypoint {self.current_wp_index}: {target}")
                    else:
                        self.get_logger().info("Completed all waypoints!")
            else:
                # Hover at last point
                target = self.waypoints[-1]
                self.publish_trajectory_setpoint(*target)
        elif not self.auto_mode:
            if hasattr(self, 'single_goal'):
                self.publish_trajectory_setpoint(*self.single_goal)
        else:
            # Hover at origin
            self.publish_trajectory_setpoint(0.0, 0.0, -2.0)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointFollower()

    # Use multi-threaded executor to handle goal subscription while controlling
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