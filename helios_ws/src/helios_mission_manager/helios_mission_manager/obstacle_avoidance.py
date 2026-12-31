import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class HeliosObstacleAvoidance(Node):
    def __init__(self):
        super().__init__('obstacle_avoidance')
        
        # Publisher to bridged cmd_vel topic
        self.cmd_pub = self.create_publisher(
            Twist, '/model/helios_robot/cmd_vel', 10
        )
        
        # Subscriber using SensorDataQoS (Best Effort) to match Gazebo bridge
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/helios/lidar/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )
        
        self.safe_distance = 1.2  # meters
        self.forward_speed = 0.4  # m/s
        self.turn_speed = 0.6     # rad/s
        self.get_logger().info('HELIOS autonomous obstacle avoidance started.')

    def scan_callback(self, msg: LaserScan):
        num_readings = len(msg.ranges)
        if num_readings == 0:
            return

        # Calculate indices dynamically using angle_min and angle_increment
        # Front (0.0 rad) is at the center of a -pi to +pi scan
        front_cone_rad = math.radians(30.0)  # +/- 30 degrees ahead
        
        front_ranges = []
        left_ranges = []
        right_ranges = []

        for i, r in enumerate(msg.ranges):
            # Filter out invalid readings (inf, nan, out of bounds)
            if math.isnan(r) or math.isinf(r) or r < msg.range_min or r > msg.range_max:
                continue
            
            angle = msg.angle_min + i * msg.angle_increment
            
            if -front_cone_rad <= angle <= front_cone_rad:
                front_ranges.append(r)
            elif front_cone_rad < angle <= math.radians(90.0):
                left_ranges.append(r)
            elif math.radians(-90.0) <= angle < -front_cone_rad:
                right_ranges.append(r)

        cmd = Twist()

        # If nothing is detected within max_range (12m), path is completely clear
        if not front_ranges:
            cmd.linear.x = self.forward_speed
            cmd.angular.z = 0.0
            self.cmd_pub.publish(cmd)
            return

        min_front = min(front_ranges)
        self.get_logger().info(f'Front distance: {min_front:.2f} m', throttle_duration_sec=1.0)

        if min_front < self.safe_distance:
            # Obstacle ahead: stop forward motion and turn toward more open side
            cmd.linear.x = 0.0
            avg_left = sum(left_ranges) / len(left_ranges) if left_ranges else msg.range_max
            avg_right = sum(right_ranges) / len(right_ranges) if right_ranges else msg.range_max
            cmd.angular.z = self.turn_speed if avg_left >= avg_right else -self.turn_speed
        else:
            # Path clear: drive forward
            cmd.linear.x = self.forward_speed
            cmd.angular.z = 0.0

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = HeliosObstacleAvoidance()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            try:
                node.cmd_pub.publish(Twist())
            except Exception:
                pass
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
