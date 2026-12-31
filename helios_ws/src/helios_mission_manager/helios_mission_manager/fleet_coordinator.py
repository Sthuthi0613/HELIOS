import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from visualization_msgs.msg import Marker


class HeliosFleetCoordinator(Node):
    def __init__(self):
        super().__init__('helios_fleet_coordinator')

        self.robots = ['helios_robot', 'helios_robot2', 'helios_robot3']
        self.assigned_routes = {
            'helios_robot': 'Center_Main_Tunnel',
            'helios_robot2': 'West_Branch_Tunnel',
            'helios_robot3': 'East_Branch_Tunnel',
        }
        self.spread_bias = {
            'helios_robot': 0.0,
            'helios_robot2': 0.42,
            'helios_robot3': -0.42,
        }
        self.start_pts = {
            'helios_robot': (0.0, -9.0),
            'helios_robot2': (-1.8, -9.0),
            'helios_robot3': (1.8, -9.0),
        }
        self.miners = {
            'Miner_West_Zone': (-3.2, 3.5),
            'Miner_East_Zone': (9.4, 1.5),
        }
        self.miners_found = set()
        self.blocked_routes = set()

        self.current_pos = {r: self.start_pts[r] for r in self.robots}
        self.last_scan_time = {r: 0.0 for r in self.robots}
        self.signal_lost = {r: False for r in self.robots}
        self.blocked_count = {r: 0 for r in self.robots}
        self.escape_ticks = {r: 0 for r in self.robots}
        self.turn_dir = {r: 1.0 for r in self.robots}
        self.latest_cmd = {r: Twist() for r in self.robots}
        self.startup_time = time.time()

        self.cmd_pubs = {}
        self.marker_pubs = {}
        for robot in self.robots:
            self.cmd_pubs[robot] = self.create_publisher(Twist, f'/model/{robot}/cmd_vel', 10)
            self.marker_pubs[robot] = self.create_publisher(Marker, f'/{robot}/viz_marker', 10)
            self.create_subscription(
                LaserScan,
                f'/{robot}/lidar/scan',
                lambda msg, r=robot: self.scan_callback(msg, r),
                qos_profile_sensor_data
            )
            self.create_subscription(
                Odometry,
                f'/model/{robot}/odometry',
                lambda msg, r=robot: self.odom_callback(msg, r),
                qos_profile_sensor_data
            )

        self.status_pub = self.create_publisher(String, '/helios/mission_status', 10)
        self.peer_pub = self.create_publisher(String, '/helios/peer_telemetry', 10)
        self.blocked_pub = self.create_publisher(String, '/helios/blocked_routes', 10)
        self.human_pub = self.create_publisher(String, '/helios/human_detected', 10)
        self.fail_sub = self.create_subscription(String, '/helios/fail_robot', self.fail_callback, 10)

        self.safe_distance = 0.85
        self.forward_speed = 0.45
        self.turn_speed = 0.75

        self.control_timer = self.create_timer(0.1, self.inspection_loop)
        self.peer_timer = self.create_timer(2.5, self.broadcast_swarm_state)

        self.publish_status(
            'HELIOS 3-Robot Swarm launched: dispersing in 3 directions to inspect tunnels and locate trapped miners.'
        )

    def publish_status(self, text: str):
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)
        self.get_logger().info(f'[HELIOS] {text}')

    def odom_callback(self, msg: Odometry, robot: str):
        sx, sy = self.start_pts[robot]
        x = sx + msg.pose.pose.position.x
        y = sy + msg.pose.pose.position.y
        self.current_pos[robot] = (x, y)

        if self.signal_lost[robot]:
            return

        for miner_id, (mx, my) in self.miners.items():
            if miner_id not in self.miners_found and math.hypot(mx - x, my - y) < 2.2:
                self.miners_found.add(miner_id)
                alert = (
                    f'HUMAN DETECTED: {robot} inspected and located {miner_id} at ({mx:.1f}, {my:.1f})! '
                    f'Broadcasting survivor coordinates to swarm.'
                )
                hmsg = String()
                hmsg.data = alert
                self.human_pub.publish(hmsg)
                self.publish_status(alert)

    def broadcast_swarm_state(self):
        statuses = []
        for r in self.robots:
            x, y = self.current_pos[r]
            state = 'SIGNAL_LOST' if self.signal_lost[r] else f'ACTIVE[{self.assigned_routes[r]}]'
            statuses.append(f'{r}@({x:.1f},{y:.1f}):{state}')

        summary = 'SWARM_SYNC -> ' + ' | '.join(statuses)
        pmsg = String()
        pmsg.data = summary
        self.peer_pub.publish(pmsg)
        self.get_logger().info(f'[SWARM_SYNC] {summary}')

    def publish_robot_marker(self, robot: str, idx: int):
        marker = Marker()
        marker.header.frame_id = f'{robot}/chassis'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = robot
        marker.id = idx
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose.position.z = 0.12
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.50
        marker.scale.y = 0.46
        marker.scale.z = 0.20

        if self.signal_lost[robot]:
            marker.color.r, marker.color.g, marker.color.b = 0.95, 0.15, 0.15
        elif self.escape_ticks[robot] > 0:
            marker.color.r, marker.color.g, marker.color.b = 1.0, 0.60, 0.0
        else:
            marker.color.r, marker.color.g, marker.color.b = 0.10, 0.75, 0.95
        marker.color.a = 0.95
        self.marker_pubs[robot].publish(marker)

    def fail_callback(self, msg: String):
        lost_robot = msg.data.strip()
        if lost_robot not in self.robots or self.signal_lost[lost_robot]:
            return

        self.signal_lost[lost_robot] = True
        stop_cmd = Twist()
        self.latest_cmd[lost_robot] = stop_cmd
        self.cmd_pubs[lost_robot].publish(stop_cmd)

        orphaned_route = self.assigned_routes[lost_robot]
        lx, ly = self.current_pos[lost_robot]
        active_peers = [r for r in self.robots if not self.signal_lost[r]]

        if len(active_peers) == 2:
            rescuer = active_peers[0]
            self.assigned_routes[rescuer] = f'{self.assigned_routes[rescuer]} + {orphaned_route}'
            self.publish_status(
                f'1 ROBOT SIGNAL LOST ({lost_robot} at ({lx:.1f},{ly:.1f})). '
                f'2 active peers remain: {rescuer} absorbed {orphaned_route} while {active_peers[1]} holds {self.assigned_routes[active_peers[1]]}.'
            )
        elif len(active_peers) == 1:
            sole_survivor = active_peers[0]
            self.assigned_routes[sole_survivor] = f'{self.assigned_routes[sole_survivor]} + {orphaned_route}'
            self.publish_status(
                f'2 ROBOTS SIGNAL LOST ({lost_robot} also down at ({lx:.1f},{ly:.1f})). '
                f'CRITICAL SWARM FALLBACK: {sole_survivor} now coordinates all remaining routes ({self.assigned_routes[sole_survivor]}) & miner search!'
            )
        else:
            self.publish_status(f'ALL 3 ROBOTS SIGNAL LOST ({lost_robot} was last active unit).')

    def scan_callback(self, msg: LaserScan, robot: str):
        if self.signal_lost[robot]:
            return

        self.last_scan_time[robot] = time.time()
        front_cone = math.radians(28.0)
        front_ranges, left_ranges, right_ranges = [], [], []

        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r) or r < msg.range_min or r > msg.range_max:
                continue
            angle = msg.angle_min + i * msg.angle_increment
            if -front_cone <= angle <= front_cone:
                front_ranges.append(r)
            elif front_cone < angle <= math.radians(95.0):
                left_ranges.append(r)
            elif math.radians(-95.0) <= angle < -front_cone:
                right_ranges.append(r)

        min_front = min(front_ranges) if front_ranges else msg.range_max
        cmd = Twist()

        if self.escape_ticks[robot] > 0:
            self.escape_ticks[robot] -= 1
            if self.escape_ticks[robot] > 14:
                cmd.linear.x = -0.25
                cmd.angular.z = 0.0
            else:
                cmd.linear.x = 0.35
                cmd.angular.z = self.turn_dir[robot] * self.turn_speed
            self.latest_cmd[robot] = cmd
            if self.escape_ticks[robot] == 0:
                self.publish_status(
                    f'{robot} entered alternate inspection route ({self.assigned_routes[robot]}) and resumed searching.'
                )
            return

        if min_front < self.safe_distance:
            self.blocked_count[robot] += 1
            avg_left = sum(left_ranges) / len(left_ranges) if left_ranges else msg.range_max
            avg_right = sum(right_ranges) / len(right_ranges) if right_ranges else msg.range_max
            self.turn_dir[robot] = 1.0 if avg_left >= avg_right else -1.0

            if self.blocked_count[robot] >= 5:
                self.escape_ticks[robot] = 22
                self.blocked_count[robot] = 0
                old_route = self.assigned_routes[robot]
                new_route = 'Alternate_West_Bypass' if self.turn_dir[robot] > 0 else 'Alternate_East_Bypass'
                self.assigned_routes[robot] = new_route
                self.blocked_routes.add(old_route)

                x, y = self.current_pos[robot]
                b_alert = (
                    f'DO_NOT_FOLLOW SIGNAL from {robot}: {old_route} blocked at ({x:.1f},{y:.1f}) [{min_front:.2f}m]! '
                    f'Other robots warned not to follow; {robot} switching to {new_route}.'
                )
                bmsg = String()
                bmsg.data = b_alert
                self.blocked_pub.publish(bmsg)
                self.publish_status(b_alert)
            else:
                cmd.linear.x = 0.15
                cmd.angular.z = self.turn_dir[robot] * self.turn_speed
        else:
            self.blocked_count[robot] = 0
            cmd.linear.x = self.forward_speed
            elapsed = time.time() - self.startup_time
            cmd.angular.z = self.spread_bias[robot] if elapsed < 3.0 else 0.0

        self.latest_cmd[robot] = cmd

    def inspection_loop(self):
        now = time.time()
        elapsed = now - self.startup_time
        for idx, robot in enumerate(self.robots):
            self.publish_robot_marker(robot, idx)
            if self.signal_lost[robot]:
                continue

            if (now - self.last_scan_time[robot]) > 1.0:
                cmd = Twist()
                cmd.linear.x = self.forward_speed
                cmd.angular.z = self.spread_bias[robot] if elapsed < 3.0 else 0.0
                self.latest_cmd[robot] = cmd

            self.cmd_pubs[robot].publish(self.latest_cmd[robot])


def main(args=None):
    rclpy.init(args=args)
    node = HeliosFleetCoordinator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            for pub in node.cmd_pubs.values():
                try:
                    pub.publish(Twist())
                except Exception:
                    pass
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
