import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class HeliosMissionManager(Node):

    def __init__(self):
        super().__init__('helios_mission_manager')

        self.tasks = {
            'A': 'Robot1',
            'B': 'Robot1',
            'C': 'Robot1',
            'D': 'Robot2',
            'E': 'Robot2',
            'F': 'Robot2'
        }

        self.completed = set()
        self.failed_robots = set()

        self.failure_sub = self.create_subscription(
            String, '/helios/fail_robot', self.failure_callback, 10
        )
        self.complete_sub = self.create_subscription(
            String, '/helios/complete_zone', self.complete_callback, 10
        )
        self.status_pub = self.create_publisher(
            String, '/helios/mission_status', 10
        )

        self.get_logger().info('HELIOS Mission Manager started.')
        self.display_status()

    def complete_callback(self, msg):
        zone = msg.data.upper().strip()
        if zone in self.tasks and zone not in self.completed:
            self.completed.add(zone)
            self.get_logger().info(f'Zone {zone} completed.')
            self.display_status()

    def failure_callback(self, msg):
        robot = msg.data.strip()

        if robot in self.failed_robots:
            return

        self.failed_robots.add(robot)
        self.get_logger().warning(f'FAILURE DETECTED: {robot}')

        available = [
            r for r in ['Robot1', 'Robot2']
            if r not in self.failed_robots
        ]

        if not available:
            self.get_logger().error('No operational robots available!')
            return

        recovery_robot = available[0]

        for zone, assigned in list(self.tasks.items()):
            if assigned == robot and zone not in self.completed:
                self.tasks[zone] = recovery_robot
                self.get_logger().warning(
                    f'RECOVERY: Zone {zone} reassigned to {recovery_robot}'
                )

        self.display_status()

    def display_status(self):
        lines = ['HELIOS MISSION STATUS']

        for zone, robot in self.tasks.items():
            state = 'COMPLETED' if zone in self.completed else 'PENDING'
            lines.append(f'Zone {zone}: {robot} - {state}')

        msg = String()
        msg.data = '\n'.join(lines)
        self.status_pub.publish(msg)

        for line in lines:
            self.get_logger().info(line)


def main(args=None):
    rclpy.init(args=args)
    node = HeliosMissionManager()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
