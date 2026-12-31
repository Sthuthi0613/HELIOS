"""swarm_node.py - ROS 2 wrapper around swarm_core.SwarmAgent (one node per robot).

Run one per robot (four) (the launch file does it), one per robot, each with its own
robot_name parameter.  There is NO central coordinator: every node decides for
itself and talks to the others only through these topics:

  /swarm/heartbeat          each robot, 2 Hz   {id, x, y, yaw, state, target}
  /swarm/events             PERSON / DEAD_END / ASSIST_DONE / ROUTE messages
  /<robot>/local_map        what that robot has seen itself (shared with peers)
  /<robot>/map              the merged map this robot believes (show in RViz)
  /swarm/markers            robots, targets, paths, people, lost robots, dead ends
  /helios/rescue/<miner>    path from a found miner to the entrance
  /helios/mission_status    human readable story of what is happening
  /helios/fail_robot        publish a robot name to simulate signal loss
  /helios/recover_robot     publish a robot name to bring it back
"""
import json
import math
import os
import subprocess

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

from helios_mission_manager import swarm_core as sc

COLORS = {
    'helios_robot': (0.10, 0.80, 0.95),
    'helios_robot2': (0.20, 0.90, 0.30),
    'helios_robot3': (1.00, 0.85, 0.10),
    'helios_robot4': (0.85, 0.30, 1.00),
}
PERSON_COLORS = {'TRAPPED': (1.0, 0.0, 0.2), 'ESCORT': (1.0, 0.8, 0.0), 'SAFE': (0.1, 0.9, 0.2)}
STATE_COLORS = {
    'GUARD': (1.0, 0.1, 0.8), 'RESCUE_GO': (1.0, 0.3, 0.3), 'ESCORT': (0.2, 0.6, 1.0), 'ASSIST': (1.0, 0.5, 0.0), 'ASSIST_HOLD': (1.0, 0.5, 0.0),
    'DONE': (0.6, 0.6, 0.6), 'WAIT': (0.6, 0.6, 0.6), 'FAILED': (1.0, 0.0, 0.0),
}


class SwarmNode(Node):
    def __init__(self):
        super().__init__('swarm_node')
        self.declare_parameter('robot_name', 'helios_robot')
        self.declare_parameter('robots', ['helios_robot', 'helios_robot2', 'helios_robot3', 'helios_robot4'])
        self.declare_parameter('people_ids', ['miner_1', 'miner_2', 'miner_3'])
        self.declare_parameter('people_xy', [-7.5, -9.0, 6.0, -6.0, 3.0, 6.0])
        self.declare_parameter('world_name', 'helios_world')

        self.name = self.get_parameter('robot_name').value
        robots = list(self.get_parameter('robots').value)
        ids = list(self.get_parameter('people_ids').value)
        xy = list(self.get_parameter('people_xy').value)
        people = {ids[i]: (xy[2 * i], xy[2 * i + 1]) for i in range(len(ids))}
        world = self.get_parameter('world_name').value

        self.agent = sc.SwarmAgent(self.name, robots, people, self)
        self.robots = robots
        self.seen_frames = set()
        self.last_pose_warn = 0.0

        # ---- publishers
        self.cmd_pub = self.create_publisher(Twist, f'/model/{self.name}/cmd_vel', 10)
        self.hb_pub = self.create_publisher(String, '/swarm/heartbeat', 20)
        self.ev_pub = self.create_publisher(String, '/swarm/events', 50)
        self.status_pub = self.create_publisher(String, '/helios/mission_status', 50)
        self.alert_pub = self.create_publisher(String, '/helios/alerts', 50)
        self.world_name = world
        self._move_procs = {}
        self.local_map_pub = self.create_publisher(OccupancyGrid, f'/{self.name}/local_map', 1)
        self.map_pub = self.create_publisher(OccupancyGrid, f'/{self.name}/map', 1)
        self.marker_pub = self.create_publisher(MarkerArray, '/swarm/markers', 10)
        self.route_pubs = {pid: self.create_publisher(Path, f'/helios/rescue/{pid}', 1)
                           for pid in people}

        # ---- subscribers
        self.create_subscription(LaserScan, f'/{self.name}/lidar/scan', self.on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, f'/model/{self.name}/pose_gt', self.on_pose,
                                 qos_profile_sensor_data)
        self.create_subscription(String, '/swarm/heartbeat', self.on_hb, 20)
        self.create_subscription(String, '/swarm/events', self.on_ev, 50)
        self.create_subscription(String, '/helios/fail_robot', self.on_fail, 10)
        self.create_subscription(String, '/helios/recover_robot', self.on_recover, 10)
        for r in robots:
            if r != self.name:
                self.create_subscription(OccupancyGrid, f'/{r}/local_map',
                                         lambda m, r=r: self.on_remote_map(m, r), 1)

        # ---- timers
        self.create_timer(0.1, self.t_control)
        self.create_timer(1.0, self.t_plan)
        self.create_timer(0.5, self.t_heartbeat)
        self.create_timer(1.0, self.t_maps)
        self.create_timer(0.5, self.t_markers)
        self.create_timer(2.0, self.t_routes)
        self.get_logger().info(f'{self.name} swarm node up. Waiting for pose + LiDAR...')

    # ------------------------------------------------ io for the agent ----
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send_cmd(self, v, w):
        m = Twist()
        m.linear.x = float(v)
        m.angular.z = float(w)
        self.cmd_pub.publish(m)

    def send_heartbeat(self, d):
        self.hb_pub.publish(String(data=json.dumps(d)))

    def send_event(self, d):
        self.ev_pub.publish(String(data=json.dumps(d)))

    def log(self, text):
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def alert(self, text):
        """Message for the operator / rescue team: topic + log + file."""
        self.get_logger().warn('>>> ' + text)
        self.status_pub.publish(String(data=text))
        self.alert_pub.publish(String(data=text))
        try:
            import time
            with open(os.path.expanduser('~/HELIOS/alerts.log'), 'a') as f:
                f.write(time.strftime('%H:%M:%S ') + text + '\n')
        except OSError:
            pass

    def move_person(self, pid, x, y):
        """Move the miner model in Gazebo so he walks behind his rescue robot."""
        pr = self._move_procs.get(pid)
        if pr is not None and pr.poll() is None:
            return
        req = f'name: "{pid}" position: {{x: {x:.3f}, y: {y:.3f}, z: 0.0}} orientation: {{w: 1.0}}'
        try:
            self._move_procs[pid] = subprocess.Popen(
                ['gz', 'service', '-s', f'/world/{self.world_name}/set_pose',
                 '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                 '--timeout', '800', '--req', req],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError:
            pass

    # ------------------------------------------------------ callbacks ----
    def on_pose(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.agent.on_pose(msg.pose.pose.position.x, msg.pose.pose.position.y, yaw, self.now())

    def on_scan(self, m):
        self.agent.on_scan(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max,
                           self.now())

    def on_hb(self, m):
        try:
            self.agent.on_heartbeat(json.loads(m.data), self.now())
        except (ValueError, KeyError):
            pass

    def on_ev(self, m):
        try:
            self.agent.on_event(json.loads(m.data), self.now())
        except (ValueError, KeyError):
            pass

    def on_remote_map(self, m, name):
        if len(m.data) == sc.N * sc.N:
            self.agent.on_remote_map(name, np.array(m.data, dtype=np.int8).reshape(sc.N, sc.N))

    def on_fail(self, m):
        if m.data.strip() == self.name and not self.agent.failed:
            self.agent.fail()
            self.send_cmd(0.0, 0.0)
            self.log(f'*** {self.name}: SIGNAL LOST / HARDWARE FAILURE (simulated). '
                     f'Going silent - no heartbeat, no map, no commands. ***')

    def on_recover(self, m):
        if m.data.strip() == self.name and self.agent.failed:
            self.agent.recover()
            self.log(f'*** {self.name}: link restored, rejoining the swarm. ***')

    # ---------------------------------------------------------- timers ----
    def t_control(self):
        a = self.agent
        if a.pose is None:
            t = self.now()
            if t - self.last_pose_warn > 5.0:
                self.last_pose_warn = t
                self.get_logger().warn(
                    f'no pose for "{self.name}" yet. child_frame_ids seen on dynamic_pose/info: '
                    f'{sorted(self.seen_frames)[:12]}')
            return
        a.tick_control(self.now())
        if a.replan_now and self.now() - getattr(self, '_last_plan', 0.0) > 0.4:
            self.t_plan()

    def t_plan(self):
        self._last_plan = self.now()
        self.agent.tick_plan(self.now())

    def t_heartbeat(self):
        self.agent.heartbeat(self.now())

    def _grid(self, state):
        g = OccupancyGrid()
        g.header.frame_id = 'world'
        g.header.stamp = self.get_clock().now().to_msg()
        g.info.resolution = sc.RES
        g.info.width = sc.N
        g.info.height = sc.N
        g.info.origin.position.x = sc.ORIGIN
        g.info.origin.position.y = sc.ORIGIN
        g.info.origin.orientation.w = 1.0
        g.data = state.reshape(-1).tolist()
        return g

    def t_maps(self):
        a = self.agent
        if a.failed or a.pose is None:
            return
        self.local_map_pub.publish(self._grid(a.local_state()))
        self.map_pub.publish(self._grid(a.merged()))

    def t_routes(self):
        a = self.agent
        if a.failed:
            return
        for pid, pts in a.routes.items():
            p = Path()
            p.header.frame_id = 'world'
            p.header.stamp = self.get_clock().now().to_msg()
            for (x, y) in pts:
                ps = PoseStamped()
                ps.header = p.header
                ps.pose.position.x, ps.pose.position.y = float(x), float(y)
                ps.pose.orientation.w = 1.0
                p.poses.append(ps)
            if pid not in self.route_pubs:
                self.route_pubs[pid] = self.create_publisher(Path, f'/helios/rescue/{pid}', 1)
            self.route_pubs[pid].publish(p)

    # ---------------------------------------------------------- markers ----
    def _mk(self, ns, mid, mtype, x, y, z, sx, sy, sz, rgb, a=0.9, text=None):
        m = Marker()
        m.header.frame_id = 'world'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(sz)
        m.color.r, m.color.g, m.color.b, m.color.a = float(rgb[0]), float(rgb[1]), float(rgb[2]), float(a)
        if text is not None:
            m.text = text
        return m

    def t_markers(self):
        a = self.agent
        if a.pose is None:
            return
        arr = MarkerArray()
        if not a.failed:
            x, y, yaw = a.pose
            col = STATE_COLORS.get(a.state, COLORS.get(self.name, (1, 1, 1)))
            arr.markers.append(self._mk(f'ring_{self.name}', 0, Marker.CYLINDER, x, y, 0.02,
                                        0.8, 0.8, 0.03, col, 0.85))
            m = self._mk(f'robot_{self.name}', 0, Marker.MESH_RESOURCE, x, y, 0.0, 0.8, 0.8, 0.8, (0, 0, 0), 0.0)
            m.mesh_resource = 'file:///home/maiya/HELIOS/models/helios_robot/meshes/rbsummit_xl_chassis.dae'
            m.mesh_use_embedded_materials = True
            m.pose.orientation.z = math.sin(yaw / 2)
            m.pose.orientation.w = math.cos(yaw / 2)
            arr.markers.append(m)
            arr.markers.append(self._mk(f'label_{self.name}', 0, Marker.TEXT_VIEW_FACING, x, y,
                                        1.1, 0, 0, 0.45, (1, 1, 1),
                                        text=f'{self.name[-6:]} {a.state}'))
            if a.target:
                arr.markers.append(self._mk(f'target_{self.name}', 0, Marker.SPHERE, a.target[0],
                                            a.target[1], 0.3, 0.4, 0.4, 0.4,
                                            COLORS.get(self.name, (1, 1, 1)), 0.7))
            line = self._mk(f'path_{self.name}', 0, Marker.LINE_STRIP, 0, 0, 0.05, 0.06, 0, 0,
                            COLORS.get(self.name, (1, 1, 1)), 0.8)
            for (px, py) in [(x, y)] + list(a.path):
                line.points.append(Point(x=float(px), y=float(py), z=0.05))
            arr.markers.append(line)
        for i, (pid, p) in enumerate(a.people.items()):
            if p.get('kind') == 'robot':
                continue
            col = PERSON_COLORS.get(p.get('status', 'TRAPPED'), (1.0, 0.0, 0.8))
            px, py = p['x'], p['y']
            arr.markers.append(self._mk('people', i, Marker.CYLINDER, px, py, 0.02, 0.6, 0.6, 0.03, col, 0.9))
            arr.markers.append(self._mk('people_legs', i, Marker.CYLINDER, px, py, 0.225, 0.26, 0.26, 0.45, (0.1, 0.15, 0.3)))
            arr.markers.append(self._mk('people_vest', i, Marker.CYLINDER, px, py, 0.70, 0.36, 0.36, 0.5, col))
            arr.markers.append(self._mk('people_head', i, Marker.SPHERE, px, py, 1.10, 0.28, 0.28, 0.28, (1.0, 0.8, 0.65)))
            arr.markers.append(self._mk('people_hat', i, Marker.SPHERE, px, py, 1.23, 0.32, 0.32, 0.30, (1.0, 0.9, 0.0)))
            arm = self._mk('people_arm', i, Marker.CYLINDER, px, py - 0.33, 1.03, 0.09, 0.09, 0.4, col)
            arm.pose.orientation.x = math.sin(0.35)
            arm.pose.orientation.w = math.cos(0.35)
            arr.markers.append(arm)
            arr.markers.append(self._mk('people_hand', i, Marker.SPHERE, px, py - 0.46, 1.19, 0.12, 0.12, 0.12, (1.0, 0.8, 0.65)))
            arr.markers.append(self._mk('people_txt', i, Marker.TEXT_VIEW_FACING, p['x'], p['y'],
                                        2.3, 0, 0, 0.5, (1, 1, 1),
                                        text=f'{pid} {p.get("status", "TRAPPED")}'))
        for n, (lx, ly) in a.lost.items():
            arr.markers.append(self._mk(f'lost_{n}', 0, Marker.CUBE, lx, ly, 0.3, 0.7, 0.5, 0.4,
                                        (1.0, 0.0, 0.0), 0.95))
            arr.markers.append(self._mk(f'lost_txt_{n}', 0, Marker.TEXT_VIEW_FACING, lx, ly, 1.1,
                                        0, 0, 0.45, (1, 0.3, 0.3), text=f'{n[-6:]} LOST'))
        for i, (ex, ey, by) in enumerate(a.dead_ends):
            arr.markers.append(self._mk('deadend', i, Marker.CYLINDER, ex, ey, 0.05, 1.0, 1.0,
                                        0.1, (1.0, 0.45, 0.0), 0.8))
            arr.markers.append(self._mk('deadend_txt', i, Marker.TEXT_VIEW_FACING, ex, ey, 0.8,
                                        0, 0, 0.4, (1, 0.6, 0.2), text='DEAD END'))
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = SwarmNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node.send_cmd(0.0, 0.0)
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
