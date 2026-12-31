#!/usr/bin/env python3
"""fast_sim.py - lightweight 2D replacement for Gazebo (no graphics, runs in ROS 2)."""
import argparse
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan

MAZE = [
    "###############", "#.....#.......#", "#.###.#.#####.#", "#.#...#G....#.#",
    "#.#.#######.#.#", "#.#.......#.#.#", "#.#######.#.#.#", "#.......#.#...#",
    "#######.#.###.#", "#.....#.#.....#", "#.###.#R#######", "#...#.#.......#",
    "###.#.#######.#", "#...#.213.....#", "######...######",
]
BYPASS_WALL = (9, 6)
ROCK = (0.0, -4.0, 1.4, 1.0)
STARTS = {'helios_robot': (0.0, -9.0), 'helios_robot2': (-1.5, -9.0),
          'helios_robot3': (-3.0, -9.0), 'helios_robot4': (1.5, -9.0)}
FINE, FN, FORG = 0.05, int(24.0 / 0.05), -12.0
DT = 0.05


class World:
    def __init__(self):
        W = np.zeros((FN, FN), bool)

        def box(cx, cy, sx, sy):
            x0, x1 = int(round((cx - sx / 2 - FORG) / FINE)), int(round((cx + sx / 2 - FORG) / FINE))
            y0, y1 = int(round((cy - sy / 2 - FORG) / FINE)), int(round((cy + sy / 2 - FORG) / FINE))
            W[y0:y1, x0:x1] = True
        for r, row in enumerate(MAZE):
            for c, ch in enumerate(row):
                if ch == '#' and (r, c) != BYPASS_WALL:
                    box(-10.5 + 1.5 * c, 10.5 - 1.5 * r, 1.5, 1.5)
        box(*ROCK)
        self.W = W
        self.steps = np.arange(0.1, 12.0, FINE)
        self.angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)

    def occupied(self, x, y):
        ix = np.floor((np.asarray(x) - FORG) / FINE).astype(int)
        iy = np.floor((np.asarray(y) - FORG) / FINE).astype(int)
        ok = (ix >= 0) & (ix < FN) & (iy >= 0) & (iy < FN)
        out = np.zeros(np.shape(ix), bool)
        out[ok] = self.W[iy[ok], ix[ok]]
        return out

    def lidar(self, x, y, yaw, discs):
        ang = yaw + self.angles
        X = x + self.steps[:, None] * np.cos(ang)[None, :]
        Y = y + self.steps[:, None] * np.sin(ang)[None, :]
        hit = self.occupied(X, Y)
        r = np.where(hit.any(axis=0), self.steps[np.argmax(hit, axis=0)], np.inf)
        ux, uy = np.cos(ang), np.sin(ang)
        for (cx, cy, rad) in discs:
            dx, dy = cx - x, cy - y
            b = dx * ux + dy * uy
            d = b * b - (dx * dx + dy * dy - rad * rad)
            ok = (d >= 0) & (b > 0)
            t = np.where(ok, b - np.sqrt(np.where(ok, d, 0.0)), np.inf)
            r = np.minimum(r, np.where(t > 0.1, t, np.inf))
        return np.where(r < 12.0, r, np.inf)

    def collides(self, x, y, rad=0.30):
        return any(self.occupied(x + rad * math.cos(a), y + rad * math.sin(a))
                   for a in np.linspace(0, 2 * math.pi, 12, endpoint=False))


class FastSim(Node):
    def __init__(self, speed):
        super().__init__('fast_sim')
        self.speed = speed
        self.world = World()
        self.names = list(STARTS)
        self.pose = {n: [STARTS[n][0], STARTS[n][1], 0.0] for n in self.names}
        self.cmd = {n: (0.0, 0.0) for n in self.names}
        self.step_no = 0
        self.t = 0.0
        self.acc = 0.0
        self.last_wall = time.monotonic()
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.pose_pub, self.scan_pub = {}, {}
        for n in self.names:
            self.pose_pub[n] = self.create_publisher(Odometry, f'/model/{n}/pose_gt', qos_profile_sensor_data)
            self.scan_pub[n] = self.create_publisher(LaserScan, f'/{n}/lidar/scan', qos_profile_sensor_data)
            self.create_subscription(Twist, f'/model/{n}/cmd_vel',
                                     lambda m, n=n: self.cmd.__setitem__(n, (m.linear.x, m.angular.z)), 10)
        self.create_timer(0.02, self.tick)
        self.get_logger().info(f'fast_sim up: 4 robots, speed x{speed}. No graphics needed.')

    def stamp(self, msg):
        msg.sec = int(self.t)
        msg.nanosec = int((self.t - int(self.t)) * 1e9)

    def physics(self):
        P = self.pose
        for n in self.names:
            v, w = self.cmd[n]
            v = max(-0.6, min(0.6, v))
            w = max(-1.5, min(1.5, w))
            x, y, yaw = P[n]
            yaw += w * DT
            nx, ny = x + v * math.cos(yaw) * DT, y + v * math.sin(yaw) * DT
            blocked = self.world.collides(nx, ny)
            for m in self.names:
                if m != n:
                    dn = math.hypot(nx - P[m][0], ny - P[m][1])
                    do = math.hypot(x - P[m][0], y - P[m][1])
                    if dn < 0.55 and dn < do:
                        blocked = True
            P[n] = [x, y, yaw] if blocked else [nx, ny, yaw]

    def publish_pose(self, n):
        x, y, yaw = self.pose[n]
        o = Odometry()
        self.stamp(o.header.stamp)
        o.header.frame_id = 'world'
        o.child_frame_id = n
        o.pose.pose.position.x, o.pose.pose.position.y = float(x), float(y)
        o.pose.pose.orientation.z = math.sin(yaw / 2)
        o.pose.pose.orientation.w = math.cos(yaw / 2)
        self.pose_pub[n].publish(o)

    def publish_scan(self, n):
        x, y, yaw = self.pose[n]
        discs = [(self.pose[m][0], self.pose[m][1], 0.3) for m in self.names if m != n]
        r = self.world.lidar(x, y, yaw, discs)
        s = LaserScan()
        self.stamp(s.header.stamp)
        s.header.frame_id = f'{n}/lidar'
        s.angle_min, s.angle_max = -math.pi, math.pi
        s.angle_increment = 2 * math.pi / 360
        s.range_min, s.range_max = 0.1, 12.0
        s.ranges = [float(v) for v in r]
        self.scan_pub[n].publish(s)

    def tick(self):
        now = time.monotonic()
        self.acc += min(0.25, now - self.last_wall) * self.speed
        self.last_wall = now
        n_steps = min(int(self.acc / DT), 60)
        self.acc -= n_steps * DT if n_steps < 60 else self.acc
        for _ in range(n_steps):
            self.physics()
            self.step_no += 1
            self.t = self.step_no * DT
            if self.step_no % 2 == 0:
                for n in self.names:
                    self.publish_pose(n)
            if self.step_no % 4 == 0:
                for n in self.names:
                    self.publish_scan(n)
        c = Clock()
        self.stamp(c.clock)
        self.clock_pub.publish(c)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, default=3.0)
    args, _ = ap.parse_known_args()
    rclpy.init()
    node = FastSim(args.speed)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
