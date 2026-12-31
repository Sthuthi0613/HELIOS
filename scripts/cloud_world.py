import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
NAMES = ['helios_robot', 'helios_robot2', 'helios_robot3', 'helios_robot4']
class Relay(Node):
    def __init__(s):
        super().__init__('cloud_world')
        s.pose, s.pub, s.n = {}, {}, {}
        for k, name in enumerate(NAMES):
            out = '/helios/cloud3d' if k == 0 else '/helios/cloud3d_%d' % (k + 1)
            s.pub[name] = s.create_publisher(PointCloud2, out, qos_profile_sensor_data)
            s.n[name] = 0
            s.create_subscription(Odometry, '/model/%s/pose_gt' % name,
                                  lambda m, n=name: s.on_pose(n, m), qos_profile_sensor_data)
            s.create_subscription(PointCloud2, '/%s/lidar3d/points' % name,
                                  lambda m, n=name: s.on_cloud(n, m), qos_profile_sensor_data)
    def on_pose(s, name, m):
        p = m.pose.pose
        o = p.orientation
        s.pose[name] = (p.position.x, p.position.y, p.position.z, o.x, o.y, o.z, o.w)
    def on_cloud(s, name, m):
        if name not in s.pose:
            return
        a = pc2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
        pts = np.stack([a['x'], a['y'], a['z']], axis=1).astype(np.float64)
        if len(pts) == 0:
            return
        px, py, pz, x, y, z, w = s.pose[name]
        R = np.array([
            [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
            [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
            [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]])
        pts = pts @ R.T + np.array([px, py, pz + 0.32])
        h = m.header
        h.frame_id = 'world'
        s.pub[name].publish(pc2.create_cloud_xyz32(h, pts.astype(np.float32)))
        s.n[name] += 1
        if s.n[name] == 1:
            print('%s: first 3D cloud published (%d points)' % (name, len(pts)), flush=True)
rclpy.init()
rclpy.spin(Relay())
