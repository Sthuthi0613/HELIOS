"""swarm.launch.py - HELIOS swarm: Gazebo + 3 robots + miners + rockfall + 3 swarm nodes."""
import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node

WORLD_NAME = 'helios_world'
ROBOTS = [('helios_robot', 0.0), ('helios_robot2', -1.5), ('helios_robot3', -3.0), ('helios_robot4', 1.5)]  # single file
MINERS = [('miner_1', -7.5, -9.0), ('miner_2', 6.0, -6.0), ('miner_3', 3.0, 6.0),
          ('miner_4', -9.0, 0.0), ('miner_5', 9.0, 3.0), ('miner_6', -6.0, 9.0)]
ROCKFALL = (0.0, -4.0)


def create(sdf, name, x, y, z):
    return ExecuteProcess(
        cmd=['ros2', 'run', 'ros_gz_sim', 'create', '-file', sdf, '-name', name,
             '-x', str(x), '-y', str(y), '-z', str(z)],
        output='screen')


def generate_launch_description():
    H = os.path.join(os.path.expanduser('~'), 'HELIOS')
    models = os.path.join(H, 'models')
    world = os.path.join(H, 'worlds', 'helios_tunnel.sdf')

    gazebo = ExecuteProcess(
        cmd=['ros2', 'launch', 'ros_gz_sim', 'gz_sim.launch.py', f'gz_args:=-r -s {world}'],
        output='screen')

    spawns = [create(os.path.join(models, 'uneven_floor', 'model.sdf'), 'uneven_mine_floor', 0, 0, 0.0),
              create(os.path.join(models, 'rockfall_obstacle', 'model.sdf'), 'earthquake_rockfall',
                     ROCKFALL[0], ROCKFALL[1], 0.5)]
    for name, x in ROBOTS:
        spawns.append(create(os.path.join(models, name, 'model.sdf'), name, x, -9.0, 0.25))
    for name, x, y in MINERS:
        spawns.append(create(os.path.join(models, 'miner', 'model.sdf'), name, x, y, 0.0))

    bridge_args = []
    for name, _ in ROBOTS:
        bridge_args += [
            f'/model/{name}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            f'/{name}/lidar/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            f'/model/{name}/pose_gt@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ]
    bridge = ExecuteProcess(
        cmd=['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge'] + bridge_args + ['/helios_robot/lidar3d/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked'], output='screen')

    static_tf = Node(package='tf2_ros', executable='static_transform_publisher',
                     arguments=['--frame-id', 'map', '--child-frame-id', 'world'])

    names = [n for n, _ in ROBOTS]
    ids = [m[0] for m in MINERS]
    xy = [v for m in MINERS for v in (m[1], m[2])]
    nodes = [Node(package='helios_mission_manager', executable='swarm_node',
                  name=f'swarm_{n}', output='screen',
                  parameters=[{'robot_name': n, 'robots': names, 'people_ids': ids,
                               'people_xy': xy, 'world_name': WORLD_NAME}])
             for n in names]

    return LaunchDescription([
        gazebo, static_tf,
        TimerAction(period=3.0, actions=spawns),
        TimerAction(period=5.0, actions=[bridge]),
        TimerAction(period=9.0, actions=nodes),
    ])