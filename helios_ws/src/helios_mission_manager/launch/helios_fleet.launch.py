import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    home = os.path.expanduser('~')
    world_path = os.path.join(home, 'HELIOS', 'worlds', 'helios_tunnel.sdf')

    robot1_sdf = os.path.join(home, 'HELIOS', 'models', 'helios_robot', 'model.sdf')
    robot2_sdf = os.path.join(home, 'HELIOS', 'models', 'helios_robot2', 'model.sdf')
    robot3_sdf = os.path.join(home, 'HELIOS', 'models', 'helios_robot3', 'model.sdf')
    rockfall_sdf = os.path.join(home, 'HELIOS', 'models', 'rockfall_obstacle', 'model.sdf')
    uneven_floor_sdf = os.path.join(home, 'HELIOS', 'models', 'uneven_floor', 'model.sdf')
    miner_sdf = os.path.join(home, 'HELIOS', 'models', 'miner_person', 'model.sdf')

    start_gazebo = ExecuteProcess(
        cmd=['ros2', 'launch', 'ros_gz_sim', 'gz_sim.launch.py', f'gz_args:=-r {world_path}'],
        output='screen'
    )

    spawn_entities = TimerAction(
        period=3.0,
        actions=[
            ExecuteProcess(
                cmd=['ros2', 'run', 'ros_gz_sim', 'create', '-file', uneven_floor_sdf, '-name', 'uneven_mine_floor', '-x', '0', '-y', '0', '-z', '0.0'],
                output='screen'
            ),
            ExecuteProcess(
                cmd=['ros2', 'run', 'ros_gz_sim', 'create', '-file', robot1_sdf, '-name', 'helios_robot', '-x', '0.0', '-y', '-9.0', '-z', '0.25'],
                output='screen'
            ),
            ExecuteProcess(
                cmd=['ros2', 'run', 'ros_gz_sim', 'create', '-file', robot2_sdf, '-name', 'helios_robot2', '-x', '-1.8', '-y', '-9.0', '-z', '0.25'],
                output='screen'
            ),
            ExecuteProcess(
                cmd=['ros2', 'run', 'ros_gz_sim', 'create', '-file', robot3_sdf, '-name', 'helios_robot3', '-x', '1.8', '-y', '-9.0', '-z', '0.25'],
                output='screen'
            ),
            ExecuteProcess(
                cmd=['ros2', 'run', 'ros_gz_sim', 'create', '-file', rockfall_sdf, '-name', 'earthquake_rockfall', '-x', '0.0', '-y', '-3.5', '-z', '0.5'],
                output='screen'
            ),
            ExecuteProcess(
                cmd=['ros2', 'run', 'ros_gz_sim', 'create', '-file', miner_sdf, '-name', 'miner_west', '-x', '-3.2', '-y', '3.5', '-z', '0.0'],
                output='screen'
            ),
            ExecuteProcess(
                cmd=['ros2', 'run', 'ros_gz_sim', 'create', '-file', miner_sdf, '-name', 'miner_east', '-x', '9.4', '-y', '1.5', '-z', '0.0'],
                output='screen'
            ),
        ]
    )

    start_bridge = TimerAction(
        period=5.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                    '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                    '/model/helios_robot/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                    '/model/helios_robot2/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                    '/model/helios_robot3/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                    '/model/helios_robot/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                    '/model/helios_robot2/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                    '/model/helios_robot3/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                    '/helios_robot/lidar/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                    '/helios_robot2/lidar/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                    '/helios_robot3/lidar/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                    '/model/helios_robot/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                    '/model/helios_robot2/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                    '/model/helios_robot3/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                    '--ros-args',
                    '-r', '/model/helios_robot/tf:=/tf',
                    '-r', '/model/helios_robot2/tf:=/tf',
                    '-r', '/model/helios_robot3/tf:=/tf',
                ],
                output='screen'
            )
        ]
    )

    start_coordinator = TimerAction(
        period=7.0,
        actions=[
            Node(
                package='helios_mission_manager',
                executable='fleet_coordinator',
                name='helios_fleet_coordinator',
                output='screen'
            )
        ]
    )

    return LaunchDescription([
        start_gazebo,
        spawn_entities,
        start_bridge,
        start_coordinator,
    ])
