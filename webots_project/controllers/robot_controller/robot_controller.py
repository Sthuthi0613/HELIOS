from controller import Robot
import math

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Motor setup
left_motor = robot.getDevice("left_motor")
right_motor = robot.getDevice("right_motor")

left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))

left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

# LiDAR setup
lidar = robot.getDevice("lidar")
lidar.enable(timestep)

MAX_SPEED = 5.0

print("HELIOS robot controller started")

while robot.step(timestep) != -1:

    ranges = lidar.getRangeImage()

    if not ranges:
        left_motor.setVelocity(0.0)
        right_motor.setVelocity(0.0)
        continue

    count = len(ranges)

    # Divide scan into regions
    front_start = int(count * 0.40)
    front_end = int(count * 0.60)

    left_start = int(count * 0.60)
    left_end = int(count * 0.85)

    right_start = int(count * 0.15)
    right_end = int(count * 0.40)

    front = min(ranges[front_start:front_end])
    left = min(ranges[left_start:left_end])
    right = min(ranges[right_start:right_end])

    # Obstacle avoidance
    if front < 0.8:

        if left > right:
            left_motor.setVelocity(-2.0)
            right_motor.setVelocity(3.0)

        else:
            left_motor.setVelocity(3.0)
            right_motor.setVelocity(-2.0)

    else:

        left_motor.setVelocity(MAX_SPEED)
        right_motor.setVelocity(MAX_SPEED)