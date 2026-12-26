# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Checks the two_robots example from an unmodified ROS 2 node.

usage: ROS_DOMAIN_ID=<1 or 2> python3 ros2_client.py <1 or 2>
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage

ROBOT = int(sys.argv[1])
WALL = {1: 3.0, 2: 5.0}[ROBOT]

rclpy.init()
node = rclpy.create_node('client')
seen = {}


def spin(done, what, seconds=20):
    end = time.monotonic() + seconds
    while not done():
        assert time.monotonic() < end, f'no {what}: {sorted(seen)}'
        rclpy.spin_once(node, timeout_sec=0.1)


def listen(kind, topic, qos):
    node.create_subscription(kind, topic, lambda m: seen.__setitem__(topic, m), qos)


for kind, topic, qos in [
        (Clock, '/clock', qos_profile_sensor_data), (LaserScan, '/scan', qos_profile_sensor_data),
        (Odometry, '/odom', 10), (TFMessage, '/tf', 100), (Imu, '/imu', 10)]:
    listen(kind, topic, qos)
plain = node.create_publisher(Twist, '/cmd_vel', 10)
stamped = node.create_publisher(TwistStamped, '/cmd_vel_stamped', 10)

spin(lambda: len(seen) == 5, 'message on every topic')
scan = seen['/scan']
assert (scan.header.frame_id, len(scan.ranges)) == ('laser', 181)
assert abs(scan.ranges[90] - WALL) < 1e-3, scan.ranges[90]
assert math.isclose(scan.angle_min + 180 * scan.angle_increment, scan.angle_max, abs_tol=1e-5)
assert (seen['/odom'].header.frame_id, seen['/odom'].child_frame_id) == ('odom', 'base_link')
[transform] = seen['/tf'].transforms
assert (transform.header.frame_id, transform.child_frame_id) == ('odom', 'base_link')
assert abs(seen['/imu'].linear_acceleration.z - 9.81) < 0.1, seen['/imu']
stamp = seen['/clock'].clock
assert stamp.sec + stamp.nanosec * 1e-9 > 0

[publisher] = node.get_publishers_info_by_topic('/scan')
assert (publisher.node_name, publisher.topic_type) == ('gz_ros_bridge', 'sensor_msgs/msg/LaserScan')
print('scan qos', publisher.qos_profile)
[subscriber] = node.get_subscriptions_info_by_topic('/cmd_vel')
assert subscriber.node_name == 'gz_ros_bridge'

forward = Twist()
forward.linear.x = 0.1 * ROBOT
spin(lambda: plain.publish(forward) or abs(seen['/odom'].twist.twist.linear.x - forward.linear.x) < 1e-3,
     'forward motion')
turn = TwistStamped()
turn.twist.angular.z = 0.5
spin(lambda: stamped.publish(turn) or abs(seen['/odom'].twist.twist.angular.z - 0.5) < 1e-3, 'turn')
spin(lambda: abs(seen['/tf'].transforms[0].transform.rotation.z) > 0.01, 'turned transform')
plain.publish(Twist())
print(f'ROS2_CLIENT_PASS robot {ROBOT}')
