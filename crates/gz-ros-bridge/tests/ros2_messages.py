# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Prints ros2_messages.json: type hashes and serialized messages from ROS 2.

Run it with a sourced ROS 2 installation. Jazzy and Lyrical agree on every
byte but alignment padding, which they leave uninitialized. The file has zeros
there: PADDING lists the offsets.
"""
import json

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from std_msgs.msg import Bool, Float64, Header, String
from tf2_msgs.msg import TFMessage

PADDING = {
    'CameraInfo': [23, 46, 47],
    'Image': [23, 42, 43],
    'JointState': [
        17, 18, 19, 37, 38, 39, 49, 50, 51, 56, 57, 58, 59, 80, 81, 82, 83, 104, 105, 106, 107],
    'LaserScan': [22, 23],
    'Odometry': [21, 22, 23, 38, 39, 40, 41, 42, 43],
    'TFMessage': [25, 26, 27, 42, 43, 122, 123, 136, 137, 138, 139],
    'TwistStamped': [26, 27],
}
STAMP = Time(sec=12, nanosec=345000000)


def head(frame):
    return Header(stamp=STAMP, frame_id=frame)


def turned(orientation):
    orientation.z, orientation.w = 0.6, 0.8


scan = LaserScan(
    header=head('laser'), angle_min=-1.5, angle_max=1.5, angle_increment=1.0, range_min=0.125,
    range_max=30.0, ranges=[1.0, 2.5, float('inf'), 4.0], intensities=[0.0, 7.0, 0.0, 2000.0])

odometry = Odometry(header=head('odom'), child_frame_id='base_link')
position = odometry.pose.pose.position
position.x, position.y, position.z = 1.0, -2.0, 0.5
turned(odometry.pose.pose.orientation)
odometry.twist.twist.linear.x = 0.75
odometry.twist.twist.angular.z = -0.25

transforms = TFMessage()
for parent, child, x in ('odom', 'base_link', 1.0), ('base_link', 'laser_x', 0.25):
    transform = TransformStamped(header=head(parent), child_frame_id=child)
    transform.transform.translation.x = x
    turned(transform.transform.rotation)
    transforms.transforms.append(transform)

imu = Imu(header=head('imu'))
turned(imu.orientation)
imu.orientation_covariance[0] = 0.25
imu.angular_velocity.z = 0.5
imu.angular_velocity_covariance[4] = 0.5
imu.linear_acceleration.z = 9.75
imu.linear_acceleration_covariance[8] = 0.125

twist = Twist()
twist.linear.x, twist.linear.y, twist.angular.z = 0.5, 0.125, -1.25
stamped = TwistStamped(header=head('base_link'), twist=twist)

joints = JointState(
    header=Header(stamp=STAMP), name=['shoulder', 'lift'], position=[0.5, -0.25],
    velocity=[1.5, 0.0], effort=[-2.0, 9.75])

image = Image(
    header=head('camera'), height=2, width=3, encoding='rgb8', step=9, data=list(range(1, 19)))
camera_info = CameraInfo(
    header=head('camera'), height=2, width=3, distortion_model='plumb_bob',
    d=[0.5, 0.25, 0.0, 0.0, -0.125], k=[2.0, 0.0, 1.5, 0.0, 2.5, 1.0, 0.0, 0.0, 1.0],
    r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
    p=[2.0, 0.0, 1.5, -0.75, 0.0, 2.5, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0])

messages = {}
for message in (
        Clock(clock=STAMP), scan, odometry, transforms, imu, twist, stamped, joints, image, camera_info,
        Bool(data=True), Float64(data=-0.75), String(data='crate_1')):
    package, name = type(message).__module__.split('.')[0], type(message).__name__
    with open(f'{get_package_share_directory(package)}/msg/{name}.json') as file:
        [digest] = [entry['hash_string'] for entry in json.load(file)['type_hashes']
                    if entry['type_name'] == f'{package}/msg/{name}']
    cdr = bytearray(serialize_message(message))
    for offset in PADDING.get(name, []):
        cdr[offset] = 0
    messages[f'{package}::msg::dds_::{name}_/{digest}'] = cdr.hex()
print(json.dumps(messages, indent=2))
