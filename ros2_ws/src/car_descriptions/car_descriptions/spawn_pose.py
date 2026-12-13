"""Resolve a vehicle pose in base_link to the Gazebo world frame."""

import math

from geometry_msgs.msg import Pose
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import TransformException


def pose_in_world(tf_buffer, x=0.0, y=0.0, z=0.0, yaw=0.0, timeout=5.0):
    if not all(math.isfinite(value) for value in (x, y, z, yaw, timeout)) or timeout <= 0:
        raise ValueError('Car pose must be finite and transform timeout must be positive')
    try:
        transform = tf_buffer.lookup_transform('world', 'base_link', Time(), timeout=Duration(seconds=timeout))
    except TransformException as error:
        raise RuntimeError(f'Cannot spawn car: world to base_link transform unavailable: {error}') from error
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = x, y, z
    pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return do_transform_pose(pose, transform)


def quaternion_to_rpy(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw
