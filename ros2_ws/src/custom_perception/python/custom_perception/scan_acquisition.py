"""Acquire fresh camera clouds and record transforms at their capture timestamps."""

import threading
import time

from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import TransformException


class CaptureCancelled(Exception):
    """The scan operation was cancelled while waiting for a cloud or transform."""


class CameraCapture:
    def __init__(self, node, topic, callback_group):
        self._condition = threading.Condition()
        self._latest = None
        self._sequence = 0
        self._subscription = node.create_subscription(
            PointCloud2, topic, self._on_cloud, qos_profile_sensor_data,
            callback_group=callback_group)
        self._node = node

    def _on_cloud(self, message):
        with self._condition:
            self._latest = message
            self._sequence += 1
            self._condition.notify_all()

    def close(self):
        self._node.destroy_subscription(self._subscription)

    def capture(self, after_stamp_ns, timeout, retries, cancelled):
        """Get a newly received cloud stamped strictly after the supplied cutoff."""
        if timeout <= 0 or retries < 0:
            raise ValueError('capture timeout must be positive and retries non-negative')
        with self._condition:
            observed = self._sequence
            for _ in range(retries + 1):
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    if cancelled():
                        raise CaptureCancelled('Scan cancelled during camera capture')
                    if self._sequence != observed:
                        observed = self._sequence
                        stamp = self._latest.header.stamp
                        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
                        if stamp_ns > after_stamp_ns:
                            return self._latest
                    self._condition.wait(timeout=min(0.1, max(0.0, deadline - time.monotonic())))
        raise TimeoutError('No fresh camera cloud arrived within the capture attempts')


def capture_transform(cloud, target_frame, tf_buffer, timeout, retries, cancelled):
    """Record the TF at acquisition time without modifying the cloud."""
    if not target_frame or not cloud.header.frame_id or timeout <= 0 or retries < 0:
        raise ValueError('Invalid target frame, source frame, timeout, or retry count')
    if cloud.header.frame_id == target_frame:
        transform = TransformStamped()
        transform.header.frame_id = target_frame
        transform.header.stamp = cloud.header.stamp
        transform.child_frame_id = cloud.header.frame_id
        transform.transform.rotation.w = 1.0
        return transform
    last_error = None
    for _ in range(retries + 1):
        if cancelled():
            raise CaptureCancelled('Scan cancelled while waiting for a transform')
        try:
            return tf_buffer.lookup_transform(
                target_frame, cloud.header.frame_id, Time.from_msg(cloud.header.stamp),
                timeout=Duration(seconds=timeout))
        except TransformException as error:
            last_error = error
    raise RuntimeError(f'Transform failed after retries: {last_error}')
