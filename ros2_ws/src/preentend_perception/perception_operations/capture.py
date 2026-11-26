"""Fresh camera acquisition, validation and frame registration."""
import time
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs_py import point_cloud2
from tf2_ros import TransformException

class CaptureOperations:
    def snapshots(self, after, goal):
        deadline = time.monotonic() + self.snapshot_timeout
        with self.condition:
            while rclpy.ok():
                if goal.is_cancel_requested:
                    raise RuntimeError('Scan canceled')
                clouds = [self.latest.get(topic) for topic in self.topics]
                if all(cloud is not None and Time.from_msg(cloud.header.stamp) > after for cloud in clouds):
                    return clouds
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError('Timed out waiting for fresh point clouds from every camera')
                self.condition.wait(min(remaining, 0.1))
        raise RuntimeError('ROS is shutting down')

    def transform(self, cloud):
        if not cloud.header.frame_id:
            raise RuntimeError('Point cloud has no frame_id')
        try:
            transform = self.tf.lookup_transform(self.frame, cloud.header.frame_id,
                                                 Time.from_msg(cloud.header.stamp),
                                                 timeout=Duration(seconds=self.transform_timeout)).transform
        except TransformException as exc:
            raise RuntimeError(f'Cannot transform cloud from {cloud.header.frame_id}: {exc}') from exc
        points = point_cloud2.read_points(cloud, field_names=['x', 'y', 'z'], skip_nans=True)
        xyz = np.column_stack((points['x'], points['y'], points['z'])).astype(np.float64)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        q = transform.rotation
        norm = np.linalg.norm([q.x, q.y, q.z, q.w])
        if not np.isfinite(norm) or norm == 0:
            raise RuntimeError('Invalid transform quaternion')
        x, y, z, w = np.array([q.x, q.y, q.z, q.w]) / norm
        rotation = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                             [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                             [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
        t = transform.translation
        return (xyz @ rotation.T + [t.x, t.y, t.z]).astype(np.float32)

    def capture_viewpoint(self, name, goal):
        if self.settled_viewpoint != name or self.settled_time is None:
            raise RuntimeError('Move to and settle at this viewpoint before capture')
        additions = []
        for topic, cloud in zip(self.topics, self.snapshots(self.settled_time, goal)):
            points = self.transform(cloud)
            if not len(points):
                raise RuntimeError(f'No finite points from {topic} at {name}')
            self.get_logger().info(f'Captured {len(points)} finite points from {topic} at {name}')
            additions.append(points)
        if goal.is_cancel_requested:
            raise RuntimeError('Scan canceled')
        return np.concatenate(additions, axis=0)

