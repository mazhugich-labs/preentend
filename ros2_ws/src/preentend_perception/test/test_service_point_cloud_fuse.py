"""Exercise fusion, TF, voxel centroids and request validation through ROS."""
import copy
import math
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
import rclpy
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from tf2_ros.transform_broadcaster import TransformBroadcaster
from preentend_perception.srv import FusePointClouds


class FusionServiceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_fusion_client')
        cls.log = tempfile.TemporaryFile(mode='w+')
        executable = Path(get_package_prefix('preentend_perception')) / 'lib' / \
            'preentend_perception' / 'service_point_cloud_fuse'
        cls.process = subprocess.Popen([str(executable), '--ros-args', '-r', '__ns:=/fuse_test',
                                        '-p', 'tf_timeout_seconds:=0.2'],
                                       stdout=cls.log, stderr=cls.log)
        cls.client = cls.node.create_client(FusePointClouds, '/fuse_test/service_point_cloud_fuse')
        if not cls.client.wait_for_service(timeout_sec=15):
            cls.log.seek(0)
            cls.process.terminate()
            cls.process.wait(timeout=5)
            raise RuntimeError(cls.log.read())
        cls.broadcaster = StaticTransformBroadcaster(cls.node)
        transform = TransformStamped()
        transform.header.frame_id = 'fusion_world'
        transform.child_frame_id = 'fusion_camera'
        transform.transform.translation.x = 1.0
        transform.transform.rotation.z = math.sin(math.pi / 4)
        transform.transform.rotation.w = math.cos(math.pi / 4)
        cls.broadcaster.sendTransform(transform)

    @classmethod
    def tearDownClass(cls):
        cls.process.send_signal(signal.SIGINT)
        try:
            cls.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            cls.process.kill()
            cls.process.wait()
        cls.log.close()
        cls.node.destroy_node()
        rclpy.shutdown()

    def cloud(self, points, frame='fusion_world', stamp=1, color=None, big=False,
              organized=False):
        cloud = PointCloud2()
        cloud.header.frame_id = frame
        cloud.header.stamp.sec = stamp
        cloud.width = 1 if organized else len(points)
        cloud.height = len(points) if organized else 1
        cloud.point_step = 16 if color else 12
        cloud.row_step = cloud.width * cloud.point_step + 4
        cloud.is_bigendian = big
        # Deliberately claim dense even when points contain NaN: filtering must inspect XYZ.
        cloud.is_dense = True
        cloud.fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, name in enumerate(['x', 'y', 'z'])]
        if color:
            cloud.fields.append(PointField(name=color, offset=12,
                                           datatype=PointField.UINT32, count=1))
        fmt = ('>' if big else '<') + ('fffI' if color else 'fff')
        data = bytearray()
        for row in range(cloud.height):
            for col in range(cloud.width):
                data.extend(struct.pack(fmt, *points[row * cloud.width + col]))
            data.extend(b'PAD!')
        cloud.data = bytes(data)
        return cloud

    def call(self, clouds, voxel=1.0, target=''):
        future = self.client.call_async(FusePointClouds.Request(
            clouds=clouds, voxel_size=voxel, target_frame=target))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10)
        self.assertTrue(future.done())
        return future.result()

    def points(self, cloud):
        fields = {field.name: field.offset for field in cloud.fields}
        return [tuple(struct.unpack_from('<f', cloud.data, i * cloud.point_step + fields[axis])[0]
                      for axis in ('x', 'y', 'z')) for i in range(cloud.width)]

    def test_merge_voxel_centroids_and_invalid_points(self):
        a = self.cloud([(0.1, 0.1, 0.1), (2.1, 0.1, 0.1), (float('nan'), 0., 0.)])
        b = self.cloud([(0.3, 0.3, 0.3), (2.3, 0.3, 0.3)], stamp=3, organized=True)
        response = self.call([b, a])
        self.assertTrue(response.success, response.message)
        out = response.fused_cloud
        self.assertEqual((out.height, out.width), (1, 2))
        self.assertTrue(out.is_dense)
        self.assertEqual(out.header, b.header)
        points = sorted(self.points(out))
        for point, expected in zip(points, [(0.2, 0.2, 0.2), (2.2, 0.2, 0.2)]):
            for actual, value in zip(point, expected):
                self.assertAlmostEqual(actual, value, places=5)

    def test_transform_rotation_and_translation(self):
        # camera point (1, 0, 0) maps to world (1, 1, 0).
        a = self.cloud([(1., 0., 0.)], frame='fusion_camera')
        b = self.cloud([(1.02, 1.02, 0.)], stamp=4)
        response = self.call([a, b], voxel=0.1, target='fusion_world')
        self.assertTrue(response.success, response.message)
        self.assertEqual(response.fused_cloud.header.frame_id, 'fusion_world')
        self.assertEqual(response.fused_cloud.header.stamp.sec, 4)
        self.assertEqual(response.fused_cloud.width, 1)
        for actual, expected in zip(self.points(response.fused_cloud)[0], (1.01, 1.01, 0.)):
            self.assertAlmostEqual(actual, expected, places=5)

    def test_transform_uses_each_cloud_timestamp(self):
        broadcaster = TransformBroadcaster(self.node)
        transforms = []
        for stamp, x in [(1, 0.0), (3, 1.0)]:
            transform = TransformStamped()
            transform.header.frame_id = 'fusion_world'
            transform.child_frame_id = 'fusion_dynamic_camera'
            transform.header.stamp.sec = stamp
            transform.transform.translation.x = x
            transform.transform.rotation.w = 1.0
            transforms.append(transform)
        # Allow discovery before publishing the volatile /tf samples.
        deadline = time.monotonic() + 2
        while broadcaster.pub_tf.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        broadcaster.sendTransform(transforms)
        clouds = [self.cloud([(0.25, 0.25, 0.25)], frame='fusion_dynamic_camera', stamp=stamp)
                  for stamp in (1, 3)]
        response = self.call(clouds, voxel=0.1, target='fusion_world')
        self.assertTrue(response.success, response.message)
        self.assertEqual(sorted(self.points(response.fused_cloud)),
                         [(0.25, 0.25, 0.25), (1.25, 0.25, 0.25)])

    def test_rgb_and_rgba_average_including_big_endian(self):
        for color in ('rgb', 'rgba'):
            with self.subTest(color=color):
                a = self.cloud([(0.1, 0.1, 0.1, 0x10203040)], color=color)
                b = self.cloud([(0.3, 0.3, 0.3, 0x30405060)], color=color, big=True)
                response = self.call([a, b])
                self.assertTrue(response.success, response.message)
                out = response.fused_cloud
                field = next(field for field in out.fields if field.name == color)
                bits = struct.unpack_from('<I', out.data, field.offset)[0]
                self.assertEqual(bits & 0x00ffffff, 0x00304050)
                if color == 'rgba':
                    self.assertEqual(bits, 0x20304050)

    def test_missing_tf_fails_without_partial_output(self):
        response = self.call([self.cloud([(0., 0., 0.)]),
                              self.cloud([(0., 0., 0.)], frame='unknown_fusion_frame')])
        self.assertFalse(response.success)
        self.assertIn('cloud[1] TF', response.message)
        self.assertEqual(len(response.fused_cloud.data), 0)

    def test_invalid_requests(self):
        cloud = self.cloud([(0., 0., 0.)])
        self.assertFalse(self.call([]).success)
        for voxel in (0., -1., float('nan'), float('inf'), 1e-100):
            self.assertFalse(self.call([cloud], voxel=voxel).success)
        bad = copy.deepcopy(cloud)
        bad.data = b'bad'
        self.assertFalse(self.call([cloud, bad]).success)
        bad = copy.deepcopy(cloud)
        bad.fields[0].datatype = PointField.FLOAT64
        self.assertFalse(self.call([bad]).success)
        colored = self.cloud([(0., 0., 0., 0)], color='rgb')
        self.assertFalse(self.call([cloud, colored]).success)

    def test_all_invalid_and_empty_clouds(self):
        for cloud in (self.cloud([(float('inf'), 0., 0.)]), self.cloud([])):
            response = self.call([cloud])
            self.assertTrue(response.success, response.message)
            self.assertEqual((response.fused_cloud.width, response.fused_cloud.height), (0, 1))
            self.assertEqual(len(response.fused_cloud.data), 0)

    def test_voxel_overflow_rejected_instead_of_skipping_filter(self):
        cloud = self.cloud([(0., 0., 0.), (100., 100., 100.)])
        response = self.call([cloud], voxel=0.001)
        self.assertFalse(response.success)
        self.assertIn('PCL limits', response.message)
        response = self.call([self.cloud([(1e20, 0., 0.)])])
        self.assertFalse(response.success)
        self.assertIn('overflow', response.message)

    def test_overlapping_requests_keep_results_separate(self):
        futures = []
        for marker in range(8):
            cloud = self.cloud([(float(marker) + 0.1, 0.1, 0.1)] * 100)
            futures.append(self.client.call_async(FusePointClouds.Request(
                clouds=[cloud, cloud], voxel_size=1.0)))
        deadline = time.monotonic() + 10
        while not all(future.done() for future in futures) and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        for marker, future in enumerate(futures):
            self.assertTrue(future.done())
            response = future.result()
            self.assertTrue(response.success, response.message)
            self.assertEqual(response.fused_cloud.width, 1)
            self.assertAlmostEqual(self.points(response.fused_cloud)[0][0], marker + 0.1, places=4)


if __name__ == '__main__':
    unittest.main()
