"""Check pixelwise averaging through the real ROS service."""
import copy
import math
import os
import time
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import unittest

from ament_index_python.packages import get_package_prefix
import rclpy
from sensor_msgs.msg import PointCloud2, PointField
from preentend_perception.srv import AveragePointClouds


class AverageServiceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_point_cloud_avg_client')
        cls.log = tempfile.TemporaryFile(mode='w+')
        executable = Path(get_package_prefix('preentend_perception')) / 'lib' / \
            'preentend_perception' / 'service_point_cloud_avg'
        cls.process = subprocess.Popen([str(executable), '--ros-args', '-r', '__ns:=/avg_test',
                                        '--log-level', 'debug'],
                                       stdout=cls.log, stderr=cls.log)
        cls.client = cls.node.create_client(AveragePointClouds, '/avg_test/service_point_cloud_avg')
        if not cls.client.wait_for_service(timeout_sec=15):
            cls.log.seek(0)
            cls.process.terminate()
            cls.process.wait(timeout=5)
            raise RuntimeError(cls.log.read())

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

    def cloud(self, values, stamp=1, padding=4, big=False, rgba=False):
        cloud = PointCloud2()
        cloud.header.frame_id = 'camera'
        cloud.header.stamp.sec = stamp
        cloud.height, cloud.width = 2, 1
        cloud.is_bigendian = big
        cloud.is_dense = False
        cloud.point_step, cloud.row_step = 20, 20 + padding
        cloud.fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, name in enumerate(['x', 'y', 'z'])]
        cloud.fields += [PointField(name='rgba' if rgba else 'rgb', offset=12,
                                    datatype=PointField.UINT32 if rgba else PointField.FLOAT32,
                                    count=1),
                         PointField(name='intensity', offset=16, datatype=PointField.FLOAT32,
                                    count=1)]
        cloud.data = b''.join(struct.pack(('>' if big else '<') + 'fffIf', *point) + b'P' * padding
                              for point in values)
        return cloud

    def call(self, clouds):
        future = self.client.call_async(AveragePointClouds.Request(clouds=clouds))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10)
        self.assertTrue(future.done())
        return future.result()

    def test_xyz_rgb_average_and_newest_layout(self):
        early = self.cloud([(1., 2., 3., 0x00102030, 7.), (2., 4., 6., 0x00204060, 8.)],
                           stamp=1, padding=0)
        latest = self.cloud([(3., 4., 5., 0x00304050, 9.), (4., 6., 8., 0x00406080, 10.)],
                            stamp=2, padding=8)
        response = self.call([latest, early])
        self.assertTrue(response.success, response.message)
        output = response.averaged_cloud
        self.assertEqual((output.width, output.height, output.row_step), (1, 2, 28))
        self.assertEqual(output.header, latest.header)
        self.assertEqual(output.fields, latest.fields)
        self.assertEqual(struct.unpack_from('<fffIf', output.data), (2., 3., 4., 0x00203040, 9.))
        self.assertEqual(struct.unpack_from('<fffIf', output.data, 28),
                         (3., 5., 7., 0x00305070, 10.))
        self.assertEqual(bytes(output.data[20:28]), b'P' * 8)
        self.assertTrue(output.is_dense)

    def test_nan_and_infinity_samples_ignored(self):
        invalid = self.cloud([(float('nan'), 2., 3., 0, 0.),
                              (1., float('inf'), 3., 0, 0.)])
        valid = self.cloud([(5., 6., 7., 0x00102030, 1.),
                            (float('nan'), 1., 2., 0, 0.)], stamp=2)
        response = self.call([invalid, valid])
        self.assertTrue(response.success, response.message)
        output = response.averaged_cloud
        self.assertEqual(struct.unpack_from('<fffI', output.data), (5., 6., 7., 0x00102030))
        xyz = struct.unpack_from('<fff', output.data, output.row_step)
        self.assertTrue(all(math.isnan(value) for value in xyz))
        self.assertFalse(output.is_dense)

    def test_big_endian_rgba(self):
        a = self.cloud([(1., 2., 3., 0x10203040, 2.)] * 2, big=True, rgba=True)
        b = self.cloud([(3., 4., 5., 0x30405060, 2.)] * 2, big=True, rgba=True)
        response = self.call([a, b])
        self.assertTrue(response.success, response.message)
        self.assertTrue(response.averaged_cloud.is_bigendian)
        self.assertEqual(struct.unpack_from('>fffI', response.averaged_cloud.data),
                         (2., 3., 4., 0x20304050))

    def test_single_cloud(self):
        cloud = self.cloud([(1., 2., 3., 0x102030, 5.)] * 2)
        cloud.is_dense = True
        response = self.call([cloud])
        self.assertTrue(response.success, response.message)
        self.assertEqual(response.averaged_cloud, cloud)

    def test_concurrent_requests(self):
        requests = []
        for marker in range(8):
            a = self.cloud([(float(marker), 2., 4., 0x102030, float(marker))] * 2,
                           padding=0)
            b = self.cloud([(float(marker + 2), 4., 6., 0x304050, float(marker))] * 2,
                           padding=0)
            for cloud in (a, b):
                cloud.width, cloud.height = 256, 256
                cloud.row_step = cloud.width * cloud.point_step
                cloud.data = bytes(cloud.data[:20]) * (cloud.width * cloud.height)
            requests.append(AveragePointClouds.Request(clouds=[a, b] * 3))
        log_start = os.fstat(self.log.fileno()).st_size
        futures = [self.client.call_async(request) for request in requests]
        deadline = time.monotonic() + 30
        while not all(future.done() for future in futures) and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        for marker, future in enumerate(futures):
            self.assertTrue(future.done(), 'Concurrent request timed out')
            response = future.result()
            self.assertTrue(response.success, response.message)
            output = response.averaged_cloud
            expected = struct.pack('<fffIf', float(marker + 1), 3., 5., 0x203040,
                                   float(marker))
            self.assertEqual(bytes(output.data), expected * (256 * 256))
        # Debug lifecycle logs prove callbacks overlapped, independently of response timing.
        size = os.fstat(self.log.fileno()).st_size - log_start
        events = os.pread(self.log.fileno(), size, log_start).decode()
        active, peak, begun, ended = 0, 0, 0, 0
        for line in events.splitlines():
            if 'avg_request_begin:' in line:
                active += 1
                begun += 1
                peak = max(peak, active)
            elif 'avg_request_end:' in line:
                active -= 1
                ended += 1
        self.assertEqual((begun, ended, active), (8, 8, 0))
        self.assertGreaterEqual(peak, 2, 'Service callbacks did not overlap')
        self.assertLessEqual(peak, 4, 'Exceeded configured concurrency limit')

    def test_empty_request(self):
        response = self.call([])
        self.assertFalse(response.success)
        self.assertIn('empty', response.message)

    def test_reject_incompatible_inputs(self):
        cloud = self.cloud([(1., 2., 3., 0, 5.)] * 2)
        for attribute, value in [('width', 2), ('height', 1), ('point_step', 19),
                                 ('row_step', 1), ('data', b'bad'), ('is_bigendian', True)]:
            with self.subTest(attribute=attribute):
                bad = copy.deepcopy(cloud)
                setattr(bad, attribute, value)
                response = self.call([cloud, bad])
                self.assertFalse(response.success)
                self.assertEqual(len(response.averaged_cloud.data), 0)
        bad = copy.deepcopy(cloud)
        bad.header.frame_id = 'another_camera'
        self.assertFalse(self.call([cloud, bad]).success)
        bad = copy.deepcopy(cloud)
        bad.fields[0].offset = 4
        self.assertFalse(self.call([bad]).success)

    def test_reject_unorganized_cloud(self):
        cloud = self.cloud([(1., 2., 3., 0, 5.)] * 2)
        cloud.height, cloud.width = 1, 2
        cloud.row_step = 40
        cloud.data = b'\0' * 40
        self.assertFalse(self.call([cloud]).success)


if __name__ == '__main__':
    unittest.main()
