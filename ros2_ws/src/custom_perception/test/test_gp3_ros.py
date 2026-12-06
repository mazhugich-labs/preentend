"""Exercise GP3 and open/closed validation through the ROS service."""

import copy
import importlib.util
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import unittest
import uuid

HAS_ROS = importlib.util.find_spec('rclpy') is not None


@unittest.skipUnless(HAS_ROS, 'ROS 2 is required')
class GP3ServiceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ['ROS_DOMAIN_ID'] = str(100 + uuid.uuid4().int % 100)
        import rclpy
        from ament_index_python.packages import get_package_prefix
        from custom_perception.srv import ProcessScans, ValidatePipeline
        from sensor_msgs.msg import PointCloud2, PointField
        from geometry_msgs.msg import TransformStamped

        cls.rclpy = rclpy
        cls.ProcessScans = ProcessScans
        cls.ValidatePipeline = ValidatePipeline
        cls.PointCloud2 = PointCloud2
        cls.PointField = PointField
        cls.TransformStamped = TransformStamped
        executable = Path(get_package_prefix('custom_perception')) / 'lib/custom_perception/scan_processing_server'
        cls.server = subprocess.Popen([str(executable)], stdout=subprocess.DEVNULL,
                                      stderr=subprocess.DEVNULL, start_new_session=True)
        rclpy.init()
        cls.node = rclpy.create_node('gp3_service_test')
        cls.processor = cls.node.create_client(ProcessScans, 'process_scans')
        cls.validator = cls.node.create_client(ValidatePipeline, 'validate_pipeline')
        if not cls.processor.wait_for_service(timeout_sec=15) or not cls.validator.wait_for_service(timeout_sec=15):
            cls.tearDownClass()
            raise RuntimeError('Processing services did not start')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        cls.rclpy.shutdown()
        if cls.server.poll() is None:
            os.killpg(cls.server.pid, signal.SIGTERM)
            try:
                cls.server.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(cls.server.pid, signal.SIGKILL)
                cls.server.wait()

    def pipeline(self, validator='custom_perception/ValidateMesh'):
        return [
            {'plugin': 'custom_perception/Voxel', 'options': {'leaf_size': 0.02}},
            {'plugin': 'custom_perception/MovingLeastSquares',
             'options': {'search_radius': 0.12, 'viewpoint': [0.0, 0.0, 1.0]}},
            {'plugin': 'custom_perception/GP3', 'options': {'search_radius': 0.13, 'mu': 2.5}},
            {'plugin': validator},
        ]

    def call(self, client, request):
        future = client.call_async(request)
        self.rclpy.spin_until_future_complete(self.node, future, timeout_sec=60)
        self.assertTrue(future.done(), 'Service request timed out')
        return future.result()

    def process(self, pipeline, output):
        import yaml
        # Two measured planar patches separated by an unobserved gap > search radius.
        points = [(x * 0.05 + offset, y * 0.05, 0.5)
                  for offset in (0.0, 1.0) for x in range(10) for y in range(10)]
        cloud = self.PointCloud2()
        cloud.header.frame_id = 'map'
        cloud.height = 1
        cloud.width = len(points)
        cloud.fields = [self.PointField(name=name, offset=offset, datatype=self.PointField.FLOAT32, count=1)
                        for name, offset in (('x', 0), ('y', 4), ('z', 8))]
        cloud.point_step = 12
        cloud.row_step = 12 * len(points)
        cloud.is_dense = True
        cloud.data = b''.join(struct.pack('<fff', *point) for point in points)
        transform = self.TransformStamped()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'map'
        transform.transform.rotation.w = 1.0
        request = self.ProcessScans.Request()
        request.point_clouds = [cloud]
        request.transforms = [transform]
        request.target_frame = 'map'
        request.pipeline_yaml = yaml.safe_dump(pipeline)
        request.output_directory = str(output)
        return self.call(self.processor, request)

    def test_gp3_open_mesh_succeeds_and_closed_validation_rejects_it(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            result = self.process(self.pipeline(), root / 'open')
            self.assertTrue(result.status, result.message)
            self.assertFalse(result.mesh_is_closed)
            report = (root / 'open/stage_4.txt').read_text()
            self.assertIn('Closed by edge count: false', report)
            boundary = int(next(line.split(': ')[1] for line in report.splitlines()
                                if line.startswith('Boundary edges:')))
            self.assertGreater(boundary, 0)
            mesh_path = root / 'open/stage_3.ply'
            self.assertTrue(mesh_path.is_file())
            with mesh_path.open() as stream:
                vertex_count = face_count = None
                for line in stream:
                    if line.startswith('element vertex '):
                        vertex_count = int(line.split()[-1])
                    if line.startswith('element face '):
                        face_count = int(line.split()[-1])
                    if line.strip() == 'end_header':
                        break
                self.assertIsNotNone(vertex_count)
                self.assertIsNotNone(face_count)
                vertices = [tuple(map(float, next(stream).split()[:3])) for _ in range(vertex_count)]
                faces = [list(map(int, next(stream).split()[1:])) for _ in range(face_count)]
            for face in faces:
                self.assertEqual(len(face), 3)
                coordinates = [vertices[index] for index in face]
                self.assertFalse(min(p[0] for p in coordinates) < 0.6 and
                                 max(p[0] for p in coordinates) > 0.85,
                                 'GP3 bridged the unsampled gap')
                for i in range(3):
                    self.assertLessEqual(math.dist(coordinates[i], coordinates[(i + 1) % 3]),
                                         0.13001)
            self.assertIn('Degenerate faces discarded:',
                          (root / 'open/stage_3_gp3_stats.txt').read_text())
            closed = self.process(self.pipeline('custom_perception/ValidateClosedMesh'), root / 'closed')
            self.assertFalse(closed.status)
            self.assertIn('closed-edge validation', closed.message)

    def test_gp3_invalid_options_are_rejected_before_processing(self):
        import yaml
        bad = self.pipeline()
        bad[2] = copy.deepcopy(bad[2])
        bad[2]['options']['search_raduis'] = 0.13
        request = self.ValidatePipeline.Request()
        request.pipeline_yaml = yaml.safe_dump(bad)
        result = self.call(self.validator, request)
        self.assertFalse(result.status)
        self.assertIn('search_raduis', result.message)
        bad = self.pipeline()
        bad[2]['options']['min_triangle_angle'] = 1.5
        bad[2]['options']['max_triangle_angle'] = 0.5
        request.pipeline_yaml = yaml.safe_dump(bad)
        result = self.call(self.validator, request)
        self.assertFalse(result.status)
        self.assertIn('angle', result.message)


if __name__ == '__main__':
    unittest.main()
