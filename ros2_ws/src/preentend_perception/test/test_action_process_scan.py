"""Real ROS processing worker: geometry, file input, plugin loading, cancel and timeout."""
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
import yaml

from preentend_perception.action import ProcessScan
from preentend_perception.cloud_io import write_pcd


def wait(future, timeout=25):
    ready = threading.Event()
    future.add_done_callback(lambda _: ready.set())
    if not future.done() and not ready.wait(timeout):
        raise TimeoutError('Processing test future timed out')
    return future.result()


def cloud():
    n = 800
    z = 1-2*(np.arange(n)+0.5)/n
    angle = np.arange(n)*np.pi*(3-np.sqrt(5))
    xyz = np.c_[np.sqrt(1-z*z)*np.cos(angle), np.sqrt(1-z*z)*np.sin(angle), z]
    result = PointCloud2(header=Header(frame_id='processing_test_world'), width=n, height=1,
        fields=[PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                for i, name in enumerate(('x', 'y', 'z'))],
        point_step=12, row_step=n*12, data=xyz.astype('<f4').tobytes(), is_dense=True)
    result.header.stamp.sec = 123
    return result


class ProcessingActionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.root = Path(cls.temp.name)
        cls.config = cls.root/'processing.yaml'
        cls.config.write_text(yaml.safe_dump({'version': 1, 'stages': [
            {'name': 'normals', 'plugin': 'preentend_perception.processing.normals:KNNNormals',
             'parameters': {'neighbors': 20, 'orientation': 'outward'}},
            {'name': 'surface', 'plugin': 'preentend_perception.processing.reconstruction:BallPivoting',
             'parameters': {'radii': [0.1, 0.16, 0.25]}},
            {'name': 'sample', 'plugin': 'preentend_perception.processing.sampling:UniformSample',
             'parameters': {'spacing': 0.1}},
        ]}))
        (cls.root/'native_stage.py').write_text(
            'import ctypes, os\n'
            'from preentend_perception.processing.api import Stage\n'
            'class NativeBlock(Stage):\n'
            ' def run(self, state, context):\n'
            '  context.progress("native_pid="+str(os.getpid()))\n'
            '  ctypes.CDLL(None).sleep(60)\n'
            '  return {}\n')
        cls.block_config = cls.root/'blocking.yaml'
        cls.block_config.write_text(yaml.safe_dump({'version': 1, 'stages': [
            {'name': 'native', 'plugin': 'native_stage:NativeBlock'}]}))
        rclpy.init()
        cls.node = Node('processing_test_client')
        cls.client = ActionClient(cls.node, ProcessScan, '/processing_test/action_process_scan')
        cls.executor = MultiThreadedExecutor(num_threads=3)
        cls.executor.add_node(cls.node)
        cls.spin = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.spin.start()
        executable = Path(get_package_prefix('preentend_perception'))/'lib/preentend_perception/action_process_scan'
        cls.log = (cls.root/'server.log').open('w+')
        env = dict(os.environ, PYTHONPATH=str(cls.root)+os.pathsep+os.environ.get('PYTHONPATH', ''))
        cls.process = subprocess.Popen([str(executable), '--ros-args', '-r', '__ns:=/processing_test',
            '-p', 'pipeline_config:='+str(cls.config), '-p', 'output_directory:='+str(cls.root/'outputs'),
            '-p', 'max_processing_seconds:=10.0'], stdout=cls.log, stderr=cls.log, env=env)
        assert cls.client.wait_for_server(timeout_sec=15)

    @classmethod
    def tearDownClass(cls):
        if cls.process.poll() is None:
            cls.process.send_signal(signal.SIGINT)
            cls.process.wait(timeout=8)
        cls.executor.shutdown()
        cls.spin.join(timeout=3)
        cls.client.destroy()
        cls.node.destroy_node()
        rclpy.shutdown()
        cls.log.close()
        cls.temp.cleanup()

    def setUp(self):
        self.feedback = []

    def send(self, **kwargs):
        request = ProcessScan.Goal(clouds=[cloud()], **kwargs)
        goal = wait(self.client.send_goal_async(request, feedback_callback=lambda msg: self.feedback.append(msg.feedback)))
        self.assertTrue(goal.accepted)
        return goal

    def native_pid(self):
        deadline = time.monotonic()+10
        while time.monotonic() < deadline:
            for feedback in self.feedback:
                if feedback.message.startswith('native_pid='):
                    return int(feedback.message.split('=')[1])
            time.sleep(0.02)
        self.fail('External native plugin never started')

    def test_cancel_native_plugin_reject_busy_goal_and_allow_next_request(self):
        goal = self.send(pipeline_config=str(self.block_config))
        pid = self.native_pid()
        self.assertFalse(wait(self.client.send_goal_async(ProcessScan.Goal(clouds=[cloud()]))).accepted)
        wait(goal.cancel_goal_async())
        response = wait(goal.get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_CANCELED, response.result.message)
        with self.assertRaises(ProcessLookupError):
            os.kill(pid, 0)
        manifest = json.loads((Path(response.result.output_directory)/'manifest.json').read_text())
        self.assertEqual(manifest['status'], 'canceled')
        next_goal = self.send()
        self.assertTrue(wait(next_goal.get_result_async()).result.success)

    def test_mismatched_frames_fail_without_partial_geometry(self):
        first, second = cloud(), cloud()
        second.header.frame_id = 'another_frame'
        goal = wait(self.client.send_goal_async(ProcessScan.Goal(clouds=[first, second])))
        self.assertTrue(goal.accepted)
        response = wait(goal.get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('fixed frame', response.result.message)
        self.assertFalse(response.result.success)
        self.assertEqual(response.result.processed_cloud.width, 0)

    def test_native_stage_timeout_is_bounded(self):
        started = time.monotonic()
        goal = self.send(pipeline_config=str(self.block_config))
        pid = self.native_pid()
        response = wait(goal.get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('max_processing_seconds', response.result.message)
        self.assertLess(time.monotonic()-started, 16)
        with self.assertRaises(ProcessLookupError):
            os.kill(pid, 0)

    def test_saved_scan_reuses_averages_and_does_not_change_source(self):
        scan = self.root/'saved_scan'
        scan.mkdir()
        message = cloud()
        write_pcd(scan/'stage_1_t1.pcd', message)
        write_pcd(scan/'stage_1_t2.pcd', message)
        manifest = {'completed_targets': 1, 'config': {'containment_bbox': {
            'enabled': True, 'frame': message.header.frame_id, 'origin': [0., 0., 0.], 'size': [2.1, 2.1, 2.1]}},
            'stages': [dict(kind='average', target_index=0, file=f'stage_1_t{i}.pcd',
                            frame_id=message.header.frame_id, stamp={'sec': 123, 'nanosec': 0}) for i in (1, 2)]}
        (scan/'manifest.json').write_text(json.dumps(manifest))
        before = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in scan.iterdir()}
        goal = wait(self.client.send_goal_async(ProcessScan.Goal(scan_directory=str(scan), save_intermediate=True)))
        self.assertTrue(goal.accepted)
        response = wait(goal.get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_SUCCEEDED, response.result.message)
        output = Path(response.result.output_directory)
        self.assertEqual(output.parent, scan/'processing')
        data = json.loads((output/'manifest.json').read_text())
        self.assertEqual(len(data['inputs']), 2)
        self.assertEqual(data['measured_points'], 1600)
        self.assertEqual(data['frame_id'], message.header.frame_id)
        self.assertTrue(data['config']['save_intermediate'])
        self.assertEqual(len(list(output.glob('[0-9][0-9]_*.pcd'))), 3)
        self.assertEqual(len(list(output.glob('[0-9][0-9]_*.ply'))), 2)
        for stage in data['stages']:
            self.assertTrue((output/stage['cloud_file']).is_file())
            if stage['triangles']:
                self.assertTrue((output/stage['mesh_file']).is_file())
        for name, digest in before.items():
            self.assertEqual(hashlib.sha256((scan/name).read_bytes()).hexdigest(), digest)

    def test_success_returns_cloud_normals_mesh_and_recorded_parameters(self):
        goal = self.send(return_geometry=True)
        response = wait(goal.get_result_async())
        result = response.result
        self.assertEqual(response.status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertTrue(result.success)
        self.assertGreater(result.processed_cloud.width, 100)
        self.assertGreater(len(result.mesh.triangles), 100)
        self.assertEqual(result.processed_cloud.header.frame_id, 'processing_test_world')
        self.assertEqual(result.processed_cloud.header.stamp.sec, 123)
        self.assertIn('normal_z', [f.name for f in result.processed_cloud.fields])
        self.assertIn('source_distance', [f.name for f in result.processed_cloud.fields])
        manifest = json.loads((Path(result.output_directory)/'manifest.json').read_text())
        self.assertEqual(manifest['config']['stages'][0]['parameters']['neighbors'], 20)
        self.assertEqual(len(manifest['stages']), 3)
        self.assertTrue(Path(result.mesh_path).is_file())
        self.assertTrue(any(f.stage == 'sample' for f in self.feedback))

    def test_z_shutdown_stops_native_worker(self):
        goal = self.send(pipeline_config=str(self.block_config))
        pid = self.native_pid()
        self.process.send_signal(signal.SIGINT)
        self.assertEqual(self.process.wait(timeout=8), 0)
        with self.assertRaises(ProcessLookupError):
            os.kill(pid, 0)


if __name__ == '__main__':
    unittest.main()
