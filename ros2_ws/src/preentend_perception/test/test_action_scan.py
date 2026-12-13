"""Real scan/processing nodes with deterministic MoveIt and camera test doubles."""
import copy
import json
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import threading
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import TransformStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import ApplyPlanningScene
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, PointCloud2, PointField
from tf2_ros import TransformBroadcaster
from std_msgs.msg import Header
import yaml

from preentend_perception.action import Scan
from preentend_perception.cloud_io import (StageLog, cloud_view, finite_points, points_in_box,
                                          transform_cloud, write_pcd)
from preentend_perception.scan_config import load_config
from preentend_perception.srv import AveragePointClouds, BBoxApprox, CollisionVoxels, FusePointClouds


def wait(future, timeout=15):
    ready = threading.Event()
    future.add_done_callback(lambda _: ready.set())
    if not future.done() and not ready.wait(timeout):
        raise TimeoutError('ROS test future timed out')
    return future.result()


class Harness(Node):
    def __init__(self):
        super().__init__('scan_test_harness')
        self.group = ReentrantCallbackGroup()
        self.events = []
        self.fail_moves = 0
        self.move_delay = 0.06
        self.second_move_delay = None
        self.fail_average = False
        self.fuse_inputs = []
        self.fail_accumulation = False
        self.disabled_topics = set()
        self.apply_failure = False
        self.fail_voxel_scene = False
        self.fail_voxelization = False
        self.voxel_requests = []
        self.cloud_offset = 0.0
        self.scenes = []
        self.joint_position = 0.0
        self.moving = False
        self.tail_motion = 0.0
        self.moving_until = 0.0
        self.stationary_stamps = []
        self.last_stationary_until = 0.0
        self.invalid_topics = set()
        self.stale_topics = set()
        self.camera_frame = False
        self.freeze_joint_stamps = False
        self.frozen_joint_stamp = None
        self.joint_publisher = self.create_publisher(JointState, '/joint_states', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.publishers_ = [self.create_publisher(PointCloud2, '/scan_test/raw_camera%d' % i,
                                                 qos_profile_sensor_data) for i in (1, 2)]
        self.timer = self.create_timer(0.02, self.publish, callback_group=self.group)
        self.move = ActionServer(self, MoveGroup, '/move_action', self.execute_move,
                                 cancel_callback=lambda _: CancelResponse.ACCEPT,
                                 callback_group=self.group)
        self.scene = self.create_service(ApplyPlanningScene, '/apply_planning_scene',
                                         self.apply, callback_group=self.group)
        self.avg_client = self.create_client(AveragePointClouds,
                                              '/scan_test/service_point_cloud_avg',
                                              callback_group=self.group)
        self.slow = self.create_service(AveragePointClouds, '/scan_test/slow_average',
                                        self.average, callback_group=self.group)

        self.fuse_client = self.create_client(FusePointClouds, '/scan_test/service_point_cloud_fuse',
                                              callback_group=self.group)
        self.fuse_server = self.create_service(FusePointClouds, '/scan_test/recorded_fuse',
                                               self.fusion, callback_group=self.group)
        self.voxel_client = self.create_client(CollisionVoxels, '/scan_test/service_collision_voxels',
                                                callback_group=self.group)
        self.voxel_server = self.create_service(CollisionVoxels, '/scan_test/recorded_voxels',
                                                self.voxelize, callback_group=self.group)

    def record(self, name, value=None):
        self.events.append((name, time.monotonic(), value))

    def publish(self):
        now = self.get_clock().now()
        velocity = 1.0 if self.moving or time.monotonic() < self.moving_until else 0.0
        if velocity == 0.0 and self.moving_until > self.last_stationary_until:
            self.last_stationary_until = self.moving_until
            self.stationary_stamps.append(now.nanoseconds)
        if self.freeze_joint_stamps and self.frozen_joint_stamp is None:
            self.frozen_joint_stamp = now.to_msg()
        joint_stamp = self.frozen_joint_stamp if self.freeze_joint_stamps else now.to_msg()
        self.joint_publisher.publish(JointState(
            header=Header(stamp=joint_stamp), name=['joint'],
            position=[self.joint_position], velocity=[velocity]))
        if self.camera_frame:
            transform = TransformStamped(header=Header(frame_id='scan_test_world', stamp=now.to_msg()),
                                         child_frame_id='scan_test_camera')
            transform.transform.translation.x = self.joint_position * 3.0
            transform.transform.rotation.w = 1.0
            self.tf_broadcaster.sendTransform(transform)
        for i, publisher in enumerate(self.publishers_):
            if i in self.disabled_topics:
                continue
            cloud = PointCloud2()
            cloud.header.frame_id = 'scan_test_camera' if self.camera_frame else 'scan_test_world'
            cloud.header.stamp = (now - rclpy.duration.Duration(seconds=2)).to_msg() if i in self.stale_topics else now.to_msg()
            cloud.height, cloud.width = 2, 2
            cloud.point_step, cloud.row_step = 16, 36
            cloud.fields = [PointField(name=name, offset=4 * k,
                                        datatype=PointField.FLOAT32, count=1)
                            for k, name in enumerate(('x', 'y', 'z', 'rgb'))]
            cloud.data = b''.join(struct.pack('<fffIfffI', 0.1 + self.cloud_offset, y, 0.5, 0x123456,
                                                     0.2 + self.cloud_offset, y, 0.5, 0x123456) + b'PAD!'
                                   for y in (0.1, 0.2))
            if i in self.invalid_topics:
                cloud.data = struct.pack('<f', float('nan')) * (len(cloud.data) // 4)
            publisher.publish(cloud)

    def execute_move(self, goal):
        target = goal.request.request.goal_constraints[0].joint_constraints[0].position
        self.record('move_start', target)
        self.moving = True
        delay = self.second_move_delay if target == 1.0 and self.second_move_delay else self.move_delay
        deadline = time.monotonic() + delay
        result = MoveGroup.Result()
        while time.monotonic() < deadline:
            if goal.is_cancel_requested:
                self.record('move_canceled', target)
                self.moving = False
                result.error_code.val = MoveItErrorCodes.PREEMPTED
                goal.canceled()
                return result
            time.sleep(0.005)
        self.moving = False
        if self.fail_moves:
            self.fail_moves -= 1
            self.record('move_failed', target)
            result.error_code.val = MoveItErrorCodes.PLANNING_FAILED
            goal.abort()
        else:
            self.joint_position = target
            self.moving_until = time.monotonic() + self.tail_motion
            self.record('move_success', target)
            result.error_code.val = MoveItErrorCodes.SUCCESS
            goal.succeed()
        return result

    def apply(self, request, response):
        self.scenes.append(request.scene)
        self.record('scene')
        response.success = not (self.apply_failure or
                                (self.fail_voxel_scene and request.scene.world.octomap.octomap.data))
        return response

    def voxelize(self, request, response):
        self.voxel_requests.append(request)
        if self.fail_voxelization:
            response.message = 'Injected voxelization failure'
            return response
        return wait(self.voxel_client.call_async(request))

    def average(self, request, response):
        self.record('avg_start')
        time.sleep(0.4)
        if self.fail_average:
            response.message = 'Injected averaging failure'
        else:
            actual = wait(self.avg_client.call_async(request))
            response.success = actual.success
            response.message = actual.message
            response.averaged_cloud = actual.averaged_cloud
        self.record('avg_end')
        return response


    def fusion(self, request, response):
        self.record('fuse_start')
        self.fuse_inputs.append([cloud.width * cloud.height for cloud in request.clouds])
        if self.fail_accumulation and len(self.fuse_inputs) == 2:
            response.message = 'Injected accumulation failure'
        else:
            actual = wait(self.fuse_client.call_async(request))
            response.success, response.message = actual.success, actual.message
            response.fused_cloud = actual.fused_cloud
        self.record('fuse_end')
        return response



class ScanIntegrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.temp = tempfile.TemporaryDirectory()
        cls.node = Harness()
        cls.client = ActionClient(cls.node, Scan, '/scan_test/action_scan', callback_group=cls.node.group)
        cls.bbox = cls.node.create_client(BBoxApprox, '/scan_test/service_bbox_approx',
                                          callback_group=cls.node.group)
        # Register late-started servers' clients before spinning, so wait sets include them.
        cls.serial_client = ActionClient(cls.node, Scan, '/scan_serial/action_scan', callback_group=cls.node.group)
        cls.shutdown_client = ActionClient(cls.node, Scan, '/scan_shutdown/action_scan', callback_group=cls.node.group)
        cls.pipeline_client = ActionClient(cls.node, Scan, '/scan_pipeline/action_scan', callback_group=cls.node.group)
        cls.executor = MultiThreadedExecutor(num_threads=10)
        cls.executor.add_node(cls.node)
        cls.spin = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.spin.start()
        cls.processes, cls.logs = [], []
        prefix = Path(get_package_prefix('preentend_perception')) / 'lib/preentend_perception'
        # A real isolated processing worker with controllable failure/native blocking.
        cls.processing_mode = Path(cls.temp.name)/'processing_mode'
        cls.processing_mode.write_text('success')
        (Path(cls.temp.name)/'scan_pipeline_plugin.py').write_text(
            'import ctypes, os\nfrom pathlib import Path\n'
            'from preentend_perception.processing.api import Stage\n'
            'class Controlled(Stage):\n'
            ' def __init__(self, mode_file): self.mode_file = mode_file\n'
            ' def run(self, state, context):\n'
            '  mode = Path(self.mode_file).read_text()\n'
            '  if mode == "failure": raise RuntimeError("Injected post-processing failure")\n'
            '  if mode == "block":\n'
            '   context.progress("native_pid="+str(os.getpid()))\n'
            '   ctypes.CDLL(None).sleep(60)\n'
            '  return {"mode": mode}\n')
        processing_config = Path(cls.temp.name)/'processing.yaml'
        processing_config.write_text(yaml.safe_dump({'version': 1, 'save_intermediate': False, 'stages': [
            {'name': 'controlled', 'plugin': 'scan_pipeline_plugin:Controlled',
             'parameters': {'mode_file': str(cls.processing_mode)}},
            {'name': 'downsample', 'plugin': 'preentend_perception.processing.filters:VoxelDownsample',
             'parameters': {'voxel_size': 0.02}},
        ]}))
        log = open(Path(cls.temp.name)/'processing.log', 'w+')
        cls.logs.append(log)
        environment = dict(os.environ, PYTHONPATH=cls.temp.name+os.pathsep+os.environ.get('PYTHONPATH', ''))
        cls.processes.append(subprocess.Popen(
            [str(prefix/'action_process_scan'), '--ros-args', '-r', '__ns:=/scan_pipeline',
             '-p', 'pipeline_config:='+str(processing_config)], stdout=log, stderr=log, env=environment))
        for executable in ('service_point_cloud_avg', 'service_point_cloud_fuse',
                           'service_bbox_approx', 'service_collision_voxels'):
            log = open(Path(cls.temp.name) / (executable + '.log'), 'w+')
            cls.logs.append(log)
            cls.processes.append(subprocess.Popen(
                [str(prefix / executable), '--ros-args', '-r', '__ns:=/scan_test'],
                stdout=log, stderr=log))
        filter_config = Path(cls.temp.name) / 'self_filter.yaml'
        filter_config.write_text(yaml.safe_dump({'/**': {'ros__parameters': {
            'robot_description': '<robot name="test"><link name="scan_test_world">'
                                 '<collision><origin xyz="0.1 0.1 0.5"/>'
                                 '<geometry><sphere radius="0.02"/></geometry></collision>'
                                 '</link></robot>',
            'self_see_links.names': ['scan_test_world'], 'sensor_frame': '',
            'lidar_sensor_type': 1, 'zero_for_removed_points': False,
            'publish_collision_shapes': False,
            'default_sphere_padding': 0.0, 'keep_organized': True,
        }}}))
        log = open(Path(cls.temp.name) / 'self_filter.log', 'w+')
        cls.logs.append(log)
        filter_prefix = Path(get_package_prefix('robot_self_filter')) / 'lib/robot_self_filter'
        for index in (1, 2):
            cls.processes.append(subprocess.Popen(
                [str(filter_prefix / 'self_filter'), '--ros-args', '-r', '__ns:=/scan_test',
                 '-r', '__node:=camera_filter%d' % index,
                 '-r', '/cloud_in:=/scan_test/raw_camera%d' % index,
                 '-r', 'cloud_out:=/scan_test/camera%d' % index,
                 '--params-file', str(filter_config)], stdout=log, stderr=log))
        config = yaml.safe_load((Path(get_package_share_directory('preentend_perception')) /
                                 'config/scan.yaml').read_text())
        config.update(joint_names=['joint'], targets=[{'positions': [0.0]}, {'positions': [1.0]}],
                      point_cloud_topics=['/scan_test/camera1', '/scan_test/camera2'],
                      snapshots_per_topic=2, replannings=1, settle_time=0.06, settle_timeout=2.0,
                      snapshot_timeout=1.0, service_timeout=5.0, dependency_timeout=5.0,
                      output_directory=str(Path(cls.temp.name) / 'scans'))
        config.pop('self_filters', None)
        config['containment_bbox'] = dict(enabled=True, frame='scan_test_world',
                                          origin=[5., 0., 0.5], size=[30., 2., 2.])
        config['collision_bbox'].update(frame='scan_test_world', origin=[0.1, 0.1, 0.5],
                                        size=[0.05, 0.05, 0.2], minimum_size=0.1)
        cls.config_file = Path(cls.temp.name) / 'scan.yaml'
        cls.config_file.write_text(yaml.safe_dump(config))
        cls.config = config
        log = open(Path(cls.temp.name) / 'action_scan.log', 'w+')
        cls.logs.append(log)
        cls.processes.append(subprocess.Popen(
            [str(prefix / 'action_scan'), '--ros-args', '-r', '__ns:=/scan_test',
             '-r', 'service_point_cloud_avg:=/scan_test/slow_average',
             '-r', 'service_point_cloud_fuse:=/scan_test/recorded_fuse',
             '-r', 'service_collision_voxels:=/scan_test/recorded_voxels',
             '-p', 'post_processing_enabled:=false',
             '-p', 'config_file:=' + str(cls.config_file)], stdout=log, stderr=log))
        # Start alternate configurations before running tests, allowing all action
        # endpoints to finish discovery while the main pipeline initializes.
        for namespace in ('scan_serial', 'scan_shutdown', 'scan_pipeline'):
            alternate = copy.deepcopy(config)
            if namespace == 'scan_serial':
                alternate['containment_bbox']['enabled'] = False
            path = Path(cls.temp.name) / (namespace + '.yaml')
            path.write_text(yaml.safe_dump(alternate))
            log = open(Path(cls.temp.name) / (namespace + '.log'), 'w+')
            cls.logs.append(log)
            process = subprocess.Popen(
                [str(prefix / 'action_scan'), '--ros-args', '-r', '__ns:=/' + namespace,
                 '-r', 'service_point_cloud_avg:=/scan_test/slow_average',
                 '-r', 'service_point_cloud_fuse:=/scan_test/recorded_fuse',
                 '-r', 'service_bbox_approx:=/scan_test/service_bbox_approx',
                 '-r', 'service_collision_voxels:=/scan_test/recorded_voxels',
                 '-p', 'post_processing_enabled:=' + ('true' if namespace == 'scan_pipeline' else 'false'),
                 '-p', 'config_file:=' + str(path)], stdout=log, stderr=log)
            cls.processes.append(process)
            if namespace == 'scan_shutdown':
                cls.shutdown_process = process
        assert cls.serial_client.wait_for_server(timeout_sec=15)
        assert cls.shutdown_client.wait_for_server(timeout_sec=15)
        assert cls.pipeline_client.wait_for_server(timeout_sec=15)
        if not cls.client.wait_for_server(timeout_sec=15):
            for log in cls.logs:
                log.seek(0)
                print(log.read())
            raise RuntimeError('Scan server did not start')
        assert cls.bbox.wait_for_service(timeout_sec=10)

    @classmethod
    def tearDownClass(cls):
        for process in reversed(cls.processes):
            if process.poll() is not None:
                continue
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        cls.executor.shutdown(timeout_sec=5)
        cls.spin.join(timeout=5)
        cls.serial_client.destroy()
        cls.shutdown_client.destroy()
        cls.pipeline_client.destroy()
        cls.client.destroy()
        cls.node.move.destroy()
        cls.node.destroy_node()
        rclpy.shutdown()
        for log in cls.logs:
            log.close()
        cls.temp.cleanup()

    def setUp(self):
        self.node.events.clear()
        self.node.scenes.clear()
        self.node.fail_moves = 0
        self.node.move_delay = 0.06
        self.node.second_move_delay = None
        self.node.fail_average = False
        self.node.fuse_inputs.clear()
        self.node.fail_accumulation = False
        self.node.disabled_topics = set()
        self.node.apply_failure = False
        self.node.fail_voxel_scene = False
        self.node.fail_voxelization = False
        self.node.voxel_requests.clear()
        self.node.cloud_offset = 0.0
        self.node.joint_position = 0.0
        self.node.moving = False
        self.node.tail_motion = 0.0
        self.node.moving_until = 0.0
        self.node.last_stationary_until = 0.0
        self.node.stationary_stamps.clear()
        self.node.invalid_topics = set()
        self.node.stale_topics = set()
        self.node.camera_frame = False
        self.node.freeze_joint_stamps = False
        self.node.frozen_joint_stamp = None
        self.processing_mode.write_text('success')

    def send_pipeline(self, feedback=None):
        goal = wait(self.pipeline_client.send_goal_async(
            Scan.Goal(), feedback_callback=lambda msg: feedback.append(msg.feedback) if feedback is not None else None))
        self.assertTrue(goal.accepted)
        return goal

    def test_full_pipeline_processes_only_after_scan_and_logs_stages_in_scan_directory(self):
        self.node.camera_frame = True
        feedback = []
        response = wait(self.send_pipeline(feedback).get_result_async(), timeout=25)
        result = response.result
        self.assertEqual(response.status, GoalStatus.STATUS_SUCCEEDED, result.message)
        scan = Path(result.output_directory)
        processing = Path(result.processing_output_directory)
        self.assertEqual(processing.parent, scan/'processing')
        self.assertEqual(Path(result.final_cloud_path), scan/'stage_2.pcd')
        self.assertEqual(Path(result.processed_cloud_path), processing/'processed.pcd')
        self.assertTrue(Path(result.processed_cloud_path).is_file())
        manifest = json.loads((scan/'manifest.json').read_text())
        processed = json.loads((processing/'manifest.json').read_text())
        self.assertEqual(manifest['status'], 'succeeded')
        self.assertEqual(manifest['acquisition_status'], 'succeeded')
        self.assertEqual(manifest['post_processing']['status'], 'succeeded')
        self.assertEqual(manifest['post_processing']['cloud_path'], result.processed_cloud_path)
        collision = manifest['final_collision']
        self.assertEqual(collision['status'], 'succeeded')
        self.assertTrue(collision['applied'])
        self.assertEqual(collision['source_cloud_path'], result.processed_cloud_path)
        self.assertTrue((scan/collision['centers_file']).is_file())
        self.assertTrue((scan/collision['octomap_file']).is_file())
        self.assertEqual(collision['occupied_voxels'], 7)
        scene = self.node.scenes[-1]
        self.assertEqual(scene.world.collision_objects[0].id, 'scan_bbox')
        self.assertEqual(scene.world.collision_objects[0].operation,
                         scene.world.collision_objects[0].REMOVE)
        self.assertEqual(scene.world.octomap.header.frame_id, 'scan_test_world')
        self.assertEqual(scene.world.octomap.origin.orientation.w, 1.0)
        self.assertEqual(scene.world.octomap.octomap.id, 'OcTree')
        self.assertTrue(scene.world.octomap.octomap.binary)
        self.assertTrue(scene.world.octomap.octomap.data)
        self.assertEqual(self.node.voxel_requests[-1].cloud.width, processed['output_points'])
        self.assertEqual(len(processed['inputs']), 4)
        self.assertTrue(processed['config']['save_intermediate'])
        self.assertEqual([s['cloud_file'] for s in processed['stages']],
                         ['01_controlled.pcd', '02_downsample.pcd'])
        for stage in processed['stages']:
            self.assertTrue((processing/stage['cloud_file']).is_file())
        stages = [f.stage for f in feedback]
        self.assertIn('post_processing/downsample', stages)
        first_processing = stages.index('post_processing')
        self.assertEqual(sum(f.stage == 'processed' for f in feedback[:first_processing]), 2)
        self.assertTrue(all(f.completed_targets == 2 for f in feedback[first_processing:]))
        self.assertGreater(stages.index('updating_voxel_collision'),
                           max(i for i, stage in enumerate(stages) if stage.startswith('post_processing/')))

    def test_voxelization_failure_keeps_last_bbox_and_aborts_completed_scan(self):
        self.node.fail_voxelization = True
        response = wait(self.send().get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('Injected voxelization failure', response.result.message)
        self.assertEqual(response.result.completed_targets, 2)
        self.assertEqual(len(self.node.scenes), 3)
        obj = self.node.scenes[-1].world.collision_objects[0]
        self.assertEqual(obj.operation, obj.ADD)
        manifest = json.loads((Path(response.result.output_directory)/'manifest.json').read_text())
        self.assertEqual(manifest['final_collision']['status'], 'failed')
        self.assertFalse(manifest['final_collision']['applied'])

    def test_rejected_final_voxel_scene_prevents_action_success(self):
        self.node.fail_voxel_scene = True
        response = wait(self.send().get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('MoveIt rejected', response.result.message)
        manifest = json.loads((Path(response.result.output_directory)/'manifest.json').read_text())
        self.assertFalse(manifest['final_collision']['applied'])
        self.assertEqual(manifest['acquisition_status'], 'succeeded')

    def test_post_processing_failure_aborts_pipeline_and_preserves_scan(self):
        self.processing_mode.write_text('failure')
        response = wait(self.send_pipeline().get_result_async(), timeout=25)
        self.assertEqual(response.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('Injected post-processing failure', response.result.message)
        self.assertEqual(response.result.completed_targets, 2)
        self.assertTrue(Path(response.result.final_cloud_path).is_file())
        self.assertFalse(response.result.processed_cloud_path)
        scan = json.loads((Path(response.result.output_directory)/'manifest.json').read_text())
        self.assertEqual(scan['acquisition_status'], 'succeeded')
        self.assertEqual(scan['post_processing']['status'], 'failed')
        processing = json.loads((Path(response.result.processing_output_directory)/'manifest.json').read_text())
        self.assertEqual(processing['status'], 'failed')

    def test_stop_during_post_processing_kills_native_worker_before_releasing_pipeline(self):
        self.processing_mode.write_text('block')
        feedback = []
        goal = self.send_pipeline(feedback)
        deadline = time.monotonic()+15
        while time.monotonic() < deadline:
            messages = [f.message for f in feedback if 'native_pid=' in f.message]
            if messages:
                break
            time.sleep(0.02)
        self.assertTrue(messages, 'Native worker never started')
        pid = int(messages[0].split('native_pid=')[1])
        self.assertFalse(wait(self.pipeline_client.send_goal_async(Scan.Goal())).accepted)
        wait(goal.cancel_goal_async())
        response = wait(goal.get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_CANCELED, response.result.message)
        with self.assertRaises(ProcessLookupError):
            os.kill(pid, 0)
        scan = json.loads((Path(response.result.output_directory)/'manifest.json').read_text())
        self.assertEqual(scan['acquisition_status'], 'succeeded')
        self.assertEqual(scan['post_processing']['status'], 'canceled')
        self.assertEqual(response.result.completed_targets, 2)

    def test_failed_capture_does_not_run_post_processing(self):
        self.node.disabled_topics = {1}
        response = wait(self.send_pipeline().get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(response.result.processing_output_directory)
        self.assertFalse((Path(response.result.output_directory)/'processing').exists())

    def send(self):
        goal = wait(self.client.send_goal_async(Scan.Goal()))
        self.assertTrue(goal.accepted)
        return goal

    def test_sequential_pipeline_retry_stream_filters_bbox_and_pcd_logs(self):
        self.node.fail_moves = 1
        goal = self.send()
        response = wait(goal.get_result_async())
        result = response.result
        self.assertEqual(response.status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertTrue(result.success)
        self.assertEqual(result.completed_targets, 2)
        self.assertEqual(result.fused_cloud.width, 3)
        # Three camera points lie outside the initial box and must survive full scan fusion.
        points = cloud_view(result.fused_cloud)
        initial = self.config['collision_bbox']
        self.assertGreater(float(points['x'].max()), initial['origin'][0] + initial['size'][0] / 2)
        self.assertGreater(float(points['y'].max()), initial['origin'][1] + initial['size'][1] / 2)
        self.assertEqual(result.fused_cloud.header.frame_id, 'scan_test_world')
        rgb_offset = next(f.offset for f in result.fused_cloud.fields if f.name == 'rgb')
        self.assertTrue(all(struct.unpack_from('<I', result.fused_cloud.data,
                                               i*result.fused_cloud.point_step+rgb_offset)[0]
                            & 0xffffff == 0x123456 for i in range(result.fused_cloud.width)))
        self.assertEqual(len([e for e in self.node.events if e[0] == 'move_start']), 3)
        starts = [e for e in self.node.events if e[0] == 'move_start' and e[2] == 1.0]
        average_ends = [e for e in self.node.events if e[0] == 'avg_end']
        self.assertGreater(starts[0][1], average_ends[1][1])
        self.assertLess(next(e[1] for e in self.node.events if e[0] == 'scene'),
                        next(e[1] for e in self.node.events if e[0] == 'move_start'))
        self.assertEqual(len(self.node.scenes), 4)
        self.assertEqual(self.node.scenes[0].world.octomap.octomap.id, 'cleared')
        for scene in self.node.scenes[:-1]:
            self.assertTrue(scene.is_diff)
            self.assertFalse(scene.world.octomap.octomap.data)
            self.assertEqual(len(scene.world.collision_objects), 1)
            obj = scene.world.collision_objects[0]
            self.assertEqual(obj.id, 'scan_bbox')
            self.assertEqual(obj.header.frame_id, 'scan_test_world')
            self.assertEqual(obj.pose.orientation.w, 1.0)
            self.assertEqual(obj.primitives[0].type, obj.primitives[0].BOX)
        fitted = self.node.scenes[1].world.collision_objects[0]
        self.assertAlmostEqual(fitted.primitive_poses[0].position.x, 0.15, places=5)
        self.assertAlmostEqual(fitted.primitives[0].dimensions[0], 0.2, places=5)
        output = Path(result.output_directory)
        manifest = json.loads((output / 'manifest.json').read_text())
        self.assertEqual(manifest['status'], 'succeeded')
        self.assertEqual(len(manifest['bounding_boxes']), 2)
        self.assertEqual(len(manifest['stages']), 6)
        self.assertEqual([stage['file'] for stage in manifest['stages']],
                         ['stage_1_t1.pcd', 'stage_1_t2.pcd', 'stage_1.pcd',
                          'stage_2_t1.pcd', 'stage_2_t2.pcd', 'stage_2.pcd'])
        for stage in manifest['stages']:
            content = (output / stage['file']).read_bytes()
            header, data = content.split(b'DATA binary\n', 1)
            self.assertIn(b'FIELDS x y z', header)
            self.assertEqual(len(data), stage['width'] * stage['height'] * 16)
        self.assertTrue(all(stage['width'] == 3 and stage['containment_filtered'] for stage in manifest['stages']
                            if stage['kind'] == 'fusion'))
        self.assertTrue(all(stage['frame_id'] == 'scan_test_world' for stage in manifest['stages']))
        self.assertTrue(all(abs(box['centre'][0] - 0.15) < 1e-5 for box in manifest['bounding_boxes']))
        self.assertTrue(all(box['input_points'] == 3 for box in manifest['bounding_boxes']))
        self.assertTrue(Path(result.final_cloud_path).exists())
        self.assertEqual(Path(result.final_cloud_path).name, 'stage_2.pcd')
        self.assertEqual(sum(stage['kind'] == 'average' for stage in manifest['stages']), 4)
        self.assertEqual(len(manifest['captures']), 2)
        for capture in manifest['captures']:
            self.assertGreaterEqual(capture['settled_stamp_ns'], capture['motion_success_stamp_ns'])
            self.assertGreaterEqual(capture['capture_after_stamp_ns'], capture['settled_stamp_ns'])
            for topic in capture['topics'].values():
                self.assertEqual(len(topic['stamps_ns']), 2)
                self.assertGreater(min(topic['stamps_ns']), capture['capture_after_stamp_ns'])
                self.assertEqual(topic['stamps_ns'], sorted(set(topic['stamps_ns'])))
        self.assertGreater(starts[0][1], manifest['captures'][0]['capture_complete_steady'])
        self.assertEqual(self.node.fuse_inputs, [[4, 4], [3, 4, 4]])
        events = [event[0] for event in self.node.events]
        first_fuse = events.index('fuse_start')
        next_scene = events.index('scene', events.index('scene') + 1)
        second_move = next(i for i, event in enumerate(self.node.events)
                           if event[0] == 'move_start' and event[2] == 1.0)
        self.assertLess(events.index('avg_end'), first_fuse)
        self.assertLess(events.index('fuse_end'), next_scene)
        self.assertLess(next_scene, second_move)

    def test_cancel_motion_and_reject_second_scan(self):
        self.node.move_delay = 3.0
        goal = self.send()
        deadline = time.monotonic() + 5
        while not any(e[0] == 'move_start' for e in self.node.events) and time.monotonic() < deadline:
            time.sleep(0.01)
        other = wait(self.client.send_goal_async(Scan.Goal()))
        self.assertFalse(other.accepted)
        wait(goal.cancel_goal_async())
        response = wait(goal.get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_CANCELED, response.result.message)
        self.assertEqual(response.result.completed_targets, 0)
        self.assertTrue(any(e[0] == 'move_canceled' for e in self.node.events))
        manifest = json.loads((Path(response.result.output_directory) / 'manifest.json').read_text())
        self.assertEqual(manifest['status'], 'canceled')

    def test_bbox_does_not_select_points_and_fits_entire_filtered_cloud(self):
        self.node.cloud_offset = 10.0
        response = wait(self.send().get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_SUCCEEDED, response.result.message)
        self.assertEqual(response.result.completed_targets, 2)
        self.assertEqual(response.result.fused_cloud.width, 4)
        self.assertGreater(float(cloud_view(response.result.fused_cloud)['x'].min()), 10.0)
        self.assertEqual(len(self.node.scenes), 4)
        manifest = json.loads((Path(response.result.output_directory) / 'manifest.json').read_text())
        self.assertTrue(all(box['updated'] for box in manifest['bounding_boxes']))
        self.assertTrue(all(box['centre'][0] > 10 for box in manifest['bounding_boxes']))
        self.assertTrue(all(box['input_points'] == 4 for box in manifest['bounding_boxes']))
        self.assertEqual(len(manifest['stages']), 6)
        self.assertTrue(all(stage['width'] * stage['height'] > 0 for stage in manifest['stages']))

    def test_missing_one_camera_aborts_capture(self):
        self.node.disabled_topics = {1}
        response = wait(self.send().get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('Snapshot timeout', response.result.message)
        self.assertEqual(response.result.completed_targets, 0)
        self.assertEqual(len([e for e in self.node.events if e[0] == 'move_start']), 1)
        self.assertFalse(any(e[0] == 'avg_start' for e in self.node.events))

    def test_waits_for_joint_standstill_after_moveit_reports_success(self):
        self.node.tail_motion = 0.18
        response = wait(self.send().get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_SUCCEEDED, response.result.message)
        manifest = json.loads((Path(response.result.output_directory) / 'manifest.json').read_text())
        # Action-result delivery latency can overlap the simulated tail motion.
        # Check settling from the first actually stationary joint-state sample.
        self.assertEqual(len(self.node.stationary_stamps), len(manifest['captures']))
        for capture, stationary in zip(manifest['captures'], self.node.stationary_stamps):
            self.assertGreaterEqual((capture['capture_after_stamp_ns'] - stationary) / 1e9,
                                    self.config['settle_time'])

    def test_invalid_or_stale_camera_cannot_release_next_motion(self):
        for attribute in ('invalid_topics', 'stale_topics'):
            with self.subTest(attribute=attribute):
                self.node.events.clear()
                setattr(self.node, attribute, {1})
                goal = self.send()
                deadline = time.monotonic() + 5
                while not any(e[0] == 'move_success' for e in self.node.events) and time.monotonic() < deadline:
                    time.sleep(0.01)
                time.sleep(0.25)
                self.assertEqual(len([e for e in self.node.events if e[0] == 'move_start']), 1)
                setattr(self.node, attribute, set())
                response = wait(goal.get_result_async())
                self.assertEqual(response.status, GoalStatus.STATUS_SUCCEEDED, response.result.message)
                manifest = json.loads((Path(response.result.output_directory) / 'manifest.json').read_text())
                self.assertEqual(len(manifest['stages']), 6)

    def test_motion_during_capture_discards_batch_and_settles_again(self):
        self.node.disabled_topics = {1}
        goal = self.send()
        deadline = time.monotonic() + 5
        while not any(e[0] == 'move_success' for e in self.node.events) and time.monotonic() < deadline:
            time.sleep(0.01)
        time.sleep(0.16)
        self.node.moving = True
        time.sleep(0.08)
        self.node.moving = False
        after_motion = self.node.get_clock().now().nanoseconds
        self.node.disabled_topics = set()
        response = wait(goal.get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_SUCCEEDED, response.result.message)
        manifest = json.loads((Path(response.result.output_directory) / 'manifest.json').read_text())
        for topic in manifest['captures'][0]['topics'].values():
            self.assertGreater(min(topic['stamps_ns']), after_motion)

    def test_averages_and_filtered_cumulative_fusion_use_capture_transforms(self):
        self.node.camera_frame = True
        response = wait(self.send().get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_SUCCEEDED, response.result.message)
        output = Path(response.result.output_directory)
        manifest = json.loads((output / 'manifest.json').read_text())
        self.assertEqual(response.result.fused_cloud.width, 7)
        self.assertEqual(self.node.fuse_inputs, [[4, 4], [3, 4, 4]])
        for target, expected_min in [(1, 0.1), (2, 3.1)]:
            content = (output / ('stage_%d_t1.pcd' % target)).read_bytes().split(b'DATA binary\n')[1]
            values = [struct.unpack_from('<fff', content, i * 16)[0] for i in range(4)]
            self.assertAlmostEqual(min(v for v in values if math.isfinite(v)), expected_min, places=5)
            frozen = manifest['captures'][target - 1]['topics']['/scan_test/camera1']
            self.assertAlmostEqual(frozen['translation'][0], (target - 1) * 3.0)
        self.assertTrue(all(stage['frame_id'] == 'scan_test_world' for stage in manifest['stages']))

    def test_nonadvancing_joint_state_timestamps_do_not_allow_capture(self):
        self.node.freeze_joint_stamps = True
        response = wait(self.send().get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('did not settle', response.result.message)
        self.assertEqual(len([e for e in self.node.events if e[0] == 'move_start']), 1)
        self.assertEqual(list(Path(response.result.output_directory).glob('*.pcd')), [])

    def test_averaging_failure_prevents_next_move(self):
        self.node.fail_average = True
        self.node.second_move_delay = 3.0
        response = wait(self.send().get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('averaging failure', response.result.message)
        self.assertEqual(len([e for e in self.node.events if e[0] == 'move_start']), 1)
        self.assertEqual(len(self.node.scenes), 1)
        self.assertFalse(any(e[0] == 'fuse_start' for e in self.node.events))

    def test_empty_containment_result_prevents_bbox_update_and_next_move(self):
        self.node.cloud_offset = 100.0
        response = wait(self.send().get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('Containment filter left no points', response.result.message)
        self.assertEqual(len([e for e in self.node.events if e[0] == 'move_start']), 1)
        self.assertEqual(len(self.node.scenes), 1)
        self.assertEqual(response.result.completed_targets, 0)
        self.assertFalse((Path(response.result.output_directory) / 'stage_1.pcd').exists())

    def test_containment_crops_cumulative_cloud_before_collision_and_next_fusion(self):
        # ROI ends at x=20; each camera sees two points on either side.
        self.node.cloud_offset = 19.85
        response = wait(self.send().get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_SUCCEEDED, response.result.message)
        self.assertEqual(response.result.fused_cloud.width, 2)
        self.assertEqual(self.node.fuse_inputs, [[4, 4], [2, 4, 4]])
        self.assertLessEqual(float(cloud_view(response.result.fused_cloud)['x'].max()), 20.)
        manifest = json.loads((Path(response.result.output_directory) / 'manifest.json').read_text())
        self.assertTrue(all(box['input_points'] == 2 for box in manifest['bounding_boxes']))
        for stage in manifest['stages']:
            if stage['kind'] == 'fusion':
                self.assertEqual(stage['filter_input_points'], 4)
                self.assertEqual(stage['accumulated_points'], 2)

    def test_accumulation_failure_preserves_previous_stage_and_stops_route(self):
        self.node.fail_accumulation = True
        response = wait(self.send().get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('accumulation failure', response.result.message)
        self.assertEqual(len(self.node.scenes), 2)  # Initial box plus successful first stage.
        self.assertEqual(response.result.completed_targets, 1)
        self.assertEqual(response.result.fused_cloud.width, 3)
        self.assertEqual(Path(response.result.final_cloud_path).name, 'stage_1.pcd')
        self.assertFalse((Path(response.result.output_directory) / 'stage_2.pcd').exists())

    def test_replanning_budget_is_bounded(self):
        self.node.fail_moves = 100
        response = wait(self.send().get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(len([e for e in self.node.events if e[0] == 'move_start']), 2)
        self.assertEqual(response.result.completed_targets, 0)

    def test_scene_failure_prevents_motion(self):
        self.node.apply_failure = True
        response = wait(self.send().get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(any(e[0] == 'move_start' for e in self.node.events))

    def test_disabled_containment_retains_full_scene_and_waits_for_processing(self):
        self.node.cloud_offset = 100.0
        client = self.serial_client
        goal = wait(client.send_goal_async(Scan.Goal()))
        self.assertTrue(goal.accepted)
        response = wait(goal.get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_SUCCEEDED, response.result.message)
        self.assertGreater(float(cloud_view(response.result.fused_cloud)['x'].min()), 100.)
        starts = [event for event in self.node.events if event[0] == 'move_start' and event[2] == 1.0]
        average_ends = [event for event in self.node.events if event[0] == 'avg_end']
        self.assertGreater(starts[0][1], average_ends[0][1])
        self.assertEqual(len(self.node.scenes), 4)
        for scene in self.node.scenes[:-1]:
            self.assertEqual(scene.world.collision_objects[0].id, 'scan_bbox')
            self.assertTrue(all(x > 0 for x in scene.world.collision_objects[0].primitives[0].dimensions))

    def test_shutdown_cancels_motion_before_closing_ros(self):
        process = self.shutdown_process
        client = self.shutdown_client
        self.node.move_delay = 3.0
        goal = wait(client.send_goal_async(Scan.Goal()))
        self.assertTrue(goal.accepted)
        deadline = time.monotonic() + 5
        while not any(e[0] == 'move_start' for e in self.node.events) and time.monotonic() < deadline:
            time.sleep(0.01)
        process.send_signal(signal.SIGINT)
        self.assertEqual(process.wait(timeout=5), 0)
        self.assertTrue(any(e[0] == 'move_canceled' for e in self.node.events))
        self.assertNotIn('Traceback', (Path(self.temp.name) / 'scan_shutdown.log').read_text())

    def test_bbox_fit_and_rejected_inputs(self):
        cloud = PointCloud2(header=Header(frame_id='box_frame'), height=1, width=3,
                            fields=[PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32,
                                               count=1) for i, name in enumerate(('x', 'y', 'z'))],
                            point_step=12, row_step=36,
                            data=struct.pack('<fffffffff', 1., 2., 3., 3., 6., 3., float('nan'), 0., 0.))
        response = wait(self.bbox.call_async(BBoxApprox.Request(cloud=cloud, padding=0.1)))
        self.assertTrue(response.success, response.message)
        self.assertEqual(response.header.frame_id, 'box_frame')
        self.assertEqual((response.pose.position.x, response.pose.position.y, response.pose.position.z),
                         (2., 4., 3.))
        self.assertAlmostEqual(response.size.x, 2.2)
        self.assertAlmostEqual(response.size.y, 4.2)
        self.assertAlmostEqual(response.size.z, 0.2)
        self.assertFalse(wait(self.bbox.call_async(BBoxApprox.Request(cloud=cloud, padding=-1.))).success)
        cloud.data = b'bad'
        self.assertFalse(wait(self.bbox.call_async(BBoxApprox.Request(cloud=cloud))).success)
    def test_configuration_rejects_bad_joint_target(self):
        invalid = copy.deepcopy(self.config)
        invalid['targets'][0]['positions'] = [0., 1.]
        path = Path(self.temp.name) / 'invalid.yaml'
        path.write_text(yaml.safe_dump(invalid))
        with self.assertRaises(ValueError):
            load_config(path)

    def test_configuration_validates_final_voxel_resolution_and_limits(self):
        for value in ({'resolution': 0.0}, {'resolution': float('nan')}, {'resolution': True},
                      {'max_voxels': 0}, {'max_voxels': 1000001}, {'max_voxels': 1.5},
                      {'unexpected': 1}):
            with self.subTest(value=value):
                invalid = copy.deepcopy(self.config)
                invalid['collision_voxels'] = value
                path = Path(self.temp.name)/'invalid_voxels.yaml'
                path.write_text(yaml.safe_dump(invalid))
                with self.assertRaises(ValueError):
                    load_config(path)

    def test_configuration_rejects_invalid_containment_and_filter_wiring(self):
        for change in ('negative_size', 'wrong_frame', 'nonfinite_origin', 'non_boolean', 'bad_wiring'):
            with self.subTest(change=change):
                invalid = copy.deepcopy(self.config)
                if change == 'negative_size':
                    invalid['containment_bbox']['size'][0] = -1.
                elif change == 'wrong_frame':
                    invalid['containment_bbox']['frame'] = 'another_frame'
                elif change == 'nonfinite_origin':
                    invalid['containment_bbox']['origin'][0] = float('nan')
                elif change == 'non_boolean':
                    invalid['containment_bbox']['enabled'] = 'false'
                else:
                    invalid['self_filters'] = [dict(input_topic='/raw', output_topic='/wrong',
                                                    sensor_frame='camera')]
                path = Path(self.temp.name) / 'invalid_roi.yaml'
                path.write_text(yaml.safe_dump(invalid))
                with self.assertRaises(ValueError):
                    load_config(path)


class CloudIOTest(unittest.TestCase):
    def test_pcd_preserves_rgb_bits_vector_fields_and_big_endian_padded_rows(self):
        fields = [PointField(name=name, offset=offset, datatype=PointField.FLOAT32, count=count)
                  for name, offset, count in [('x', 0, 1), ('y', 4, 1), ('z', 8, 1),
                                              ('rgb', 16, 1), ('normal', 20, 3)]]
        points = [(float(i), 0., 1., 0xffc01234, 1., 2., 3.) for i in range(4)]
        rows = [b''.join(struct.pack('>fff4xIfff', *point) for point in points[i:i + 2]) + b'PAD!'
                for i in (0, 2)]
        cloud = PointCloud2(header=Header(frame_id='camera'), height=2, width=2, fields=fields,
                            is_bigendian=True, point_step=32, row_step=68, data=b''.join(rows))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'stage_1.pcd'
            write_pcd(path, cloud)
            header, data = path.read_bytes().split(b'DATA binary\n', 1)
            self.assertIn(b'COUNT 1 1 1 1 3', header)
            self.assertIn(b'WIDTH 2', header)
            self.assertIn(b'HEIGHT 2', header)
            self.assertEqual(data, b''.join(struct.pack('<fffIfff', *point) for point in points))
        original = bytes(cloud.data)
        selected = finite_points(cloud)
        self.assertEqual(list(cloud_view(selected)['x'][0]), [0., 1., 2., 3.])
        self.assertEqual(bytes(cloud.data), original)

    def test_containment_includes_faces_rejects_nonfinite_and_preserves_fields(self):
        fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(('x', 'y', 'z', 'rgb'))]
        points = [(x, y, z, 0xffc01234) for x, y, z in
                  [(0., 0., 1.), (1., 0., 1.), (2., 0., 1.), (3., 0., 1.),
                   (1.5, float('nan'), 1.), (float('inf'), 0., 1.)]]
        cloud = PointCloud2(header=Header(frame_id='world'), height=2, width=3, fields=fields,
                            is_bigendian=True, point_step=16, row_step=52,
                            data=b''.join(b''.join(struct.pack('>fffI', *point) for point in points[i:i+3])
                                          + b'PAD!' for i in (0, 3)))
        original = bytes(cloud.data)
        box = dict(frame='world', origin=[1.5, 0., 1.], size=[1., 2., 2.])
        out = points_in_box(cloud, box)
        self.assertEqual((out.height, out.width, out.row_step), (1, 2, 32))
        self.assertEqual(out.header, cloud.header)
        self.assertEqual(out.fields, cloud.fields)
        self.assertTrue(out.is_bigendian)
        self.assertEqual(bytes(out.data), b''.join(struct.pack('>fffI', *p) for p in points[1:3]))
        self.assertEqual(bytes(cloud.data), original)
        box['origin'][0] = 100.
        self.assertEqual(points_in_box(cloud, box).width, 0)
        box['frame'] = 'another_frame'
        with self.assertRaises(ValueError):
            points_in_box(cloud, box)

    def test_frozen_transform_preserves_organization_color_and_source(self):
        fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(('x', 'y', 'z', 'rgb'))]
        cloud = PointCloud2(header=Header(frame_id='camera'), height=2, width=2, fields=fields,
                            is_bigendian=True, point_step=16, row_step=36,
                            data=b''.join(struct.pack('>fffIfffI', float(i), 0., 1., 0xffc01234,
                                                     float(i+1), 0., 1., 0xffc01234) + b'PAD!'
                                          for i in (0, 2)))
        transform = TransformStamped(header=Header(frame_id='world'), child_frame_id='camera')
        transform.transform.translation.x = 1.
        transform.transform.translation.y = 2.
        transform.transform.translation.z = 3.
        transform.transform.rotation.z = math.sin(math.pi / 4)
        transform.transform.rotation.w = math.cos(math.pi / 4)
        original = bytes(cloud.data)
        out = transform_cloud(cloud, transform)
        view = cloud_view(out)
        self.assertEqual((out.height, out.width, out.row_step), (2, 2, 32))
        self.assertEqual(out.header.frame_id, 'world')
        for i in range(4):
            self.assertAlmostEqual(float(view['x'].flat[i]), 1.)
            self.assertAlmostEqual(float(view['y'].flat[i]), i + 2.)
            self.assertAlmostEqual(float(view['z'].flat[i]), 4.)
            self.assertEqual(struct.unpack_from('>I', out.data, i*16+12)[0], 0xffc01234)
        self.assertEqual(bytes(cloud.data), original)
        self.assertEqual(cloud.header.frame_id, 'camera')

    def test_stage_log_names_and_empty_cloud_rejection(self):
        fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(('x', 'y', 'z'))]
        cloud = PointCloud2(header=Header(frame_id='world'), height=2, width=2, fields=fields,
                            point_step=12, row_step=24,
                            data=struct.pack('<fff', 1., 2., 3.) * 4)
        with tempfile.TemporaryDirectory() as directory:
            log = StageLog(Path(directory) / 'scan', {}, 'test')
            self.assertEqual(Path(log.save(cloud, 'average', 0, '/cam1', topic_index=0)).name,
                             'stage_1_t1.pcd')
            self.assertEqual(Path(log.save(cloud, 'fusion', 0)).name, 'stage_1.pcd')
            with self.assertRaises(FileExistsError):
                log.save(cloud, 'fusion', 0)
            with self.assertRaises(ValueError):
                log.save(cloud, 'snapshot', 1)
            invalid = copy.deepcopy(cloud)
            invalid.data = struct.pack('<f', float('nan')) * 12
            with self.assertRaises(ValueError):
                log.save(invalid, 'fusion', 1)
            empty = PointCloud2(header=cloud.header, height=1, width=0, fields=fields,
                                point_step=12, row_step=0, data=b'')
            with self.assertRaises(ValueError):
                log.save(empty, 'fusion', 1)
            self.assertEqual(sorted(path.name for path in log.directory.glob('*.pcd')),
                             ['stage_1.pcd', 'stage_1_t1.pcd'])


if __name__ == '__main__':
    unittest.main()
