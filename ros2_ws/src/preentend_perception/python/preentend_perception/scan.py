"""Sequential scan of streaming self-filtered clouds with an independent containment box."""
from datetime import datetime, timezone
from pathlib import Path
import json
import threading
import math
import signal
import time
import uuid

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, TransformStamped, Vector3
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, MoveItErrorCodes, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.serialization import serialize_message
from sensor_msgs.msg import JointState, PointCloud2
from tf2_ros import Buffer, TransformListener
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header

from preentend_perception.action import ProcessScan, Scan
from preentend_perception.srv import AveragePointClouds, BBoxApprox, CollisionVoxels, FusePointClouds
from .cloud_io import StageLog, finite_point_count, points_in_box, transform_cloud, write_pcd
from .processing.io import read_pcd
from .scan_config import load_config


class ScanCanceled(Exception):
    pass


class ScanNode(Node):
    def __init__(self):
        super().__init__('action_scan')
        self.config = load_config(self.declare_parameter('config_file', '').value)
        self.post_processing_enabled = self.declare_parameter('post_processing_enabled', True).value
        self.post_processing_timeout = float(self.declare_parameter('post_processing_timeout', 660.0).value)
        if not math.isfinite(self.post_processing_timeout) or self.post_processing_timeout <= 0:
            raise ValueError('post_processing_timeout must be positive and finite')
        self.group = ReentrantCallbackGroup()
        self.state_lock = threading.RLock()
        self.capture_condition = threading.Condition()
        self.busy = False
        self.motion_unresolved = False
        self.scene_unresolved = False
        self.processing_unresolved = False
        self.stop = threading.Event()
        self.active_move = None
        self.active_processing = None
        self.capture = None
        self.joints = None
        self.completed = 0
        self.fused = PointCloud2()
        self.final_path = ''
        self.move_client = ActionClient(self, MoveGroup, '/move_action', callback_group=self.group)
        self.processing_client = ActionClient(self, ProcessScan, 'action_process_scan', callback_group=self.group)
        self.avg = self.create_client(AveragePointClouds, 'service_point_cloud_avg', callback_group=self.group)
        self.fuse = self.create_client(FusePointClouds, 'service_point_cloud_fuse', callback_group=self.group)
        self.bbox = self.create_client(BBoxApprox, 'service_bbox_approx', callback_group=self.group)
        self.voxels = self.create_client(CollisionVoxels, 'service_collision_voxels', callback_group=self.group)
        self.scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene', callback_group=self.group)
        self.tf_buffer = Buffer(cache_time=Duration(seconds=600), node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.joint_subscription = self.create_subscription(
            JointState, self.config.get('joint_state_topic', '/joint_states'), self._joint_state,
            qos_profile_sensor_data, callback_group=self.group)
        self.subscriptions_ = [self.create_subscription(
            PointCloud2, topic, lambda cloud, key=topic: self._cloud(key, cloud),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT), callback_group=self.group)
            for topic in self.config['point_cloud_topics']]
        self.server = ActionServer(self, Scan, 'action_scan', execute_callback=self.execute,
                                   goal_callback=self.accept, cancel_callback=self.cancel,
                                   callback_group=self.group)
        self.get_logger().info('Scan action ready; route contains %d targets' % len(self.config['targets']))

    def accept(self, _request):
        with self.state_lock:
            if self.busy or self.motion_unresolved or self.scene_unresolved or self.processing_unresolved:
                return GoalResponse.REJECT
            self.busy = True
            self.stop.clear()
            return GoalResponse.ACCEPT

    def cancel(self, _goal):
        self.stop.set()
        with self.state_lock:
            active = self.active_move
            processing = self.active_processing
        if active is not None:
            active[0].cancel_goal_async()
        if processing is not None:
            processing[0].cancel_goal_async()
        with self.capture_condition:
            self.capture_condition.notify_all()
        return CancelResponse.ACCEPT

    def _check(self):
        if self.stop.is_set() or not self.context.ok():
            raise ScanCanceled('Scan canceled')

    def _wait(self, future, timeout, check_stop=True):
        ready = threading.Event()
        future.add_done_callback(lambda _: ready.set())
        deadline = time.monotonic() + timeout
        while not future.done():
            if check_stop:
                self._check()
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('Operation timed out after %.1f seconds' % timeout)
            ready.wait(min(remaining, 0.05))
        if check_stop:
            self._check()
        return future.result()

    def _call(self, client, request):
        self._check()
        response = self._wait(client.call_async(request), self.config['service_timeout'])
        if response is None or not response.success:
            raise RuntimeError('Service %s failed: %s' %
                               (client.srv_name, response.message if response else 'no response'))
        return response

    def _feedback(self, goal, index, stage, message=''):
        goal.publish_feedback(Scan.Feedback(target_index=index, completed_targets=self.completed,
                                           stage=stage, message=message))

    def _dependencies(self):
        deadline = time.monotonic() + self.config['dependency_timeout']
        clients = [self.avg, self.fuse, self.bbox, self.voxels, self.scene]
        for client in clients:
            while not client.wait_for_service(timeout_sec=0.1):
                self._check()
                if time.monotonic() >= deadline:
                    raise TimeoutError('Service unavailable: ' + client.srv_name)
        while not self.move_client.wait_for_server(timeout_sec=0.1):
            self._check()
            if time.monotonic() >= deadline:
                raise TimeoutError('MoveGroup /move_action is unavailable')
        if self.post_processing_enabled:
            while not self.processing_client.wait_for_server(timeout_sec=0.1):
                self._check()
                if time.monotonic() >= deadline:
                    raise TimeoutError('Post-processing action_process_scan is unavailable')

    def _processing_finished(self, _future):
        with self.state_lock:
            self.processing_unresolved = False

    def _cancel_late_processing(self, future):
        try:
            handle = future.result()
            if handle is not None and handle.accepted:
                result = handle.get_result_async()
                result.add_done_callback(self._processing_finished)
                handle.cancel_goal_async()
            else:
                self._processing_finished(future)
        except Exception:
            self.get_logger().error('Could not confirm cancellation of pending processing goal')

    def _post_process(self, goal, log, result):
        index = len(self.config['targets']) - 1
        info = {'status': 'running'}
        log.update(post_processing=info)
        self._feedback(goal, index, 'post_processing', 'Starting surface processing')
        response = None
        try:
            self._check()
            request = ProcessScan.Goal(scan_directory=str(log.directory),
                                       output_directory=str(log.directory/'processing'),
                                       save_intermediate=True)

            def feedback(message):
                current = message.feedback
                self._feedback(goal, index, 'post_processing/' + current.stage,
                               '%d/%d: %s' % (current.stage_index + 1, current.total_stages,
                                              current.message))

            sent = self.processing_client.send_goal_async(request, feedback_callback=feedback)
            try:
                handle = self._wait(sent, self.config['dependency_timeout'])
            except Exception:
                with self.state_lock:
                    self.processing_unresolved = True
                sent.add_done_callback(self._cancel_late_processing)
                raise
            if handle is None or not handle.accepted:
                raise RuntimeError('Post-processing goal rejected; the processor may be busy')
            pending = handle.get_result_async()
            with self.state_lock:
                self.active_processing = (handle, pending)
            try:
                response = self._wait(pending, self.post_processing_timeout)
            except Exception:
                handle.cancel_goal_async()
                try:
                    # Do not release scan ownership while a native worker is still running.
                    response = self._wait(pending, self.config['service_timeout'], check_stop=False)
                except Exception as error:
                    self.get_logger().error('Could not confirm processing stopped: ' + str(error))
                finally:
                    with self.state_lock:
                        self.processing_unresolved = not pending.done()
                    pending.add_done_callback(self._processing_finished)
                raise
            finally:
                with self.state_lock:
                    self.active_processing = None
            if (response is None or response.status != GoalStatus.STATUS_SUCCEEDED or
                    not response.result.success):
                raise RuntimeError('Post-processing failed: ' +
                                   (response.result.message if response else 'no response'))
            self._check()
            info.update(status='succeeded', message=response.result.message)
        except Exception as error:
            info.update(status='canceled' if isinstance(error, ScanCanceled) else 'failed', message=str(error))
            raise
        finally:
            if response is not None:
                processed = response.result
                result.processing_output_directory = processed.output_directory
                result.processed_cloud_path, result.mesh_path = processed.cloud_path, processed.mesh_path
                info.update(processing_id=processed.processing_id, output_directory=processed.output_directory,
                            cloud_path=processed.cloud_path, mesh_path=processed.mesh_path)
            log.update(post_processing=info)

    def _final_collision(self, goal, log, result):
        index = len(self.config['targets']) - 1
        settings = self.config['collision_voxels']
        info = {'status': 'preparing', 'applied': False, **settings}
        log.update(final_collision=info)
        try:
            self._check()
            self._feedback(goal, index, 'voxelizing_collision')
            if self.post_processing_enabled:
                # The processing manifest declares the frame; never infer it from a filename.
                manifest = json.loads((Path(result.processing_output_directory)/'manifest.json').read_text())
                if manifest['status'] != 'succeeded' or manifest['frame_id'] != self.fused.header.frame_id:
                    raise ValueError('Processed collision cloud must be in the scan accumulation frame')
                header = Header(frame_id=manifest['frame_id'])
                header.stamp.sec, header.stamp.nanosec = manifest['stamp']['sec'], manifest['stamp']['nanosec']
                cloud = read_pcd(result.processed_cloud_path, header, max_points=2000000)
                source_path = result.processed_cloud_path
            else:
                cloud, source_path = self.fused, self.final_path
            info.update(source_cloud_path=source_path, frame_id=cloud.header.frame_id)
            response = self._call(self.voxels, CollisionVoxels.Request(
                cloud=cloud, resolution=float(settings['resolution']), max_voxels=settings['max_voxels']))
            if (not response.octomap.data or response.octomap.id != 'OcTree' or
                    response.octomap.header.frame_id != cloud.header.frame_id or not response.occupied_voxels):
                raise RuntimeError('Voxelization did not return a valid occupied OcTree')
            write_pcd(log.directory/'collision_voxels.pcd', response.voxel_centers)
            (log.directory/'collision_octomap.cdr').write_bytes(serialize_message(response.octomap))
            info.update(status='prepared', occupied_voxels=response.occupied_voxels,
                        centers_file='collision_voxels.pcd', octomap_file='collision_octomap.cdr')
            log.update(final_collision=info)
            scene = PlanningScene(is_diff=True)
            scene.robot_state.is_diff = True
            scene.world.collision_objects = [CollisionObject(id='scan_bbox', operation=CollisionObject.REMOVE)]
            scene.world.octomap.header = response.octomap.header
            scene.world.octomap.origin.orientation.w = 1.0
            scene.world.octomap.octomap = response.octomap
            self._feedback(goal, index, 'updating_voxel_collision',
                           '%d occupied cells at %.3f m' % (response.occupied_voxels, settings['resolution']))
            self._apply_scene(scene)
            info.update(status='succeeded', applied=True)
            log.update(final_collision=info)
            self._check()
        except Exception as error:
            info.update(status='canceled' if isinstance(error, ScanCanceled) else 'failed', message=str(error))
            log.update(final_collision=info)
            raise

    def _apply_bbox(self, header, pose, size, clear_voxels=False):
        self._check()
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        obj = CollisionObject(header=header, id='scan_bbox', operation=CollisionObject.ADD)
        obj.pose.orientation.w = 1.0
        obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX,
                                         dimensions=[size.x, size.y, size.z])]
        obj.primitive_poses = [pose]
        scene.world.collision_objects = [obj]
        if clear_voxels:
            # MoveIt uses a nonempty ID and empty data to explicitly clear an OctoMap diff.
            scene.world.octomap.octomap.id = 'cleared'
        self._apply_scene(scene)
        self._check()

    def _apply_scene(self, scene):
        self._check()
        future = self.scene.call_async(ApplyPlanningScene.Request(scene=scene))
        try:
            # A scene mutation must finish before this scan can release ownership.
            response = self._wait(future, self.config['service_timeout'], check_stop=False)
        except Exception:
            with self.state_lock:
                self.scene_unresolved = not future.done()
            future.add_done_callback(self._scene_finished)
            raise
        if response is None or not response.success:
            raise RuntimeError('MoveIt rejected the collision geometry update')

    def _scene_finished(self, _future):
        with self.state_lock:
            self.scene_unresolved = False

    def _motion_finished(self, _future):
        with self.state_lock:
            self.motion_unresolved = False

    def _cancel_late_goal(self, future):
        try:
            handle = future.result()
            if handle is not None and handle.accepted:
                result = handle.get_result_async()
                result.add_done_callback(self._motion_finished)
                handle.cancel_goal_async()
            else:
                self._motion_finished(future)
        except Exception:
            # Keep rejecting scans when the action transport cannot confirm motion stopped.
            self.get_logger().error('Could not confirm cancellation of pending MoveGroup goal')

    def _halt_motion(self, handle, result):
        handle.cancel_goal_async()
        try:
            self._wait(result, self.config['service_timeout'], check_stop=False)
        finally:
            with self.state_lock:
                self.motion_unresolved = not result.done()
            result.add_done_callback(self._motion_finished)

    def _move(self, goal, index, target):
        for attempt in range(self.config['replannings'] + 1):
            self._check()
            self._feedback(goal, index, 'moving', 'Attempt %d' % (attempt + 1))
            request = MoveGroup.Goal()
            request.request.group_name = self.config['move_group']
            request.request.start_state.is_diff = True
            request.request.num_planning_attempts = 1
            request.request.allowed_planning_time = float(self.config['planning_time'])
            request.request.max_velocity_scaling_factor = float(self.config['velocity_scaling'])
            request.request.max_acceleration_scaling_factor = float(self.config['acceleration_scaling'])
            constraint = Constraints(name=target.get('name', 'scan_target'))
            tolerance = float(self.config['joint_tolerance'])
            constraint.joint_constraints = [JointConstraint(
                joint_name=name, position=float(position), tolerance_above=tolerance,
                tolerance_below=tolerance, weight=1.0)
                for name, position in zip(self.config['joint_names'], target['positions'])]
            request.request.goal_constraints = [constraint]
            request.planning_options.plan_only = False
            request.planning_options.replan = False  # Explicit, bounded retries below.
            request.planning_options.planning_scene_diff.is_diff = True
            request.planning_options.planning_scene_diff.robot_state.is_diff = True
            sent = self.move_client.send_goal_async(request)
            try:
                handle = self._wait(sent, self.config['dependency_timeout'])
            except Exception:
                with self.state_lock:
                    self.motion_unresolved = True
                sent.add_done_callback(self._cancel_late_goal)
                raise
            if handle is None or not handle.accepted:
                if attempt == self.config['replannings']:
                    raise RuntimeError('MoveGroup rejected target %d' % index)
                continue
            result = handle.get_result_async()
            with self.state_lock:
                self.active_move = (handle, result)
            try:
                response = self._wait(result, self.config['motion_timeout'])
            except Exception:
                self._halt_motion(handle, result)
                raise
            finally:
                with self.state_lock:
                    self.active_move = None
            if response.status == GoalStatus.STATUS_SUCCEEDED and response.result.error_code.val == MoveItErrorCodes.SUCCESS:
                return {'stamp_ns': self.get_clock().now().nanoseconds,
                        'steady_time': time.monotonic()}
            if attempt == self.config['replannings']:
                raise RuntimeError('MoveGroup failed target %d, error %d, status %d' %
                                   (index, response.result.error_code.val, response.status))

    def _joint_state(self, message):
        stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
        if stamp <= 0:
            return
        names = {name: i for i, name in enumerate(message.name)}
        with self.capture_condition:
            previous = self.joints
            if previous is not None and stamp <= previous['stamp_ns']:
                return
            positions, velocities = {}, {}
            for name in self.config['joint_names']:
                i = names.get(name)
                if i is None or i >= len(message.position) or not math.isfinite(message.position[i]):
                    return
                positions[name] = message.position[i]
                if i < len(message.velocity) and math.isfinite(message.velocity[i]):
                    velocities[name] = abs(message.velocity[i])
                elif previous is not None:
                    dt = (stamp - previous['stamp_ns']) / 1e9
                    velocities[name] = abs(positions[name] - previous['positions'][name]) / dt
                else:
                    velocities[name] = math.inf
            self.joints = {'stamp_ns': stamp, 'positions': positions, 'velocities': velocities}
            if self.capture is not None:
                reason = self._not_stationary(self.capture['target'])
                if reason:
                    self.capture['motion_error'] = reason
            self.capture_condition.notify_all()

    def _not_stationary(self, target):
        state = self.joints
        if state is None:
            return 'Waiting for complete joint states'
        age = (self.get_clock().now().nanoseconds - state['stamp_ns']) / 1e9
        if age > self.config['joint_state_max_age'] or age < -0.1:
            return 'Joint state timestamp is stale or ahead of the ROS clock'
        for name, position in zip(self.config['joint_names'], target['positions']):
            if abs(state['positions'][name] - position) > self.config['joint_tolerance']:
                return 'Joint %s has not reached its target' % name
            if state['velocities'][name] > self.config['settle_velocity_tolerance']:
                return 'Joint %s is still moving' % name
        return ''

    def _settle(self, goal, index, target, motion, deadline):
        self._feedback(goal, index, 'settling')
        deadline = min(deadline, time.monotonic() + self.config['settle_timeout'])
        stable_since = None
        with self.capture_condition:
            while True:
                self._check()
                reason = self._not_stationary(target)
                if reason:
                    stable_since = None
                else:
                    stamp = self.joints['stamp_ns']
                    if stable_since is None:
                        stable_since = max(stamp, motion['stamp_ns'])
                    if stamp - stable_since >= self.config['settle_time'] * 1e9:
                        return dict(self.joints)
                if time.monotonic() >= deadline:
                    raise TimeoutError('Robot did not settle at target %d: %s' %
                                       (index + 1, reason or 'stable ROS-time interval not reached'))
                self.capture_condition.wait(timeout=0.05)

    def _cloud(self, topic, cloud):
        with self.capture_condition:
            capture = self.capture
            if capture is None:
                return
            samples = capture['samples'][topic]
            if len(samples) >= self.config['snapshots_per_topic']:
                return
            stamp = cloud.header.stamp.sec * 1000000000 + cloud.header.stamp.nanosec
            now = self.get_clock().now().nanoseconds
            reason = self._not_stationary(capture['target'])
            if reason:
                capture['motion_error'] = reason
                self.capture_condition.notify_all()
                return
            if stamp <= capture['after']:
                capture['rejected'][topic] = 'Frame predates capture start by %.3fs' % ((capture['after'] - stamp) / 1e9)
                return
            if samples and stamp <= capture['stamps'][topic][-1]:
                capture['rejected'][topic] = 'Duplicate or out-of-order timestamp'
                return
            if stamp > now + 100000000:
                capture['rejected'][topic] = 'Frame is %.3fs ahead of ROS clock' % ((stamp - now) / 1e9)
                return
            if now - stamp > self.config['max_snapshot_age'] * 1e9:
                capture['rejected'][topic] = 'Filtered frame age %.3fs exceeds %.3fs limit' % (
                    (now - stamp) / 1e9, self.config['max_snapshot_age'])
                return
            try:
                if not cloud.header.frame_id or cloud.height <= 1 or cloud.width == 0:
                    raise ValueError('Expected a nonempty organized cloud with a frame')
                if finite_point_count(cloud) == 0:
                    raise ValueError('Cloud has no finite XYZ points')
                signature = (cloud.header.frame_id, cloud.height, cloud.width,
                             cloud.point_step, cloud.is_bigendian,
                             tuple((f.name, f.offset, f.datatype, f.count) for f in cloud.fields))
                if samples and signature != capture['schemas'][topic]:
                    raise ValueError('Cloud layout or frame changed during capture')
            except (ValueError, TypeError) as error:
                capture['rejected'][topic] = str(error)
                return
            capture['schemas'][topic] = signature
            capture['stamps'][topic].append(stamp)
            samples.append(cloud)
            self.capture_condition.notify_all()

    def _capture_transform(self, cloud, timeout):
        target = self.config['collision_bbox']['frame']
        if target == cloud.header.frame_id:
            transform = TransformStamped(header=Header(frame_id=target, stamp=cloud.header.stamp),
                                         child_frame_id=cloud.header.frame_id)
            transform.transform.rotation.w = 1.0
            return transform
        stamp = Time.from_msg(cloud.header.stamp)
        waiting = self.tf_buffer.wait_for_transform_async(target, cloud.header.frame_id, stamp)
        try:
            self._wait(waiting, timeout)
        except Exception:
            waiting.cancel()
            raise
        return self.tf_buffer.lookup_transform(target, cloud.header.frame_id, stamp)

    def _snapshots(self, goal, index, target, motion):
        total_deadline = time.monotonic() + self.config['settle_timeout'] + self.config['snapshot_timeout']
        while True:
            self._check()
            if time.monotonic() >= total_deadline:
                raise TimeoutError('Could not capture a stationary batch before the capture deadline')
            settled = self._settle(goal, index, target, motion, total_deadline)
            self._feedback(goal, index, 'capturing')
            with self.capture_condition:
                capture = {'after': max(self.get_clock().now().nanoseconds, settled['stamp_ns']),
                           'target': target, 'motion_error': '',
                           'samples': {topic: [] for topic in self.config['point_cloud_topics']},
                           'stamps': {topic: [] for topic in self.config['point_cloud_topics']},
                           'schemas': {}, 'rejected': {}}
                self.capture = capture
                deadline = min(total_deadline, time.monotonic() + self.config['snapshot_timeout'])
                try:
                    while not all(len(samples) == self.config['snapshots_per_topic']
                                  for samples in capture['samples'].values()):
                        self._check()
                        if capture['motion_error']:
                            break
                        if time.monotonic() >= deadline:
                            counts = {topic: len(samples) for topic, samples in capture['samples'].items()}
                            raise TimeoutError('Snapshot timeout; received %s; rejected %s' %
                                               (counts, capture['rejected']))
                        self.capture_condition.wait(timeout=0.05)
                finally:
                    self.capture = None
                if capture['motion_error']:
                    continue  # Discard this batch and settle again before accepting any frames.
            transforms = {}
            for topic, clouds in capture['samples'].items():
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('Capture-time transforms were not available before snapshot timeout')
                transforms[topic] = self._capture_transform(clouds[-1], remaining)
            with self.capture_condition:
                if self._not_stationary(target):
                    continue
            metadata = {
                'target_index': index, 'motion_success_stamp_ns': motion['stamp_ns'],
                'motion_success_steady': motion['steady_time'],
                'settled_stamp_ns': settled['stamp_ns'], 'capture_after_stamp_ns': capture['after'],
                'capture_complete_stamp_ns': self.get_clock().now().nanoseconds,
                'capture_complete_steady': time.monotonic(),
                'joint_positions': settled['positions'], 'topics': {},
            }
            for topic, transform in transforms.items():
                t, q = transform.transform.translation, transform.transform.rotation
                metadata['topics'][topic] = {
                    'stamps_ns': capture['stamps'][topic], 'source_frame': transform.child_frame_id,
                    'target_frame': transform.header.frame_id,
                    'translation': [t.x, t.y, t.z], 'rotation': [q.x, q.y, q.z, q.w],
                }
            self._feedback(goal, index, 'captured')
            return {'clouds': capture['samples'], 'transforms': transforms, 'metadata': metadata}

    def _process(self, goal, index, batches, log):
        self._feedback(goal, index, 'averaging')
        averages = []
        for topic_index, (topic, clouds) in enumerate(batches['clouds'].items()):
            response = self._call(self.avg, AveragePointClouds.Request(clouds=clouds))
            average = transform_cloud(response.averaged_cloud, batches['transforms'][topic])
            if finite_point_count(average) == 0:
                raise RuntimeError('Averaging produced no valid points for ' + topic)
            averages.append(average)
            log.save(average, 'average', index, topic, topic_index=topic_index)
        self._feedback(goal, index, 'fusing')
        # Inputs are already self-filtered at their own capture timestamps upstream.
        # Keep the retained cumulative result as the input to the next viewpoint.
        accumulated_inputs = ([self.fused] if self.fused.width * self.fused.height else []) + averages
        accumulated = self._call(self.fuse, FusePointClouds.Request(
            clouds=accumulated_inputs, target_frame=self.config['collision_bbox']['frame'],
            voxel_size=float(self.config['voxel_size']))).fused_cloud
        input_points = finite_point_count(accumulated)
        if input_points == 0:
            raise RuntimeError('Accumulation produced no finite points')
        containment = self.config['containment_bbox']
        if containment['enabled']:
            self._feedback(goal, index, 'containment_filtering')
            accumulated = points_in_box(accumulated, containment)
            if accumulated.width == 0:
                raise RuntimeError('Containment filter left no points inside containment_bbox')
        final_path = log.save(accumulated, 'fusion', index,
                              containment_filtered=containment['enabled'],
                              filter_input_points=input_points,
                              accumulated_points=finite_point_count(accumulated))
        box = self._call(self.bbox, BBoxApprox.Request(
            cloud=accumulated, padding=float(self.config['collision_bbox']['padding']),
            minimum_size=float(self.config['collision_bbox']['minimum_size'])))
        self._feedback(goal, index, 'updating_collision')
        self._apply_bbox(box.header, box.pose, box.size)
        # Commit the accumulator only after the stage and collision update succeed.
        self.fused = accumulated
        self.final_path = final_path
        self.completed += 1
        boxes = log.manifest.get('bounding_boxes', []) + [{
            'target_index': index, 'updated': True, 'input_points': finite_point_count(accumulated),
            'centre': [box.pose.position.x, box.pose.position.y, box.pose.position.z],
            'size': [box.size.x, box.size.y, box.size.z], 'frame_id': box.header.frame_id}]
        log.update(completed_targets=self.completed, final_cloud_path=final_path, bounding_boxes=boxes)
        self._feedback(goal, index, 'processed')

    def execute(self, goal):
        result = Scan.Result()
        log = None
        self.completed, self.fused, self.final_path = 0, PointCloud2(), ''
        status = 'aborted'
        try:
            scan_id = datetime.now(timezone.utc).strftime('scan_%Y%m%dT%H%M%SZ_') + uuid.uuid4().hex[:8]
            directory = Path(goal.request.output_directory or self.config['output_directory']).expanduser().resolve() / scan_id
            result.scan_id, result.output_directory = scan_id, str(directory)
            log = StageLog(directory, self.config, scan_id)
            self._feedback(goal, 0, 'waiting_for_dependencies')
            self._dependencies()
            box = self.config['collision_bbox']
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = map(float, box['origin'])
            pose.orientation.w = 1.0
            size = Vector3(x=float(box['size'][0]), y=float(box['size'][1]), z=float(box['size'][2]))
            self._feedback(goal, 0, 'initial_collision')
            self._apply_bbox(Header(frame_id=box['frame']), pose, size, clear_voxels=True)
            for index, target in enumerate(self.config['targets']):
                self._check()
                motion = self._move(goal, index, target)
                batches = self._snapshots(goal, index, target, motion)
                log.record_capture(batches['metadata'])
                self._process(goal, index, batches, log)
            log.update(acquisition_status='succeeded')
            if self.post_processing_enabled:
                self._post_process(goal, log, result)
            else:
                log.update(post_processing={'status': 'disabled'})
            self._final_collision(goal, log, result)
            self._check()
            goal.succeed()
            result.success, status = True, 'succeeded'
            result.message = 'Scan and post-processing complete' if self.post_processing_enabled else 'Scan complete'
        except ScanCanceled as error:
            result.message, status = str(error), 'canceled'
            goal.canceled() if goal.is_cancel_requested else goal.abort()
        except Exception as error:
            result.message = str(error)
            goal.abort()
        finally:
            self.stop.set()
            result.completed_targets = self.completed
            result.fused_cloud = self.fused
            result.final_cloud_path = self.final_path
            if log is not None:
                try:
                    log.update(status=status, message=result.message, completed_targets=self.completed,
                               acquisition_status=log.manifest.get('acquisition_status', status))
                except Exception as error:
                    self.get_logger().error('Could not finalize scan manifest: ' + str(error))
            with self.state_lock:
                self.busy = False
        return result


def main():
    # Keep ROS transport alive during SIGINT cleanup so MoveGroup can acknowledge cancellation.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ScanNode()
    shutdown_requested = threading.Event()

    def stop_scan(_signum, _frame):
        shutdown_requested.set()
        node.stop.set()

    signal.signal(signal.SIGINT, stop_scan)
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        while node.context.ok():
            executor.spin_once(timeout_sec=0.1)
            if shutdown_requested.is_set() and not node.busy:
                break
    finally:
        node.stop.set()
        executor.shutdown()
        node.server.destroy()
        node.move_client.destroy()
        node.processing_client.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
