"""Real BT executor against controllable ROS service and MoveGroup servers."""
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_prefix
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from moveit_msgs.action import MoveGroup
from std_srvs.srv import Trigger
from preentend_perception.srv import (
    CollisionConfigs, CapturePointClouds, FusePointClouds, SurfaceReconstruction,
    AddPcdToMoveitOctomap, RemovePcdFromMoveitOctomap,
)
from preentend_planning.srv import StartWashPathPlan, ReadWashPaths, ClearWashPathPlan
from preentend_orchestrator.srv import StartScan
from preentend_orchestrator.msg import OrchestratorStatus


def wait(predicate, timeout=8):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(.01)
    raise AssertionError('Condition did not become true before timeout')


class Harness:
    def __init__(self, tmp_path, **params):
        self.prefix = f'/orchestrator_test_{os.getpid()}_{time.monotonic_ns()}'
        self.node = rclpy.create_node('test_client', namespace=self.prefix)
        self.group = ReentrantCallbackGroup()
        self.events = []
        self.requests = []
        self.goals = []
        self.status = None
        self.blocks = {}
        self.failures = set()
        self.scene_configs = set()
        self.path_production_done = threading.Event()
        self.path_production_done.set()
        self.cancel_release = threading.Event()
        self.cancel_release.set()
        self.accept_release = threading.Event()
        self.accept_release.set()
        self.services = []
        for key, interface in (
            ('apply_configs', CollisionConfigs), ('undo_configs', CollisionConfigs),
            ('capture', CapturePointClouds), ('fuse', FusePointClouds),
            ('surface_reconstruction', SurfaceReconstruction),
            ('start_wash_paths', StartWashPathPlan), ('read_wash_paths', ReadWashPaths),
            ('clear_wash_paths', ClearWashPathPlan),
            ('add_octomap', AddPcdToMoveitOctomap), ('remove_octomap', RemovePcdFromMoveitOctomap),
        ):
            def callback(request, response, key=key):
                capture = f'_{request.capture_id}' if hasattr(request, 'capture_id') else ''
                name = key + capture
                self.requests.append((key, request))
                self.events.append(name + '_start')
                if name in self.blocks:
                    self.blocks[name].wait(15)
                success = name not in self.failures
                if key == 'apply_configs' and success:
                    self.scene_configs.update(request.config_names)
                elif key == 'undo_configs':
                    # Match MoveIt's rejection when removing absent objects.
                    success = success and all(config in self.scene_configs for config in request.config_names)
                    if success:
                        self.scene_configs.difference_update(request.config_names)
                if hasattr(response, 'status'):
                    response.status = success
                else:
                    response.success = success
                if key == 'start_wash_paths' and success:
                    response.plan_id = request.job_id+'/'+request.scan_id
                if key == 'read_wash_paths':
                    response.state = 'completed' if self.path_production_done.is_set() else 'running'
                    response.finished = self.path_production_done.is_set()
                response.message = 'ok' if success else f'{name} rejected'
                self.events.append(name + '_end')
                return response
            self.services.append(self.node.create_service(interface, self.prefix+'/'+key,
                callback, callback_group=self.group))

        def accept(goal):
            self.events.append('goal_received')
            self.accept_release.wait(10)
            return GoalResponse.ACCEPT

        def execute(handle):
            name = handle.request.request.goal_constraints[0].name
            self.goals.append(handle.request)
            self.events.append(name + '_start')
            started = time.monotonic()
            while time.monotonic() - started < .08 or (name in self.blocks and not self.blocks[name].is_set()):
                if handle.is_cancel_requested:
                    self.events.append(name + '_cancel_requested')
                    self.cancel_release.wait(10)
                    handle.canceled()
                    self.events.append(name + '_canceled')
                    result = MoveGroup.Result()
                    result.error_code.val = -7
                    return result
                time.sleep(.005)
            result = MoveGroup.Result()
            result.error_code.val = -1 if name in self.failures else 1
            if name in self.failures:
                handle.abort()
            else:
                handle.succeed()
            self.events.append(name + '_end')
            return result

        self.action = ActionServer(self.node, MoveGroup, self.prefix+'/move_action', execute,
            callback_group=self.group, goal_callback=accept, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.subscription = self.node.create_subscription(OrchestratorStatus, 'orchestrator/status',
            lambda status: setattr(self, 'status', status),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.executor = MultiThreadedExecutor(num_threads=8)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        binary = Path(get_package_prefix('preentend_orchestrator'))/'lib/preentend_orchestrator/orchestrator'
        args = [str(binary), '--ros-args', '-r', '__ns:='+self.prefix]
        endpoints = ('apply_configs', 'undo_configs', 'capture', 'fuse',
                     'surface_reconstruction', 'start_wash_paths', 'read_wash_paths', 'clear_wash_paths', 'add_octomap', 'remove_octomap', 'move_action')
        for name in endpoints:
            args += ['-p', f'endpoints.{name}:={self.prefix}/{name}']
        for name, value in params.items():
            args += ['-p', f'{name}:={str(value).lower() if isinstance(value, bool) else value}']
        self.log = (tmp_path/'orchestrator.log').open('w+')
        self.process = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT)
        self.clients = {name: self.node.create_client(interface, 'orchestrator/'+name)
                        for name, interface in [('start', StartScan), ('stop', Trigger),
                                                ('resume', Trigger), ('reset', Trigger)]}
        if not self.clients['start'].wait_for_service(timeout_sec=10):
            self.log.seek(0)
            raise AssertionError(self.log.read())
        self.state('idle')

    def block(self, name):
        event = threading.Event()
        self.blocks[name] = event
        return event

    def call(self, operation, **kwargs):
        request = StartScan.Request(job_id='job_1', scan_id='scan_1', **kwargs) if operation == 'start' else Trigger.Request()
        future = self.clients[operation].call_async(request)
        wait(future.done)
        return future.result()

    def state(self, name):
        try:
            return wait(lambda: self.status if self.status and self.status.state == name else None)
        except AssertionError as error:
            raise AssertionError(f'{error}; current status: {self.status}; events: {self.events}') from error

    def seen(self, name):
        wait(lambda: name in self.events)

    def close(self):
        for event in self.blocks.values():
            event.set()
        self.accept_release.set()
        self.cancel_release.set()
        self.process.send_signal(signal.SIGINT)
        try:
            self.process.wait(timeout=13)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
            pytest.fail('Orchestrator failed to shut down')
        self.executor.shutdown(timeout_sec=5)
        self.thread.join(5)
        self.action.destroy()
        self.node.destroy_node()
        self.log.seek(0)
        output = self.log.read()
        self.log.close()
        assert self.process.returncode == 0, output


@pytest.fixture
def harness(tmp_path):
    rclpy.init()
    instances = []
    def start(**params):
        result = Harness(tmp_path, **params)
        instances.append(result)
        return result
    yield start
    for instance in instances:
        instance.close()
    rclpy.shutdown()


def test_pipeline_parallel_branches_srdf_goals_ids_and_reset(harness):
    h = harness()
    home, fuse = h.block('home'), h.block('fuse')
    add, reconstruct = h.block('add_octomap'), h.block('surface_reconstruction')
    assert h.call('start').status
    assert not h.call('start').status
    h.seen('home_start')
    h.seen('fuse_start')
    assert 'undo_configs_start' not in h.events
    assert 'add_octomap_start' not in h.events
    home.set()
    h.seen('undo_configs_end')
    assert 'add_octomap_start' not in h.events  # Barrier also waits for fusion.
    fuse.set()
    h.seen('add_octomap_start')
    h.seen('surface_reconstruction_start')
    add.set()
    reconstruct.set()
    h.state('completed')
    assert not h.call('start').status
    assert [g.request.goal_constraints[0].name for g in h.goals] == [
        'viewpoint1', 'viewpoint2', 'viewpoint3', 'viewpoint4', 'home']
    for i, goal in enumerate(h.goals):
        assert goal.request.group_name == 'preentend'
        assert goal.request.start_state.is_diff
        assert not goal.planning_options.plan_only
        assert len(goal.request.goal_constraints[0].joint_constraints) == 14
        assert goal.request.max_velocity_scaling_factor == .2
        if i < 4:
            assert h.events.index(f'viewpoint{i+1}_end') < h.events.index(f'capture_{i+1}_start')
    mesh_requests = [r for key, r in h.requests if key == 'surface_reconstruction']
    assert len(mesh_requests) == 1
    assert mesh_requests[0].job_id == 'job_1' and mesh_requests[0].scan_id == 'scan_1'
    captures = [r for key, r in h.requests if key == 'capture']
    assert [r.capture_id for r in captures] == ['1', '2', '3', '4']
    assert all(r.job_id == 'job_1' and r.scan_id == 'scan_1' for r in captures)
    assert all(r.config_names == ['scan_config'] for key, r in h.requests if key.endswith('configs'))
    assert h.call('reset').success
    h.state('idle')
    assert 'remove_octomap_end' in h.events
    assert h.events.count('undo_configs_start') == 1
    assert not h.scene_configs
    assert h.call('reset').success
    h.state('idle')
    assert h.events.count('undo_configs_start') == 1
    assert h.call('start').status
    h.state('completed')
    assert h.events.count('undo_configs_start') == 2


def test_stop_cancel_ack_resume_same_viewpoint_without_replaying_captures(harness):
    h = harness()
    viewpoint = h.block('viewpoint2')
    h.cancel_release.clear()
    assert h.call('start').status
    h.seen('viewpoint2_start')
    assert h.call('stop').success
    h.seen('viewpoint2_cancel_requested')
    h.state('pausing')
    assert not h.call('resume').success
    assert 'capture_2_start' not in h.events
    h.cancel_release.set()
    h.state('paused')
    assert h.events.count('capture_1_start') == 1
    viewpoint.set()
    assert h.call('resume').success
    h.state('completed')
    assert h.events.count('viewpoint2_start') == 2
    assert h.events.count('viewpoint1_start') == 1
    assert h.events.count('capture_1_start') == 1
    assert h.events.count('capture_2_start') == 1


def test_stop_during_service_retains_response_and_no_duplicate_capture(harness):
    h = harness()
    capture = h.block('capture_1')
    h.call('start')
    h.seen('capture_1_start')
    assert h.call('stop').success
    h.state('pausing')
    assert not h.call('resume').success
    capture.set()
    h.state('paused')
    assert 'viewpoint2_start' not in h.events
    assert h.call('resume').success
    h.state('completed')
    assert h.events.count('capture_1_start') == 1


def test_reset_during_capture_drains_it_before_cleanup_and_never_resumes_scan(harness):
    h = harness()
    capture = h.block('capture_1')
    h.call('start')
    h.seen('capture_1_start')
    assert h.call('reset').success
    h.state('resetting')
    assert 'remove_octomap_start' not in h.events
    assert not h.call('start').status
    capture.set()
    h.state('idle')
    assert h.events.index('capture_1_end') < h.events.index('remove_octomap_start')
    assert 'viewpoint2_start' not in h.events


def test_reset_during_final_parallel_services_waits_for_late_add(harness):
    h = harness()
    add = h.block('add_octomap')
    reconstruct = h.block('surface_reconstruction')
    h.call('start')
    h.seen('add_octomap_start')
    h.seen('surface_reconstruction_start')
    h.call('reset')
    add.set()
    h.seen('add_octomap_end')
    assert 'remove_octomap_start' not in h.events
    reconstruct.set()
    h.state('idle')
    assert h.events.index('add_octomap_end') < h.events.index('remove_octomap_start')
    assert h.events.index('surface_reconstruction_end') < h.events.index('remove_octomap_start')


def test_stop_in_parallel_home_branch_keeps_completed_fusion(harness):
    h = harness()
    home = h.block('home')
    h.call('start')
    h.seen('home_start')
    h.seen('fuse_end')
    h.call('stop')
    h.state('paused')
    assert 'undo_configs_start' not in h.events
    home.set()
    h.call('resume')
    h.state('completed')
    assert h.events.count('home_start') == 2
    assert h.events.count('fuse_start') == 1


def test_service_timeout_cancels_parallel_motion_and_blocks_unsafe_reset(harness):
    h = harness(service_timeout=.15)
    h.block('home')
    fuse = h.block('fuse')
    h.call('start')
    h.state('failed')
    assert 'home_canceled' in h.events
    assert not h.status.can_reset
    assert not h.call('reset').success
    assert not h.call('start').status
    fuse.set()  # A late service response must not unlock an ambiguous run.
    h.seen('fuse_end')
    assert not h.call('reset').success


@pytest.mark.parametrize('failure', ['apply_configs', 'capture_2', 'viewpoint3', 'surface_reconstruction'])
def test_failures_block_new_work_until_reset(harness, failure):
    h = harness()
    h.failures.add(failure)
    h.call('start')
    status = h.state('failed')
    assert status.message
    assert not h.call('resume').success
    assert not h.call('start').status
    if failure == 'apply_configs':
        assert not h.goals
    if failure == 'capture_2':
        assert 'viewpoint3_start' not in h.events
    assert h.call('reset').success
    h.state('idle')


def test_reset_attempts_both_cleanups_and_failure_can_be_retried(harness):
    h = harness()
    h.block('viewpoint1')
    h.call('start')
    h.seen('viewpoint1_start')
    h.failures.add('remove_octomap')
    assert h.call('reset').success
    h.state('failed')
    assert 'undo_configs_end' in h.events
    assert not h.call('start').status
    h.failures.clear()
    h.call('reset')
    h.state('idle')
    assert h.events.count('undo_configs_start') == 1


def test_reset_while_apply_is_pending_waits_then_removes_acknowledged_config(harness):
    h = harness()
    apply = h.block('apply_configs')
    h.call('start')
    h.seen('apply_configs_start')
    h.call('reset')
    h.state('resetting')
    assert 'undo_configs_start' not in h.events
    apply.set()
    h.state('idle')
    assert h.events.count('undo_configs_start') == 1
    assert not h.scene_configs
    assert not h.goals


def test_reset_while_home_undo_is_pending_does_not_repeat_successful_undo(harness):
    h = harness()
    undo = h.block('undo_configs')
    h.call('start')
    h.seen('undo_configs_start')
    h.call('reset')
    h.state('resetting')
    undo.set()
    h.state('idle')
    assert h.events.count('undo_configs_start') == 1
    assert not h.scene_configs
    assert 'add_octomap_start' not in h.events


def test_failed_home_undo_is_retried_by_reset_until_acknowledged(harness):
    h = harness()
    h.failures.add('undo_configs')
    h.call('start')
    h.state('failed')
    assert h.scene_configs == {'scan_config'}
    h.call('reset')
    h.state('failed')
    assert h.events.count('undo_configs_start') == 2
    assert h.scene_configs == {'scan_config'}
    h.failures.clear()
    h.call('reset')
    h.state('idle')
    assert h.events.count('undo_configs_start') == 3
    assert not h.scene_configs
    h.call('reset')
    h.state('idle')
    assert h.events.count('undo_configs_start') == 3


def test_stop_before_goal_acceptance_cancels_the_late_owned_goal(harness):
    h = harness()
    h.accept_release.clear()
    h.block('viewpoint1')
    h.call('start')
    h.seen('goal_received')
    h.call('stop')
    h.state('pausing')
    assert not h.call('resume').success
    h.accept_release.set()
    h.seen('viewpoint1_canceled')
    h.state('paused')
    h.call('reset')
    h.state('idle')


def test_motion_timeout_cancels_then_requires_reset(harness):
    h = harness(motion_timeout=.2)
    h.block('viewpoint1')
    h.call('start')
    h.state('failed')
    assert 'viewpoint1_canceled' in h.events
    assert not h.call('resume').success
    h.call('reset')
    h.state('idle')


def test_service_discovery_wait_is_pausable_and_sends_only_one_request(harness):
    endpoint = f'/late_apply_{time.monotonic_ns()}'
    h = harness(**{'endpoints.apply_configs': endpoint})
    h.call('start')
    time.sleep(.1)
    assert h.status.state == 'running'
    h.call('stop')
    h.state('paused')
    seen = []
    def apply(request, response):
        seen.append(request.config_names)
        h.scene_configs.update(request.config_names)
        response.success = True
        return response
    service = h.node.create_service(CollisionConfigs, endpoint, apply, callback_group=h.group)
    time.sleep(.1)
    assert not seen
    h.call('resume')
    h.state('completed')
    assert seen == [['scan_config']]
    h.node.destroy_service(service)


def test_unavailable_service_fails_after_bounded_discovery_wait(harness):
    h = harness(goal_response_timeout=.2, **{'endpoints.apply_configs': f'/missing_{time.monotonic_ns()}'})
    h.call('start')
    h.state('failed')
    assert not h.goals
    assert h.status.can_reset  # No request was sent; the result is known.
    h.call('reset')
    h.state('idle')


@pytest.mark.parametrize('job,scan', [('../bad', 'scan'), ('job', '.hidden'), ('job', 'bad/scan'), ('', 'scan')])
def test_invalid_job_scan_rejected_without_side_effects(harness, job, scan):
    h = harness()
    future = h.clients['start'].call_async(StartScan.Request(job_id=job, scan_id=scan))
    wait(future.done)
    assert not future.result().status
    assert not h.events
    h.state('idle')


def test_stop_during_surface_reconstruction_retains_result_until_resume(harness):
    h = harness()
    release = h.block('surface_reconstruction')
    h.call('start')
    h.seen('surface_reconstruction_start')
    assert h.status.state != 'completed'
    assert h.call('stop').success
    h.state('pausing')
    assert not h.call('resume').success
    release.set()
    h.state('paused')
    assert h.status.state != 'completed'
    assert h.call('resume').success
    h.state('completed')
    assert h.events.count('surface_reconstruction_start') == 1
    assert h.events.count('home_start') == 1
    assert all(h.events.count(f'capture_{i}_start') == 1 for i in range(1, 5))


def test_tree_runs_real_surface_reconstruction_to_completion(harness, tmp_path):
    jobs = tmp_path / 'jobs'
    directory = jobs / 'job_1' / 'scan_1'
    directory.mkdir(parents=True)
    # Other scan leaves are controlled peers; the combined processing node is real.
    count = 200
    samples = []
    for i in range(count):
        z = 1. - 2. * (i + .5) / count
        angle = i * math.pi * (3. - math.sqrt(5.))
        radius = math.sqrt(1. - z*z)
        samples.append((radius * math.cos(angle), radius * math.sin(angle), z))
    pcd = ('# frame_id: base_link\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n'
           'TYPE F F F\nCOUNT 1 1 1\n' + f'WIDTH {count}\nHEIGHT 1\nPOINTS {count}\nDATA ascii\n' +
           ''.join(f'{x} {y} {z}\n' for x, y, z in samples))
    (directory / 'fused.pcd').write_text(pcd)
    prefix = f'/bt_point_cloud_pipeline_{os.getpid()}'
    h = harness(**{'endpoints.surface_reconstruction': prefix + '/surface_reconstruction'})
    parameters = {'jobs_folder': str(jobs), 'output_filename': 'mesh.ply',
                  'morphological.voxel_size': .1, 'morphological.topological_sphere_level': 5,
                  'morphological.projection_iterations': 3, 'sdf.voxel_size': .1,
                  'smoothing.iterations': 3}
    config = tmp_path / 'surface_reconstruction.yaml'
    config.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
    binary = Path(get_package_prefix('preentend_perception')) / 'lib/preentend_perception/surface_reconstruction_service'
    with (tmp_path / 'surface_reconstruction.log').open('w+') as log:
        process = subprocess.Popen([str(binary), '--ros-args', '--params-file', str(config),
                                    '-r', '__ns:=' + prefix], stdout=log, stderr=subprocess.STDOUT)
        try:
            client = h.node.create_client(SurfaceReconstruction, prefix + '/surface_reconstruction')
            assert client.wait_for_service(timeout_sec=10)
            assert h.call('start').status
            h.state('completed')
            assert h.status.message == 'Scan complete: OctoMap applied, mesh reconstructed, and wash paths ready'
            # Scan completion requires the processed mesh to be fully written.
            with (directory / 'mesh.ply').open('rb') as mesh:
                header = []
                while True:
                    line = mesh.readline().decode('ascii').strip()
                    assert line, 'Incomplete processed mesh header'
                    header.append(line)
                    if line == 'end_header':
                        break
                assert header[:2] == ['ply', 'format binary_little_endian 1.0']
                assert 'comment frame_id: base_link' in header
                assert 'comment source_cloud: job_1/scan_1/fused' in header
                vertices = int(next(line.split()[-1] for line in header if line.startswith('element vertex ')))
                triangles = int(next(line.split()[-1] for line in header if line.startswith('element face ')))
                assert vertices > 20 and triangles > 20
                assert len(mesh.read()) == vertices * 24 + triangles * 13
            assert not any(key == 'surface_reconstruction' for key, _ in h.requests)
            assert not list(directory.glob('.surface-reconstruction-*'))
        finally:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            log.seek(0)
            assert process.returncode == 0, log.read()


def test_path_queue_starts_after_mesh_and_reset_cancels_producer(harness):
    h = harness()
    h.path_production_done.clear()
    assert h.call('start').status
    h.seen('read_wash_paths_end')
    assert h.status.state == 'running'
    assert h.events.index('surface_reconstruction_end') < h.events.index('start_wash_paths_start')
    starts = [r for key, r in h.requests if key == 'start_wash_paths']
    assert len(starts) == 1
    assert set(starts[0].get_fields_and_field_types()) == {'job_id', 'scan_id'}
    assert (starts[0].job_id, starts[0].scan_id) == ('job_1', 'scan_1')
    assert h.call('reset').success
    h.state('idle')
    assert h.events.index('clear_wash_paths_end') < h.events.index('remove_octomap_start')
    clears = [r for key, r in h.requests if key == 'clear_wash_paths']
    assert len(clears) == 1 and clears[0].plan_id == 'job_1/scan_1'
    assert h.call('reset').success
    h.state('idle')
    assert h.events.count('clear_wash_paths_start') == 1


def test_stop_resume_retains_queue_session_and_waits_for_production(harness):
    h = harness()
    h.path_production_done.clear()
    assert h.call('start').status
    h.seen('read_wash_paths_end')
    assert h.call('stop').success
    h.state('paused')
    h.path_production_done.set()  # Remote production may finish while progression is paused.
    time.sleep(.15)
    assert h.status.state == 'paused'
    assert h.call('resume').success
    h.state('completed')
    assert h.events.count('start_wash_paths_start') == 1
    assert 'clear_wash_paths_start' not in h.events


def test_path_failure_and_cleanup_retry_keep_ownership(harness):
    h = harness()
    h.failures.add('read_wash_paths')
    assert h.call('start').status
    h.state('failed')
    h.failures.add('clear_wash_paths')
    assert h.call('reset').success
    h.state('failed')
    assert 'remove_octomap_start' not in h.events
    h.failures.remove('clear_wash_paths')
    assert h.call('reset').success
    h.state('idle')
    assert h.events.count('clear_wash_paths_start') == 2


def test_tree_runs_real_path_producer_and_fitted_divider_cleanup(harness, tmp_path):
    from moveit_msgs.msg import CollisionObject
    from moveit_msgs.srv import ApplyPlanningScene
    jobs = tmp_path/'jobs'
    directory = jobs/'job_1'/'scan_1'
    directory.mkdir(parents=True)
    vertices = [(-2., -1., .5), (2., -1., .5), (2., 1., .5), (-2., 1., .5),
                (-2., -1., 1.5), (2., -1., 1.5), (2., 1., 1.5), (-2., 1., 1.5)]
    faces = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
             (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    mesh = ('ply\nformat ascii 1.0\ncomment frame_id: base_link\nelement vertex 8\n'
            'property double x\nproperty double y\nproperty double z\nelement face 12\n'
            'property list uchar uint vertex_indices\nend_header\n'+
            ''.join(f'{x} {y} {z}\n' for x, y, z in vertices)+
            ''.join(f'3 {a} {b} {c}\n' for a, b, c in faces))
    (directory/'mesh.ply').write_text(mesh)
    prefix = f'/real_wash_pipeline_{os.getpid()}_{time.monotonic_ns()}'
    h = harness(**{f'endpoints.{name}_wash_paths': prefix+'/'+endpoint
                   for name, endpoint in [('start', 'start'), ('read', 'read'), ('clear', 'clear')]})
    world, changes = {}, []
    def apply(request, response):
        for obj in request.scene.world.collision_objects:
            changes.append(obj)
            if obj.operation == CollisionObject.ADD:
                world[obj.id] = obj
            else:
                world.pop(obj.id, None)
        response.success = True
        return response
    peer = h.node.create_service(ApplyPlanningScene, prefix+'/moveit', apply, callback_group=h.group)
    config = tmp_path/'real_paths.yaml'
    config.write_text(yaml.safe_dump({'/**': {'ros__parameters': {
        'jobs_folder': str(jobs), 'y_offset': .2, 'z_offset': .75, 'width_max': .4,
        'preparation_service': prefix+'/prepare',
        'apply_collision_configs_service': prefix+'/apply',
        'undo_collision_configs_service': prefix+'/undo'}}}))
    planning = Path(get_package_prefix('preentend_planning'))/'lib/preentend_planning'
    perception = Path(get_package_prefix('preentend_perception'))/'lib/preentend_perception'
    commands = [
        [str(planning/'prepare_trajectory_planning_service'), '--ros-args', '--params-file', str(config),
         '-r', 'prepare_trajectory_planning:='+prefix+'/prepare'],
        [str(perception/'update_planning_scene_service'), '--ros-args',
         '-p', 'apply_planning_scene_service:='+prefix+'/moveit',
         '-r', 'apply_collision_configs_server:='+prefix+'/apply',
         '-r', 'undo_collision_configs_server:='+prefix+'/undo'],
        [str(planning/'plane_slice_plan_wash_service'), '--ros-args', '--params-file', str(config),
         '-r', 'plane_slice_plan_wash/start:='+prefix+'/start',
         '-r', 'plane_slice_plan_wash/read:='+prefix+'/read',
         '-r', 'plane_slice_plan_wash/clear:='+prefix+'/clear'],
    ]
    processes, logs = [], []
    client = h.node.create_client(ReadWashPaths, prefix+'/read')
    try:
        for i, command in enumerate(commands):
            logs.append((tmp_path/f'real_paths_{i}.log').open('w+'))
            processes.append(subprocess.Popen(command, stdout=logs[-1], stderr=subprocess.STDOUT))
        assert client.wait_for_service(timeout_sec=10)
        assert h.call('start').status
        h.state('completed')
        token = wait(lambda: h.status.wash_plan_id)
        future = client.call_async(ReadWashPaths.Request(plan_id=token, robot_id=3, max_paths=1))
        wait(future.done)
        batch = future.result()
        assert batch.status and len(batch.paths) == 2 and batch.state == 'completed'
        assert batch.robot_1_count == batch.robot_2_count == 5  # The planner's configured width .4 determines N.
        assert batch.header.frame_id == 'base_link'
        assert all(p.tool_poses for p in batch.paths)
        assert [(p.robot_id, p.index) for p in batch.paths] == [(1, 0), (2, 0)]
        assert len(world) == 1
        divider = next(iter(world.values()))
        assert divider.id == 'preentend/collision_configs/workspace_divider/plane_0'
        assert divider.pose.position.z == pytest.approx(1.25)
        assert divider.header.frame_id == 'base_link'
        assert list(divider.primitives[0].dimensions) == [5., 1.5, .01]
        assert divider.pose.position.z-divider.primitives[0].dimensions[1]/2 == pytest.approx(.5)
        assert divider.pose.position.z+divider.primitives[0].dimensions[1]/2 == pytest.approx(2.)
        assert h.call('reset').success
        h.state('idle')
        assert not world and not h.status.wash_plan_id
        assert [obj.operation for obj in changes] == [CollisionObject.ADD, CollisionObject.REMOVE]
        assert (directory/'mesh.ply').read_text() == mesh
    finally:
        h.node.destroy_client(client)
        for process, log in reversed(list(zip(processes, logs))):
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            log.seek(0)
            output = log.read()
            log.close()
            assert process.returncode == 0, output
        h.node.destroy_service(peer)


def test_read_only_queue_timeout_allows_reset_without_ambiguous_side_effects(harness):
    h = harness(service_timeout=.2)
    release = h.block('read_wash_paths')
    assert h.call('start').status
    h.seen('read_wash_paths_start')
    h.state('failed')
    assert h.status.can_reset
    assert 'remote result unknown' not in h.status.message
    release.set()
    assert h.call('reset').success
    h.state('idle')
    assert h.events.count('clear_wash_paths_start') == 1
