"""Exercise production, replayable per-robot reads, and acknowledged scene cleanup."""

import threading
import time

import numpy as np
import pytest
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from preentend_perception.srv import CollisionConfigs
from preentend_planning.srv import StartWashPathPlan, ReadWashPaths, ClearWashPathPlan
from test_plane_slice_plan_wash_service import planner, make_box
from test_prepare_trajectory_planning_service import rotation, xyz


def until(predicate, timeout=12):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(.002)
    raise AssertionError('Queue operation timed out')


@pytest.fixture
def queue(planner):
    launch, _, _, directory = planner
    node = rclpy.create_node(f'queue_client_{time.monotonic_ns()}')
    group = ReentrantCallbackGroup()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    instances = []

    class API:
        def __init__(self, width_max=.3, **settings):
            self.plan_id = ''
            self.gate = threading.Event()
            self.gate.set()
            self.rejections = set()
            self.calls = []
            prefix = f'/queue_scene_{time.monotonic_ns()}'
            self.servers = []
            for operation in ('apply', 'undo'):
                def callback(request, response, operation=operation):
                    self.calls.append((operation, request))
                    if operation == 'apply':
                        assert self.gate.wait(15)
                    response.success = operation not in self.rejections
                    response.message = 'rejected' if not response.success else 'ok'
                    return response
                self.servers.append(node.create_service(CollisionConfigs, prefix+'/'+operation,
                    callback, callback_group=group))
            client, _, _ = launch(width_max=width_max, apply_collision_configs_service=prefix+'/apply',
                undo_collision_configs_service=prefix+'/undo', **settings)
            self.clients = {name: node.create_client(kind, client.srv_name+'/'+name, callback_group=group)
                for name, kind in [('start', StartWashPathPlan), ('read', ReadWashPaths), ('clear', ClearWashPathPlan)]}
            assert all(c.wait_for_service(timeout_sec=10) for c in self.clients.values())
            instances.append(self)

        def request(self, operation, **values):
            types = {'start': StartWashPathPlan, 'read': ReadWashPaths, 'clear': ClearWashPathPlan}
            future = self.clients[operation].call_async(types[operation].Request(**values))
            until(future.done)
            return future.result()

        def start(self):
            response = self.request('start', job_id='job_1', scan_id='scan_1')
            if response.status:
                self.plan_id = response.plan_id
            return response

        def read(self, robot=0, cursor=0, count=3):
            return self.request('read', plan_id=self.plan_id, robot_id=robot, cursor=cursor, max_paths=count)

        def terminal(self):
            return until(lambda: (result if (result := self.read()).finished else None))

        def collect(self, robot):
            paths, cursor = [], 0
            while True:
                result = self.read(robot, cursor)
                assert result.status, result.message
                paths.extend(result.paths)
                cursor = result.next_cursor
                if result.finished:
                    return paths
                time.sleep(.002)

        def clear(self):
            return self.request('clear', plan_id=self.plan_id)

    yield API, directory
    for api in instances:
        api.gate.set()
        api.rejections.clear()
        if api.plan_id:
            assert api.clear().status
        for client in api.clients.values():
            node.destroy_client(client)
        for server in api.servers:
            node.destroy_service(server)
    executor.shutdown(timeout_sec=5)
    thread.join(5)
    node.destroy_node()


def test_streams_completed_poses_before_end_replays_batches_and_places_divider(queue):
    API, directory = queue
    matrix, center = make_box(directory, .23)
    api = API(point_spacing=.02, max_paths_per_robot=128, width_max=.02)
    api.gate.clear()
    started = time.monotonic()
    assert api.start().status
    assert time.monotonic()-started < 2.
    until(lambda: api.calls)
    discovered = api.request('read', robot_id=0)
    assert (discovered.plan_id, discovered.job_id, discovered.scan_id) == (api.plan_id, 'job_1', 'scan_1')
    waiting = api.read(1)
    assert waiting.status and waiting.state == 'running' and not waiting.paths and not waiting.finished
    assert not api.start().status
    operation, placement = api.calls[0]
    assert operation == 'apply' and placement.config_names == ['workspace_divider']
    assert placement.use_reference_pose and placement.reference_frame == 'base_link'
    assert xyz(placement.reference_pose.position) == pytest.approx(center+.25*matrix[:, 2])
    assert placement.use_plane_size
    assert placement.plane_length == pytest.approx(5.)
    assert placement.plane_width == pytest.approx(1.5)
    assert rotation(placement.reference_pose.orientation) == pytest.approx(matrix)
    api.gate.set()
    first = until(lambda: (r if (r := api.read(3, count=1)).paths else None))
    # Both members become visible in one response while later pairs are uncomputed.
    assert first.state == 'running'
    assert [(p.robot_id, p.index) for p in first.paths] == [(1, 0), (2, 0)]
    assert first.robot_1_count == first.robot_2_count
    for robot in (1, 2):
        assert api.read(robot, count=1).paths == [first.paths[robot-1]]
    replay = api.read(3, count=1)
    assert replay.paths == first.paths and replay.next_cursor == first.next_cursor == 1
    assert first.paths[0].tool_poses and len(first.paths[0].points) == len(first.paths[0].normals)
    assert first.paths[0].name == 'lower_boundary'
    assert all(abs(n.z) < 1.e-10 for n in first.paths[0].normals)
    one, two = api.collect(1), api.collect(2)
    assert [p.index for p in one] == list(range(len(one)))
    assert [p.index for p in two] == list(range(len(two)))
    assert all(p.robot_id == 1 for p in one) and all(p.robot_id == 2 for p in two)
    for paths in (one, two):
        assert paths[0].name == 'lower_boundary' and paths[-1].name == 'longitudinal_boundary'
        assert [p.reference_distance for p in paths] == sorted(p.reference_distance for p in paths)
    terminal = api.terminal()
    assert terminal.status and terminal.state == 'completed'
    assert (terminal.robot_1_count, terminal.robot_2_count) == (len(one), len(two))
    assert api.read(1, len(one)).finished
    assert api.read(3, len(one)).finished
    paired_batch = api.read(3, count=2)
    assert [(p.robot_id, p.index) for p in paired_batch.paths] == [(1, 0), (2, 0), (1, 1), (2, 1)]
    assert paired_batch.next_cursor == 2
    assert api.clear().status and api.clear().status
    assert [op for op, _ in api.calls] == ['apply', 'undo']
    assert not api.read().status
    assert api.start().status  # Explicit successful cleanup releases the producer slot.


def test_clear_cancels_active_producer_waits_for_divider_and_cleans_once(queue):
    API, directory = queue
    make_box(directory)
    api = API()
    api.gate.clear()
    assert api.start().status
    until(lambda: api.calls)
    future = api.clients['clear'].call_async(ClearWashPathPlan.Request(plan_id=api.plan_id))
    time.sleep(.1)
    assert not future.done()  # Cannot report cleanup while the scene apply is still in flight.
    api.gate.set()
    until(future.done)
    assert future.result().status
    assert [op for op, _ in api.calls] == ['apply', 'undo']
    assert not api.read(1).status
    assert api.clear().status


def test_failed_divider_prevents_paths_and_failed_cleanup_retains_session(queue):
    API, directory = queue
    make_box(directory)
    api = API()
    api.rejections.add('apply')
    assert api.start().status
    result = api.terminal()
    assert not result.status and result.state == 'failed' and result.robot_1_count == 0
    assert api.clear().status
    assert [op for op, _ in api.calls] == ['apply']
    api.rejections.clear()
    assert api.start().status
    assert api.terminal().status
    wrong = api.request('clear', plan_id='someone-elses-plan')
    assert not wrong.status
    api.rejections.add('undo')
    assert not api.clear().status
    assert not api.read(1).status  # Cleanup invalidates a session even when removal fails.
    assert not api.start().status  # Retain ownership until removal is acknowledged.
    api.rejections.clear()
    assert api.clear().status


def test_failed_production_invalidates_previously_buffered_paths(queue):
    API, directory = queue
    make_box(directory)
    api = API(point_spacing=.05, max_total_path_points=450, width_max=.1)
    assert api.start().status
    result = api.terminal()
    assert not result.status and result.state == 'failed'
    assert result.robot_1_count > 0  # Failure after an earlier pair was queued.
    assert result.robot_1_count == result.robot_2_count
    invalidated = api.read(1)
    assert not invalidated.status and not invalidated.paths
    assert api.clear().status


def test_queue_validates_cursors_robots_batches_and_failed_mesh(queue):
    API, directory = queue
    make_box(directory)
    api = API(apply_workspace_divider=False)
    assert not api.request('start', job_id='../bad', scan_id='scan_1').status
    assert not api.request('start', job_id='job_1', scan_id='../scan_1').status
    assert api.start().status and api.terminal().status
    for robot, cursor, count in [(4, 0, 1), (1, 0, 0), (1, 0, 129), (2, 100000, 1)]:
        assert not api.request('read', plan_id=api.plan_id, robot_id=robot, cursor=cursor, max_paths=count).status
    assert not api.request('read', plan_id='unknown', robot_id=0).status
    assert api.clear().status
    (directory/'mesh.ply').unlink()
    assert api.start().status
    result = api.terminal()
    assert not result.status and result.state == 'failed'
    assert not api.calls


@pytest.mark.parametrize('padding_x,padding_z', [(0., 0.), (.3, .7), (.8, 0.)])
def test_divider_bounds_follow_rotated_bbox_with_asymmetric_z_padding(queue, padding_x, padding_z):
    API, directory = queue
    matrix, center = make_box(directory, -.31, center=(1., -.3, 1.))
    api = API(workspace_divider_padding_x=padding_x, workspace_divider_padding_z=padding_z)
    assert api.start().status and api.terminal().status
    placement = next(request for op, request in api.calls if op == 'apply')
    pose = placement.reference_pose
    axes = rotation(pose.orientation)
    corners = np.array([xyz(pose.position)+axes@np.array([sx*placement.plane_length/2., 0., sz*placement.plane_width/2.])
                        for sx in (-1, 1) for sz in (-1, 1)])
    in_bbox = (corners-center)@matrix
    assert in_bbox[:, 0].min() == pytest.approx(-2.-padding_x)
    assert in_bbox[:, 0].max() == pytest.approx(2.+padding_x)
    assert in_bbox[:, 1] == pytest.approx(np.zeros(4), abs=1.e-10)
    assert in_bbox[:, 2].min() == pytest.approx(-.5)  # No extension below the bbox.
    assert in_bbox[:, 2].max() == pytest.approx(.5+padding_z)



def test_pair_over_budget_does_not_expose_a_single_robot_path(queue):
    API, directory = queue
    make_box(directory)
    api = API(point_spacing=.05, max_total_path_points=200)
    assert api.start().status
    failed = api.terminal()
    assert not failed.status and failed.state == 'failed'
    assert failed.robot_1_count == failed.robot_2_count == 0
    assert not api.read(3).paths
