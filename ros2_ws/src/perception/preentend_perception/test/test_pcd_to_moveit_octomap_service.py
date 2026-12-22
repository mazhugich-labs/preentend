"""Exercise PCD occupancy, request locking and real MoveIt add/clear diffs."""

import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetStateValidity
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from shape_msgs.msg import SolidPrimitive

from preentend_perception.srv import AddPcdToMoveitOctomap, RemovePcdFromMoveitOctomap
from test_fuse_point_clouds_service import write_pcd
from test_update_planning_scene_service import node, move_group  # noqa: F401


@pytest.fixture
def octomap_server(tmp_path, node):
    processes = []
    jobs = tmp_path / 'jobs'
    directory = jobs / 'job_1' / 'scan_1'

    def start(**overrides):
        suffix = f'{os.getpid()}_{time.monotonic_ns()}'
        prefix = f'/pcd_octomap_{suffix}'
        parameters = {'jobs_folder': str(jobs), 'cloud_frame': 'world', 'resolution': .1,
                      'service_timeout': .5, 'apply_planning_scene_service': prefix+'/moveit',
                      **overrides}
        arguments = []
        for key, value in parameters.items():
            arguments += ['-p', f'{key}:={str(value).lower() if isinstance(value, bool) else value}']
        binary = (Path(get_package_prefix('preentend_perception')) / 'lib' /
                  'preentend_perception/pcd_to_moveit_octomap_service')
        process = subprocess.Popen([str(binary), '--ros-args', *arguments,
            '-r', f'pcd_to_moveit_octomap/add:={prefix}/add',
            '-r', f'pcd_to_moveit_octomap/remove:={prefix}/remove'],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        processes.append(process)
        return prefix, process

    yield start, directory
    for process in reversed(processes):
        running = process.poll() is None
        if running:
            process.send_signal(signal.SIGINT)
        try:
            output, _ = process.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            output, _ = process.communicate()
            pytest.fail(f'OctoMap service did not stop:\n{output}')
        if running:
            assert process.returncode == 0, output


def call(node, prefix, operation, **changes):
    interface = AddPcdToMoveitOctomap if operation == 'add' else RemovePcdFromMoveitOctomap
    client = node.create_client(interface, prefix+'/'+operation)
    try:
        assert client.wait_for_service(timeout_sec=10)
        request = interface.Request(**({'job_id': 'job_1', 'scan_id': 'scan_1', **changes}
                                       if operation == 'add' else {}))
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=8)
        assert future.done()
        return future.result()
    finally:
        node.destroy_client(client)


def decode(tmp_path, message, samples):
    data = tmp_path / 'octomap.bin'
    data.write_bytes(bytes(value % 256 for value in message.data))
    result = subprocess.run([os.environ['OCTOMAP_TEST_READER'], str(data), str(message.resolution),
                             '1' if message.binary else '0',
                             *(str(value) for point in samples for value in point)],
                            capture_output=True, text=True, check=True)
    return json.loads(result.stdout)


@pytest.mark.parametrize('encoding', ['ascii', 'binary', 'binary_compressed'])
def test_add_occupied_voxels_remove_and_require_remove_before_another_add(node, octomap_server, tmp_path, encoding):
    start, directory = octomap_server
    points = [(.15, .25, .35), (.16, .26, .36), (1.05, .25, .35), (float('nan'), 0., 0.)]
    dtype = np.dtype([(name, '<f8') for name in ('x', 'y', 'z')])
    write_pcd(directory/'fused.pcd', points, dtype, encoding=encoding)
    original = (directory/'fused.pcd').read_bytes()
    prefix, _ = start()
    requests = []
    def apply(request, response):
        requests.append(copy.deepcopy(request.scene))
        response.success = True
        return response
    mock = node.create_service(ApplyPlanningScene, prefix+'/moveit', apply)
    try:
        assert call(node, prefix, 'add').status
        assert len(requests) == 1
        scene = requests[-1]
        assert scene.is_diff and scene.robot_state.is_diff and not scene.world.collision_objects
        assert scene.world.octomap.origin.orientation.w == 1.
        octree = scene.world.octomap.octomap
        assert octree.id == 'OcTree' and octree.binary and octree.resolution == .1
        assert scene.world.octomap.header.frame_id == octree.header.frame_id == 'base_link'
        stored = decode(tmp_path, octree, [points[0], points[2], (.5, .25, .35)])
        assert stored == {'occupied': 2, 'free': 0, 'samples': [1, 1, -1]}
        assert not call(node, prefix, 'add', scan_id='different_scan').status
        assert len(requests) == 1
        assert call(node, prefix, 'remove').status
        clear = requests[-1]
        assert clear.is_diff and clear.robot_state.is_diff and not clear.world.collision_objects
        assert clear.world.octomap.octomap.id == 'OcTree' and not clear.world.octomap.octomap.data
        assert call(node, prefix, 'add').status
        assert (directory/'fused.pcd').read_bytes() == original
    finally:
        node.destroy_service(mock)


def test_missing_frame_uses_configured_fallback_and_remove_is_idempotent(node, octomap_server):
    start, directory = octomap_server
    write_pcd(directory/'fused.pcd', [(0., 0., 0.)])
    p = directory/'fused.pcd'
    p.write_bytes(p.read_bytes().replace(b'# frame_id: base_link\n', b''))
    prefix, _ = start()
    scenes = []
    def apply(request, response):
        scenes.append(request.scene)
        response.success = True
        return response
    mock = node.create_service(ApplyPlanningScene, prefix+'/moveit', apply)
    try:
        assert call(node, prefix, 'remove').status
        assert call(node, prefix, 'add').status
        assert scenes[-1].world.octomap.header.frame_id == 'world'
        assert call(node, prefix, 'remove').status
        assert call(node, prefix, 'remove').status
    finally:
        node.destroy_service(mock)


def test_rejected_add_allows_retry_but_rejected_remove_keeps_lock(node, octomap_server):
    start, directory = octomap_server
    write_pcd(directory/'fused.pcd', [(0., 0., 0.)])
    prefix, _ = start()
    replies = iter([False, True, False, True, True])
    calls = []
    def apply(request, response):
        calls.append(request.scene)
        response.success = next(replies)
        return response
    mock = node.create_service(ApplyPlanningScene, prefix+'/moveit', apply)
    try:
        assert not call(node, prefix, 'add').status
        assert call(node, prefix, 'add').status
        assert not call(node, prefix, 'remove').status
        assert not call(node, prefix, 'add').status and len(calls) == 3
        assert call(node, prefix, 'remove').status
        assert call(node, prefix, 'add').status
    finally:
        node.destroy_service(mock)


@pytest.mark.parametrize('operation', ['add', 'remove'])
def test_timeout_blocks_add_and_remove_until_pending_reply_prevents_update_races(node, octomap_server, operation):
    start, directory = octomap_server
    write_pcd(directory/'fused.pcd', [(0., 0., 0.)])
    prefix, _ = start(service_timeout=.15, use_sim_time=True)
    ready = threading.Event()
    release = threading.Event()
    mock_node = rclpy.create_node('delayed_octomap_mock')
    executor = SingleThreadedExecutor()
    executor.add_node(mock_node)
    requests = []
    def apply(request, response):
        requests.append(request.scene)
        if len(requests) == (1 if operation == 'add' else 2):
            ready.set()
            release.wait(timeout=5)
        response.success = True
        return response
    mock_node.create_service(ApplyPlanningScene, prefix+'/moveit', apply)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        if operation == 'remove':
            assert call(node, prefix, 'add').status
        result = call(node, prefix, operation)
        assert not result.status and 'timed out' in result.message and ready.is_set()
        assert not call(node, prefix, 'add').status
        assert not call(node, prefix, 'remove').status
        assert len(requests) == (1 if operation == 'add' else 2)
        release.set()
        deadline = time.monotonic()+3
        while time.monotonic() < deadline:
            result = call(node, prefix, 'remove' if operation == 'add' else 'add')
            if result.status:
                break
            time.sleep(.02)
        assert result.status, result.message
        if operation == 'add':
            assert call(node, prefix, 'add').status
    finally:
        release.set()
        executor.shutdown()
        thread.join(timeout=5)
        mock_node.destroy_node()


@pytest.mark.parametrize('failure', ['missing', 'corrupt', 'empty', 'nonfinite', 'range', 'schema',
                                     'symlink', 'directory_symlink', 'job_id', 'scan_id'])
def test_bad_input_never_applies_or_locks_scene(node, octomap_server, tmp_path, failure):
    start, directory = octomap_server
    directory.mkdir(parents=True)
    kwargs = {}
    if failure == 'corrupt':
        (directory/'fused.pcd').write_text('invalid PCD')
    elif failure == 'empty':
        write_pcd(directory/'fused.pcd', [])
    elif failure == 'nonfinite':
        write_pcd(directory/'fused.pcd', [(float('nan'), 0., 0.)])
    elif failure == 'range':
        write_pcd(directory/'fused.pcd', [(1e20, 0., 0.)])
    elif failure == 'schema':
        write_pcd(directory/'fused.pcd', [(1.,)], np.dtype([('intensity', '<f4')]))
    elif failure == 'symlink':
        outside = tmp_path/'outside.pcd'
        write_pcd(outside, [(0., 0., 0.)])
        (directory/'fused.pcd').symlink_to(outside)
    elif failure == 'directory_symlink':
        directory.rmdir()
        outside = tmp_path/'outside'
        write_pcd(outside/'fused.pcd', [(0., 0., 0.)])
        directory.symlink_to(outside, target_is_directory=True)
    elif failure in ('job_id', 'scan_id'):
        kwargs[failure] = '../invalid'
    prefix, _ = start()
    scenes = []
    def apply(request, response):
        scenes.append(request.scene)
        response.success = True
        return response
    mock = node.create_service(ApplyPlanningScene, prefix+'/moveit', apply)
    try:
        result = call(node, prefix, 'add', **kwargs)
        assert not result.status and result.message and not scenes
        if directory.is_symlink():
            directory.unlink()
        elif (directory/'fused.pcd').is_symlink():
            (directory/'fused.pcd').unlink()
        write_pcd(directory/'fused.pcd', [(0., 0., 0.)])
        assert call(node, prefix, 'add').status
    finally:
        node.destroy_service(mock)


def test_unavailable_moveit_does_not_lock_add(node, octomap_server):
    start, directory = octomap_server
    write_pcd(directory/'fused.pcd', [(0., 0., 0.)])
    prefix, _ = start(service_timeout=.1)
    response = call(node, prefix, 'add')
    assert not response.status and 'unavailable' in response.message
    mock = node.create_service(ApplyPlanningScene, prefix+'/moveit',
        lambda request, response: type(response)(success=True))
    try:
        assert call(node, prefix, 'add').status
    finally:
        node.destroy_service(mock)


@pytest.mark.parametrize('overrides', [{'resolution': 0.}, {'resolution': -.1},
    {'resolution': float('nan')}, {'service_timeout': 0.}, {'jobs_folder': ''}, {'cloud_frame': ''}])
def test_invalid_startup_parameters(node, octomap_server, overrides):
    start, _ = octomap_server
    _, process = start(**overrides)
    assert process.wait(timeout=5) != 0
    assert '[ERROR]' in process.communicate()[0]


def test_real_moveit_add_clear_readd_and_preserve_collision_objects(node, octomap_server, move_group, tmp_path):
    process, namespace = move_group
    start, directory = octomap_server
    write_pcd(directory/'fused.pcd', [(.01, .01, .01)])
    path = directory/'fused.pcd'
    path.write_bytes(path.read_bytes().replace(b'# frame_id: base_link', b'# frame_id: world'))
    prefix, _ = start(apply_planning_scene_service=namespace+'/apply_planning_scene', service_timeout=3.)
    def query(interface, endpoint, request):
        client = node.create_client(interface, namespace+'/'+endpoint)
        try:
            assert client.wait_for_service(timeout_sec=5)
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            assert process.poll() is None and future.done()
            return future.result()
        finally:
            node.destroy_client(client)
    unrelated = CollisionObject(id='unrelated', operation=CollisionObject.ADD)
    unrelated.header.frame_id = 'world'
    unrelated.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[.1, .1, .1])]
    pose = Pose()
    pose.position.x = 5.
    pose.orientation.w = 1.
    unrelated.primitive_poses = [pose]
    update = ApplyPlanningScene.Request()
    update.scene.is_diff = update.scene.robot_state.is_diff = True
    update.scene.world.collision_objects = [unrelated]
    assert query(ApplyPlanningScene, 'apply_planning_scene', update).success
    for _ in range(2):
        assert call(node, prefix, 'add').status
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.OCTOMAP | PlanningSceneComponents.WORLD_OBJECT_NAMES
        scene = query(GetPlanningScene, 'get_planning_scene', request).scene
        assert scene.world.octomap.octomap.data
        assert {obj.id for obj in scene.world.collision_objects} == {'unrelated'}
        result = decode(tmp_path, scene.world.octomap.octomap, [(.01, .01, .01)])
        assert result['samples'] == [1]
        validity = GetStateValidity.Request(group_name='arm')
        validity.robot_state.is_diff = True
        assert not query(GetStateValidity, 'check_state_validity', validity).valid
        assert not call(node, prefix, 'add').status
        assert call(node, prefix, 'remove').status
        scene = query(GetPlanningScene, 'get_planning_scene', request).scene
        assert not scene.world.octomap.octomap.data
        assert {obj.id for obj in scene.world.collision_objects} == {'unrelated'}
        assert query(GetStateValidity, 'check_state_validity', validity).valid
