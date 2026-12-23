"""Check named scene updates through the installed service and a MoveIt endpoint."""

import copy
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from moveit_msgs.msg import CollisionObject, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetStateValidity
from preentend_perception.srv import CollisionConfigs
from shape_msgs.msg import SolidPrimitive
import pytest
import rclpy
import yaml


CONFIGS = {'collision_configs': {
    'floor': {'frame': 'world', 'shapes': [
        {'type': 'plane', 'length': 4.0, 'width': 6.0, 'thickness': 0.02,
         'origin': [0.0, 0.0, 2.0]}]},
    'walls': {'frame': 'base_link', 'shapes': [
        {'type': 'plane', 'length': 3.0, 'width': 4.0,
         'origin': [1.0, 2.0, 3.0], 'rpy': [0.0, 0.0, math.pi / 2]},
        {'type': 'plane', 'length': 5.0, 'width': 6.0}]},
}}


@pytest.fixture
def node():
    rclpy.init()
    client = rclpy.create_node(f'scene_service_test_{os.getpid()}')
    yield client
    client.destroy_node()
    rclpy.shutdown()


@pytest.fixture
def start_server(tmp_path):
    processes = []

    def start(configs=None, timeout=0.5, moveit_service=None):
        suffix = f'{os.getpid()}_{time.monotonic_ns()}'
        prefix = f'/scene_test_{suffix}'
        config_file = tmp_path / f'configs_{len(processes)}.yaml'
        config_file.write_text(yaml.safe_dump(CONFIGS if configs is None else configs))
        binary = (Path(get_package_prefix('preentend_perception')) / 'lib' /
                  'preentend_perception' / 'update_planning_scene_service')
        process = subprocess.Popen([
            str(binary), '--ros-args', '-p', f'collision_configs_file:={config_file}',
            '-p', f'apply_planning_scene_service:={moveit_service or prefix + "/moveit"}',
            '-p', f'service_timeout:={timeout}', '-p', 'use_sim_time:=false',
            '-r', f'apply_collision_configs_server:={prefix}/apply',
            '-r', f'undo_collision_configs_server:={prefix}/undo',
        ], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        processes.append(process)
        return process, prefix

    yield start
    for process in reversed(processes):
        running = process.poll() is None
        if running:
            process.send_signal(signal.SIGINT)
        try:
            output, _ = process.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            output, _ = process.communicate()
            pytest.fail(f'Scene service did not stop cleanly:\n{output}')
        if running:
            assert process.returncode == 0, output


def call(node, prefix, operation, names):
    client = node.create_client(CollisionConfigs, f'{prefix}/{operation}')
    try:
        assert client.wait_for_service(timeout_sec=10)
        future = client.call_async(CollisionConfigs.Request(config_names=names))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        assert future.done(), 'Scene-management service did not reply'
        return future.result()
    finally:
        node.destroy_client(client)


def test_named_batches_multiple_planes_stable_ids_and_independent_undo(node, start_server):
    process, prefix = start_server()
    requests = []
    world = {'unrelated_object': None}

    def apply(request, response):
        requests.append(request.scene)
        for obj in request.scene.world.collision_objects:
            if obj.operation == CollisionObject.ADD:
                world[obj.id] = obj
            else:
                world.pop(obj.id, None)
        response.success = True
        return response

    mock = node.create_service(ApplyPlanningScene, f'{prefix}/moveit', apply)
    try:
        result = call(node, prefix, 'apply', ['walls', 'floor', 'walls'])
        assert result.success, result.message
        assert len(requests) == 1
        scene = requests[0]
        assert scene.is_diff and scene.robot_state.is_diff
        assert not scene.robot_state.attached_collision_objects
        wall1, wall2, floor = scene.world.collision_objects
        assert all(len(obj.primitives) == len(obj.primitive_poses) == 1 and not obj.planes
                   for obj in scene.world.collision_objects)
        assert wall1.header.frame_id == wall2.header.frame_id == 'base_link'
        assert floor.header.frame_id == 'world'
        assert wall1.pose.orientation.w == floor.pose.orientation.w == 1.0
        assert all(obj.primitives[0].type == SolidPrimitive.BOX
                   for obj in scene.world.collision_objects)
        assert list(floor.primitives[0].dimensions) == [4.0, 6.0, 0.02]
        assert list(wall1.primitives[0].dimensions) == [3.0, 4.0, 0.01]
        assert floor.primitive_poses[0].position.z == 2.0
        assert floor.primitive_poses[0].orientation.w == 1.0
        assert wall2.primitive_poses[0].orientation.w == 1.0
        pose = wall1.primitive_poses[0]
        assert (pose.position.x, pose.position.y, pose.position.z) == (1.0, 2.0, 3.0)
        assert pose.orientation.z == pytest.approx(math.sin(math.pi / 4))
        assert pose.orientation.w == pytest.approx(math.cos(math.pi / 4))
        wall_ids = {wall1.id, wall2.id}
        assert len(wall_ids | {floor.id}) == 3

        assert call(node, prefix, 'apply', ['floor']).success
        assert requests[-1].world.collision_objects[0].id == floor.id
        assert len(world) == 4  # Reapply replaces the same objects; unrelated objects survive.

        assert call(node, prefix, 'undo', ['walls']).success
        removals = requests[-1].world.collision_objects
        assert {obj.id for obj in removals} == wall_ids
        assert all(obj.operation == CollisionObject.REMOVE and
                   not obj.planes and not obj.primitives for obj in removals)
        assert set(world) == {'unrelated_object', floor.id}

        assert call(node, prefix, 'apply', ['walls']).success
        assert call(node, prefix, 'undo', ['floor', 'walls']).success
        assert {obj.id for obj in requests[-1].world.collision_objects} == wall_ids | {floor.id}
        assert set(world) == {'unrelated_object'}
        assert process.poll() is None
    finally:
        node.destroy_service(mock)


@pytest.mark.parametrize('operation', ['apply', 'undo'])
@pytest.mark.parametrize('names', [[], ['floor', 'missing'], ['missing']])
def test_invalid_names_reject_entire_request(node, start_server, operation, names):
    _, prefix = start_server()
    requests = []

    def apply(request, response):
        requests.append(request)
        response.success = True
        return response

    mock = node.create_service(ApplyPlanningScene, f'{prefix}/moveit', apply)
    try:
        result = call(node, prefix, operation, names)
        assert not result.success and result.message
        assert not requests
    finally:
        node.destroy_service(mock)


def test_moveit_rejection_propagates_and_can_retry(node, start_server):
    _, prefix = start_server()
    accept = False

    def apply(request, response):
        response.success = accept
        return response

    mock = node.create_service(ApplyPlanningScene, f'{prefix}/moveit', apply)
    try:
        result = call(node, prefix, 'apply', ['floor'])
        assert not result.success and 'rejected' in result.message
        accept = True
        assert call(node, prefix, 'apply', ['floor']).success
    finally:
        node.destroy_service(mock)


def test_moveit_unavailable_returns_failure(node, start_server):
    _, prefix = start_server(timeout=0.15)
    result = call(node, prefix, 'apply', ['floor'])
    assert not result.success and 'unavailable' in result.message


def test_moveit_timeout_does_not_report_success_and_can_retry(node, start_server):
    _, prefix = start_server(timeout=0.1)
    slow = True

    def apply(request, response):
        if slow:
            time.sleep(0.3)
        response.success = True
        return response

    mock = node.create_service(ApplyPlanningScene, f'{prefix}/moveit', apply)
    try:
        result = call(node, prefix, 'apply', ['floor'])
        assert not result.success and 'timed out' in result.message
        slow = False
        assert call(node, prefix, 'apply', ['floor']).success
    finally:
        node.destroy_service(mock)


@pytest.mark.parametrize('shape, message', [
    ({'type': 'box', 'length': 1.0, 'width': 2.0}, 'only shape type'),
    ({'type': 'plane', 'width': 2.0}, 'plane length'),
    ({'type': 'plane', 'length': 0.0, 'width': 2.0}, 'plane length'),
    ({'type': 'plane', 'length': 1.0, 'width': -2.0}, 'plane width'),
    ({'type': 'plane', 'length': 1.0, 'width': float('nan')}, 'finite'),
    ({'type': 'plane', 'length': 1.0, 'width': float('inf')}, 'finite'),
    ({'type': 'plane', 'length': 1.0, 'width': 2.0, 'thickness': 0.0}, 'plane thickness'),
    ({'type': 'plane', 'length': 1.0, 'width': 2.0, 'origin': [1.0]}, '3 numbers'),
    ({'type': 'plane', 'length': 1.0, 'width': 2.0, 'rpy': [0.0]}, '3 numbers'),
    ({'type': 'plane', 'length': 1.0, 'width': 2.0,
      'coefficients': [0.0, 0.0, 1.0, 0.0]}, 'origin/rpy'),
])
def test_invalid_plane_definitions_rejected_at_startup(start_server, shape, message):
    configs = copy.deepcopy(CONFIGS)
    configs['collision_configs']['floor']['shapes'] = [shape]
    process, _ = start_server(configs=configs)
    output, _ = process.communicate(timeout=10)
    assert process.returncode != 0 and message in output


@pytest.mark.parametrize('configs, message', [
    ({'collision_configs': {}}, 'nonempty mapping'),
    ({'collision_configs': {'empty': {'frame': 'world', 'shapes': []}}}, 'nonempty sequence'),
])
def test_empty_definitions_rejected_at_startup(start_server, configs, message):
    process, _ = start_server(configs=configs)
    output, _ = process.communicate(timeout=10)
    assert process.returncode != 0 and message in output


def test_config_name_encoding_keeps_group_ids_distinct(node, start_server):
    definition = CONFIGS['collision_configs']['floor']
    _, prefix = start_server(configs={'collision_configs': {
        'a/b': definition, 'a%2Fb': definition}})
    objects = []

    def apply(request, response):
        objects.extend(request.scene.world.collision_objects)
        response.success = True
        return response

    mock = node.create_service(ApplyPlanningScene, f'{prefix}/moveit', apply)
    try:
        assert call(node, prefix, 'apply', ['a/b', 'a%2Fb']).success
        assert len({obj.id for obj in objects}) == 2
    finally:
        node.destroy_service(mock)


@pytest.fixture
def move_group(node, tmp_path):
    # A real FCL-backed scene checks geometry registration and finite bounds.
    parameters = {
        'robot_description': '<robot name="scene_test"><link name="world"/>'
            '<link name="tool"><collision><geometry><box size="0.1 0.1 0.1"/>'
            '</geometry></collision></link><joint name="axis" type="revolute">'
            '<parent link="world"/><child link="tool"/><axis xyz="0 0 1"/>'
            '<limit lower="-3.14" upper="3.14" effort="10" velocity="1"/>'
            '</joint></robot>',
        'robot_description_semantic': '<robot name="scene_test"><group name="arm">'
            '<joint name="axis"/></group></robot>',
        'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl',
        'ompl': {'planning_plugins': ['ompl_interface/OMPLPlanner']},
        'allow_trajectory_execution': False, 'use_sim_time': False,
    }
    params_file = tmp_path / 'move_group.yaml'
    params_file.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
    binary = Path(get_package_prefix('moveit_ros_move_group')) / 'lib/moveit_ros_move_group/move_group'
    log = (tmp_path / 'move_group.log').open('w+')
    namespace = f'/plane_regression_{os.getpid()}_{time.monotonic_ns()}'
    process = subprocess.Popen([str(binary), '--ros-args', '--params-file', str(params_file),
                                '-r', f'__ns:={namespace}'],
                               stdout=log, stderr=subprocess.STDOUT)
    client = node.create_client(GetPlanningScene, f'{namespace}/get_planning_scene')
    try:
        assert client.wait_for_service(timeout_sec=15)
        yield process, namespace
    finally:
        node.destroy_client(client)
        running = process.poll() is None
        if running:
            # Some Jazzy builds crash while unloading MoveGroup capability
            # callbacks on shutdown. This fixture tests live scene operations,
            # not upstream teardown: stop only after checking it is still alive.
            process.kill()
            process.wait()
        log.seek(0)
        output = log.read()
        log.close()
        assert running, output


def test_multiple_planes_first_in_empty_real_moveit_scene(node, start_server, move_group):
    move_group_process, move_group_namespace = move_group
    configs = {'collision_configs': {
        'wash_bay_walls': {'frame': 'world', 'shapes': [
            {'type': 'plane', 'length': 5.4, 'width': 4.2, 'origin': [-3.5, 0.0, 2.1],
             'rpy': [math.pi / 2, 0.0, math.pi / 2]},
            {'type': 'plane', 'length': 5.4, 'width': 4.2, 'origin': [3.5, 0.0, 2.1],
             'rpy': [math.pi / 2, 0.0, math.pi / 2]},
            {'type': 'plane', 'length': 7.0, 'width': 4.2, 'origin': [0.0, -2.7, 2.1],
             'rpy': [math.pi / 2, 0.0, 0.0]},
            {'type': 'plane', 'length': 7.0, 'width': 4.2, 'origin': [0.0, 2.7, 2.1],
             'rpy': [math.pi / 2, 0.0, 0.0]}]},
        'ceiling': {'frame': 'world', 'shapes': [
            {'type': 'plane', 'length': 7.0, 'width': 5.4,
             'origin': [0.0, 0.0, 4.2]}]},
    }}
    _, prefix = start_server(configs=configs, timeout=3.0,
                             moveit_service=f'{move_group_namespace}/apply_planning_scene')
    scene_client = node.create_client(GetPlanningScene, f'{move_group_namespace}/get_planning_scene')
    validity_client = node.create_client(GetStateValidity,
                                         f'{move_group_namespace}/check_state_validity')

    def query(client, request):
        assert client.wait_for_service(timeout_sec=5)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        assert move_group_process.poll() is None, 'move_group crashed during a scene operation'
        assert future.done()
        return future.result()

    def objects():
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        return query(scene_client, request).scene.world.collision_objects

    try:
        for names in (['wash_bay_walls', 'ceiling'], ['ceiling', 'wash_bay_walls'],
                      ['wash_bay_walls']):
            assert not objects()
            result = call(node, prefix, 'apply', names)
            assert result.success, result.message
            expected_count = 5 if 'ceiling' in names else 4
            stored = objects()
            assert len(stored) == expected_count
            assert all(len(obj.primitives) == len(obj.primitive_poses) == 1
                       and obj.primitives[0].type == SolidPrimitive.BOX and not obj.planes
                       for obj in stored)
            original_ids = {obj.id for obj in stored}
            assert call(node, prefix, 'apply', names).success
            assert {obj.id for obj in objects()} == original_ids
            validity = GetStateValidity.Request(group_name='arm')
            validity.robot_state.is_diff = True
            assert query(validity_client, validity).valid
            assert call(node, prefix, 'undo', ['wash_bay_walls']).success
            assert len(objects()) == (1 if 'ceiling' in names else 0)
            if 'ceiling' in names:
                assert call(node, prefix, 'undo', ['ceiling']).success
            assert not objects()
    finally:
        node.destroy_client(scene_client)
        node.destroy_client(validity_client)


def test_finite_extent_orientation_and_thickness_in_real_moveit_scene(node, start_server, move_group):
    process, namespace = move_group
    cases = {
        'centre': ({'length': 2.0, 'width': 2.0}, False),
        'beyond_length': ({'length': 1.0, 'width': 2.0, 'origin': [1.0, 0.0, 0.0]}, True),
        'beyond_width': ({'length': 2.0, 'width': 1.0, 'origin': [0.0, 1.0, 0.0]}, True),
        'rotated_vertical': ({'length': 2.0, 'width': 4.0, 'origin': [0.0, 0.0, 1.5],
                              'rpy': [math.pi / 2, 0.0, 0.0]}, False),
        'thin_above': ({'length': 2.0, 'width': 2.0, 'origin': [0.0, 0.0, 0.2],
                        'thickness': 0.1}, True),
        'thick_above': ({'length': 2.0, 'width': 2.0, 'origin': [0.0, 0.0, 0.2],
                         'thickness': 0.5}, False),
    }
    configs = {'collision_configs': {
        name: {'frame': 'world', 'shapes': [{'type': 'plane', **shape}]}
        for name, (shape, _) in cases.items()
    }}
    _, prefix = start_server(configs=configs, timeout=3.0,
                             moveit_service=f'{namespace}/apply_planning_scene')
    validity_client = node.create_client(GetStateValidity, f'{namespace}/check_state_validity')
    try:
        assert validity_client.wait_for_service(timeout_sec=5)
        for name, (_, expected_valid) in cases.items():
            result = call(node, prefix, 'apply', [name])
            assert result.success, result.message
            validity = GetStateValidity.Request(group_name='arm')
            validity.robot_state.is_diff = True
            future = validity_client.call_async(validity)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            assert process.poll() is None
            assert future.done() and future.result().valid == expected_valid, name
            assert call(node, prefix, 'undo', [name]).success
    finally:
        node.destroy_client(validity_client)


def test_reference_pose_places_named_templates_without_changing_ids(node, start_server):
    _, prefix = start_server()
    scenes = []
    def apply(request, response):
        scenes.append(request.scene)
        response.success = True
        return response
    mock = node.create_service(ApplyPlanningScene, f'{prefix}/moveit', apply)
    client = node.create_client(CollisionConfigs, f'{prefix}/apply')
    try:
        assert client.wait_for_service(timeout_sec=10)
        request = CollisionConfigs.Request(config_names=['walls'], use_reference_pose=True, reference_frame='map',
                                          use_plane_size=True, plane_length=6.5, plane_width=2.75)
        request.reference_pose.position.x = 2.
        request.reference_pose.position.y = -1.
        request.reference_pose.orientation.z = math.sin(.2)
        request.reference_pose.orientation.w = math.cos(.2)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        assert future.result().success
        placed = scenes[-1].world.collision_objects
        assert all(obj.pose == request.reference_pose and obj.header.frame_id == 'map' for obj in placed)
        assert placed[0].primitive_poses[0].position.x == 1.
        assert all(list(obj.primitives[0].dimensions) == [6.5, 2.75, .01] for obj in placed)
        ids = [obj.id for obj in placed]
        assert call(node, prefix, 'undo', ['walls']).success
        assert [obj.id for obj in scenes[-1].world.collision_objects] == ids
        # Overrides leave stored templates unchanged for subsequent ordinary applies.
        assert call(node, prefix, 'apply', ['walls']).success
        assert [list(obj.primitives[0].dimensions) for obj in scenes[-1].world.collision_objects] == [
            [3., 4., .01], [5., 6., .01]]
        # A non-unit placement quaternion must be rejected before reaching MoveIt.
        request.reference_pose.orientation.w = 0.
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        assert not future.result().success
        assert len(scenes) == 3
    finally:
        node.destroy_client(client)
        node.destroy_service(mock)


@pytest.mark.parametrize('length,width', [(0., 1.), (-1., 1.), (1., 0.), (1., -1.),
                                         (float('nan'), 1.), (1., float('inf'))])
def test_invalid_plane_size_override_is_rejected_before_scene_update(node, start_server, length, width):
    _, prefix = start_server()
    client = node.create_client(CollisionConfigs, f'{prefix}/apply')
    try:
        assert client.wait_for_service(timeout_sec=10)
        request = CollisionConfigs.Request(config_names=['walls'], use_plane_size=True,
                                          plane_length=length, plane_width=width)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        assert future.done()
        assert not future.result().success
        assert 'positive and finite' in future.result().message
    finally:
        node.destroy_client(client)
