"""Integration checks for surface paths, preparation client, and RViz markers."""

import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import numpy as np
import pytest
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
import yaml
from visualization_msgs.msg import MarkerArray, Marker
from preentend_planning.srv import PlaneSlicePlanWash, PrepareTrajectoryPlanning
from test_prepare_trajectory_planning_service import box, write_mesh, xyz, rotation


@pytest.fixture
def planner(tmp_path):
    rclpy.init()
    node = rclpy.create_node(f'wash_paths_test_{os.getpid()}')
    directory = tmp_path / 'jobs/job_1/scan_1'
    directory.mkdir(parents=True)
    prefix = Path(get_package_prefix('preentend_planning')) / 'lib/preentend_planning'
    processes, subscriptions, fake_servers = [], [], []

    def start(preparation='real', **settings):
        suffix = f'{os.getpid()}_{time.monotonic_ns()}'
        endpoint = f'/plane_slice_plan_wash_{suffix}'
        prepare_endpoint = f'/prepare_paths_{suffix}'
        marker_topic = f'/wash_markers_{suffix}'
        config = tmp_path / f'{suffix}.yaml'
        values = {'jobs_folder': str(tmp_path / 'jobs'), 'y_offset': .2, 'z_offset': .75,
                  'point_spacing': .1, 'width_max': 10., 'tool_offset': 0., 'show_tool_frames': False, 'preparation_timeout': 2.,
                  'preparation_service': prepare_endpoint, **settings}
        if 'sample_spacing' in settings and 'point_spacing' not in settings:
            values.pop('point_spacing')
        config.write_text(yaml.safe_dump({'/**': {'ros__parameters': values}}))
        if preparation == 'real':
            child = subprocess.Popen([str(prefix / 'prepare_trajectory_planning_service'), '--ros-args',
                '--params-file', str(config), '-r', f'__node:=prepare_{suffix}',
                '-r', f'prepare_trajectory_planning:={prepare_endpoint}'],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            processes.append(child)
        elif callable(preparation):
            fake_servers.append(node.create_service(PrepareTrajectoryPlanning, prepare_endpoint, preparation))
        child = subprocess.Popen([str(prefix / 'plane_slice_plan_wash_service'), '--ros-args',
            '--params-file', str(config), '-r', f'__node:=plan_{suffix}',
            '-r', f'plane_slice_plan_wash:={endpoint}', '-r', f'/planning/wash_paths:={marker_topic}',
            '-r', f'plane_slice_plan_wash/start:={endpoint}/start',
            '-r', f'plane_slice_plan_wash/read:={endpoint}/read',
            '-r', f'plane_slice_plan_wash/clear:={endpoint}/clear'],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        processes.append(child)
        client = node.create_client(PlaneSlicePlanWash, endpoint)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and child.poll() is None and not client.service_is_ready():
            rclpy.spin_once(node, timeout_sec=.02)
        return client, marker_topic, child

    def call(client, **changes):
        assert client.service_is_ready()
        req = PlaneSlicePlanWash.Request(**{'job_id': 'job_1', 'scan_id': 'scan_1', **changes})
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=35)
        assert future.done(), 'Path planner did not respond'
        return future.result()

    def markers(topic):
        received = []
        subscriptions.append(node.create_subscription(MarkerArray, topic, received.append,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)))
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and not received:
            rclpy.spin_once(node, timeout_sec=.02)
        assert received, 'No latched RViz markers'
        return received[-1]

    yield start, call, markers, directory
    for process in reversed(processes):
        running = process.poll() is None
        if running:
            process.send_signal(signal.SIGINT)
        try:
            output, _ = process.communicate(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            output, _ = process.communicate()
            pytest.fail(f'Planner did not shut down:\n{output}')
        if running:
            assert process.returncode == 0, output
    node.destroy_node()
    rclpy.shutdown()


def make_box(directory, angle=0., center=(0., 0., 1.)):
    points, faces = box()
    c, s = np.cos(angle), np.sin(angle)
    matrix = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    points = points @ matrix.T + center
    write_mesh(directory / 'mesh.ply', points, faces)
    return matrix, np.array(center)


@pytest.mark.parametrize('angle', [0., .3, -.25])
def test_two_paths_per_robot_on_rotated_mesh(planner, angle):
    start, call, markers, directory = planner
    matrix, center = make_box(directory, angle)
    before = (directory / 'mesh.ply').read_bytes()
    client, topic, _ = start(z_offset=.75)
    result = call(client)
    assert result.status, result.message
    assert result.header.frame_id == 'base_link'
    assert [(p.robot_id, p.name) for p in result.paths] == [
        (1, 'lower_boundary'), (2, 'lower_boundary'),
        (1, 'longitudinal_boundary'), (2, 'longitudinal_boundary')]
    for path in result.paths:
        points = np.array([xyz(p) for p in path.points])
        local = (points-center) @ matrix
        sign = 1. if path.robot_id == 1 else -1.
        assert np.all(local[:, 1]*sign >= .2-1.e-6)
        assert local[0, 0] == pytest.approx(2., abs=1.e-6)
        assert local[-1, 0] == pytest.approx(-2., abs=1.e-6)
        assert local[[0, -1], 1] == pytest.approx([sign*.2, sign*.2], abs=1.e-6)
        assert points[[0, -1], 2] == pytest.approx([.75, .75], abs=1.e-6)
        # Every sample lies on one of the source box faces, including section turns.
        face_distance = np.min(np.abs(np.abs(local)-[2., 1., .5]), axis=1)
        assert np.max(face_distance) < 1.e-6
        lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
        assert np.max(lengths) <= .1+1.e-6
        assert path.length == pytest.approx(lengths.sum(), abs=1.e-6)
        if path.name == 'longitudinal_boundary':
            assert local[:, 1] == pytest.approx(np.full(len(local), sign*.2), abs=1.e-6)
            assert np.max(points[:, 2]) == pytest.approx(1.5, abs=1.e-6)
            assert path.length == pytest.approx(5.5, abs=1.e-6)
        else:
            assert points[:, 2] == pytest.approx(np.full(len(points), .75), abs=1.e-6)
            assert path.length == pytest.approx(5.6, abs=1.e-6)
    latest = markers(topic)  # Subscriber joins after planning: transient-local data is required.
    assert latest.markers[0].action == Marker.DELETEALL
    lines = [m for m in latest.markers if m.type == Marker.LINE_STRIP and m.action == Marker.ADD]
    assert len(lines) == 4
    assert all(m.header.frame_id == 'base_link' and m.header.stamp.sec == 0 for m in lines)
    assert [len(m.points) for m in lines] == [len(p.points) for p in result.paths]
    assert (directory / 'mesh.ply').read_bytes() == before
    assert {p.name for p in directory.iterdir()} == {'mesh.ply'}


def test_configured_width_controls_path_count_and_failure_clears_visualization(planner):
    start, call, markers, directory = planner
    make_box(directory)
    client, topic, _ = start(z_offset=.75, width_max=.1)
    coarse, _, _ = start(z_offset=.75, width_max=.9)
    first = call(client)
    second = call(coarse)
    assert first.status and second.status
    assert len(first.paths) > len(second.paths)
    for robot in (1, 2):
        for name in ('longitudinal_boundary', 'lower_boundary'):
            a = next(p for p in first.paths if p.robot_id == robot and p.name == name)
            b = next(p for p in second.paths if p.robot_id == robot and p.name == name)
            assert a.points == b.points
    failed = call(client, scan_id='missing')
    assert not failed.status and not failed.paths
    assert [m.action for m in markers(topic).markers] == [Marker.DELETEALL]


@pytest.mark.parametrize('settings', [{'y_offset': 2.}, {'z_offset': 4.}, {'z_offset': .4},
    {'max_mesh_faces': 2}, {'max_reference_faces': 2}, {'max_path_points': 3}, {'max_total_path_points': 2}])
def test_invalid_geometry_or_budget_returns_no_paths(planner, settings):
    start, call, markers, directory = planner
    make_box(directory)
    client, topic, _ = start(**settings)
    result = call(client)
    assert not result.status and result.message and not result.paths
    assert [m.action for m in markers(topic).markers] == [Marker.DELETEALL]


@pytest.mark.parametrize('width', [0., -1., float('nan'), float('inf')])
def test_invalid_configured_width_is_rejected_at_startup(planner, width):
    start, _, _, _ = planner
    client, _, process = start(width_max=width)
    assert process.wait(timeout=5) != 0
    assert not client.service_is_ready()


def test_preparation_failure_is_propagated(planner):
    start, call, _, directory = planner
    make_box(directory)
    seen = []
    def failure(request, response):
        seen.append((request.job_id, request.scan_id))
        response.status = False
        response.message = 'fixture preparation failure'
        return response
    client, _, _ = start(preparation=failure)
    result = call(client)
    assert not result.status and 'fixture preparation failure' in result.message
    assert seen == [('job_1', 'scan_1')]


def test_missing_preparation_service_times_out(planner):
    start, call, _, directory = planner
    make_box(directory)
    client, _, _ = start(preparation='absent', preparation_timeout=.2)
    begin = time.monotonic()
    result = call(client)
    assert not result.status and 'unavailable' in result.message
    assert time.monotonic()-begin < 3.


def test_front_direction_can_be_reversed(planner):
    start, call, _, directory = planner
    make_box(directory)
    client, _, _ = start(z_offset=.75, front_at_positive_x=False)
    result = call(client)
    assert result.status, result.message
    for path in result.paths:
        assert path.points[0].x == pytest.approx(-2., abs=1.e-6)
        assert path.points[-1].x == pytest.approx(2., abs=1.e-6)


def test_sloped_roof_path_stays_on_offset_xz_plane(planner):
    start, call, _, directory = planner
    points, faces = box()
    points += [0., 0., 1.]
    # The roof slopes across Y. A surface geodesic can leave the offset plane
    # to cross the front/roof edge; the requested section boundary cannot.
    points[4:, 2] -= .3*points[4:, 1]
    angle = .35
    c, s = np.cos(angle), np.sin(angle)
    matrix = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    points = points @ matrix.T
    write_mesh(directory / 'mesh.ply', points, faces)
    client, _, _ = start(z_offset=.75)
    response = call(client)
    assert response.status, response.message
    for path in response.paths:
        sampled = np.array([xyz(p) for p in path.points]) @ matrix
        sign = 1. if path.robot_id == 1 else -1.
        if path.name == 'longitudinal_boundary':
            assert sampled[:, 1] == pytest.approx(np.full(len(sampled), sign*.2), abs=1.e-6)
            roof_z = 1.5-.3*sign*.2
            assert sampled[:, 2].max() == pytest.approx(roof_z, abs=1.e-6)
            assert path.length == pytest.approx(4.+2.*(roof_z-.75), abs=1.e-6)
            # Every sample lies on the actual front, roof, or rear surface.
            distance_to_surface = np.minimum(np.abs(np.abs(sampled[:, 0])-2.),
                                            np.abs(sampled[:, 2]-(1.5-.3*sampled[:, 1])))
            assert distance_to_surface.max() < 1.e-6
        else:
            assert sampled[:, 2] == pytest.approx(np.full(len(sampled), .75), abs=1.e-6)
        assert sampled[[0, -1], 1] == pytest.approx([sign*.2]*2, abs=1.e-6)
        assert sampled[[0, -1], 2] == pytest.approx([.75]*2, abs=1.e-6)


@pytest.mark.parametrize('angle', [0., .3])
def test_fan_planes_use_equal_geodesic_gap_count(planner, angle):
    start, call, markers, directory = planner
    matrix, center = make_box(directory, angle)
    client, topic, _ = start(width_max=.4, z_offset=.75)
    result = call(client)
    assert result.status, result.message
    assert len(result.paths) == 10  # 4 gaps: 2 boundary + 3 internal paths per robot.
    assert len(result.spacing) == 2
    for info in result.spacing:
        sign = 1. if info.robot_id == 1 else -1.
        assert info.reference_length == pytest.approx(1.55, abs=1.e-6)
        assert info.interval_count == 4
        assert info.spacing == pytest.approx(1.55/4., abs=1.e-6)
        assert info.spacing <= .4
        anchors = np.array([xyz(p) for p in info.sample_points])
        local = (anchors-center) @ matrix
        assert local[:, 0] == pytest.approx(np.zeros(5), abs=1.e-6)
        for i, point in enumerate(local):
            # Unfold the box roof and side to independently measure surface distance.
            arc_distance = sign*point[1]-.2 if abs(point[2]-.5) < 1.e-6 else .8+(.5-point[2])
            assert info.reference_length-arc_distance == pytest.approx(i*info.spacing, abs=1.e-6)
        paths = [p for p in result.paths if p.robot_id == info.robot_id]
        assert [p.index for p in paths] == list(range(5))
        assert [p.name for p in paths] == ['lower_boundary', 'intermediate_boundary_1',
            'intermediate_boundary_2', 'intermediate_boundary_3', 'longitudinal_boundary']
        for i, path in enumerate(paths):
            assert path.reference_distance == pytest.approx(i*info.spacing)
            points = np.array([xyz(p) for p in path.points])
            body = (points-center) @ matrix
            normal = xyz(path.plane_normal)
            assert np.linalg.norm(normal) == pytest.approx(1.)
            assert np.max(np.abs(points @ normal+path.plane_offset)) < 1.e-6
            assert abs(anchors[i] @ normal+path.plane_offset) < 1.e-6
            assert points[[0, -1]] == pytest.approx(np.array([xyz(paths[0].points[0]), xyz(paths[0].points[-1])]), abs=1.e-6)
            assert np.min(body[:, 1]*sign) >= .2-1.e-6
            assert np.min(points[:, 2]) >= .75-1.e-6
            assert np.max(np.min(np.abs(np.abs(body)-[2., 1., .5]), axis=1)) < 1.e-6
    latest = markers(topic)
    added = [m for m in latest.markers if m.action == Marker.ADD]
    assert len(added) == 22
    assert len({(m.ns, m.id) for m in added}) == len(added)
    samples = [m for m in added if m.ns.endswith('/spacing_samples')]
    assert len(samples) == 2 and all(len(m.points) == 5 for m in samples)


def test_one_gap_adds_no_intermediate_paths(planner):
    start, call, _, directory = planner
    make_box(directory)
    client, _, _ = start(width_max=2., z_offset=.75)
    response = call(client)
    assert response.status, response.message
    assert len(response.paths) == 4
    assert all(s.interval_count == 1 and len(s.sample_points) == 2 for s in response.spacing)
    assert all('intermediate' not in p.name for p in response.paths)


@pytest.mark.parametrize('settings,width', [({'max_paths_per_robot': 4}, .4),
    ({}, 1.e-100), ({'max_total_path_points': 30}, .4)])
def test_intermediate_path_budgets_fail_without_partial_results(planner, settings, width):
    start, call, markers, directory = planner
    make_box(directory)
    client, topic, _ = start(width_max=width, z_offset=.75, **settings)
    result = call(client)
    assert not result.status and result.message
    assert not result.paths and not result.spacing
    assert [m.action for m in markers(topic).markers] == [Marker.DELETEALL]


def normal_steps(normals):
    return np.arccos(np.clip(np.einsum('ij,ij->i', normals[:-1], normals[1:]), -1., 1.))


@pytest.mark.parametrize('angle', [0., .3])
def test_offset_tool_poses_axes_spacing_and_rviz_frames(planner, angle):
    start, call, markers, directory = planner
    matrix, _ = make_box(directory, angle)
    client, topic, _ = start(width_max=.4, tool_offset=.15, point_spacing=.07, max_normal_step_angle=.06,
                             show_tool_frames=True, pose_marker_stride=5, heading_blend_threshold=0.)
    response = call(client)
    assert response.status, response.message
    for path in response.paths:
        surface = np.array([xyz(p) for p in path.points])
        normals = np.array([xyz(n) for n in path.normals])
        positions = np.array([xyz(p.position) for p in path.tool_poses])
        assert len(surface) == len(normals) == len(positions) > 2
        assert np.linalg.norm(normals, axis=1) == pytest.approx(np.ones(len(normals)), abs=1.e-10)
        assert positions == pytest.approx(surface+.15*normals, abs=1.e-9)
        assert normal_steps(normals).max() <= .06+1.e-6
        assert np.linalg.norm(np.diff(positions, axis=0), axis=1).max() <= .07+1.e-6
        assert path.tool_length == pytest.approx(np.linalg.norm(np.diff(positions, axis=0), axis=1).sum(), abs=1.e-8)
        previous = None
        for i, pose in enumerate(path.tool_poses):
            axes = rotation(pose.orientation)
            assert np.linalg.det(axes) == pytest.approx(1., abs=1.e-10)
            assert axes[:, 2] == pytest.approx(-normals[i], abs=1.e-9)
            assert abs(axes[:, 0] @ normals[i]) < 1.e-9
            lo, hi = max(0, i-1), min(len(positions)-1, i+1)
            tangent = positions[hi]-positions[lo]
            tangent -= normals[i]*np.dot(tangent, normals[i])
            if np.linalg.norm(tangent) > 1.e-10:
                assert abs(axes[:, 0] @ (tangent/np.linalg.norm(tangent))) == pytest.approx(1., abs=1.e-7)
            projection = axes[:, 0] @ matrix[:, 0]
            assert projection >= -1.e-8 if path.robot_id == 1 else projection <= 1.e-8
            quat = np.array([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])
            if previous is not None:
                assert quat @ previous >= -1.e-10
            previous = quat
    visualization = markers(topic)
    lines = [m for m in visualization.markers if m.action == Marker.ADD and m.type == Marker.LINE_STRIP]
    assert len(lines) == len(response.paths)
    for line, path in zip(lines, response.paths):
        assert line.points == [pose.position for pose in path.tool_poses]
    frames = [m for m in visualization.markers if m.type == Marker.LINE_LIST and m.action == Marker.ADD]
    assert len(frames) == 4*len(response.paths)
    x_frame = next(m for m in frames if m.ns == 'robot_1/longitudinal_boundary/tool_axis_x')
    first = next(p for p in response.paths if p.robot_id == 1 and p.name == 'longitudinal_boundary').tool_poses[0]
    assert xyz(x_frame.points[0]) == pytest.approx(xyz(first.position))
    assert xyz(x_frame.points[1])-xyz(x_frame.points[0]) == pytest.approx(.06*rotation(first.orientation)[:, 0])


def test_point_spacing_controls_interpolation_and_standoff_does_not_change_fan(planner):
    start, call, _, directory = planner
    make_box(directory)
    coarse, _, _ = start(point_spacing=.15, tool_offset=.1)
    fine, _, _ = start(point_spacing=.03, tool_offset=.1)
    on_surface, _, _ = start(point_spacing=.15, tool_offset=0.)
    a, b, zero = call(coarse), call(fine), call(on_surface)
    assert a.status and b.status and zero.status
    assert a.spacing == b.spacing == zero.spacing
    assert sum(len(p.points) for p in b.paths) > sum(len(p.points) for p in a.paths)
    for path in b.paths:
        positions = np.array([xyz(p.position) for p in path.tool_poses])
        assert np.linalg.norm(np.diff(positions, axis=0), axis=1).max() <= .03+1.e-6
    for path in zero.paths:
        assert path.points == [pose.position for pose in path.tool_poses]


def test_normal_filter_and_step_limit_reduce_abrupt_turns(planner):
    start, call, _, directory = planner
    make_box(directory)
    rough, _, _ = start(point_spacing=.3, normal_smoothing_iterations=0,
                        normal_smoothing_radius=0., max_normal_step_angle=np.pi)
    smooth, _, _ = start(point_spacing=.3, normal_smoothing_radius=.3,
                         normal_smoothing_iterations=3, max_normal_step_angle=.05)
    a, b = call(rough), call(smooth)
    assert a.status and b.status
    rough_max = max(normal_steps(np.array([xyz(n) for n in p.normals])).max() for p in a.paths)
    smooth_max = max(normal_steps(np.array([xyz(n) for n in p.normals])).max() for p in b.paths)
    assert rough_max > .05
    assert smooth_max <= .05+1.e-6
    # Adaptive angular interpolation can give the two responses different sample counts.
    assert any(len(p.normals) != len(q.normals) or
               not np.allclose([xyz(n) for n in p.normals], [xyz(n) for n in q.normals])
               for p, q in zip(a.paths, b.paths))


def test_inverted_closed_mesh_still_offsets_outward(planner):
    start, call, _, directory = planner
    points, faces = box()
    points += [0., 0., 1.]
    write_mesh(directory / 'mesh.ply', points, faces[:, [0, 2, 1]])
    client, _, _ = start(tool_offset=.1)
    result = call(client)
    assert result.status, result.message
    for path in result.paths:
        points = np.array([xyz(p) for p in path.points])
        normals = np.array([xyz(n) for n in path.normals])
        assert np.min(np.einsum('ij,ij->i', points-[0., 0., 1.], normals)) > 0.


def test_tool_z_direction_can_be_configured(planner):
    start, call, _, directory = planner
    make_box(directory)
    client, _, _ = start(tool_z_points_to_surface=False)
    result = call(client)
    assert result.status, result.message
    for path in result.paths:
        for pose, normal in zip(path.tool_poses, path.normals):
            assert rotation(pose.orientation)[:, 2] == pytest.approx(xyz(normal), abs=1.e-9)


def test_legacy_sample_spacing_is_supported(planner):
    start, call, _, directory = planner
    make_box(directory)
    client, _, _ = start(sample_spacing=.08)
    result = call(client)
    assert result.status, result.message
    for path in result.paths:
        assert np.linalg.norm(np.diff([xyz(p) for p in path.points], axis=0), axis=1).max() <= .08+1.e-6


@pytest.mark.parametrize('settings', [{'workspace_divider_padding_x': -.1},
    {'workspace_divider_padding_z': -.1}, {'tool_offset': -.1}, {'point_spacing': 0.},
    {'normal_smoothing_radius': -.1}, {'normal_smoothing_iterations': -1},
    {'normal_smoothing_iterations': 51}, {'max_normal_step_angle': 0.},
    {'max_normal_step_angle': 4.}, {'pose_marker_stride': 0},
    {'sample_spacing': .1, 'point_spacing': .2}, {'heading_blend_threshold': -1.}, {'heading_blend_threshold': 2.}])
def test_invalid_tool_configuration_is_rejected(planner, settings):
    start, _, _, _ = planner
    client, _, process = start(**settings)
    assert process.wait(timeout=5) != 0
    assert not client.service_is_ready()


def test_heading_blend_avoids_front_bulge_sign_flips(planner):
    start, call, _, directory = planner
    # Closed ellipsoid: the front contour passes the longitudinal extremum,
    # where strict tangent polarity would reverse tool X.
    latitudes, longitudes = 24, 48
    vertices = [[0., 0., 1.5]]
    for i in range(1, latitudes):
        theta = np.pi*i/latitudes
        for j in range(longitudes):
            phi = 2*np.pi*j/longitudes
            vertices.append([2.*np.sin(theta)*np.cos(phi), np.sin(theta)*np.sin(phi), 1.+.5*np.cos(theta)])
    bottom = len(vertices)
    vertices.append([0., 0., .5])
    faces = []
    for j in range(longitudes):
        k = (j+1) % longitudes
        faces.append([0, 1+j, 1+k])
        for i in range(latitudes-2):
            a, b = 1+i*longitudes+j, 1+i*longitudes+k
            faces.extend([[a, a+longitudes, b+longitudes], [a, b+longitudes, b]])
        a, b = 1+(latitudes-2)*longitudes+j, 1+(latitudes-2)*longitudes+k
        faces.append([a, bottom, b])
    write_mesh(directory / 'mesh.ply', vertices, faces)
    client, _, _ = start(point_spacing=.03, tool_offset=.1, heading_blend_threshold=.3)
    response = call(client)
    assert response.status, response.message
    for path in response.paths:
        quats = np.array([[p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w] for p in path.tool_poses])
        turns = 2*np.arccos(np.clip(np.abs(np.einsum('ij,ij->i', quats[:-1], quats[1:])), 0., 1.))
        assert turns.max() < np.pi/3
        sign = 1. if path.robot_id == 1 else -1.
        for pose in path.tool_poses:
            assert sign*rotation(pose.orientation)[0, 0] >= -1.e-8


@pytest.mark.parametrize('tilted', [False, True])
@pytest.mark.parametrize('smoothing_iterations', [0, 3])
def test_bottom_to_top_normals_are_constrained_before_tool_offset(planner, tilted, smoothing_iterations):
    start, call, _, directory = planner
    yaw, roll = .31, .19 if tilted else 0.
    cy, sy, cr, sr = np.cos(yaw), np.sin(yaw), np.cos(roll), np.sin(roll)
    matrix = np.array([[cy, -sy, 0.], [sy, cy, 0.], [0., 0., 1.]]) @ np.array([
        [1., 0., 0.], [0., cr, -sr], [0., sr, cr]])
    center = matrix@np.array([0., 0., 1.])+[.4, -.2, 0.]
    points, faces = box()
    write_mesh(directory/'mesh.ply', points@matrix.T+center, faces)
    client, _, _ = start(width_max=.4, tool_offset=.25, point_spacing=.12, max_normal_step_angle=.04,
                         normal_smoothing_radius=.2, normal_smoothing_iterations=smoothing_iterations,
                         up_direction=matrix[:, 2].tolist(), robot_1_side_direction=matrix[:, 1].tolist())
    result = call(client)
    assert result.status, result.message
    for robot in (1, 2):
        paths = [p for p in result.paths if p.robot_id == robot]
        assert paths[0].name == 'lower_boundary'
        assert paths[-1].name == 'longitudinal_boundary'
        assert [p.index for p in paths] == list(range(len(paths)))
        for path in paths:
            surface = np.array([xyz(p) for p in path.points])
            normals = np.array([xyz(n) for n in path.normals])
            tcp = np.array([xyz(p.position) for p in path.tool_poses])
            local_normals = normals@matrix
            assert np.linalg.norm(normals, axis=1) == pytest.approx(np.ones(len(normals)), abs=1.e-10)
            assert tcp == pytest.approx(surface+.25*normals, abs=1.e-9)
            assert local_normals[[0, -1], 2] == pytest.approx([0., 0.], abs=1.e-10)
            assert local_normals[[0, -1], 1] == pytest.approx([0., 0.], abs=1.e-10)
            assert np.abs(local_normals[[0, -1], 0]) == pytest.approx([1., 1.], abs=1.e-10)
            assert tcp[[0, -1]]@matrix[:, 1] == pytest.approx(surface[[0, -1]]@matrix[:, 1], abs=1.e-9)
            assert tcp[[0, -1]]@matrix[:, 2] == pytest.approx(surface[[0, -1]]@matrix[:, 2], abs=1.e-9)
            assert normal_steps(normals).max() <= .04+1.e-6
            assert np.linalg.norm(np.diff(tcp, axis=0), axis=1).max() <= .12+1.e-6
            for normal, pose in zip(normals, path.tool_poses):
                assert rotation(pose.orientation)[:, 2] == pytest.approx(-normal, abs=1.e-9)
            if path.name == 'lower_boundary':
                assert local_normals[:, 2] == pytest.approx(np.zeros(len(normals)), abs=1.e-10)
                assert tcp@matrix[:, 2] == pytest.approx(np.full(len(tcp), .75), abs=1.e-8)
            elif path.name == 'longitudinal_boundary':
                assert local_normals[:, 1] == pytest.approx(np.zeros(len(normals)), abs=1.e-10)
                assert tcp@matrix[:, 1] == pytest.approx(surface@matrix[:, 1], abs=1.e-9)
                assert np.abs(local_normals[[0, -1], 0]) == pytest.approx([1., 1.], abs=1.e-10)



def test_asymmetric_halves_use_common_gap_count_and_return_matching_pairs(planner):
    start, call, _, directory = planner
    points, faces = box()
    points += [0., 0., 1.]
    points[4:, 2] -= .3*points[4:, 1]
    write_mesh(directory/'mesh.ply', points, faces)
    client, _, _ = start(width_max=.4)
    response = call(client)
    assert response.status, response.message
    required = [int(np.ceil(info.reference_length/.4)) for info in response.spacing]
    assert required[0] != required[1]  # The shorter side is deliberately given extra gaps.
    count = max(required)
    assert all(info.interval_count == count for info in response.spacing)
    for info in response.spacing:
        assert info.spacing == pytest.approx(info.reference_length/count)
        assert info.spacing <= .4
        assert len(info.sample_points) == count+1
    assert [(p.robot_id, p.index) for p in response.paths] == [
        (robot, i) for i in range(count+1) for robot in (1, 2)]
    for one, two in zip(response.paths[::2], response.paths[1::2]):
        assert one.name == two.name
        assert one.index == two.index
