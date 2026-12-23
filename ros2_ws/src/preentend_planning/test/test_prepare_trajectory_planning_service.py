"""Exercise the real service with independently constructed mesh geometry."""

import os
from pathlib import Path
import signal
import struct
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
import yaml
from preentend_planning.srv import PrepareTrajectoryPlanning


@pytest.fixture
def service(tmp_path):
    rclpy.init()
    node = rclpy.create_node(f'planning_preparation_test_{os.getpid()}')
    jobs = tmp_path / 'jobs'
    directory = jobs / 'job_1' / 'scan_1'
    directory.mkdir(parents=True)
    processes = []

    def start(**overrides):
        suffix = f'{os.getpid()}_{time.monotonic_ns()}'
        endpoint = f'/planning_preparation_{suffix}'
        config = tmp_path / f'{suffix}.yaml'
        config.write_text(yaml.safe_dump({'/**': {'ros__parameters': {
            'jobs_folder': str(jobs), **overrides}}}))
        binary = Path(get_package_prefix('preentend_planning')) / 'lib/preentend_planning/prepare_trajectory_planning_service'
        process = subprocess.Popen([str(binary), '--ros-args', '--params-file', str(config),
                                    '-r', f'__node:=planning_preparation_{suffix}',
                                    '-r', f'prepare_trajectory_planning:={endpoint}'],
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        processes.append(process)
        client = node.create_client(PrepareTrajectoryPlanning, endpoint)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and not client.service_is_ready() and process.poll() is None:
            rclpy.spin_once(node, timeout_sec=.02)
        return client, process

    def call(client, **changes):
        assert client.service_is_ready()
        request = PrepareTrajectoryPlanning.Request(**{'job_id': 'job_1', 'scan_id': 'scan_1', **changes})
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=15)
        assert future.done(), 'Planning preparation did not complete'
        return future.result()

    def update(client, **values):
        remote = AsyncParameterClient(node, client.srv_name)
        assert remote.wait_for_services(timeout_sec=5)
        future = remote.set_parameters_atomically([Parameter(key, value=value) for key, value in values.items()])
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        assert future.done()
        return future.result().result

    yield start, call, directory, update
    for process in reversed(processes):
        running = process.poll() is None
        if running:
            process.send_signal(signal.SIGINT)
        try:
            output, _ = process.communicate(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            output, _ = process.communicate()
            pytest.fail(f'Planning preparation did not shut down:\n{output}')
        if running:
            assert process.returncode == 0, output
    node.destroy_node()
    rclpy.shutdown()


def box():
    points = np.array([[-2., -1., -.5], [2., -1., -.5], [2., 1., -.5], [-2., 1., -.5],
                       [-2., -1., .5], [2., -1., .5], [2., 1., .5], [-2., 1., .5]])
    triangles = np.array([[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7],
                          [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5],
                          [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]])
    return points, triangles


def write_mesh(path, points, triangles, frame='base_link', encoding='ascii'):
    header = ['ply', f'format {encoding} 1.0']
    if frame is not None:
        header.append(f'comment frame_id: {frame}')
    header += [f'element vertex {len(points)}', 'property double x', 'property double y', 'property double z',
               f'element face {len(triangles)}', 'property list uchar uint vertex_indices', 'end_header']
    prefix = ('\n'.join(header) + '\n').encode()
    if encoding == 'ascii':
        body = [' '.join(format(float(x), '.17g') for x in p) for p in points]
        body += ['3 ' + ' '.join(map(str, t)) for t in triangles]
        path.write_bytes(prefix + ('\n'.join(body) + '\n').encode())
    else:
        endian = '<' if encoding == 'binary_little_endian' else '>'
        path.write_bytes(prefix + b''.join(struct.pack(endian+'3d', *p) for p in points) +
                         b''.join(struct.pack(endian+'B3I', 3, *t) for t in triangles))


def xyz(p):
    return np.array([p.x, p.y, p.z])


def rotation(q):
    values = np.array([q.x, q.y, q.z, q.w])
    assert np.linalg.norm(values) == pytest.approx(1., abs=1.e-12)
    x, y, z, w = values
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def check_geometry(response, points, center, matrix, sizes=(4., 2., 1.), tolerance=1.e-9):
    assert response.status, response.message
    assert xyz(response.bbox_pose.position) == pytest.approx(center, abs=tolerance)
    assert xyz(response.bbox_size) == pytest.approx(sizes, abs=tolerance)
    actual = rotation(response.bbox_pose.orientation)
    assert actual == pytest.approx(matrix, abs=tolerance)
    assert np.linalg.det(actual) == pytest.approx(1.)
    local = (points-xyz(response.bbox_pose.position)) @ actual
    assert np.all(np.abs(local) <= xyz(response.bbox_size)/2 + tolerance)
    assert local.min(axis=0) == pytest.approx(-xyz(response.bbox_size)/2, abs=tolerance)
    assert local.max(axis=0) == pytest.approx(xyz(response.bbox_size)/2, abs=tolerance)
    normal = xyz(response.plane_normal)
    assert normal == pytest.approx(actual[:, 1], abs=tolerance)
    assert xyz(response.plane_origin) == pytest.approx(center, abs=tolerance)
    assert normal @ center + response.plane_offset == pytest.approx(0., abs=tolerance)
    assert normal @ actual[:, 0] == pytest.approx(0., abs=tolerance)
    assert normal @ actual[:, 2] == pytest.approx(0., abs=tolerance)
    assert normal @ (center+actual[:, 1]) + response.plane_offset > 0.
    assert normal @ (center-actual[:, 1]) + response.plane_offset < 0.
    assert response.header.stamp.sec > 0


@pytest.mark.parametrize('angle,center', [(0., [0., 0., 1.]), (.27, [1.4, -.7, 2.]),
    (-.31, [-3., .2, 1.]), (1.3, [0., 0., 1.]), (.17, [1.e8, -1.e8, 1.e8])])
def test_rotated_translated_box_and_longitudinal_plane(service, angle, center):
    start, call, directory, _ = service
    points, faces = box()
    c, s = np.cos(angle), np.sin(angle)
    matrix = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    center = np.array(center)
    points = points @ matrix.T + center
    write_mesh(directory / 'mesh.ply', points, faces)
    before = (directory / 'mesh.ply').read_bytes()
    client, _ = start()
    response = call(client)
    check_geometry(response, points, center, matrix, tolerance=1.e-6 if np.max(np.abs(center)) > 1.e6 else 1.e-9)
    assert response.header.frame_id == 'base_link'
    assert (directory / 'mesh.ply').read_bytes() == before
    assert {p.name for p in directory.iterdir()} == {'mesh.ply'}


@pytest.mark.parametrize('encoding', ['ascii', 'binary_little_endian', 'binary_big_endian'])
def test_ply_encodings_frame_priority_and_unused_vertices(service, encoding):
    start, call, directory, _ = service
    points, faces = box()
    write_mesh(directory / 'mesh.ply', np.vstack((points, [10000., -10000., 10000.])), faces,
               frame='scan_frame', encoding=encoding)
    client, _ = start(mesh_frame='fallback_frame')
    response = call(client)
    check_geometry(response, points, np.zeros(3), np.eye(3))
    assert response.header.frame_id == 'scan_frame'


def test_fallback_frame_and_no_cached_geometry(service):
    start, call, directory, _ = service
    points, faces = box()
    write_mesh(directory / 'mesh.ply', points, faces, frame=None)
    client, _ = start(mesh_frame='fallback_frame')
    first = call(client)
    assert first.status and first.header.frame_id == 'fallback_frame'
    points += [3., -2., 1.]
    write_mesh(directory / 'mesh.ply', points, faces, frame='updated_frame')
    second = call(client)
    check_geometry(second, points, np.array([3., -2., 1.]), np.eye(3))
    assert second.header.frame_id == 'updated_frame'


def test_configurable_up_and_side_directions(service):
    start, call, directory, _ = service
    points, faces = box()
    # Box X -> frame Y, box Y -> frame Z, box Z -> frame X.
    matrix = np.eye(3)[:, [1, 2, 0]]
    points = points @ matrix.T
    write_mesh(directory / 'mesh.ply', points, faces)
    client, _ = start(up_direction=[2., 0., 0.], robot_1_side_direction=[0., 0., 3.])
    check_geometry(call(client), points, np.zeros(3), matrix)


def test_reversing_robot_side_keeps_right_handed_basis(service):
    start, call, directory, _ = service
    points, faces = box()
    write_mesh(directory / 'mesh.ply', points, faces)
    client, _ = start(robot_1_side_direction=[0., -1., 0.])
    check_geometry(call(client), points, np.zeros(3), np.diag([-1., -1., 1.]))


def test_surface_moments_ignore_uneven_tessellation(service):
    start, call, directory, _ = service
    points, faces = box()
    vertices, faces = points.tolist(), faces.tolist()
    for _ in range(3):
        edges = {}
        def middle(a, b):
            key = tuple(sorted((a, b)))
            if key not in edges:
                edges[key] = len(vertices)
                vertices.append(((np.array(vertices[a])+vertices[b])/2).tolist())
            return edges[key]
        updated = []
        for a, b, c in faces:
            ab, bc, ca = middle(a, b), middle(b, c), middle(c, a)
            updated += [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]
        faces = updated
    points = np.array(vertices)
    exponent = 1.+3.*(points[:, 1]+1.)/2.
    points[:, 0] = 4.*((points[:, 0]+2.)/4.)**exponent - 2.
    # An unweighted vertex covariance would rotate this unchanged rectangular box.
    _, vectors = np.linalg.eigh(np.cov(points[:, :2].T))
    assert abs(vectors[1, -1]) > .05
    write_mesh(directory / 'mesh.ply', points, faces)
    client, _ = start()
    check_geometry(call(client), points, np.zeros(3), np.eye(3))


@pytest.mark.parametrize('job,scan', [('', 's'), ('../escape', 's'), ('j', '/tmp'), ('j', '..'), ('a/b', 's')])
def test_invalid_ids(service, job, scan):
    start, call, _, _ = service
    client, _ = start()
    response = call(client, job_id=job, scan_id=scan)
    assert not response.status and response.message and not response.header.frame_id


@pytest.mark.parametrize('case', ['missing', 'corrupt', 'symmetric', 'degenerate', 'ambiguous_side', 'tiny_extent'])
def test_input_failure_and_recovery(service, case):
    start, call, directory, _ = service
    points, faces = box()
    if case == 'symmetric':
        points[:, 0] /= 2.
    if case == 'degenerate':
        points[1] = points[0]
    if case == 'ambiguous_side':
        points = points[:, [1, 0, 2]]
        faces = faces[:, [0, 2, 1]]
    if case == 'tiny_extent':
        points[:, 2] *= 1.e-7
    if case != 'missing':
        write_mesh(directory / 'mesh.ply', points, faces)
    if case == 'corrupt':
        (directory / 'mesh.ply').write_text('not a mesh')
    client, _ = start()
    response = call(client)
    assert not response.status and response.message
    points, faces = box()
    write_mesh(directory / 'mesh.ply', points, faces)
    assert call(client).status


@pytest.mark.parametrize('case', ['input_symlink', 'scan_symlink'])
def test_paths_outside_jobs_are_rejected(service, tmp_path, case):
    start, call, directory, _ = service
    outside = tmp_path / 'outside'
    outside.mkdir()
    points, faces = box()
    write_mesh(outside / 'mesh.ply', points, faces)
    if case == 'input_symlink':
        (directory / 'mesh.ply').symlink_to(outside / 'mesh.ply')
    else:
        directory.rmdir()
        directory.symlink_to(outside, target_is_directory=True)
    client, _ = start()
    response = call(client)
    assert not response.status and 'escapes' in response.message
    assert {p.name for p in outside.iterdir()} == {'mesh.ply'}


@pytest.mark.parametrize('frame', ['bad frame', ''])
def test_invalid_frame_metadata(service, frame):
    start, call, directory, _ = service
    points, faces = box()
    write_mesh(directory / 'mesh.ply', points, faces, frame=frame)
    client, _ = start()
    assert not call(client).status


@pytest.mark.parametrize('config', [{'up_direction': [0., 0., 0.]}, {'up_direction': [1., 0.]},
    {'robot_1_side_direction': [0., 0., 1.]}, {'minimum_axis_ratio': 1.0},
    {'minimum_box_extent': -1.}, {'mesh_frame': ''}, {'jobs_folder': ''}])
def test_invalid_startup_config(service, config):
    start, _, _, _ = service
    client, process = start(**config)
    assert process.wait(timeout=5) != 0
    assert not client.service_is_ready()


def test_settings_are_explicitly_read_only(service):
    start, call, directory, update = service
    points, faces = box()
    write_mesh(directory / 'mesh.ply', points, faces)
    client, _ = start()
    assert not update(client, robot_1_side_direction=[0., -1., 0.]).successful
    check_geometry(call(client), points, np.zeros(3), np.eye(3))
