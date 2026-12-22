"""Exercise the actual service and independently check the clipped surface geometry."""

from collections import Counter
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import numpy as np
import pytest
import rclpy
import yaml

from preentend_perception.srv import MeshSegmentation
from reconstruction_helpers import read_mesh


@pytest.fixture
def service(tmp_path):
    rclpy.init()
    node = rclpy.create_node(f'segmentation_test_{os.getpid()}')
    jobs = tmp_path / 'jobs'
    directory = jobs / 'job_1' / 'scan_1'
    directory.mkdir(parents=True)
    processes = []

    def start(**overrides):
        suffix = f'{os.getpid()}_{time.monotonic_ns()}'
        endpoint = f'/segmentation_{suffix}'
        config = tmp_path / f'{suffix}.yaml'
        config.write_text(yaml.safe_dump({'/**': {'ros__parameters': {
            'jobs_folder': str(jobs), **overrides}}}))
        binary = Path(get_package_prefix('preentend_perception')) / 'lib/preentend_perception/mesh_segmentation_service'
        process = subprocess.Popen([str(binary), '--ros-args', '--params-file', str(config),
                                    '-r', f'__node:=segmentation_{suffix}',
                                    '-r', f'mesh_segmentation:={endpoint}'],
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        processes.append(process)
        client = node.create_client(MeshSegmentation, endpoint)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and not client.service_is_ready() and process.poll() is None:
            rclpy.spin_once(node, timeout_sec=.02)
        return client, process

    def call(client, **changes):
        assert client.service_is_ready()
        request = MeshSegmentation.Request(**{'job_id': 'job_1', 'scan_id': 'scan_1', **changes})
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=15)
        assert future.done(), 'Segmentation did not complete'
        return future.result()

    yield start, call, directory
    for process in reversed(processes):
        running = process.poll() is None
        if running:
            process.send_signal(signal.SIGINT)
        try:
            output, _ = process.communicate(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            output, _ = process.communicate()
            pytest.fail(f'Segmentation did not shut down:\n{output}')
        if running:
            assert process.returncode == 0, output
    node.destroy_node()
    rclpy.shutdown()


def box():
    vertices = np.array([[-2., -1., -.5], [2., -1., -.5], [2., 1., -.5], [-2., 1., -.5],
                         [-2., -1., .5], [2., -1., .5], [2., 1., .5], [-2., 1., .5]])
    triangles = np.array([[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7],
                          [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5],
                          [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]])
    return vertices, triangles


def write_mesh(path, points, triangles):
    lines = ['ply', 'format ascii 1.0', 'comment frame_id: base_link',
             f'element vertex {len(points)}', 'property double x', 'property double y', 'property double z',
             f'element face {len(triangles)}', 'property list uchar uint vertex_indices', 'end_header']
    lines += [' '.join(format(float(x), '.17g') for x in p) for p in points]
    lines += ['3 ' + ' '.join(map(str, t)) for t in triangles]
    path.write_text('\n'.join(lines) + '\n')


def transform(points, angle, center):
    c, s = np.cos(angle), np.sin(angle)
    rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    return points @ rotation.T + center, rotation


def area(points, triangles):
    a, b, c = (points[triangles[:, i]] for i in range(3))
    return np.linalg.norm(np.cross(b-a, c-a), axis=1).sum() / 2


def check_halves(directory, rotation, center, tolerance=1.e-9, robot_1_sign=1.):
    seams = []
    for i, sign in ((1, robot_1_sign), (2, -robot_1_sign)):
        points, triangles, header = read_mesh(directory / f'robot_{i}_mesh.ply')
        local = (points-center) @ rotation
        assert np.all(local[:, 1]*sign >= -tolerance)
        assert np.isclose(local[:, 1].min() if sign > 0 else local[:, 1].max(), 0., atol=tolerance)
        assert np.isclose(local[:, 1].max() if sign > 0 else local[:, 1].min(), sign, atol=tolerance)
        assert 'comment frame_id: base_link' in header
        assert 'comment source_mesh: job_1/scan_1/mesh' in header
        assert area(points, triangles) == pytest.approx(14., abs=tolerance*100)
        # All triangles retain the source's outward winding; no artificial caps.
        a, b, c = (local[triangles[:, j]] for j in range(3))
        normals = np.cross(b-a, c-a)
        assert np.all(np.einsum('ij,ij->i', normals, (a+b+c)/3.) > 0.)
        edges = Counter(tuple(sorted((int(t[j]), int(t[(j+1) % 3]))))
                        for t in triangles for j in range(3))
        assert set(edges.values()) <= {1, 2}
        boundary = {index for edge, count in edges.items() if count == 1 for index in edge}
        assert boundary
        assert np.all(np.abs(local[list(boundary), 1]) < tolerance)
        seams.append({tuple(np.round(p, 8)) for p in points[list(boundary)]})
    assert seams[0] == seams[1]


@pytest.mark.parametrize('angle,center', [
    (0., [0., 0., 1.]), (.23, [1.4, -.7, 2.]), (-.31, [-3., .2, 1.]),
    (1.3, [0., 0., 1.]), (.17, [1.e8, -1.e8, 1.e8])])
def test_rotated_translated_mesh_and_exact_seam(service, angle, center):
    start, call, directory = service
    points, triangles = box()
    center = np.array(center)
    points, rotation = transform(points, angle, center)
    write_mesh(directory / 'mesh.ply', points, triangles)
    client, _ = start()
    response = call(client)
    assert response.status, response.message
    assert response.mesh_ids == ['job_1/scan_1/robot_1_mesh', 'job_1/scan_1/robot_2_mesh']
    check_halves(directory, rotation, center, tolerance=1.e-6 if np.max(np.abs(center)) > 1.e6 else 1.e-9)
    assert not list(directory.glob('.mesh-segmentation-*'))


def test_uneven_tessellation_does_not_bias_axis(service):
    start, call, directory = service
    points, triangles = box()
    # Subdivide with shared vertices then bunch the x samples toward one end.
    # The geometry remains exactly the same box, but vertex-weighted PCA is biased.
    vertices = points.tolist()
    faces = triangles.tolist()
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
    points[:, 0] = 4.*((points[:, 0]+2.)/4.)**4 - 2.
    points, rotation = transform(points, .29, np.array([.7, -.2, 1.]))
    write_mesh(directory / 'mesh.ply', points, faces)
    client, _ = start()
    response = call(client)
    assert response.status, response.message
    check_halves(directory, rotation, np.array([.7, -.2, 1.]))


def test_robot_side_can_be_reversed_and_existing_pair_replaced(service):
    start, call, directory = service
    points, triangles = box()
    write_mesh(directory / 'mesh.ply', points, triangles)
    for i in (1, 2):
        (directory / f'robot_{i}_mesh.ply').write_text('previous output')
    client, _ = start(robot_1_side_direction=[0., -1., 0.])
    response = call(client)
    assert response.status, response.message
    check_halves(directory, np.eye(3), np.zeros(3), robot_1_sign=-1.)
    # Binary PLY written by the service is accepted on the next request, too.
    (directory / 'mesh.ply').write_bytes((directory / 'robot_1_mesh.ply').read_bytes())
    response = call(client)
    assert response.status, response.message


def test_configurable_up_direction(service):
    start, call, directory = service
    points, triangles = box()
    # Car length along Y, width along Z, and vertical axis along X.
    points = points[:, [2, 0, 1]]
    write_mesh(directory / 'mesh.ply', points, triangles)
    client, _ = start(up_direction=[1., 0., 0.], robot_1_side_direction=[0., 0., 1.])
    response = call(client)
    assert response.status, response.message
    first, faces, _ = read_mesh(directory / 'robot_1_mesh.ply')
    assert np.min(first[:, 2]) >= -1.e-9 and np.max(first[:, 2]) == pytest.approx(1.)
    assert area(first, faces) == pytest.approx(14.)


@pytest.mark.parametrize('job,scan', [('', 's'), ('../escape', 's'), ('j', '/tmp'), ('j', '..'), ('a/b', 's')])
def test_invalid_ids(service, job, scan):
    start, call, directory = service
    client, _ = start()
    response = call(client, job_id=job, scan_id=scan)
    assert not response.status and not response.mesh_ids
    assert not list(directory.glob('robot*'))


@pytest.mark.parametrize('case', ['missing', 'corrupt', 'symmetric', 'degenerate', 'ambiguous_side'])
def test_input_failure_preserves_previous_pair(service, case):
    start, call, directory = service
    points, triangles = box()
    if case == 'symmetric':
        points[:, 0] /= 2.
    if case == 'degenerate':
        points[1] = points[0]
    if case == 'ambiguous_side':
        points, _ = transform(points, np.pi/2, np.zeros(3))
    if case != 'missing':
        write_mesh(directory / 'mesh.ply', points, triangles)
    if case == 'corrupt':
        (directory / 'mesh.ply').write_text('not a mesh')
    for i in (1, 2):
        (directory / f'robot_{i}_mesh.ply').write_text(f'previous {i}')
    client, _ = start()
    response = call(client)
    assert not response.status and not response.mesh_ids and response.message
    for i in (1, 2):
        assert (directory / f'robot_{i}_mesh.ply').read_text() == f'previous {i}'
    assert not list(directory.glob('.mesh-segmentation-*'))


@pytest.mark.parametrize('case', ['input_symlink', 'scan_symlink', 'output_symlink', 'output_directory'])
def test_unsafe_paths(service, tmp_path, case):
    start, call, directory = service
    outside = tmp_path / 'outside'
    outside.mkdir()
    points, triangles = box()
    write_mesh(directory / 'mesh.ply', points, triangles)
    if case == 'input_symlink':
        (directory / 'mesh.ply').rename(outside / 'mesh.ply')
        (directory / 'mesh.ply').symlink_to(outside / 'mesh.ply')
    elif case == 'scan_symlink':
        (directory / 'mesh.ply').rename(outside / 'mesh.ply')
        directory.rmdir()
        directory.symlink_to(outside, target_is_directory=True)
    elif case == 'output_symlink':
        (outside / 'victim').write_text('untouched')
        (directory / 'robot_2_mesh.ply').symlink_to(outside / 'victim')
    else:
        (directory / 'robot_2_mesh.ply').mkdir()
    client, _ = start()
    response = call(client)
    assert not response.status and not response.mesh_ids
    assert not (directory / 'robot_1_mesh.ply').exists()
    if case == 'output_symlink':
        assert (outside / 'victim').read_text() == 'untouched'


@pytest.mark.parametrize('config', [
    {'up_direction': [0., 0., 0.]}, {'robot_1_side_direction': [0., 0., 1.]},
    {'minimum_axis_ratio': 1.0}, {'plane_tolerance': -1.}, {'input_filename': '../mesh.ply'},
    {'input_filename': 'robot_1_mesh.ply'}])
def test_invalid_startup_config(service, config):
    start, _, _ = service
    client, process = start(**config)
    assert process.wait(timeout=5) != 0
    assert not client.service_is_ready()
