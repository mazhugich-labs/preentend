"""Exercise the installed service and dynamically loaded CGAL algorithm."""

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

from preentend_perception.srv import ReconstructSurface
from test_fuse_point_clouds_service import write_pcd


CUBE = [(x, y, z) for x in (0., 1.) for y in (0., 1.) for z in (0., 1.)]


def read_mesh(path):
    with path.open('rb') as mesh:
        header = []
        while True:
            line = mesh.readline().decode('ascii').strip()
            assert line, 'Incomplete PLY header'
            header.append(line)
            if line == 'end_header':
                break
        assert header[:2] == ['ply', 'format binary_little_endian 1.0']
        vertices = int(next(line.split()[-1] for line in header if line.startswith('element vertex ')))
        faces = int(next(line.split()[-1] for line in header if line.startswith('element face ')))
        points = np.frombuffer(mesh.read(vertices * 24), dtype='<f8').reshape(-1, 3)
        dtype = np.dtype([('count', 'u1'), ('indices', '<u4', (3,))])
        triangles = np.frombuffer(mesh.read(faces * 13), dtype=dtype)
        assert not mesh.read()
    assert len(points) == vertices and len(triangles) == faces
    assert np.all(triangles['count'] == 3)
    return points, triangles['indices'], header


@pytest.fixture
def reconstruction(tmp_path):
    rclpy.init()
    node = rclpy.create_node(f'reconstruction_test_{os.getpid()}')
    processes = []
    jobs = tmp_path / 'jobs'
    directory = jobs / 'job_1' / 'scan_1'

    def start(**overrides):
        suffix = f'{os.getpid()}_{time.monotonic_ns()}'
        service = f'/reconstruct_{suffix}'
        parameters = {
            'jobs_folder': str(jobs),
            'algorithm_plugin': 'preentend_perception/CgalAlphaWrapping',
            'algorithm.alpha': .6, 'algorithm.offset': .05,
            **overrides,
        }
        config = tmp_path / f'{suffix}.yaml'
        config.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
        binary = (Path(get_package_prefix('preentend_perception')) / 'lib' /
                  'preentend_perception' / 'reconstruct_surface_service')
        process = subprocess.Popen([
            str(binary), '--ros-args', '--params-file', str(config),
            '-r', f'reconstruct_surface:={service}',
        ], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        processes.append(process)
        client = node.create_client(ReconstructSurface, service)
        deadline = time.monotonic() + 10
        while not client.service_is_ready() and time.monotonic() < deadline:
            if process.poll() is not None:
                break
            rclpy.spin_once(node, timeout_sec=.02)
        return client, process

    def call(client, timeout_sec=30, **changes):
        assert client.service_is_ready()
        future = client.call_async(ReconstructSurface.Request(
            **{'job_id': 'job_1', 'scan_id': 'scan_1', **changes}))
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_sec)
        assert future.done(), 'Reconstruction did not finish'
        return future.result()

    yield start, call, directory
    for process in reversed(processes):
        running = process.poll() is None
        if running:
            process.send_signal(signal.SIGINT)
        try:
            output, _ = process.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            output, _ = process.communicate()
            pytest.fail(f'Reconstruction service did not stop:\n{output}')
        if running:
            assert process.returncode == 0, output
    node.destroy_node()
    rclpy.shutdown()


def test_alpha_wrapping_produces_closed_triangle_mesh(reconstruction):
    start, call, directory = reconstruction
    write_pcd(directory / 'fused.pcd', CUBE)
    original = (directory / 'fused.pcd').read_bytes()
    client, _ = start()
    response = call(client)
    assert response.status, response.message
    assert response.mesh_id == 'job_1/scan_1/mesh'
    assert 'CgalAlphaWrapping' in response.message and 'triangles' in response.message
    points, triangles, header = read_mesh(directory / 'mesh.ply')
    assert len(points) >= 4 and len(triangles) >= 4
    assert np.all(np.isfinite(points)) and np.all(triangles < len(points))
    assert 'comment frame_id: base_link' in header
    assert np.all(points.min(axis=0) < 0.) and np.all(points.max(axis=0) > 1.)
    edges = Counter()
    for triangle in triangles:
        assert len(set(triangle)) == 3
        for i in range(3):
            edges[tuple(sorted((int(triangle[i]), int(triangle[(i+1) % 3]))))] += 1
    assert set(edges.values()) == {2}, 'Closed triangle mesh must have two faces at every edge'
    assert (directory / 'fused.pcd').read_bytes() == original
    assert not list(directory.glob('.mesh-*'))


@pytest.mark.parametrize('encoding', ['binary', 'ascii', 'binary_compressed'])
def test_float64_nonfinite_filtering_and_pcd_formats(reconstruction, encoding):
    start, call, directory = reconstruction
    dtype = np.dtype([(name, '<f8') for name in ('x', 'y', 'z')])
    write_pcd(directory / 'fused.pcd', CUBE + [(float('nan'), 0., 0.)], dtype, encoding=encoding)
    client, _ = start()
    response = call(client)
    assert response.status, response.message
    assert '8 finite points' in response.message
    assert len(read_mesh(directory / 'mesh.ply')[1]) > 0


def test_can_wrap_planar_points(reconstruction):
    start, call, directory = reconstruction
    write_pcd(directory / 'fused.pcd', [(0., 0., 0.), (1., 0., 0.), (0., 1., 0.), (1., 1., 0.)])
    client, _ = start()
    response = call(client)
    assert response.status, response.message
    assert len(read_mesh(directory / 'mesh.ply')[1]) > 0


def test_rerun_uses_new_fused_cloud_and_replaces_mesh(reconstruction):
    start, call, directory = reconstruction
    write_pcd(directory / 'fused.pcd', CUBE)
    client, _ = start()
    assert call(client).status
    old_points, _, _ = read_mesh(directory / 'mesh.ply')
    write_pcd(directory / 'fused.pcd', [(x+10, y, z) for x, y, z in CUBE])
    response = call(client)
    assert response.status, response.message
    new_points, _, _ = read_mesh(directory / 'mesh.ply')
    assert new_points[:, 0].min() > old_points[:, 0].max()


@pytest.mark.parametrize('kind', ['missing', 'corrupt', 'empty', 'nonfinite', 'too_few', 'duplicates',
                                  'missing_xyz', 'symlink'])
def test_errors_preserve_previous_mesh(reconstruction, tmp_path, kind):
    start, call, directory = reconstruction
    directory.mkdir(parents=True)
    original = b'previous mesh'
    (directory / 'mesh.ply').write_bytes(original)
    if kind == 'corrupt':
        (directory / 'fused.pcd').write_text('invalid PCD')
    elif kind == 'empty':
        write_pcd(directory / 'fused.pcd', [])
    elif kind == 'nonfinite':
        write_pcd(directory / 'fused.pcd', [(float('nan'), 0., 0.)])
    elif kind == 'too_few':
        write_pcd(directory / 'fused.pcd', CUBE[:3])
    elif kind == 'duplicates':
        write_pcd(directory / 'fused.pcd', [CUBE[0]] * 10)
    elif kind == 'missing_xyz':
        write_pcd(directory / 'fused.pcd', [(1.,)], np.dtype([('intensity', '<f4')]))
    elif kind == 'symlink':
        outside = tmp_path / 'outside.pcd'
        write_pcd(outside, CUBE)
        (directory / 'fused.pcd').symlink_to(outside)
    client, _ = start()
    response = call(client)
    assert not response.status and response.message and not response.mesh_id
    assert (directory / 'mesh.ply').read_bytes() == original
    assert not list(directory.glob('.mesh-*'))


@pytest.mark.parametrize('field,value', [('job_id', '..'), ('scan_id', ''),
                                        ('scan_id', '../scan'), ('job_id', '/absolute')])
def test_invalid_identifiers(reconstruction, field, value):
    start, call, directory = reconstruction
    client, _ = start()
    response = call(client, **{field: value})
    assert not response.status and not response.mesh_id and not directory.exists()


@pytest.mark.parametrize('parameters', [
    {'algorithm_plugin': 'missing_package/MissingAlgorithm'},
    {'algorithm.alpha': 0.}, {'algorithm.alpha': -1.}, {'algorithm.alpha': float('nan')},
    {'algorithm.offset': 0.}, {'algorithm.offset': float('inf')},
])
def test_bad_plugin_or_configuration_fails_at_startup(reconstruction, parameters):
    start, _, _ = reconstruction
    _, process = start(**parameters)
    assert process.wait(timeout=5) != 0
    output = process.communicate()[0]
    if 'algorithm_plugin' in parameters:
        assert 'missing_package/MissingAlgorithm' in output
    else:
        assert 'positive finite' in output
