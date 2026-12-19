"""Verify service behavior and signed distances in the saved OpenVDB file."""

import json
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

from preentend_perception.srv import MeshToSdf


CUBE = np.array([(0., 0., 0.), (1., 0., 0.), (1., 1., 0.), (0., 1., 0.),
                 (0., 0., 1.), (1., 0., 1.), (1., 1., 1.), (0., 1., 1.)])
TRIANGLES = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
             (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5),
             (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]


def write_mesh(path, vertices=CUBE, triangles=TRIANGLES, encoding='binary_little_endian', frame='base_link'):
    header = f'ply\nformat {encoding} 1.0\n'
    if frame:
        header += f'comment frame_id: {frame}\n'
    header += (f'element vertex {len(vertices)}\nproperty double x\nproperty double y\n'
               f'property double z\nelement face {len(triangles)}\n'
               'property list uchar uint vertex_indices\nend_header\n')
    if encoding == 'ascii':
        data = (''.join(' '.join(map(str, v)) + '\n' for v in vertices) +
                ''.join(f'{len(t)} ' + ' '.join(map(str, t)) + '\n' for t in triangles)).encode()
    else:
        endian = '<' if encoding == 'binary_little_endian' else '>'
        data = b''.join(struct.pack(endian + 'ddd', *v) for v in vertices)
        data += b''.join(struct.pack(endian + 'B' + 'I'*len(t), len(t), *t) for t in triangles)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(header.encode() + data)


def read_sdf(path, samples=()):
    reader = os.environ['SDF_TEST_READER']
    result = subprocess.run([reader, str(path), *(str(value) for p in samples for value in p)],
                            capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stderr
    return json.loads(result.stdout)


@pytest.fixture
def sdf(tmp_path):
    rclpy.init()
    node = rclpy.create_node(f'sdf_test_{os.getpid()}')
    jobs = tmp_path / 'jobs'
    directory = jobs / 'job_1' / 'scan_1'
    processes = []

    def start(**overrides):
        suffix = f'{os.getpid()}_{time.monotonic_ns()}'
        endpoint = f'/sdf_{suffix}'
        config = tmp_path / f'{suffix}.yaml'
        parameters = {'jobs_folder': str(jobs), 'voxel_size': .1,
                      'exterior_band_width': 3., 'interior_band_width': 3., **overrides}
        config.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
        binary = (Path(get_package_prefix('preentend_perception')) / 'lib' /
                  'preentend_perception' / 'mesh_to_sdf_service')
        process = subprocess.Popen([str(binary), '--ros-args', '--params-file', str(config),
                                    '-r', f'__node:=sdf_{suffix}_node', '-r', f'mesh_to_sdf:={endpoint}'],
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        processes.append(process)
        client = node.create_client(MeshToSdf, endpoint)
        deadline = time.monotonic() + 10
        while not client.service_is_ready() and time.monotonic() < deadline:
            if process.poll() is not None:
                break
            rclpy.spin_once(node, timeout_sec=.02)
        return client, process

    def call(client, **changes):
        assert client.service_is_ready()
        future = client.call_async(MeshToSdf.Request(**{'job_id': 'job_1', 'scan_id': 'scan_1', **changes}))
        rclpy.spin_until_future_complete(node, future, timeout_sec=20)
        assert future.done(), 'Mesh-to-SDF request did not complete'
        return future.result()

    def update(client, **values):
        remote = AsyncParameterClient(node, client.srv_name + '_node')
        assert remote.wait_for_services(timeout_sec=5)
        future = remote.set_parameters_atomically([Parameter(key, value=value) for key, value in values.items()])
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        assert future.done()
        return future.result().result

    yield start, call, update, directory
    for process in reversed(processes):
        running = process.poll() is None
        if running:
            process.send_signal(signal.SIGINT)
        try:
            output, _ = process.communicate(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            output, _ = process.communicate()
            pytest.fail(f'Mesh-to-SDF service did not shut down:\n{output}')
        if running:
            assert process.returncode == 0, output
    node.destroy_node()
    rclpy.shutdown()


@pytest.mark.parametrize('encoding', ['binary_little_endian', 'binary_big_endian', 'ascii'])
def test_saves_world_space_signed_distances_and_metadata(sdf, encoding):
    start, call, _, directory = sdf
    write_mesh(directory / 'mesh.ply', encoding=encoding)
    original = (directory / 'mesh.ply').read_bytes()
    client, _ = start()
    response = call(client)
    assert response.status, response.message
    assert response.sdf_id == 'job_1/scan_1/sdf' and 'active SDF voxels' in response.message
    info = read_sdf(directory / 'sdf.vdb', [(.5, .5, .5), (.9, .5, .5), (1., .5, .5),
                                          (1.1, .5, .5), (2., .5, .5)])
    assert info['name'] == 'sdf' and info['level_set'] and info['active_voxels'] > 0
    np.testing.assert_allclose(info['voxel_size'], [.1]*3)
    np.testing.assert_allclose(info['origin'], [.5]*3)
    np.testing.assert_allclose(info['samples'], [-.3, -.1, 0., .1, .3], atol=.012)
    assert info['background'] == pytest.approx(.3)
    assert info['frame_id'] == 'base_link' and info['source_mesh'] == 'job_1/scan_1/mesh'
    assert info['distance_units'] == 'metres' and info['sign_convention'] == 'negative_inside'
    assert (directory / 'mesh.ply').read_bytes() == original
    assert not list(directory.glob('.sdf-*'))


def test_live_resolution_and_asymmetric_band_updates(sdf):
    start, call, update, directory = sdf
    write_mesh(directory / 'mesh.ply')
    client, _ = start(voxel_size=.2)
    assert call(client).status
    coarse = read_sdf(directory / 'sdf.vdb')
    assert update(client, voxel_size=.1, exterior_band_width=4., interior_band_width=2.).successful
    assert call(client).status
    fine = read_sdf(directory / 'sdf.vdb', [(.5, .5, .5), (2., .5, .5)])
    np.testing.assert_allclose(fine['voxel_size'], [.1]*3)
    np.testing.assert_allclose(fine['samples'], [-.2, .4], atol=.012)
    assert fine['active_voxels'] > coarse['active_voxels']
    assert fine['interior_band_width'] == 2. and fine['exterior_band_width'] == 4.
    assert not update(client, voxel_size=.2, interior_band_width=0.).successful
    assert not update(client, voxel_size=float('nan')).successful
    assert not update(client, jobs_folder=str(directory)).successful
    assert call(client).status
    np.testing.assert_allclose(read_sdf(directory / 'sdf.vdb')['voxel_size'], [.1]*3)


@pytest.mark.parametrize('reverse_winding', [False, True])
def test_translated_mesh_and_optional_frame(sdf, reverse_winding):
    start, call, _, directory = sdf
    origin = np.array([1000000., -2000000., 3000000.])
    triangles = [tuple(reversed(t)) for t in TRIANGLES] if reverse_winding else TRIANGLES
    write_mesh(directory / 'mesh.ply', CUBE * .1 + origin, triangles, frame='')
    client, _ = start(voxel_size=.01)
    response = call(client)
    assert response.status, response.message
    info = read_sdf(directory / 'sdf.vdb', [origin + [.05]*3, origin + [.11, .05, .05]])
    assert info['frame_id'] == ''
    np.testing.assert_allclose(info['origin'], origin + .05)
    np.testing.assert_allclose(info['samples'], [-.03, .01], atol=.0012)


def test_rerun_reloads_mesh_and_replaces_sdf(sdf):
    start, call, _, directory = sdf
    write_mesh(directory / 'mesh.ply')
    client, _ = start()
    assert call(client).status
    write_mesh(directory / 'mesh.ply', CUBE + [3., 0., 0.])
    response = call(client)
    assert response.status, response.message
    info = read_sdf(directory / 'sdf.vdb', [(.5, .5, .5), (3.5, .5, .5)])
    np.testing.assert_allclose(info['samples'], [.3, -.3], atol=.012)
    assert not list(directory.glob('.sdf-*'))


@pytest.mark.parametrize('kind', ['missing', 'corrupt', 'empty', 'open', 'degenerate',
                                  'nonfinite', 'bad_indices', 'input_symlink', 'scan_symlink', 'range'])
def test_errors_preserve_existing_sdf(sdf, tmp_path, kind):
    start, call, _, directory = sdf
    directory.mkdir(parents=True)
    previous = b'previous sdf'
    (directory / 'sdf.vdb').write_bytes(previous)
    options = {}
    if kind == 'corrupt':
        (directory / 'mesh.ply').write_text('invalid PLY')
    elif kind == 'empty':
        write_mesh(directory / 'mesh.ply', [], [])
    elif kind == 'open':
        write_mesh(directory / 'mesh.ply', triangles=TRIANGLES[:-1])
    elif kind in ('degenerate', 'nonfinite'):
        vertices = CUBE.copy()
        vertices[0] = vertices[1] if kind == 'degenerate' else [float('nan'), 0., 0.]
        write_mesh(directory / 'mesh.ply', vertices)
    elif kind == 'bad_indices':
        write_mesh(directory / 'mesh.ply', triangles=TRIANGLES[:-1] + [(0, 1, 99)])
    elif kind == 'input_symlink':
        outside = tmp_path / 'outside.ply'
        write_mesh(outside)
        (directory / 'mesh.ply').symlink_to(outside)
    elif kind == 'scan_symlink':
        moved = tmp_path / 'outside'
        directory.rename(moved)
        directory.symlink_to(moved, target_is_directory=True)
        write_mesh(moved / 'mesh.ply')
    elif kind == 'range':
        write_mesh(directory / 'mesh.ply')
        options['voxel_size'] = 1e-12
    client, _ = start(**options)
    response = call(client)
    assert not response.status and response.message and not response.sdf_id
    assert (directory / 'sdf.vdb').read_bytes() == previous
    assert not list(directory.glob('.sdf-*'))


def test_failed_output_rename_cleans_up_temporary_file(sdf):
    start, call, _, directory = sdf
    write_mesh(directory / 'mesh.ply')
    (directory / 'sdf.vdb').mkdir()
    client, _ = start()
    response = call(client)
    assert not response.status and not response.sdf_id
    assert (directory / 'sdf.vdb').is_dir()
    assert not list(directory.glob('.sdf-*'))


@pytest.mark.parametrize('field,value', [('job_id', '..'), ('scan_id', '../escape'),
                                        ('scan_id', ''), ('job_id', '/absolute')])
def test_invalid_identifiers(sdf, field, value):
    start, call, _, directory = sdf
    client, _ = start()
    response = call(client, **{field: value})
    assert not response.status and response.message and not response.sdf_id and not directory.exists()


@pytest.mark.parametrize('options', [
    {'voxel_size': 0.}, {'voxel_size': -1.}, {'voxel_size': float('nan')},
    {'voxel_size': 1e100}, {'exterior_band_width': .5}, {'interior_band_width': float('inf')},
])
def test_invalid_parameters_rejected_at_startup(sdf, options):
    start, _, _, _ = sdf
    _, process = start(**options)
    assert process.wait(timeout=5) != 0
    output = process.communicate()[0]
    assert next(iter(options)) in output
