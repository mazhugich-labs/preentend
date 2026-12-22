"""Check scan fusion through the installed service and independent PCD data."""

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

from preentend_perception.srv import FusePointClouds
from test_capture_point_clouds_service import read_pcd


XYZ = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4')])
ATTRIBUTES = np.dtype(XYZ.descr + [('rgb', '<u4'), ('intensity', '<u2'),
                                  ('descriptor', '<f4', (2,))])


def write_pcd(path, points, dtype=XYZ, frame='base_link', encoding='binary'):
    points = np.array(points, dtype=dtype)
    sizes, types, counts = [], [], []
    for name in dtype.names:
        field = dtype[name]
        base, shape = field.subdtype or (field, ())
        sizes.append(str(base.itemsize))
        types.append(dict(f='F', u='U', i='I')[base.kind])
        counts.append(str(int(np.prod(shape)) if shape else 1))
    header = (f'# frame_id: {frame}\n' if frame else '') + (
        'VERSION 0.7\n'
        f'FIELDS {" ".join(dtype.names)}\nSIZE {" ".join(sizes)}\n'
        f'TYPE {" ".join(types)}\nCOUNT {" ".join(counts)}\n'
        f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
        f'POINTS {len(points)}\nDATA {encoding}\n')
    if encoding == 'ascii':
        data = ''.join(' '.join(str(float(point[name])) for name in dtype.names) + '\n'
                       for point in points).encode()
    elif encoding == 'binary_compressed':
        # Valid LZF literal blocks; PCD compression stores fields as SoA.
        raw = b''.join(points[name].tobytes() for name in dtype.names)
        compressed = b''.join(bytes([len(raw[i:i+32]) - 1]) + raw[i:i+32]
                              for i in range(0, len(raw), 32))
        data = struct.pack('<II', len(compressed), len(raw)) + compressed
    else:
        data = points.tobytes()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(header.encode() + data)


@pytest.fixture
def fusion(tmp_path):
    rclpy.init()
    node = rclpy.create_node(f'fusion_test_{os.getpid()}')
    processes = []
    jobs = tmp_path / 'jobs'
    directory = jobs / 'job_1' / 'scan_1'

    def start(**overrides):
        suffix = f'{os.getpid()}_{time.monotonic_ns()}'
        service = f'/fusion_{suffix}'
        config = tmp_path / f'{suffix}.yaml'
        parameters = {'jobs_folder': str(jobs), 'leaf_size': 1.0, **overrides}
        config.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
        binary = (Path(get_package_prefix('preentend_perception')) / 'lib' /
                  'preentend_perception' / 'fuse_point_clouds_service')
        process = subprocess.Popen([
            str(binary), '--ros-args', '--params-file', str(config),
            '-r', f'__node:=fusion_{suffix}_node',
            '-r', f'fuse_point_clouds:={service}',
        ], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        processes.append(process)
        client = node.create_client(FusePointClouds, service)
        deadline = time.monotonic() + 10
        while not client.service_is_ready() and time.monotonic() < deadline:
            if process.poll() is not None:
                break
            rclpy.spin_once(node, timeout_sec=0.02)
        return client, process

    def call(client, **changes):
        assert client.service_is_ready()
        future = client.call_async(FusePointClouds.Request(
            **{'job_id': 'job_1', 'scan_id': 'scan_1', **changes}))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        assert future.done()
        return future.result()

    yield start, call, directory
    for process in reversed(processes):
        running = process.poll() is None
        if running:
            process.send_signal(signal.SIGINT)
        output, _ = process.communicate(timeout=5)
        if running:
            assert process.returncode == 0, output
    node.destroy_node()
    rclpy.shutdown()


@pytest.fixture
def update_leaf_size(fusion):
    node = rclpy.create_node(f'fusion_parameter_test_{os.getpid()}')

    def update(client, value):
        remote = AsyncParameterClient(node, client.srv_name + '_node')
        assert remote.wait_for_services(timeout_sec=5)
        future = remote.set_parameters([Parameter('leaf_size', value=value)])
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        assert future.done()
        return future.result().results[0]

    yield update
    node.destroy_node()


def test_live_leaf_size_changes_next_fusion_on_same_node(fusion, update_leaf_size):
    start, call, directory = fusion
    write_pcd(directory / 'points.pcd', [(.1, 0., 0.), (.2, 0., 0.), (.8, 0., 0.)])
    client, _ = start(leaf_size=1.)
    assert call(client).status
    assert len(read_pcd(directory / 'fused.pcd')[1]) == 1

    for leaf_size, count in [(.05, 3), (1., 1)]:
        result = update_leaf_size(client, leaf_size)
        assert result.successful, result.reason
        response = call(client)
        assert response.status, response.message
        assert len(read_pcd(directory / 'fused.pcd')[1]) == count
        assert f'leaf_size={leaf_size:.6f} m' in response.message


@pytest.mark.parametrize('value', [0., -1., float('nan'), float('inf'), 'invalid', 1])
def test_invalid_live_leaf_size_preserves_previous_value(fusion, update_leaf_size, value):
    start, call, directory = fusion
    write_pcd(directory / 'points.pcd', [(.1, 0., 0.), (.2, 0., 0.)])
    client, _ = start(leaf_size=1.)
    assert update_leaf_size(client, .05).successful
    result = update_leaf_size(client, value)
    assert not result.successful and 'leaf_size' in result.reason
    response = call(client)
    assert response.status, response.message
    assert 'leaf_size=0.050000 m' in response.message
    assert len(read_pcd(directory / 'fused.pcd')[1]) == 2


def test_fuses_all_captures_centroids_colors_and_attributes(fusion):
    start, call, directory = fusion
    write_pcd(directory / 'capture_1_robot_1.pcd',
              [(0.1, 0.2, 0.3, 0xff0000, 10, [2, 4])], ATTRIBUTES)
    write_pcd(directory / 'capture_2_robot_2.pcd',
              [(0.3, 0.4, 0.5, 0x0000ff, 30, [6, 8]),
               (2.1, 0.2, 0.3, 0x00ff00, 50, [10, 12])], ATTRIBUTES)
    original = {p.name: p.read_bytes() for p in directory.iterdir()}
    client, _ = start()
    response = call(client)
    assert response.status, response.message
    assert response.cloud_id == 'job_1/scan_1/fused'
    assert '2 files' in response.message and '3 input points -> 2 voxels' in response.message
    metadata, points, header = read_pcd(directory / 'fused.pcd')
    assert metadata['HEIGHT'] == ['1'] and '# frame_id: base_link' in header
    np.testing.assert_allclose([points[name][0] for name in ('x', 'y', 'z')], [.2, .3, .4])
    assert points['rgb'].tolist() == [0x7f007f, 0x00ff00]
    assert points['intensity'].tolist() == [20, 50]
    np.testing.assert_allclose(points['descriptor'], [[4, 6], [10, 12]])
    for name, data in original.items():
        assert (directory / name).read_bytes() == data


def test_rerun_excludes_previous_output_and_replaces_it(fusion):
    start, call, directory = fusion
    write_pcd(directory / 'capture_1_robot_1.pcd', [(0.1, 0., 0.)])
    client, _ = start()
    assert call(client).status
    write_pcd(directory / 'capture_2_robot_1.pcd', [(0.3, 0., 0.)])
    response = call(client)
    assert response.status, response.message
    assert '2 files' in response.message and '2 input points' in response.message
    _, points, _ = read_pcd(directory / 'fused.pcd')
    assert points['x'][0] == pytest.approx(.2)
    assert not list(directory.glob('.fused-*'))


def test_packed_float_rgb_from_camera(fusion):
    start, call, directory = fusion
    dtype = np.dtype(XYZ.descr + [('rgb', '<f4')])
    red = struct.unpack('<f', struct.pack('<I', 0xff0000))[0]
    blue = struct.unpack('<f', struct.pack('<I', 0x0000ff))[0]
    write_pcd(directory / 'capture_1_robot_1.pcd', [(0.1, 0., 0., red), (.3, 0., 0., blue)], dtype)
    client, _ = start()
    response = call(client)
    assert response.status, response.message
    _, points, _ = read_pcd(directory / 'fused.pcd')
    assert points['rgb'].view('<u4')[0] == 0x7f007f


def test_leaf_size_controls_voxels_and_negative_boundaries(fusion):
    start, call, directory = fusion
    write_pcd(directory / 'points.pcd', [(-.1, 0., 0.), (.1, 0., 0.), (.2, 0., 0.)])
    coarse, _ = start(leaf_size=1.0)
    assert call(coarse).status
    _, points, _ = read_pcd(directory / 'fused.pcd')
    np.testing.assert_allclose(points['x'], [-.1, .15])
    fine, _ = start(leaf_size=.05)
    assert call(fine).status
    _, points, _ = read_pcd(directory / 'fused.pcd')
    assert len(points) == 3


@pytest.mark.parametrize('encoding', ['binary', 'ascii', 'binary_compressed'])
def test_pcd_encodings_and_float64_xyz(fusion, encoding):
    start, call, directory = fusion
    dtype = np.dtype([(name, '<f8') for name in ('x', 'y', 'z')])
    write_pcd(directory / 'points.pcd', [(0.1, .2, .3), (.3, .4, .5)], dtype, encoding=encoding)
    client, _ = start()
    response = call(client)
    assert response.status, response.message
    _, points, _ = read_pcd(directory / 'fused.pcd')
    assert points.dtype['x'].itemsize == 8
    np.testing.assert_allclose([points[name][0] for name in ('x', 'y', 'z')], [.2, .3, .4])


def test_omits_nonfinite_xyz_even_when_other_fields_are_present(fusion):
    start, call, directory = fusion
    write_pcd(directory / 'points.pcd', [(float('nan'), 0., 0.), (0.1, 0., 0.),
                                        (float('inf'), 0., 0.)])
    client, _ = start()
    response = call(client)
    assert response.status, response.message
    _, points, _ = read_pcd(directory / 'fused.pcd')
    assert len(points) == 1 and points['x'][0] == pytest.approx(.1)


@pytest.mark.parametrize('kind', ['missing', 'empty', 'only_output', 'all_nonfinite', 'corrupt',
                                  'schema', 'frame', 'missing_xyz'])
def test_errors_preserve_existing_output(fusion, kind):
    start, call, directory = fusion
    if kind != 'missing':
        directory.mkdir(parents=True)
    previous = b'previous fused result'
    if kind not in ('missing', 'empty'):
        (directory / 'fused.pcd').write_bytes(previous)
    if kind == 'all_nonfinite':
        write_pcd(directory / 'points.pcd', [(float('nan'), 0., 0.)])
    elif kind == 'corrupt':
        (directory / 'points.pcd').write_text('invalid PCD')
    elif kind in ('schema', 'frame', 'missing_xyz'):
        write_pcd(directory / 'first.pcd', [(0.1, 0., 0.)])
        if kind == 'schema':
            dtype = np.dtype(XYZ.descr + [('intensity', '<f4')])
            write_pcd(directory / 'second.pcd', [(0.1, 0., 0., 42.)], dtype)
        elif kind == 'frame':
            write_pcd(directory / 'second.pcd', [(0.1, 0., 0.)], frame='camera')
        else:
            write_pcd(directory / 'second.pcd', [(42.,)], np.dtype([('intensity', '<f4')]))
    client, _ = start()
    response = call(client)
    assert not response.status and response.message and not response.cloud_id
    if (directory / 'fused.pcd').exists():
        assert (directory / 'fused.pcd').read_bytes() == previous
    if directory.exists():
        assert not list(directory.glob('.fused-*'))


@pytest.mark.parametrize('field,value', [('job_id', '../escape'), ('scan_id', '/absolute'),
                                        ('scan_id', ''), ('job_id', '..')])
def test_rejects_invalid_identifiers(fusion, field, value):
    start, call, directory = fusion
    client, _ = start()
    response = call(client, **{field: value})
    assert not response.status and not response.cloud_id
    assert not directory.exists()


@pytest.mark.parametrize('leaf_size', [0., -1., float('nan'), float('inf')])
def test_invalid_leaf_size_rejected_at_startup(fusion, leaf_size):
    start, _, _ = fusion
    _, process = start(leaf_size=leaf_size)
    assert process.wait(timeout=5) != 0
    assert 'leaf_size' in process.communicate()[0]
