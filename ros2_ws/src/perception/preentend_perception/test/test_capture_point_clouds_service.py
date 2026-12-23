"""Exercise the installed capture service, including saved PCD binary data."""

import copy
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
import numpy as np
import pytest
import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
import yaml

from preentend_perception.srv import CapturePointClouds


def spin_until(node, predicate, timeout=5):
    deadline = time.monotonic() + timeout
    while not predicate() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    assert predicate(), 'Timed out waiting for test condition'


@pytest.fixture
def capture(tmp_path):
    rclpy.init()
    node = rclpy.create_node(f'capture_test_{os.getpid()}')
    processes = []

    def start(**overrides):
        suffix = f'{os.getpid()}_{time.monotonic_ns()}'
        topics = [f'/capture_{suffix}/robot_{i}' for i in (1, 2)]
        service = f'/capture_{suffix}/capture'
        jobs = tmp_path / f'jobs_{suffix}'
        parameters = {
            'use_sim_time': False, 'jobs_folder': str(jobs), 'target_frame': 'target',
            'cloud_topics': topics, 'capture_timeout': 0.8, 'transform_timeout': 0.25,
            **overrides,
        }
        config = tmp_path / f'params_{suffix}.yaml'
        config.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
        binary = (Path(get_package_prefix('preentend_perception')) / 'lib' /
                  'preentend_perception' / 'capture_point_clouds_service')
        process = subprocess.Popen([
            str(binary), '--ros-args', '--params-file', str(config),
            '-r', f'capture_point_clouds:={service}',
        ], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        processes.append(process)
        publishers = [node.create_publisher(PointCloud2, topic, qos_profile_sensor_data)
                      for topic in topics]
        client = node.create_client(CapturePointClouds, service)
        spin_until(node, lambda: client.service_is_ready() or process.poll() is not None, 10)
        assert process.poll() is None, process.communicate()[0]
        spin_until(node, lambda: all(pub.get_subscription_count() for pub in publishers))
        return node, client, publishers, jobs, process

    yield start
    for process in processes:
        was_running = process.poll() is None
        if was_running:
            process.send_signal(signal.SIGINT)
        try:
            output, _ = process.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            output, _ = process.communicate()
            pytest.fail(f'Capture service did not stop cleanly:\n{output}')
        if was_running:
            assert process.returncode == 0, output
    node.destroy_node()
    rclpy.shutdown()


def request(**changes):
    return CapturePointClouds.Request(
        **{'job_id': 'job_1', 'scan_id': 'scan_1', 'capture_id': 'capture_1', **changes})


def cloud(node, frame='target', xyz=(1., 2., 3.), stamp=None):
    fields = [PointField(name=name, offset=offset, datatype=datatype, count=1)
              for name, offset, datatype in (
                  ('x', 0, PointField.FLOAT32), ('y', 4, PointField.FLOAT32),
                  ('z', 8, PointField.FLOAT32), ('rgb', 12, PointField.UINT32),
                  ('intensity', 16, PointField.UINT16))]
    return point_cloud2.create_cloud(
        Header(frame_id=frame, stamp=stamp or node.get_clock().now().to_msg()),
        fields, [(*xyz, 0x112233, 42)])


def send_fresh(node, client, publishers, req=None, frames=('target', 'target'), customize=None,
               before_publish=None):
    future = client.call_async(req or request())
    # Allow the service to begin before producing freshly timestamped samples.
    deadline = time.monotonic() + 0.12
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    if before_publish:
        before_publish()
    deadline = time.monotonic() + 5
    while not future.done() and time.monotonic() < deadline:
        for i, publisher in enumerate(publishers):
            message = cloud(node, frame=frames[i])
            if customize:
                customize(i, message)
            publisher.publish(message)
        rclpy.spin_once(node, timeout_sec=0.03)
    assert future.done()
    return future.result()


def read_pcd(path):
    header, data = path.read_bytes().split(b'DATA binary\n', 1)
    metadata = {}
    for line in header.decode('ascii').splitlines():
        if not line.startswith('#'):
            key, *values = line.split()
            metadata[key] = values
    dtype = np.dtype([
        (name, f'<{dict(F="f", I="i", U="u")[kind]}{size}', (int(count),))
        if int(count) != 1 else
        (name, f'<{dict(F="f", I="i", U="u")[kind]}{size}')
        for name, size, kind, count in zip(
            metadata['FIELDS'], metadata['SIZE'], metadata['TYPE'], metadata['COUNT'])])
    assert len(data) == int(metadata['POINTS'][0]) * dtype.itemsize
    return metadata, np.frombuffer(data, dtype=dtype), header.decode('ascii')


def scan_path(jobs):
    return jobs / 'job_1' / 'scan_1'


def test_saves_both_ids_fields_and_target_frame(capture):
    node, client, publishers, jobs, _ = capture()
    response = send_fresh(node, client, publishers)
    assert response.status, response.message
    assert list(response.cloud_ids) == [f'job_1/scan_1/capture_1_robot_{i}' for i in (1, 2)]
    for identifier in response.cloud_ids:
        metadata, points, header = read_pcd(jobs / f'{identifier}.pcd')
        assert metadata['WIDTH'] == ['1'] and metadata['HEIGHT'] == ['1']
        assert '# frame_id: target' in header and '# stamp:' in header
        assert [points[name][0] for name in ('x', 'y', 'z')] == [1, 2, 3]
        assert points['rgb'][0] == 0x112233 and points['intensity'][0] == 42


def test_rejects_stale_cached_or_unstamped_clouds(capture):
    node, client, publishers, jobs, _ = capture(capture_timeout=0.5)
    stale = cloud(node)
    for pub in publishers:
        pub.publish(stale)
    future = client.call_async(request())
    deadline = time.monotonic() + 3
    while not future.done() and time.monotonic() < deadline:
        for pub in publishers:
            pub.publish(stale)
        rclpy.spin_once(node, timeout_sec=0.02)
    assert future.done()
    assert not future.result().status and 'fresh clouds' in future.result().message
    assert not future.result().cloud_ids and not scan_path(jobs).exists()
    stale.header.stamp.sec = stale.header.stamp.nanosec = 0
    response = send_fresh(node, client, publishers,
                          customize=lambda _, message: setattr(message, 'header', stale.header))
    assert not response.status and not response.cloud_ids


def test_missing_camera_timeout_does_not_reuse_previous_capture(capture):
    node, client, publishers, jobs, _ = capture()
    assert send_fresh(node, client, publishers).status
    response = send_fresh(node, client, publishers[:1], request(capture_id='capture_2'))
    assert not response.status and 'robot_2' in response.message
    assert not response.cloud_ids
    assert not list(scan_path(jobs).glob('capture_2_robot_*.pcd'))


def test_timestamped_tf_rotates_translates_and_preserves_normals(capture):
    node, client, publishers, jobs, _ = capture(capture_timeout=2.0)
    static = StaticTransformBroadcaster(node)
    dynamic = TransformBroadcaster(node)
    first = TransformStamped()
    first.header.frame_id, first.child_frame_id = 'target', 'camera_1'
    first.transform.translation.x = 10.
    first.transform.rotation.z = math.sin(math.pi / 4)
    first.transform.rotation.w = math.cos(math.pi / 4)
    static.sendTransform(first)
    frames = ('camera_1', 'camera_2')
    stamps = []
    capture_stamp = None

    def at_timestamp(i, message):
        nonlocal capture_stamp
        if capture_stamp is None:
            # Synthetic future time keeps this fixed sample newer than the
            # service callback even if initial DDS request delivery is delayed.
            capture_stamp = (node.get_clock().now() + Duration(seconds=5)).to_msg()
        # Repeat the same exact sample/transform timestamps. Changing them on
        # each publication permits valid interpolation before the newest TF
        # arrives, which makes the expected coordinates depend on scheduling.
        message.header.stamp = copy.deepcopy(capture_stamp)
        fields = [PointField(name=name, offset=axis*4, datatype=PointField.FLOAT32, count=1)
                  for axis, name in enumerate(('x', 'y', 'z', 'normal_x', 'normal_y', 'normal_z'))]
        replacement = point_cloud2.create_cloud(message.header, fields, [(1., 2., 3., 1., 0., 0.)])
        message.fields, message.data = replacement.fields, replacement.data
        message.point_step, message.row_step = replacement.point_step, replacement.row_step
        if i == 1:
            transform = TransformStamped()
            transform.header = copy.deepcopy(message.header)
            transform.header.frame_id, transform.child_frame_id = 'target', 'camera_2'
            transform.transform.rotation.w = 1.
            transform.transform.translation.z = 20.
            dynamic.sendTransform(transform)
            # A later transform must not be used for this cloud.
            transform.header.stamp.sec += 1
            transform.transform.translation.z = 100.
            dynamic.sendTransform(transform)
        stamps.append((i, message.header.stamp.sec, message.header.stamp.nanosec))

    response = send_fresh(node, client, publishers, frames=frames, customize=at_timestamp)
    assert response.status, response.message
    _, points, _ = read_pcd(scan_path(jobs) / 'capture_1_robot_1.pcd')
    np.testing.assert_allclose([points[name][0] for name in ('x', 'y', 'z')], [8, 1, 3])
    np.testing.assert_allclose([points[name][0] for name in ('normal_x', 'normal_y', 'normal_z')],
                               [0, 1, 0], atol=1e-6)
    _, points, header = read_pcd(scan_path(jobs) / 'capture_1_robot_2.pcd')
    np.testing.assert_allclose([points[name][0] for name in ('x', 'y', 'z')], [1, 2, 23])
    assert any(f'# stamp: {sec} {nsec}' in header for i, sec, nsec in stamps if i == 1)


def test_missing_tf_leaves_no_files_and_can_retry(capture):
    node, client, publishers, jobs, _ = capture()
    response = send_fresh(node, client, publishers, frames=('target', 'missing_camera'))
    assert not response.status and 'TF' in response.message
    assert not response.cloud_ids and not scan_path(jobs).exists()
    assert send_fresh(node, client, publishers).status


@pytest.mark.parametrize('bad', ['', '..', '../job', '/absolute', 'foo/bar', 'foo\\bar'])
def test_invalid_ids_do_not_escape_storage(capture, bad):
    node, client, _, jobs, _ = capture()
    future = client.call_async(request(job_id=bad))
    spin_until(node, future.done)
    response = future.result()
    assert not response.status and 'job_id' in response.message
    assert not response.cloud_ids and not jobs.exists()


def test_existing_capture_is_preserved(capture):
    node, client, publishers, jobs, _ = capture()
    assert send_fresh(node, client, publishers).status
    original = (scan_path(jobs) / 'capture_1_robot_1.pcd').read_bytes()
    future = client.call_async(request())
    spin_until(node, future.done)
    response = future.result()
    assert not response.status and 'already exists' in response.message
    assert not response.cloud_ids
    assert (scan_path(jobs) / 'capture_1_robot_1.pcd').read_bytes() == original


def test_multiple_captures_share_scan_folder(capture):
    node, client, publishers, jobs, _ = capture()
    first = send_fresh(node, client, publishers)
    assert first.status, first.message
    original = {identifier: (jobs / f'{identifier}.pcd').read_bytes()
                for identifier in first.cloud_ids}
    second = send_fresh(node, client, publishers, request(capture_id='capture_2'))
    assert second.status, second.message
    assert list(second.cloud_ids) == [f'job_1/scan_1/capture_2_robot_{i}' for i in (1, 2)]
    assert {path.name for path in scan_path(jobs).iterdir()} == {
        f'capture_{capture_id}_robot_{robot_id}.pcd'
        for capture_id in (1, 2) for robot_id in (1, 2)}
    for identifier, data in original.items():
        assert (jobs / f'{identifier}.pcd').read_bytes() == data


@pytest.mark.parametrize('robot_id', [1, 2])
def test_partial_existing_capture_is_preserved(capture, robot_id):
    node, client, _, jobs, _ = capture()
    scan_path(jobs).mkdir(parents=True)
    existing = scan_path(jobs) / f'capture_1_robot_{robot_id}.pcd'
    existing.write_bytes(b'keep existing cloud')
    future = client.call_async(request())
    spin_until(node, future.done)
    response = future.result()
    assert not response.status and 'already exists' in response.message
    assert not response.cloud_ids
    assert list(scan_path(jobs).iterdir()) == [existing]
    assert existing.read_bytes() == b'keep existing cloud'


def test_invalid_second_cloud_cleans_up_first_file(capture):
    node, client, publishers, jobs, _ = capture()

    def invalidate(i, message):
        if i == 1:
            message.fields = [field for field in message.fields if field.name != 'z']

    response = send_fresh(node, client, publishers, customize=invalidate)
    assert not response.status and 'robot_2' in response.message
    assert not response.cloud_ids
    assert not list(jobs.rglob('*.pcd')) and not list(jobs.rglob('.capture-*'))


def test_big_endian_padded_organized_cloud_with_counted_fields(capture):
    node, client, publishers, jobs, _ = capture()

    def customize(_, message):
        message.height, message.width = 2, 1
        message.point_step, message.row_step = 24, 28
        message.is_bigendian = True
        message.fields.append(PointField(
            name='descriptor', offset=18, datatype=PointField.UINT16, count=2))
        message.data = (struct.pack('>fffIHHH', 1., 2., 3., 0x112233, 42, 7, 8) + b'\x00'*6 +
                        struct.pack('>fffIHHH', 4., 5., 6., 0x445566, 43, 9, 10) + b'\x00'*6)

    response = send_fresh(node, client, publishers, customize=customize)
    assert response.status, response.message
    metadata, points, _ = read_pcd(scan_path(jobs) / 'capture_1_robot_1.pcd')
    assert metadata['WIDTH'] == ['1'] and metadata['HEIGHT'] == ['2']
    assert list(points['x']) == [1, 4] and list(points['rgb']) == [0x112233, 0x445566]
    assert list(points['intensity']) == [42, 43]
    assert points['descriptor'].tolist() == [[7, 8], [9, 10]]


def test_storage_error_returns_no_ids(capture, tmp_path):
    blocker = tmp_path / 'not_a_directory'
    blocker.write_text('leave me alone')
    node, client, publishers, _, _ = capture(jobs_folder=str(blocker))
    response = send_fresh(node, client, publishers)
    assert not response.status and not response.cloud_ids
    assert blocker.read_text() == 'leave me alone'


@pytest.mark.parametrize('empty_robots', [(0,), (1,), (0, 1)])
def test_empty_clouds_timeout_without_creating_pcds_and_can_retry(capture, empty_robots):
    node, client, publishers, jobs, _ = capture(capture_timeout=.4)
    def empty(index, message):
        if index in empty_robots:
            message.width, message.height, message.row_step = 0, 1, 0
            message.data = b''
    response = send_fresh(node, client, publishers, customize=empty)
    assert not response.status and not response.cloud_ids
    assert 'empty clouds' in response.message
    assert all(f'robot_{i+1}' in response.message for i in empty_robots)
    assert not list(jobs.rglob('*.pcd'))
    assert send_fresh(node, client, publishers).status


def test_empty_frames_are_skipped_until_fresh_nonempty_clouds_arrive(capture):
    node, client, publishers, jobs, _ = capture(capture_timeout=1.)
    began = time.monotonic()
    def temporarily_empty(_, message):
        if time.monotonic()-began < .3:
            message.width, message.height, message.row_step = 0, 1, 0
            message.data = b''
    response = send_fresh(node, client, publishers, customize=temporarily_empty)
    assert response.status, response.message
    for identifier in response.cloud_ids:
        metadata, _, _ = read_pcd(jobs/f'{identifier}.pcd')
        assert metadata['POINTS'] == ['1']


@pytest.mark.parametrize('bad_coordinate', [float('nan'), float('inf')])
def test_cloud_with_no_finite_xyz_points_cannot_commit_either_file(capture, bad_coordinate):
    node, client, publishers, jobs, _ = capture()
    def invalid_second(index, message):
        if index == 1:
            message.data = struct.pack('<fffIH', bad_coordinate, 2., 3., 0x112233, 42)
    response = send_fresh(node, client, publishers, customize=invalid_second)
    assert not response.status and 'robot_2' in response.message and 'no finite XYZ' in response.message
    assert not response.cloud_ids and not list(jobs.rglob('*.pcd'))
    assert not list(jobs.rglob('.capture-*'))
