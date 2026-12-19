"""Exercise the installed box node and its unchanged robot_self_filter downstream."""

import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from tf2_ros.transform_broadcaster import TransformBroadcaster
from visualization_msgs.msg import Marker
import yaml


@pytest.fixture
def node():
    rclpy.init()
    client = rclpy.create_node(f'box_filter_test_{os.getpid()}')
    yield client
    client.destroy_node()
    rclpy.shutdown()


@pytest.fixture
def start_process(tmp_path):
    processes = []

    def start(package, executable, parameters, input_topic, output_topic, marker_topic=None):
        params_file = tmp_path / f'params_{len(processes)}.yaml'
        params_file.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
        binary = Path(get_package_prefix(package)) / 'lib' / package / executable
        arguments = [
            str(binary), '--ros-args', '--params-file', str(params_file),
            '-r', f'cloud_in:={input_topic}', '-r', f'cloud_out:={output_topic}',
        ]
        if marker_topic:
            arguments.extend(['-r', f'box_edges:={marker_topic}'])
        process = subprocess.Popen(arguments, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                   text=True)
        processes.append(process)
        return process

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
            pytest.fail(f'Filter did not stop cleanly:\n{output}')
        if running:
            assert process.returncode == 0, output


def params(**overrides):
    return {
        'use_sim_time': False,
        'box.frame': 'cloud',
        'box.size': [2.0, 4.0, 6.0],
        'box.origin': [1.0, 2.0, 3.0],
        'box.rpy': [0.0, 0.0, 0.0],
        'transform_timeout': 0.02,
        **overrides,
    }


def exchange(node, start_process, parameters, points, *, expect_output=True, downstream=False,
             stamp=None, broadcast=None, customize=None):
    suffix = f'{os.getpid()}_{time.monotonic_ns()}'
    input_topic, box_topic, output_topic = (
        f'/box_test_{suffix}/{name}' for name in ('input', 'box', 'output'))
    process = start_process('preentend_perception', 'box_containment_filter',
                            parameters, input_topic, box_topic if downstream else output_topic)
    if downstream:
        parent_params = {
            'use_sim_time': False, 'sensor_frame': '', 'lidar_sensor_type': 1,
            'in_pointcloud_topic': box_topic, 'publish_collision_shapes': False,
            'default_sphere_padding': 0.0, 'self_see_links.names': ['cloud'],
            'robot_description': '<robot name="test"><link name="cloud"><collision>'
                                 '<geometry><sphere radius="0.5"/></geometry>'
                                 '</collision></link></robot>',
        }
        start_process('robot_self_filter', 'self_filter', parent_params, box_topic, output_topic)
    received = []
    subscription = node.create_subscription(PointCloud2, output_topic, received.append,
                                            qos_profile_sensor_data)
    publisher = node.create_publisher(PointCloud2, input_topic, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 10
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            assert process.poll() is None
            if broadcast:
                broadcast()
            rclpy.spin_once(node, timeout_sec=0.05)
        assert publisher.get_subscription_count() > 0
        fields = [
            PointField(name=name, offset=offset, datatype=datatype, count=1)
            for name, offset, datatype in (
                ('x', 0, PointField.FLOAT32), ('y', 4, PointField.FLOAT32),
                ('z', 8, PointField.FLOAT32), ('rgb', 12, PointField.UINT32),
                ('intensity', 16, PointField.UINT16))
        ]
        header = Header(frame_id='cloud', stamp=stamp or node.get_clock().now().to_msg())
        cloud = point_cloud2.create_cloud(header, fields, points)
        cloud.is_dense = True  # The filter must reject nonfinite samples regardless.
        if customize:
            customize(cloud)
        deadline = time.monotonic() + (10 if expect_output else 1.0)
        while not received and time.monotonic() < deadline:
            assert process.poll() is None
            if broadcast:
                broadcast()
            publisher.publish(cloud)
            rclpy.spin_once(node, timeout_sec=0.05)
        if not expect_output:
            assert not received
            return None
        assert received
        output = received[-1]
        assert output.header == cloud.header
        if not downstream:
            assert output.fields == cloud.fields
            assert output.is_bigendian == cloud.is_bigendian
        return output
    finally:
        node.destroy_publisher(publisher)
        node.destroy_subscription(subscription)


def xyz(output):
    return [tuple(float(value) for value in point)
            for point in point_cloud2.read_points(output, field_names=('x', 'y', 'z'))]


def test_keeps_inside_and_boundaries_and_preserves_fields(node, start_process):
    points = [
        (1.0, 2.0, 3.0, 0x112233, 11),
        (0.0, 0.0, 0.0, 0x445566, 22),
        (2.0, 4.0, 6.0, 0x778899, 33),
        (2.01, 2.0, 3.0, 0, 0), (1.0, 4.01, 3.0, 0, 0),
        (1.0, 2.0, 6.01, 0, 0), (float('nan'), 2.0, 3.0, 0, 0),
        (1.0, float('inf'), 3.0, 0, 0),
    ]
    output = exchange(node, start_process, params(), points)
    assert xyz(output) == [p[:3] for p in points[:3]]
    assert list(point_cloud2.read_points(output, field_names=('rgb', 'intensity')).tolist()) == [
        (p[3], p[4]) for p in points[:3]]


@pytest.mark.parametrize('box_yaw, expected', [
    (0.0, [(2.0, 1.0, 0.0), (2.0, 2.5, 0.0)]),
    (math.pi / 2, [(2.0, 1.0, 0.0), (3.5, 1.0, 0.0)]),
])
def test_translated_rotated_frame_and_box(node, start_process, box_yaw, expected):
    broadcaster = StaticTransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.frame_id = 'cloud'
    transform.child_frame_id = 'test_box_frame'
    transform.transform.translation.x = 2.0
    transform.transform.rotation.z = math.sin(math.pi / 4)
    transform.transform.rotation.w = math.cos(math.pi / 4)
    broadcaster.sendTransform(transform)
    parameters = params(**{'box.frame': 'test_box_frame', 'box.size': [4.0, 2.0, 2.0],
                           'box.origin': [1.0, 0.0, 0.0], 'box.rpy': [0.0, 0.0, box_yaw]})
    output = exchange(node, start_process, parameters, [
        (2.0, 1.0, 0.0, 1, 1), (2.0, 2.5, 0.0, 2, 2),
        (3.5, 1.0, 0.0, 3, 3), (10.0, 0.0, 0.0, 4, 4)])
    assert xyz(output) == expected  # Output coordinates stay in the input frame.


def test_missing_transform_drops_cloud(node, start_process):
    exchange(node, start_process, params(**{'box.frame': 'missing_frame'}),
             [(1.0, 2.0, 3.0, 1, 1)], expect_output=False)


def test_uses_cloud_timestamp_instead_of_latest_transform(node, start_process):
    broadcaster = TransformBroadcaster(node)
    transforms = []
    stamp = node.get_clock().now() - rclpy.duration.Duration(seconds=2)
    for seconds, x in ((0, 2.0), (1, 10.0)):
        transform = TransformStamped()
        transform.header.frame_id = 'cloud'
        transform.child_frame_id = 'moving_box'
        transform.header.stamp = (stamp + rclpy.duration.Duration(seconds=seconds)).to_msg()
        transform.transform.translation.x = x
        transform.transform.rotation.w = 1.0
        transforms.append(transform)
    output = exchange(node, start_process, params(**{
        'box.frame': 'moving_box', 'box.size': [2.0, 2.0, 2.0],
        'box.origin': [0.0, 0.0, 0.0]}),
        [(2.0, 0.0, 0.0, 1, 1), (10.0, 0.0, 0.0, 2, 2)],
        stamp=stamp.to_msg(), broadcast=lambda: broadcaster.sendTransform(transforms))
    assert xyz(output) == [(2.0, 0.0, 0.0)]


@pytest.mark.parametrize('layout', ['padded_rows', 'big_endian'])
def test_preserves_binary_point_layout(node, start_process, layout):
    points = [(1.0, 2.0, 3.0, 0x112233, 11), (9.0, 0.0, 0.0, 0, 0),
              (0.0, 0.0, 0.0, 0x445566, 22), (2.0, 4.0, 6.0, 0x778899, 33)]

    def customize(cloud):
        if layout == 'padded_rows':
            raw = bytes(cloud.data)
            row_size = 2 * cloud.point_step
            cloud.width, cloud.height = 2, 2
            cloud.row_step = row_size + 5
            cloud.data = raw[:row_size] + b'\xff' * 5 + raw[row_size:] + b'\xff' * 5
        else:
            cloud.is_bigendian = True
            cloud.data = b''.join(struct.pack('>fffIH', *point) for point in points)

    output = exchange(node, start_process, params(), points, customize=customize)
    byte_order = '>' if layout == 'big_endian' else '<'
    assert list(struct.iter_unpack(byte_order + 'fffIH', bytes(output.data))) == [
        points[0], points[2], points[3]]


def test_empty_cloud_preserves_schema(node, start_process):
    output = exchange(node, start_process, params(), [])
    assert output.width * output.height == 0


def test_box_edges_available_to_late_subscriber_without_clouds(node, start_process):
    topic = f'/box_edges_test_{os.getpid()}_{time.monotonic_ns()}'
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    initial, late = [], []
    first_subscription = node.create_subscription(Marker, topic, initial.append, qos)
    process = start_process('preentend_perception', 'box_containment_filter',
                            params(**{'box.rpy': [0.0, 0.0, math.pi / 2]}),
                            '/unused_in', '/unused_out', marker_topic=topic)

    def wait_for(messages):
        deadline = time.monotonic() + 10
        while not messages and time.monotonic() < deadline:
            assert process.poll() is None
            rclpy.spin_once(node, timeout_sec=0.05)
        assert len(messages) == 1

    try:
        wait_for(initial)
        marker = initial[0]
        assert marker.type == Marker.LINE_LIST and marker.action == Marker.ADD
        assert marker.header.frame_id == 'cloud'
        assert marker.header.stamp.sec == marker.header.stamp.nanosec == 0
        assert marker.frame_locked
        assert marker.lifetime.sec == marker.lifetime.nanosec == 0
        assert marker.scale.x > 0 and marker.color.a > 0
        assert (marker.pose.position.x, marker.pose.position.y,
                marker.pose.position.z) == (1.0, 2.0, 3.0)
        assert marker.pose.orientation.z == pytest.approx(math.sin(math.pi / 4))
        assert marker.pose.orientation.w == pytest.approx(math.cos(math.pi / 4))
        points = [(p.x, p.y, p.z) for p in marker.points]
        assert len(points) == 24 and len(set(points)) == 8
        edges = set()
        for start, end in zip(points[::2], points[1::2]):
            assert [abs(value) for value in start] == [1.0, 2.0, 3.0]
            assert [abs(value) for value in end] == [1.0, 2.0, 3.0]
            assert sum(a != b for a, b in zip(start, end)) == 1
            edges.add(tuple(sorted((start, end))))
        assert len(edges) == 12

        # Subscribe after the marker was published; no clouds or timer are needed.
        late_subscription = node.create_subscription(Marker, topic, late.append, qos)
        try:
            wait_for(late)
            assert late[0] == marker
            deadline = time.monotonic() + 0.2
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            assert len(initial) == len(late) == 1
        finally:
            node.destroy_subscription(late_subscription)
    finally:
        node.destroy_subscription(first_subscription)


@pytest.mark.parametrize('overrides, message', [
    ({'box.size': [1.0, 2.0]}, 'three finite numbers'),
    ({'box.size': [0.0, 2.0, 3.0]}, 'must be positive'),
    ({'box.origin': [float('nan'), 0.0, 0.0]}, 'three finite numbers'),
    ({'box.frame': ''}, 'must not be empty'),
])
def test_invalid_configuration_rejected(start_process, overrides, message):
    process = start_process('preentend_perception', 'box_containment_filter',
                            params(**overrides), '/unused_in', '/unused_out')
    output, _ = process.communicate(timeout=10)
    assert process.returncode != 0
    assert message in output


def test_box_then_unchanged_robot_self_filter(node, start_process):
    output = exchange(node, start_process, params(**{
        'box.size': [4.0, 4.0, 4.0], 'box.origin': [0.0, 0.0, 0.0]}),
        [(0.0, 0.0, 0.0, 1, 1), (1.0, 0.0, 0.0, 2, 2),
         (5.0, 0.0, 0.0, 3, 3)], downstream=True)
    assert xyz(output) == [(1.0, 0.0, 0.0)]
