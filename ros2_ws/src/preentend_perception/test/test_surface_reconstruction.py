"""Exercise the ROS service, MLS normals, publication and PCD output."""
import os
from pathlib import Path
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from preentend_perception.srv import ReconstructSurface, PublishSurface


def test_reconstruction():
    os.environ['ROS_DOMAIN_ID'] = str(150 + os.getpid() % 60)
    rclpy.init()
    node = rclpy.create_node('surface_reconstruction_test')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(PointCloud2, '/scan/points', qos)
    client = node.create_client(Trigger, '/surface_reconstruction')
    reconstruct = node.create_client(ReconstructSurface, '/perception/reconstruct_surface')
    publish = node.create_client(PublishSurface, '/perception/publish_surface')
    received = []
    process = None
    try:
        with tempfile.TemporaryDirectory() as directory:
            executable = Path(get_package_prefix('preentend_perception')) / 'lib' / 'preentend_perception' / 'surface_reconstruction'
            process = subprocess.Popen([str(executable), '--ros-args', '-p',
                                        f'output_directory:={directory}'])
            assert client.wait_for_service(timeout_sec=15)
            assert reconstruct.wait_for_service(timeout_sec=15)
            assert publish.wait_for_service(timeout_sec=15)

            def call():
                future = client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=15)
                assert future.done()
                return future.result()

            assert not call().success
            header = Header(frame_id='test_frame')
            header.stamp.sec = 123
            points = [[x * 0.01, y * 0.01, 0.25] for x in range(-10, 11)
                      for y in range(-10, 11)]
            cloud = point_cloud2.create_cloud_xyz32(header, points)
            deadline = time.monotonic() + 10
            while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            assert publisher.get_subscription_count() > 0
            req = ReconstructSurface.Request(cloud=cloud)
            future = reconstruct.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=15)
            assert future.done() and future.result().success, future.result().message
            surface_cloud = future.result().cloud
            assert not list(Path(directory).glob('*.pcd'))
            future = publish.call_async(PublishSurface.Request(cloud=surface_cloud, save=True))
            rclpy.spin_until_future_complete(node, future, timeout_sec=15)
            assert future.done() and future.result().success, future.result().message
            assert Path(future.result().path).is_file()
            assert len(list(Path(directory).glob('*.pcd'))) == 1
            Path(future.result().path).unlink()
            publisher.publish(cloud)
            deadline = time.monotonic() + 10
            response = call()
            while not response.success and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                response = call()
            assert response.success, response.message
            first_files = list(Path(directory).glob('*.pcd'))
            assert len(first_files) == 1
            assert b'FIELDS x y z normal_x normal_y normal_z curvature' in first_files[0].read_bytes()[:512]

            # Subscribe after publication to verify transient-local delivery.
            node.create_subscription(PointCloud2, '/scan/surface', received.append, qos)
            deadline = time.monotonic() + 10
            while not received and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            assert received
            result = received[-1]
            assert result.header.frame_id == 'test_frame' and result.header.stamp.sec == 123
            surface = point_cloud2.read_points(result, field_names=['x', 'y', 'z', 'normal_x', 'normal_y', 'normal_z'])
            assert len(surface) > 100
            assert np.allclose(surface['z'], 0.25, atol=1e-3)
            assert np.allclose(np.abs(surface['normal_z']), 1.0, atol=1e-3)
            assert call().success
            assert len(list(Path(directory).glob('*.pcd'))) == 2
    finally:
        if process is not None:
            process.terminate()
            process.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()
