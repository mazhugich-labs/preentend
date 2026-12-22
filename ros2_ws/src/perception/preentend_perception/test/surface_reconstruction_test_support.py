"""Isolated peers for the single surface-reconstruction service."""

import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
import yaml
from preentend_perception.srv import SurfaceReconstruction


@pytest.fixture
def reconstruction_service(tmp_path):
    rclpy.init()
    node = rclpy.create_node(f'reconstruction_test_{os.getpid()}')
    jobs = tmp_path / 'jobs'
    directory = jobs / 'job_1' / 'scan_1'
    processes = []

    def start(**overrides):
        suffix = f'{os.getpid()}_{time.monotonic_ns()}'
        endpoint = f'/surface_{suffix}'
        config = tmp_path / f'{suffix}.yaml'
        values = {'jobs_folder': str(jobs), 'morphological.voxel_size': .1,
                  'morphological.topological_sphere_level': 5,
                  'morphological.projection_iterations': 3, 'sdf.voxel_size': .1,
                  'smoothing.iterations': 3, **overrides}
        config.write_text(yaml.safe_dump({'/**': {'ros__parameters': values}}))
        binary = Path(get_package_prefix('preentend_perception')) / 'lib/preentend_perception/surface_reconstruction_service'
        process = subprocess.Popen([str(binary), '--ros-args', '--params-file', str(config),
                                    '-r', f'__node:=surface_{suffix}_node',
                                    '-r', f'surface_reconstruction:={endpoint}'],
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        processes.append(process)
        client = node.create_client(SurfaceReconstruction, endpoint)
        deadline = time.monotonic() + 10
        while not client.service_is_ready() and time.monotonic() < deadline:
            if process.poll() is not None:
                break
            rclpy.spin_once(node, timeout_sec=.02)
        return client, process

    def call(client, timeout_sec=30, **changes):
        assert client.service_is_ready()
        request = SurfaceReconstruction.Request(**{'job_id': 'job_1', 'scan_id': 'scan_1', **changes})
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_sec)
        assert future.done(), 'Surface reconstruction did not complete'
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
            pytest.fail(f'Surface reconstruction did not shut down:\n{output}')
        if running:
            assert process.returncode == 0, output
    node.destroy_node()
    rclpy.shutdown()
