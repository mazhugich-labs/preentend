"""Direct backend probes, independent of production ROS service interfaces."""

import os
from pathlib import Path
import subprocess
import time
from types import SimpleNamespace

import pytest
import yaml


@pytest.fixture
def reconstruction(tmp_path):
    directory = tmp_path / 'job_1' / 'scan_1'
    processes = []

    def start(**overrides):
        config = tmp_path / f'{time.monotonic_ns()}.yaml'
        parameters = {'algorithm_plugin': 'preentend_perception/CgalAlphaWrapping',
                      'algorithm.alpha': .6, 'algorithm.offset': .05,
                      'input_file': str(directory / 'fused.pcd'),
                      'output_file': str(directory / 'mesh.ply'), **overrides}
        config.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
        command = [os.environ['ALGORITHM_PROBE'], '--ros-args', '--params-file', str(config)]
        process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        processes.append(process)
        return command, process

    def call(command, timeout_sec=30):
        result = subprocess.run(command + ['-p', 'validate_only:=false'],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                text=True, timeout=timeout_sec)
        return SimpleNamespace(status=result.returncode == 0, message=result.stdout,
                               mesh_id='job_1/scan_1/mesh' if result.returncode == 0 else '')

    yield start, call, directory
    for process in processes:
        try:
            process.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.communicate()
            pytest.fail('Backend configuration probe did not exit')
