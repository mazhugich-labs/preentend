"""Run explicitly in a sourced workspace; starts an isolated Gazebo world."""

import os
import pathlib
import signal
import subprocess
import time
import uuid

os.environ['ROS_DOMAIN_ID'] = str(100 + uuid.uuid4().int % 100)
os.environ['GZ_PARTITION'] = 'control_smoke_' + uuid.uuid4().hex

import rclpy
from rclpy.action import ActionClient
from custom_perception.action import RunScan
from ament_index_python.packages import get_package_share_directory
from preentend_bringup.cars import GazeboCars

log = open('.codex_full_launch.log', 'w')
launch = subprocess.Popen(['ros2', 'launch', 'preentend_bringup', 'control.launch.py', 'headless:=true'],
                          stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
rclpy.init()
node = rclpy.create_node('control_launch_smoke')
client = ActionClient(node, RunScan, '/run_scan')
cars = GazeboCars(pathlib.Path(get_package_share_directory('car_descriptions')) / 'models',
                  timeout_ms=1000)
try:
    deadline = time.monotonic() + 70
    expected = {'preentend_control', 'scan_coordinator', 'scan_processing_server',
                'robot_state_publisher', 'move_group'}
    seen = set()
    while time.monotonic() < deadline:
        if launch.poll() is not None:
            raise RuntimeError(f'Launch exited early: {launch.returncode}')
        seen = set(node.get_node_names())
        if expected <= seen and client.server_is_ready():
            try:
                cars.scene_cars()
                break
            except RuntimeError:
                pass
        time.sleep(0.5)
    else:
        raise RuntimeError(f'Launch did not become ready; missing={sorted(expected - seen)}, '
                           f'action={client.server_is_ready()}')
    assert cars.spawn('car_golf') == 'gazebo_car'
    deadline = time.monotonic() + 10
    while 'gazebo_car' not in cars.scene_cars():
        if time.monotonic() >= deadline:
            raise RuntimeError('Car did not appear in the launched scene')
        time.sleep(0.1)
    assert cars.remove('gazebo_car') == 'gazebo_car'
    print('Combined headless launch, GUI node, scan action, MoveIt, and car spawn/remove passed')
finally:
    client.destroy()
    node.destroy_node()
    rclpy.shutdown()
    os.killpg(launch.pid, signal.SIGINT)
    try:
        launch.wait(timeout=20)
    except subprocess.TimeoutExpired:
        os.killpg(launch.pid, signal.SIGKILL)
        launch.wait()
    log.close()
