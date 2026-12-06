"""Run explicitly in a sourced ROS environment with an X display."""

import os
import queue
import threading
import time
import tkinter as tk
import uuid

os.environ['ROS_DOMAIN_ID'] = str(100 + uuid.uuid4().int % 100)
import rclpy
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from custom_perception.action import RunScan
from preentend_bringup.gui import ControlWindow, ScanClient


class FakeCars:
    models = ['car_golf']
    def __init__(self):
        self.current = []
    def scene_cars(self):
        return list(self.current)
    def spawn(self, model):
        assert model == 'car_golf'
        self.current = ['gazebo_car']
        return self.current[0]
    def remove(self, entity):
        assert entity == 'gazebo_car'
        self.current = []
        return entity


class FakeScanServer(Node):
    def __init__(self):
        super().__init__('control_test_scan_server')
        self.release = threading.Event()
        self.server = ActionServer(self, RunScan, '/run_scan', self.execute)
    def execute(self, goal):
        assert goal.request.plan_name == 'scan'
        feedback = RunScan.Feedback()
        feedback.phase = 'capture'
        feedback.step_index = 1
        feedback.source = 'robot_2_camera'
        goal.publish_feedback(feedback)
        self.release.wait(timeout=10)
        goal.succeed()
        result = RunScan.Result()
        result.status = True
        result.message = 'finished'
        result.output_directory = '/example/result'
        return result


def wait_for(root, predicate, name):
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        root.update()
        if predicate():
            return
        time.sleep(0.02)
    raise AssertionError(f'Timed out waiting for {name}')


rclpy.init()
events = queue.Queue()
client = ScanClient(events)
server = FakeScanServer()
executor = MultiThreadedExecutor(num_threads=3)
executor.add_node(client)
executor.add_node(server)
thread = threading.Thread(target=executor.spin, daemon=True)
thread.start()
root = tk.Tk()
root.withdraw()
try:
    cars = FakeCars()
    window = ControlWindow(root, client, events, cars, {'scan': 2})
    wait_for(root, lambda: not window.car_busy and 'No car' in window.car_status.get(), 'scene refresh')
    window.spawn()
    wait_for(root, lambda: not window.car_busy and window.scene_car.get() == 'gazebo_car', 'car spawn')
    window.remove()
    wait_for(root, lambda: not window.car_busy and not window.scene_car.get(), 'car removal')
    wait_for(root, client.client.server_is_ready, 'scan server')
    window.start_scan()
    wait_for(root, lambda: 'robot_2_camera' in window.scan_status.get(), 'action feedback')
    assert 'capture' in window.scan_status.get() and '2/2' in window.scan_status.get()
    assert window.progress.get() == 1
    server.release.set()
    wait_for(root, lambda: window.scan_status.get() == 'Scan completed', 'scan result')
    assert window.progress.get() == 3
    assert '/example/result' in window.result.get()
    print('GUI car controls, scan goal, feedback, progress and result passed')
finally:
    server.release.set()
    root.destroy()
    server.server.destroy()
    executor.shutdown()
    client.destroy_node()
    server.destroy_node()
    rclpy.shutdown()
