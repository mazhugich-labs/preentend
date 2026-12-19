import os
from pathlib import Path
import signal
import subprocess
import time

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_srvs.srv import Trigger
from preentend_orchestrator.srv import ListCars, SpawnCar
from preentend_orchestrator.msg import OrchestratorStatus


@pytest.fixture
def cars(tmp_path):
    rclpy.init()
    node = rclpy.create_node('car_test_client')
    world = f'car_test_{os.getpid()}_{time.monotonic_ns()}'
    env = {**os.environ, 'GZ_PARTITION': world}
    log_path = tmp_path/'gazebo.log'
    mock = subprocess.Popen([os.environ['MOCK_GAZEBO'], world, str(log_path)], env=env)
    processes = []

    def start(pose_frame='world', use_world=world):
        prefix = f'/cars_{time.monotonic_ns()}'
        log = (tmp_path/f'{len(processes)}.log').open('w+')
        binary = Path(get_package_prefix('preentend_orchestrator'))/'lib/preentend_orchestrator/car_manager'
        process = subprocess.Popen([str(binary), '--ros-args', '-r', '__ns:='+prefix,
            '-p', 'world_name:='+use_world, '-p', 'pose_frame:='+pose_frame,
            '-p', 'gazebo_timeout_ms:=500', '-p', 'x:=1.5', '-p', 'y:=-.25', '-p', 'z:=.2'],
            stdout=log, stderr=subprocess.STDOUT, env=env)
        processes.append((process, log))
        clients = {key: node.create_client(interface, prefix+'/orchestrator/cars/'+key)
            for key, interface in [('list', ListCars), ('spawn', SpawnCar), ('delete', Trigger)]}
        assert clients['list'].wait_for_service(timeout_sec=10)

        def call(operation, car=''):
            request = {'list': ListCars.Request, 'spawn': SpawnCar.Request, 'delete': Trigger.Request}[operation]()
            if operation == 'spawn':
                request.car = car
            future = clients[operation].call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            assert future.done()
            return future.result()
        return call, prefix, process

    yield node, start, log_path
    for process, log in processes:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        log.seek(0)
        output = log.read()
        log.close()
        assert process.returncode == 0, output
    mock.terminate()
    mock.wait(timeout=5)
    node.destroy_node()
    rclpy.shutdown()


def test_car_choices_spawn_guard_delete_and_scene_guard_after_restart(cars):
    _, start, log = cars
    call, _, process = start()
    models = call('list')
    assert models.status and len(models.cars) >= 2 and not models.spawned_car
    assert not call('spawn', '../bad').status
    assert call('spawn', models.cars[0]).status
    assert not call('spawn', models.cars[1]).status
    assert call('list').spawned_car == 'gazebo_car'
    process.send_signal(signal.SIGINT)
    process.wait(timeout=5)
    call, _, _ = start()
    assert not call('spawn', models.cars[1]).status  # No process-local lock survives restart.
    assert call('delete').success
    assert not call('list').spawned_car
    assert call('spawn', models.cars[1]).status
    assert call('delete').success
    assert call('delete').success
    records = log.read_text().splitlines()
    creates = [line for line in records if line.startswith('create ')]
    assert creates == ['create gazebo_car 1.5 -0.25 0.2'] * 2


def test_missing_transform_and_unavailable_world_do_not_spawn(cars):
    _, start, log = cars
    call, _, _ = start(pose_frame='nonexistent_frame')
    model = call('list').cars[0]
    assert not call('spawn', model).status
    assert not log.read_text()
    call, _, _ = start(use_world='not_running_world')
    assert not call('list').status
    assert not call('spawn', model).status
    assert not log.read_text()


def test_car_changes_rejected_while_workflow_is_running_or_paused(cars):
    node, start, _ = cars
    call, prefix, _ = start()
    publisher = node.create_publisher(OrchestratorStatus, prefix+'/orchestrator/status',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    model = call('list').cars[0]
    for state in ('running', 'pausing', 'paused', 'resetting'):
        publisher.publish(OrchestratorStatus(state=state))
        time.sleep(.15)
        assert not call('spawn', model).status
        assert not call('delete').success
    publisher.publish(OrchestratorStatus(state='idle'))
    time.sleep(.15)
    assert call('spawn', model).status
