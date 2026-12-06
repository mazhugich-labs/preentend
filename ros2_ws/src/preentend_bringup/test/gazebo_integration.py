"""Run explicitly in a sourced Jazzy environment with Gazebo Sim installed."""

import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

os.environ['GZ_PARTITION'] = 'control_test_' + uuid.uuid4().hex
root = Path(__file__).resolve().parents[1]
from ament_index_python.packages import get_package_share_directory
models = Path(get_package_share_directory('car_descriptions')) / 'models'
os.environ['GZ_SIM_RESOURCE_PATH'] = str(models)
from preentend_bringup.cars import GazeboCars
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory

server = subprocess.Popen(['gz', 'sim', '-s', '-r', str(root / 'test/control_test_world.sdf')],
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                          start_new_session=True)
try:
    cars = GazeboCars(models, timeout_ms=1000)
    deadline = time.monotonic() + 30
    while True:
        try:
            present = cars.scene_cars()
            break
        except RuntimeError:
            if time.monotonic() >= deadline or server.poll() is not None:
                raise
    assert not present, present
    assert cars.spawn('car_golf') == 'gazebo_car'
    deadline = time.monotonic() + 10
    while 'gazebo_car' not in cars.scene_cars():
        if time.monotonic() >= deadline:
            raise AssertionError('Spawned car did not appear')
        time.sleep(0.1)
    try:
        cars.spawn('car_golf')
        raise AssertionError('Duplicate car spawn was accepted')
    except RuntimeError as error:
        assert 'already in the scene' in str(error)
    assert cars.remove('gazebo_car') == 'gazebo_car'
    deadline = time.monotonic() + 10
    while cars.scene_cars():
        if time.monotonic() >= deadline:
            raise AssertionError('Car did not disappear')
        time.sleep(0.1)
    factory = EntityFactory(sdf_filename=str(models / 'car_golf/model.sdf'),
                            name='custom_alias', allow_renaming=False)
    factory.pose.orientation.w = 1.0
    assert cars._request('create', factory, EntityFactory, Boolean).data
    deadline = time.monotonic() + 10
    while 'custom_alias' not in cars.scene_cars():
        if time.monotonic() >= deadline:
            raise AssertionError('Custom-named car was not recognized by its mesh')
        time.sleep(0.1)
    try:
        cars.spawn('car_golf')
        raise AssertionError('Duplicate spawn with custom-named car was accepted')
    except RuntimeError as error:
        assert 'already in the scene' in str(error)
    assert cars.remove('custom_alias') == 'custom_alias'
    print('Gazebo scene, spawn, duplicate prevention, custom name, and removal passed')
finally:
    os.killpg(server.pid, signal.SIGTERM)
    try:
        server.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(server.pid, signal.SIGKILL)
        server.wait()
