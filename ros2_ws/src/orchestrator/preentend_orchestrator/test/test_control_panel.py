import importlib.machinery
import importlib.util
from pathlib import Path
import time

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from python_qt_binding.QtWidgets import QApplication
from preentend_orchestrator.msg import OrchestratorStatus
from preentend_orchestrator.srv import StartScan, ListCars


@pytest.fixture
def panel():
    path = Path(get_package_prefix('preentend_orchestrator'))/'lib/preentend_orchestrator/control_panel'
    loader = importlib.machinery.SourceFileLoader('control_panel', str(path))
    spec = importlib.util.spec_from_loader(loader.name, loader)
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    app = QApplication.instance() or QApplication([])
    rclpy.init()
    node = rclpy.create_node('test_panel', namespace='/panel_test')
    widget = module.ControlPanel(node)
    widget.show()
    yield app, node, widget
    widget.timer.stop()
    widget.car_timer.stop()
    widget.close()
    node.destroy_node()
    rclpy.shutdown()


def poll(app, panel, predicate):
    deadline = time.monotonic()+5
    while time.monotonic() < deadline:
        app.processEvents()
        panel.poll()
        if predicate():
            return
        time.sleep(.01)
    raise AssertionError('Panel did not receive ROS response')


def test_panel_requests_ids_and_maps_stop_resume_status_without_blocking_qt(panel):
    app, node, widget = panel
    seen = []
    def callback(request, response):
        seen.append((request.job_id, request.scan_id))
        response.status = True
        response.message = 'started'
        return response
    service = node.create_service(StartScan, 'orchestrator/start', callback)
    widget.receive_status(OrchestratorStatus(state='idle', can_start=True, can_reset=True))
    widget.job.setText('job_42')
    widget.scan.setText('scan_9')
    poll(app, widget, lambda: widget.clients['start'].service_is_ready())
    widget.start.click()
    assert not widget.start.isEnabled()
    poll(app, widget, lambda: bool(seen) and 'start' not in widget.pending)
    assert seen == [('job_42', 'scan_9')]
    widget.receive_status(OrchestratorStatus(state='pausing', can_reset=True))
    assert not widget.stop_resume.isEnabled()
    widget.receive_status(OrchestratorStatus(state='paused', can_resume=True, can_reset=True))
    assert widget.stop_resume.isEnabled() and widget.stop_resume.text() == 'Resume'
    widget.receive_status(OrchestratorStatus(state='running', can_reset=True))
    assert widget.stop_resume.isEnabled() and widget.stop_resume.text() == 'Stop'
    assert not widget.job.isEnabled()
    node.destroy_service(service)


def test_panel_car_list_single_car_controls_reset_scan_id_and_offscreen_render(panel, tmp_path):
    app, node, widget = panel
    spawned = ['']
    def callback(_, response):
        response.status = True
        response.cars = ['car_008', 'car_121']
        response.spawned_car = spawned[0]
        response.message = 'No car spawned' if not spawned[0] else 'Car: '+spawned[0]
        return response
    service = node.create_service(ListCars, 'orchestrator/cars/list', callback)
    widget.receive_status(OrchestratorStatus(state='idle', can_start=True, can_reset=True))
    poll(app, widget, lambda: widget.clients['cars'].service_is_ready())
    widget.refresh_cars()
    poll(app, widget, lambda: widget.car.count() == 2)
    assert widget.spawn.isEnabled() and not widget.delete.isEnabled()
    widget.placement.x.setValue(.12)
    spawned[0] = 'gazebo_car'
    widget.refresh_cars()
    poll(app, widget, lambda: widget.car_present)
    assert widget.placement.x.value() == .12 and not widget.placement.isEnabled()
    assert not widget.spawn.isEnabled() and widget.delete.isEnabled()
    old_scan = widget.scan.text()
    widget.receive_status(OrchestratorStatus(state='resetting'))
    widget.receive_status(OrchestratorStatus(state='idle', can_start=True, can_reset=True))
    assert widget.scan.text() != old_scan
    app.processEvents()
    assert widget.grab().save(str(tmp_path/'control_panel.png'))
    node.destroy_service(service)


def test_vehicle_placement_and_spawn(panel):
    import math
    from unittest.mock import patch
    app, node, widget = panel
    widget.car.addItems(['car_008', 'car_199'])
    widget.car_available = True
    widget.receive_status(OrchestratorStatus(state='idle', can_start=True))
    editor = widget.placement
    assert editor.size_m == (4.59, 2., 1.59)
    editor.factor.setValue(1.5)
    assert editor.outside()
    assert editor.size_m == pytest.approx((6.885, 3., 2.385))
    editor.factor.setValue(.9)
    editor.x.setValue(.1)
    editor.y.setValue(-.05)
    editor.yaw.setValue(3.)
    assert not editor.outside()
    with patch.object(widget, 'request') as request:
        widget.spawn.click()
        op, pose = request.call_args.args
        assert op == 'spawn' and pose.car == 'car_008'
        assert (pose.x, pose.y) == (.1, -.05)
        assert pose.scale == .9
        assert pose.yaw == pytest.approx(math.radians(3))
    widget.car.setCurrentIndex(1)
    assert editor.factor.value() == 1.
    assert editor.pose() == (0., 0., 0.)
    assert editor.outside()


def test_import_obj_and_stl_with_different_units(tmp_path):
    from car_descriptions.placement import import_car, read_mesh
    source = tmp_path / 'own car.obj'
    source.write_text('v 100 0 10\nv 1900 0 10\nv 100 4000 10\nv 100 0 1510\n'
                      'f 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n')
    first = tmp_path / import_car(source, .001, tmp_path)
    second = tmp_path / import_car(first, 1., tmp_path)
    assert first != second
    for path in (first, second):
        assert read_mesh(path).GetBounds() == pytest.approx((-2., 2., -.9, .9, 0., 1.5))
    with pytest.raises(ValueError):
        import_car(source, 1., tmp_path)
