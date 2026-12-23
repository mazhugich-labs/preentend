from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET


from preentend_trajectory_planner.scan_envelope import CAR_BUFFER_M, envelope_halfspaces
from preentend_wash.rinse_world import prepare_scan_world
from preentend_wash.wash_cell import CAR_BUFFER_M as CELL_BUFFER_M
from wash_workflow import assets, car_catalog, read_car, scan_collision, split_car
import numpy as np


class FreshSceneTest(unittest.TestCase):
    def test_idle_cameras_keep_a_low_rate_for_each_live_preview(self):
        from unittest.mock import patch
        from wash_workflow import idle_cameras

        with patch("wash_workflow.subprocess.run") as run:
            idle_cameras()
        services = {call.args[0][3] for call in run.call_args_list}
        self.assertEqual(services, {f"/{side}_camera/{stream}/set_rate"
                                    for side in ("left", "right")
                                    for stream in ("depth/image_rect_raw", "color/image_raw")})
        self.assertTrue(all(call.args[0][-1] == "data: 1" for call in run.call_args_list))

    def test_wash_rviz_has_the_scanners_live_displays(self):
        import yaml

        source = Path(__file__).resolve().parents[2] / "src"
        def scan_topics(path):
            displays = yaml.safe_load(path.read_text())["Visualization Manager"]["Displays"]
            return {d["Name"]: d["Topic"] for d in displays
                    if d.get("Enabled") and
                    d.get("Class") in ("rviz_default_plugins/PointCloud2", "rviz_default_plugins/Image")}

        scanner = scan_topics(source / "scan_node/rviz/scan.rviz")
        washing = scan_topics(source / "preentend_wash/rviz/rinse.rviz")
        self.assertEqual(len(scanner), 5)
        for name, topic in scanner.items():
            self.assertEqual(washing[name], topic)

    def test_scene_starts_empty_with_cameras_and_protection_walls(self):
        source, _ = assets()
        with TemporaryDirectory() as directory:
            world = ET.parse(prepare_scan_world(source, Path(directory), 2.)).getroot().find("world")
        self.assertIsNone(world.find("model[@name='car']"))
        self.assertIsNotNone(world.find("model[@name='wash_wall_0_preview']/link/visual"))
        self.assertIsNone(world.find("model[@name='wash_wall_0_preview']/link/collision"))
        self.assertIsNotNone(world.find("plugin[@filename='gz-sim-sensors-system']"))
        self.assertEqual(float(world.findtext("physics/real_time_factor")), 2.)

    def test_assets_keep_only_the_selected_visual_and_match_its_scan_box(self):
        source, models = assets()
        self.assertGreater(len(car_catalog(models)), 2)
        for name in car_catalog(models):
            with self.subTest(name=name):
                car, guard = split_car(read_car(source, models, name))
                self.assertIsNotNone(car.find("link/visual"))
                self.assertIsNone(car.find("link/collision"))
                self.assertIsNone(guard.find("link/visual"))
                box = scan_collision(guard).scene.world.collision_objects[0]
                self.assertEqual(box.id, "car")
                self.assertTrue(all(size > 0. for size in box.primitives[0].dimensions))
                if name == "prius":
                    self.assertAlmostEqual(box.primitive_poses[0].position.x, .5)

    def test_both_motion_and_scene_use_the_fifteen_centimetre_hull(self):
        self.assertEqual(CELL_BUFFER_M, .15)
        self.assertEqual(CAR_BUFFER_M, .15)
        points = np.array([[x, y, z] for x in (-2., 2.) for y in (-1., 1.) for z in (0., 1.)])
        planes, _ = envelope_halfspaces(points, CAR_BUFFER_M)
        flank = planes[np.all(planes[:, :3] == [0., 1., 0.], axis=1)]
        np.testing.assert_allclose(flank[:, 3], -1.15)

    def test_control_window_passes_selected_car_only_after_start(self):
        from threading import Event
        from unittest.mock import Mock, patch

        from PyQt5.QtWidgets import QApplication, QComboBox, QPushButton
        from wash_workflow import show_panel

        workflow = Mock(cancel=Event())
        workflow.args.speed_percent = 100
        workflow.args.side_mode = "egor_v1"
        workflow.args.snake = True
        workflow.scene.poll.return_value = None
        workflow.run.return_value = 0

        def click(app):
            workflow.run.assert_not_called()
            panel, = app.topLevelWidgets()
            combo = panel.findChild(QComboBox)
            combo.setCurrentIndex(combo.findData("car_golf"))
            option = panel.findChild(QComboBox, "side_mode")
            self.assertEqual(option.currentData(), "egor_v1")
            self.assertEqual([option.itemData(i) for i in range(option.count())],
                             ["david_v1", "egor_v1", "egor_v2"])
            option.setCurrentIndex(option.findData("david_v1"))
            panel.findChild(QPushButton).click()
            self.assertFalse(option.isEnabled())

        with patch.dict("os.environ", {"QT_QPA_PLATFORM": "offscreen"}):
            with patch.object(QApplication, "exec", click):
                self.assertEqual(show_panel(workflow, {"prius": "Prius", "car_golf": "Golf"}, "prius"), 0)
        self.assertEqual(workflow.run.call_args.args[0], "car_golf")
        self.assertEqual(workflow.args.side_mode, "david_v1")

    def test_exit_button_cancels_the_active_workflow(self):
        from threading import Event
        from unittest.mock import Mock, patch

        from PyQt5.QtCore import QTimer
        from PyQt5.QtWidgets import QApplication, QPushButton
        from wash_workflow import show_panel

        workflow = Mock(cancel=Event())
        workflow.args.speed_percent = 100
        workflow.args.side_mode = "egor_v1"
        workflow.args.snake = True
        workflow.scene.poll.return_value = None
        workflow.run.side_effect = lambda *_: 0 if workflow.cancel.wait(2.) else 1
        seen = []

        def click():
            panel, = QApplication.topLevelWidgets()
            buttons = {button.text(): button for button in panel.findChildren(QPushButton)}
            buttons["Старт"].click()
            seen.append("Выход" in buttons)
            if seen[0]:
                buttons["Выход"].click()
            else:
                panel.close()

        with patch.dict("os.environ", {"QT_QPA_PLATFORM": "offscreen"}):
            app_exec = QApplication.exec
            def schedule(app):
                QTimer.singleShot(0, click)
                return app_exec()
            with patch.object(QApplication, "exec", schedule):
                self.assertEqual(show_panel(workflow, {"prius": "Prius"}, "prius"), 0)
        self.assertEqual(seen, [True])
        self.assertTrue(workflow.cancel.is_set())
        workflow.run.assert_called_once()

    def test_scanner_waits_for_a_timed_state_from_both_arms(self):
        from unittest.mock import Mock

        from sensor_msgs.msg import JointState
        from wash_workflow import Workflow

        node = Mock()
        subscribe = node.create_subscription

        def wait(_, __, ready, timeout):
            state = JointState()
            state.name = ["left_J6", "right_J6"]
            on_joint_state = subscribe.call_args.args[2]
            on_joint_state(state)
            self.assertFalse(ready())
            state.header.stamp.nanosec = 1
            state.name = ["left_J6"]
            on_joint_state(state)
            self.assertFalse(ready())
            state.name.append("right_J6")
            on_joint_state(state)
            self.assertTrue(ready())

        workflow = Workflow(node, Mock(poll=lambda: None), None, wait, None, None, None)
        workflow.wait_for_robots()
        node.destroy_subscription.assert_called_once_with(subscribe.return_value)
