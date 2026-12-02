from contextlib import nullcontext
import os
from pathlib import Path
import signal
from subprocess import PIPE, CompletedProcess, Popen
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import wash_demo


class WashDemoTest(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        patched = patch.object(wash_demo, "ROOT", self.root)
        patched.start()
        self.addCleanup(patched.stop)

    def scan(self, name):
        folder = self.root / "scans" / name
        folder.mkdir(parents=True)
        (folder / "merged.ply").touch()
        return folder

    def test_fresh_launch_keeps_scan_and_wash_in_one_scene(self):
        args = SimpleNamespace(scan="fresh", car="car_golf", gui="false", auto=True, rate=1.)
        scene = Mock()
        node = Mock()
        with patch("wash_workflow.assets", return_value=(self.root, self.root)):
            with patch("wash_workflow.car_catalog", return_value={"car_golf": "Golf"}):
                with patch("wash_workflow.Workflow") as workflow:
                    with patch.object(wash_demo, "launch", return_value=nullcontext(scene)) as launch:
                        workflow.return_value.run.return_value = 0
                        self.assertEqual(wash_demo.run(node, args), 0)
        launch.assert_called_once()
        self.assertIn("wash_scan.launch.py", launch.call_args.args)
        self.assertTrue(launch.call_args.kwargs["shared"])
        self.assertEqual(workflow.return_value.run.call_args.args[0], "car_golf")

    def test_desktop_waits_for_start_and_auto_launch_skips_the_panel(self):
        args = SimpleNamespace(scan="fresh", car="prius", gui="true", auto=False, rate=1.)
        with patch("wash_workflow.assets", return_value=(self.root, self.root)):
            with patch("wash_workflow.Workflow") as workflow:
                with patch("wash_workflow.show_panel", return_value=0) as panel:
                    with patch.object(wash_demo, "launch", return_value=nullcontext(Mock())):
                        self.assertEqual(wash_demo.run(None, args), 0)
                        panel.assert_called_once()
                        workflow.return_value.run.assert_not_called()
                        args.auto = True
                        self.assertEqual(wash_demo.run(None, args), workflow.return_value.run.return_value)
                        panel.assert_called_once()
                        workflow.return_value.run.assert_called_once()

    def test_latest_skips_unfinished_scan_and_accepts_a_saved_cloud(self):
        finished = self.scan("scan_20261122")
        unfinished = self.scan("scan_20261123")
        (unfinished / "manifest.json").write_text('{"status":"running"}')
        self.assertEqual(wash_demo.saved_scan("latest"), finished)
        (unfinished / "manifest.json").write_text('{"status":"complete"}')
        self.assertEqual(wash_demo.saved_scan("latest"), unfinished)
        self.assertIsNone(wash_demo.saved_scan("fresh"))

    def test_prepare_uses_cache_until_cloud_changes(self):
        folder = self.scan("scan_saved")
        cloud, mesh, plan = (folder / name for name in ("merged.ply", "vehicle_mesh.ply", "rinse_plan.json"))
        for path, stamp in ((cloud, 100), (mesh, 200), (plan, 300)):
            path.touch()
            wash_demo.os.utime(path, (stamp, stamp))
        with patch.object(wash_demo.subprocess, "run") as run:
            wash_demo.prepare_plan(folder, False)
            run.assert_not_called()
            wash_demo.prepare_plan(folder, True)
            self.assertEqual(run.call_args.args[0][3], "plan_rinse")
            run.reset_mock()
            wash_demo.os.utime(cloud, (400, 400))
            def rebuild(command, **_):
                if command[3] == "trajectory_planner":
                    wash_demo.os.utime(mesh, (500, 500))
            run.side_effect = rebuild
            wash_demo.prepare_plan(folder, False)
            self.assertEqual([call.args[0][3] for call in run.call_args_list],
                             ["trajectory_planner", "plan_rinse"])

    def test_duplicate_launch_cannot_claim_same_domain(self):
        with wash_demo.reserve_domain(42):
            with self.assertRaises(RuntimeError), wash_demo.reserve_domain(42):
                self.fail("A second simulator claimed the active ROS domain")
        with wash_demo.reserve_domain(42):
            pass

    def test_experimental_snake_uses_its_own_plan_path(self):
        folder = self.scan("scan_saved")
        (folder / "vehicle_mesh.ply").touch()
        (folder / "rinse_plan.json").touch()
        with patch.object(wash_demo.subprocess, "run") as run:
            path = wash_demo.prepare_plan(folder, False, snake=True)
        self.assertEqual(path, folder / "rinse_snake.json")
        self.assertEqual(run.call_args.args[0][-1], "--snake")

    def test_drive_speed_is_independent_of_route_style(self):
        folder = self.scan("scan_saved")
        args = SimpleNamespace(scan=str(folder), snake=True, regenerate=False,
                               speed_percent=50, gui="true", rate=1., auto=False)
        process = Mock()
        with patch.object(wash_demo, "prepare_plan", return_value=folder / "rinse_snake.json"):
            with patch.object(wash_demo, "launch", return_value=nullcontext(process)) as launch:
                wash_demo.run(None, args)
                self.assertIn("speed_percent:=50", launch.call_args.args)
                args.snake = False
                wash_demo.run(None, args)
                self.assertIn("speed_percent:=50", launch.call_args.args)

    def test_experimental_snake_rebuilds_an_old_cached_plan(self):
        from preentend_trajectory_planner.rinse_plan import ROUTE_REVISION

        folder = self.scan("scan_saved")
        (folder / "vehicle_mesh.ply").touch()
        plan = folder / "rinse_snake.json"
        plan.write_text(f'{{"settings":{{"route_revision": {ROUTE_REVISION - 1}}}}}')
        with patch.object(wash_demo.subprocess, "run") as run:
            wash_demo.prepare_plan(folder, False, snake=True)
            run.assert_called_once()
            plan.write_text(f'{{"settings":{{"route_revision": {ROUTE_REVISION}}}}}')
            run.reset_mock()
            wash_demo.prepare_plan(folder, False, snake=True)
            run.assert_not_called()

    def test_scene_shutdown_reaps_only_processes_with_its_unique_marker(self):
        for pid, marker in ((11, b"active"), (12, b"active-other"), (13, b"foreign")):
            folder = self.root / str(pid)
            folder.mkdir()
            (folder / "environ").write_bytes(b"X=1\0PREENTEND_WASH_SCENE=" + marker + b"\0")
        with patch.object(wash_demo.os, "kill") as kill:
            kill.side_effect = lambda pid, _: (self.root / str(pid) / "environ").unlink()
            wash_demo.stop_scene_children("active", self.root)
        kill.assert_called_once_with(11, signal.SIGTERM)

    def test_scene_shutdown_kills_detached_process_that_ignores_term(self):
        tag = f"test-wash-{os.getpid()}"
        command = [sys.executable, "-c",
                   "import signal; signal.signal(signal.SIGTERM, signal.SIG_IGN); "
                   "print('ready', flush=True); signal.pause()"]
        with Popen(command, stdout=PIPE, text=True, start_new_session=True,
                   env=dict(os.environ, PREENTEND_WASH_SCENE=tag)) as process:
            try:
                self.assertEqual(process.stdout.readline().strip(), "ready")
                wash_demo.stop_scene_children(tag, grace=.1)
                self.assertEqual(process.wait(timeout=2.), -signal.SIGKILL)
            finally:
                if process.poll() is None:
                    process.kill()

    def test_scene_stops_gazebo_before_the_ros_launcher(self):
        process = Mock()
        env = {"GZ_PARTITION": "the-scan"}
        with patch.object(wash_demo.subprocess, "run",
                          return_value=CompletedProcess([], 0, stdout="data: true")) as run:
            wash_demo.stop_scene(process, env)
        self.assertIn("/server_control", run.call_args.args[0])
        self.assertEqual(run.call_args.kwargs["env"], env)
        process.wait.assert_called_once_with(timeout=3.)
        process.send_signal.assert_not_called()

    def test_scene_uses_interrupt_when_gazebo_cannot_stop_itself(self):
        for code, reply in ((1, "data: true"), (0, "data: false")):
            process = Mock()
            with patch.object(wash_demo.subprocess, "run", return_value=CompletedProcess([], code, stdout=reply)):
                wash_demo.stop_scene(process, {})
            process.send_signal.assert_called_once_with(signal.SIGINT)
            process.wait.assert_called_once_with(timeout=3.)
