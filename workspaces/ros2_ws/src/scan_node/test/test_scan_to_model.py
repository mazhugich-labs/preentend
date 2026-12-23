"""Check the real scan-to-planner handoff without moving the robots."""

import importlib.util
import os
from pathlib import Path
from threading import Condition, Event, Thread
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import TransformStamped
import numpy as np
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from visualization_msgs.msg import Marker

from preentend_trajectory_planner.mesh_io import read_mesh, read_xyz
from preentend_trajectory_planner.node import TrajectoryPlanner, main as planner_main


SCAN_PACKAGE = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("scan_console", SCAN_PACKAGE / "scripts/scan_console.py")
scan_console = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scan_console)


def sample_cloud():
    azimuth, polar = np.meshgrid(np.linspace(0, 2 * np.pi, 151), np.linspace(0, np.pi, 91))
    return np.column_stack([
        (np.cos(azimuth) * np.sin(polar)).ravel(),
        (.65 * np.sin(azimuth) * np.sin(polar)).ravel(),
        (.55 * np.cos(polar)).ravel(),
    ]).astype(np.float32)


def test_live_preview_crops_camera_points_in_world_without_changing_capture():
    scanner = Mock(_active=True, _finalizing=False, _cloud_lock=Condition(),
                   _clouds={}, _cloud_seq={"left": 0})
    scanner.config = {"scan_bounds": [-3., 3., -1.4, 1.4, .01, 2.5], "point_stride": 1}
    scanner._points_in_world = scan_console.ScanNode._points_in_world.__get__(scanner)
    scanner.preview_publishers = {"left": Mock()}
    transform = TransformStamped()
    transform.transform.translation.y = 2.
    transform.transform.rotation.w = 1.
    scanner.tf_buffer.lookup_transform.return_value = transform
    raw = point_cloud2.create_cloud_xyz32(Header(frame_id="camera"), [[0., -1., 1.], [0., .6, 1.]])

    scan_console.ScanNode._on_cloud(scanner, "left", raw)
    scan_console.ScanNode._publish_preview(scanner)

    assert scanner._clouds["left"] is raw
    preview = scanner.preview_publishers["left"].publish.call_args.args[0]
    assert preview.header.frame_id == "world"
    np.testing.assert_array_equal(point_cloud2.read_points_numpy(preview), [[0., 1., 1.]])
    scanner.preview_publishers["left"].publish.reset_mock()
    scanner.tf_buffer.lookup_transform.side_effect = scan_console.TransformException("No matching TF yet")
    scan_console.ScanNode._publish_preview(scanner)
    scanner.preview_publishers["left"].publish.assert_not_called()
    scanner.tf_buffer.lookup_transform.reset_mock()
    scanner._finalizing = True
    scan_console.ScanNode._publish_preview(scanner)
    scanner.tf_buffer.lookup_transform.assert_not_called()


def test_completed_cloud_automatically_creates_a_model(tmp_path):
    config = SCAN_PACKAGE / "config/scan.yaml"
    domain = 120 + os.getpid() % 80
    rclpy.init(args=["--ros-args", "-p", f"config_file:={config}"], domain_id=domain)
    try:
        scanner = scan_console.ScanNode()
        planner = TrajectoryPlanner()
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(scanner)
        executor.add_node(planner)
        viewer = rclpy.create_node("scan_preview_test")
        executor.add_node(viewer)
        worker = Thread(target=executor.spin)
        worker.start()
        try:
            points = sample_cloud()
            failed = tmp_path / "failed"
            failed.mkdir()
            invalid = points[:3]
            invalid_manifest = {}
            with pytest.raises(RuntimeError, match="Too few finite scan points"):
                scanner._complete_cloud(failed, invalid_manifest, invalid)
            assert "model" not in invalid_manifest
            assert not (failed / "vehicle_mesh.ply").exists()
            np.testing.assert_array_equal(read_xyz(failed / "merged.ply"), invalid)
            received = {}
            cloud_received, model_received = Event(), Event()
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

            def receive(key, event):
                def remember(message):
                    received[key] = message
                    event.set()
                return remember

            viewer.create_subscription(PointCloud2, "/scan/car_points", receive("cloud", cloud_received), qos)
            assert cloud_received.wait(5.)
            assert received["cloud"].width == len(invalid)

            manifest = {}
            scanner._complete_cloud(tmp_path, manifest, points)

            np.testing.assert_array_equal(read_xyz(tmp_path / "merged.ply"), points)
            mesh = tmp_path / manifest["model"]["file"]
            vertices, faces = read_mesh(mesh)
            assert mesh.name == "vehicle_mesh.ply"
            assert len(vertices) > 0 and len(faces) > 0
            assert 0 < manifest["model"]["build_s"] <= manifest["model"]["elapsed_s"] < 60.
            viewer.create_subscription(Marker, "/scan/vehicle_model", receive("model", model_received), qos)
            assert model_received.wait(5.)
            preview = received["model"]
            assert preview.type == Marker.POINTS
            assert len(preview.points) == len(vertices)
            assert (preview.scale.x, preview.scale.y) == pytest.approx((.010, .010))
            assert (preview.color.r, preview.color.g, preview.color.b, preview.color.a) == pytest.approx(
                (.58, .64, .70, .36)
            )
            for point, position in zip(preview.points[:3], vertices[:3], strict=True):
                np.testing.assert_array_equal((point.x, point.y, point.z), position)
            # A late RViz subscriber must receive the cleared cloud as well.
            late_cloud = Event()
            viewer.create_subscription(PointCloud2, "/scan/car_points", receive("late_cloud", late_cloud), qos)
            assert late_cloud.wait(5.)
            assert received["late_cloud"].width == 0

            model_received.clear()
            with pytest.MonkeyPatch.context() as monkeypatch:
                # The visual state resets on Start, before either robot moves.
                monkeypatch.setattr(scan_console, "threading", SimpleNamespace(Thread=Mock()))
                assert scanner.start_scan()[0]
            assert model_received.wait(5.)
            assert received["model"].action == Marker.DELETE
        finally:
            executor.shutdown()
            worker.join()
            scanner.destroy_node()
            planner.destroy_node()
            viewer.destroy_node()
    finally:
        rclpy.try_shutdown()


def test_planner_can_still_build_a_saved_cloud(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(120 + os.getpid() % 80))
    source = tmp_path / "saved.ply"
    output = tmp_path / "saved_mesh.ply"
    scan_console.save_ply(source, sample_cloud())

    assert planner_main(["--ros-args", "-p", f"scan_file:={source}", "-p", f"mesh_file:={output}"]) == 0
    vertices, faces = read_mesh(output)
    assert len(vertices) > 0 and len(faces) > 0

    missing = tmp_path / "missing.ply"
    assert planner_main(["--ros-args", "-p", f"scan_file:={missing}"]) == 1


@pytest.mark.parametrize("blocked", [False, True])
def test_joint_line_checks_between_stations_before_dispatch(blocked):
    from concurrent.futures import Future
    node = Mock(controllers=["left", "right"], _cancel=Event())
    node.config = dict(velocity_scaling=1., acceleration_scaling=1.)
    node._joint_names = scan_console.ScanNode._joint_names
    node._home_waypoints.return_value = [dict(robot=s, joints=[0.] * 7) for s in node.controllers]
    targets = [dict(robot=s, joints=[.04 * sign] + [0.] * 6)
               for s, sign in zip(node.controllers, (1, -1))]
    samples = []

    def check(request):
        joints = request.robot_state.joint_state.position
        assert joints[0] == -joints[7]
        samples.append(joints[0])
        future = Future()
        future.set_result(SimpleNamespace(valid=not (blocked and joints[0] == .02), contacts=[]))
        return future

    node.valid_client.call_async.side_effect = check
    if blocked:
        with pytest.raises(RuntimeError, match="50.0%"):
            scan_console.ScanNode._move_goal(node, targets)
        node.move_client.send_goal_async.assert_not_called()
    else:
        goal = scan_console.ScanNode._move_goal(node, targets)
        points = goal.trajectory.joint_trajectory.points
        np.testing.assert_allclose(samples, np.linspace(0., .04, 5))
        np.testing.assert_allclose(points[-1].positions, targets[0]["joints"] + targets[1]["joints"])
        assert not any(points[0].velocities) and not any(points[-1].velocities)
