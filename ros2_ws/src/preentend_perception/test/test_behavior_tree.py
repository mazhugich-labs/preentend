"""Run the real BehaviorTree.CPP executor against ROS action/service doubles."""
import os
from pathlib import Path
import subprocess
import threading
import time

from ament_index_python.packages import get_package_prefix
from action_msgs.msg import GoalStatus
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from preentend_perception.action import RunPerception, MoveViewpoint, CaptureViewpoint
from preentend_perception.srv import StartSession, FinalizeScan, DiscardSession, ReconstructSurface, PublishSurface


def test_tree_runs_and_cancels():
    os.environ['ROS_DOMAIN_ID'] = str(180 + os.getpid() % 40)
    rclpy.init()
    node = rclpy.create_node('mock_perception_operations')
    group = ReentrantCallbackGroup()
    events = []
    slow = threading.Event()
    entered = threading.Event()
    canceled = threading.Event()
    fail_capture = threading.Event()
    slow_start = threading.Event()
    starting = threading.Event()

    def start(_req, res):
        events.append('start'); starting.set()
        if slow_start.is_set(): time.sleep(0.8)
        res.success = True; res.session_id = 'test'; return res
    def finalize(req, res):
        events.append('finalize'); assert req.session_id == 'test' and req.accumulate
        res.success = True; res.cloud.header.frame_id = 'fused'; return res
    def discard(req, res):
        events.append('discard'); res.success = True; return res
    def reconstruct(req, res):
        events.append('reconstruct'); assert req.cloud.header.frame_id == 'fused'
        res.success = True; res.cloud.header.frame_id = 'surface'; return res
    def publish(req, res):
        events.append('publish'); assert req.cloud.header.frame_id == 'surface' and req.save
        res.success = True; res.path = '/tmp/mock.pcd'; return res
    for srv, name, callback in [(StartSession, 'start_session', start), (FinalizeScan, 'finalize_scan', finalize),
                                (DiscardSession, 'discard_session', discard), (ReconstructSurface, 'reconstruct_surface', reconstruct),
                                (PublishSurface, 'publish_surface', publish)]:
        node.create_service(srv, '/perception/' + name, callback, callback_group=group)

    def move(handle):
        events.append('move:' + handle.request.viewpoint); entered.set()
        if slow.is_set():
            deadline = time.monotonic() + 5
            while not handle.is_cancel_requested and time.monotonic() < deadline: time.sleep(0.01)
            if handle.is_cancel_requested:
                canceled.set(); handle.canceled(); return MoveViewpoint.Result(message='canceled')
        handle.succeed(); return MoveViewpoint.Result(success=True)
    def capture(handle):
        events.append('capture:' + handle.request.viewpoint)
        if fail_capture.is_set():
            handle.abort(); return CaptureViewpoint.Result(message='camera failed')
        handle.succeed(); return CaptureViewpoint.Result(success=True)
    servers = [ActionServer(node, MoveViewpoint, '/perception/move_viewpoint', move,
                            callback_group=group, cancel_callback=lambda _: CancelResponse.ACCEPT),
               ActionServer(node, CaptureViewpoint, '/perception/capture_viewpoint', capture,
                            callback_group=group)]
    client = ActionClient(node, RunPerception, '/perception/run', callback_group=group)
    executor = MultiThreadedExecutor(num_threads=6); executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True); thread.start()
    binary = Path(get_package_prefix('preentend_perception')) / 'lib/preentend_perception/perception_tree'
    process = subprocess.Popen([str(binary)], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)

    def wait(future):
        deadline = time.monotonic() + 15
        while not future.done() and time.monotonic() < deadline: time.sleep(0.01)
        assert future.done(), 'timed out waiting for behavior tree'
        return future.result()
    try:
        assert client.wait_for_server(timeout_sec=15)
        request = RunPerception.Goal(accumulate=True, save_surface=True)
        handle = wait(client.send_goal_async(request)); assert handle.accepted
        response = wait(handle.get_result_async())
        assert response.status == GoalStatus.STATUS_SUCCEEDED, response.result.message
        assert response.result.success and response.result.saved_path == '/tmp/mock.pcd'
        assert events == ['start', 'move:pose_1', 'capture:pose_1', 'move:pose_2',
                          'capture:pose_2', 'finalize', 'reconstruct', 'publish']
        events.clear(); fail_capture.set()
        handle = wait(client.send_goal_async(request)); assert handle.accepted
        response = wait(handle.get_result_async())
        assert response.status == GoalStatus.STATUS_ABORTED
        assert response.result.message == 'camera failed' and 'discard' in events
        assert 'finalize' not in events
        events.clear(); fail_capture.clear(); slow.set(); entered.clear()
        handle = wait(client.send_goal_async(request)); assert handle.accepted
        assert entered.wait(10)
        wait(handle.cancel_goal_async())
        response = wait(handle.get_result_async())
        assert response.status == GoalStatus.STATUS_CANCELED
        assert canceled.wait(5) and 'discard' in events
        events.clear(); slow.clear(); slow_start.set(); starting.clear()
        handle = wait(client.send_goal_async(request)); assert handle.accepted
        assert starting.wait(10)
        wait(handle.cancel_goal_async())
        response = wait(handle.get_result_async())
        assert response.status == GoalStatus.STATUS_CANCELED
        deadline = time.monotonic() + 5
        while 'discard' not in events and time.monotonic() < deadline: time.sleep(0.01)
        assert 'discard' in events

    finally:
        process.terminate(); process.wait(timeout=10)
        for server in servers: server.destroy()
        executor.shutdown(); thread.join(timeout=5); node.destroy_node(); rclpy.shutdown()
