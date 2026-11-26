"""Exercise the public session and action interfaces without robot hardware."""
import os
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from rclpy.action import ActionClient
from preentend_perception.action import MoveViewpoint, CaptureViewpoint
from preentend_perception.srv import StartSession, FinalizeScan, DiscardSession


def test_operations():
    os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 40)
    rclpy.init()
    node = rclpy.create_node('operation_test')
    binary = Path(get_package_prefix('preentend_perception')) / 'lib/preentend_perception/perception_pipeline'
    config = Path(get_package_share_directory('preentend_control')) / 'config/scan.yaml'
    process = subprocess.Popen([str(binary), '--ros-args', '--params-file', str(config)])
    start = node.create_client(StartSession, '/perception/start_session')
    finish = node.create_client(FinalizeScan, '/perception/finalize_scan')
    discard = node.create_client(DiscardSession, '/perception/discard_session')
    move = ActionClient(node, MoveViewpoint, '/perception/move_viewpoint')
    capture = ActionClient(node, CaptureViewpoint, '/perception/capture_viewpoint')

    def wait(future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=15)
        assert future.done()
        return future.result()

    def action(client, request):
        handle = wait(client.send_goal_async(request))
        assert handle.accepted
        return wait(handle.get_result_async()).result

    try:
        assert all(client.wait_for_service(timeout_sec=15) for client in (start, finish, discard))
        assert move.wait_for_server(timeout_sec=15) and capture.wait_for_server(timeout_sec=15)
        session = wait(start.call_async(StartSession.Request()))
        assert session.success
        result = action(move, MoveViewpoint.Goal(session_id=session.session_id, viewpoint='unknown'))
        assert not result.success and 'Unknown viewpoint' in result.message
        result = action(capture, CaptureViewpoint.Goal(session_id=session.session_id, viewpoint='pose_1'))
        assert not result.success and 'settle' in result.message
        result = wait(finish.call_async(FinalizeScan.Request(session_id=session.session_id)))
        assert not result.success and 'Missing viewpoints' in result.message
        assert wait(discard.call_async(DiscardSession.Request(session_id=session.session_id))).success
    finally:
        process.terminate()
        process.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()
