"""Send explicit joint goals to MoveIt's robots group."""

import threading
import time

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient


class MotionCancelled(Exception):
    """The scan was cancelled while waiting for motion."""


class MotionStopUnconfirmed(RuntimeError):
    """The motion server did not confirm the robot has stopped."""


def _wait_for_future(future, cancelled, timeout):
    ready = threading.Event()
    future.add_done_callback(lambda _: ready.set())
    deadline = time.monotonic() + timeout
    while not ready.is_set():
        if cancelled():
            return 'cancelled'
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return 'timeout'
        ready.wait(min(0.1, remaining))
    return 'ready'


def retry_motion(move, retries, cancelled, on_failure):
    """Retry only after a motion has definitively failed or stopped."""
    for attempt in range(retries + 1):
        if cancelled():
            raise MotionCancelled('Scan cancelled before motion')
        try:
            move()
            return
        except (MotionCancelled, MotionStopUnconfirmed):
            raise
        except Exception as error:
            if attempt >= retries:
                raise RuntimeError(f'Motion failed after {attempt + 1} attempts: {error}') from error
            on_failure(attempt + 1, error)


class RobotMotion:
    def __init__(self, node, callback_group):
        self._client = ActionClient(node, MoveGroup, 'move_action', callback_group=callback_group)

    def move(self, joints, planning_time, joint_tolerance, server_timeout,
             execution_timeout, cancelled):
        if not joints or min(planning_time, joint_tolerance, server_timeout, execution_timeout) <= 0:
            raise ValueError('Joint targets and positive motion timing/tolerance values are required')
        if cancelled():
            raise MotionCancelled('Scan cancelled before motion')
        deadline = time.monotonic() + server_timeout
        while time.monotonic() < deadline:
            if cancelled():
                raise MotionCancelled('Scan cancelled while waiting for MoveIt')
            remaining = max(0.0, deadline - time.monotonic())
            if self._client.wait_for_server(timeout_sec=min(0.1, remaining)):
                break
        else:
            raise TimeoutError('MoveIt action server is unavailable')

        goal = MoveGroup.Goal()
        goal.request.group_name = 'robots'
        goal.request.allowed_planning_time = float(planning_time)
        goal.request.num_planning_attempts = 1
        goal.request.start_state.is_diff = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        constraints = Constraints()
        for name, value in joints.items():
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = float(value)
            constraint.tolerance_above = float(joint_tolerance)
            constraint.tolerance_below = float(joint_tolerance)
            constraint.weight = 1.0
            constraints.joint_constraints.append(constraint)
        goal.request.goal_constraints.append(constraints)

        goal_future = self._client.send_goal_async(goal)
        state = _wait_for_future(goal_future, cancelled, server_timeout)
        if state != 'ready':
            # The server may accept a goal after the client times out. Request
            # cancellation as soon as its late acknowledgement arrives.
            def cancel_late(future):
                try:
                    handle = future.result()
                    if handle and handle.accepted:
                        handle.cancel_goal_async()
                except Exception:
                    pass
            goal_future.add_done_callback(cancel_late)
            raise MotionStopUnconfirmed('MoveIt did not acknowledge the goal; robot state is unknown')
        goal_handle = goal_future.result()
        if not goal_handle or not goal_handle.accepted:
            raise RuntimeError('MoveIt rejected the robot goal')
        result_future = goal_handle.get_result_async()
        state = _wait_for_future(result_future, cancelled, execution_timeout)
        if state != 'ready':
            cancel_future = goal_handle.cancel_goal_async()
            if _wait_for_future(cancel_future, lambda: False, server_timeout) != 'ready':
                raise MotionStopUnconfirmed('MoveIt did not acknowledge motion cancellation')
            if _wait_for_future(result_future, lambda: False, server_timeout) != 'ready':
                raise MotionStopUnconfirmed('MoveIt did not confirm motion has stopped')
            if state == 'cancelled':
                raise MotionCancelled('Scan cancelled during motion')
            raise TimeoutError('MoveIt motion timed out and was cancelled')
        result = result_future.result()
        if result is None or result.result.error_code.val != MoveItErrorCodes.SUCCESS:
            code = result.result.error_code.val if result else 'no result'
            raise RuntimeError(f'MoveIt motion failed: {code}')
