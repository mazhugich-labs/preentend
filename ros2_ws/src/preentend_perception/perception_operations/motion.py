"""MoveIt motion execution and measured robot settling."""
import math
import time
import rclpy
from action_msgs.msg import GoalStatus
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.time import Time

class MotionOperations:
    def wait_future(self, future, deadline, goal, move_handle=None):
        while rclpy.ok() and not future.done():
            if goal.is_cancel_requested or time.monotonic() >= deadline:
                if move_handle is not None:
                    move_handle.cancel_goal_async()
                    cancel_deadline = time.monotonic() + 5.0
                    while rclpy.ok() and not future.done() and time.monotonic() < cancel_deadline:
                        time.sleep(0.05)
                    if not future.done():
                        self.motion_uncertain = True
                raise RuntimeError('Scan canceled' if goal.is_cancel_requested else 'Motion timed out')
            time.sleep(0.05)
        if not rclpy.ok():
            raise RuntimeError('ROS is shutting down')
        return future.result()

    def move_to(self, joints, goal):
        deadline = time.monotonic() + self.motion_timeout
        while not self.move.wait_for_server(timeout_sec=0.2):
            if goal.is_cancel_requested or time.monotonic() >= deadline:
                raise RuntimeError('Scan canceled' if goal.is_cancel_requested else 'MoveGroup action unavailable')
        request = MoveGroup.Goal()
        request.request.group_name = self.group
        request.request.num_planning_attempts = self.planning_attempts
        request.request.allowed_planning_time = self.planning_time
        request.request.max_velocity_scaling_factor = 1.0
        request.request.max_acceleration_scaling_factor = 1.0
        request.request.start_state.is_diff = True
        constraints = Constraints()
        for name, position in joints.items():
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = position
            constraint.tolerance_above = 0.001
            constraint.tolerance_below = 0.001
            constraint.weight = 1.0
            constraints.joint_constraints.append(constraint)
        request.request.goal_constraints.append(constraints)
        request.planning_options.plan_only = False
        request.planning_options.replan = self.replan_attempts > 0
        request.planning_options.replan_attempts = self.replan_attempts
        request.planning_options.replan_delay = 0.5
        send_future = self.move.send_goal_async(request)
        # If cancellation occurs while the goal is being accepted, cancel it as soon
        # as its handle arrives, so an orphaned robot motion cannot continue.
        try:
            handle = self.wait_future(send_future, deadline, goal)
        except RuntimeError:
            self.motion_uncertain = True
            def cancel_late(future):
                try:
                    late_handle = future.result()
                    if late_handle and late_handle.accepted:
                        late_handle.cancel_goal_async()
                except Exception as exc:
                    self.get_logger().error(f'Could not cancel late MoveGroup goal: {exc}')
            send_future.add_done_callback(cancel_late)
            raise
        if not handle or not handle.accepted:
            raise RuntimeError('MoveGroup rejected the pose')
        result = self.wait_future(handle.get_result_async(), deadline, goal, handle)
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(
                f'MoveGroup failed for {self.group} (status {result.status}, '
                f'error {result.result.error_code.val}); check MoveGroup logs and planning scene')

    def wait_until_settled(self, joints, goal):
        deadline = time.monotonic() + self.settle_timeout
        stable_since = None
        last_sample_time = None
        after = self.get_clock().now()
        details = 'no fresh joint feedback'
        with self.condition:
            last_sequence = self.joint_sequence
            while rclpy.ok():
                if goal.is_cancel_requested:
                    raise RuntimeError('Scan canceled')
                now = time.monotonic()
                if now >= deadline:
                    raise RuntimeError('Robot did not settle at the requested pose: ' + details)
                if self.joint_sequence == last_sequence:
                    self.condition.wait(min(0.1, deadline - now))
                    continue
                last_sequence = self.joint_sequence
                msg = self.joint_state
                if last_sample_time is not None and now - last_sample_time > self.feedback_max_gap:
                    stable_since = None
                last_sample_time = now
                if Time.from_msg(msg.header.stamp) <= after:
                    details = 'joint feedback timestamp is stale'
                    stable_since = None
                    continue
                if len(msg.position) != len(msg.name) or len(msg.velocity) != len(msg.name):
                    details = 'joint feedback is missing positions or velocities'
                    stable_since = None
                    continue
                positions = dict(zip(msg.name, msg.position))
                velocities = dict(zip(msg.name, msg.velocity))
                missing = [name for name in joints if name not in positions]
                if missing:
                    details = 'joint feedback missing ' + ', '.join(missing)
                    stable_since = None
                    continue
                errors = {name: abs(positions[name] - target) for name, target in joints.items()}
                speeds = {name: abs(velocities[name]) for name in joints}
                if (not all(math.isfinite(v) for v in list(errors.values()) + list(speeds.values()))):
                    details = 'joint feedback contains non-finite values'
                    stable_since = None
                    continue
                worst = max(errors, key=errors.get)
                fastest = max(speeds, key=speeds.get)
                details = (f'{worst} position error {errors[worst]:.4f}, '
                           f'{fastest} speed {speeds[fastest]:.4f}')
                if errors[worst] <= self.position_tolerance and speeds[fastest] <= self.velocity_tolerance:
                    if stable_since is None:
                        stable_since = now
                    if now - stable_since >= self.settle_time:
                        return
                else:
                    stable_since = None
        raise RuntimeError('ROS is shutting down')

    def move_viewpoint(self, name, goal):
        if name not in self.pose_names:
            raise RuntimeError('Unknown viewpoint: ' + name)
        self.settled_viewpoint = None
        self.settled_time = None
        joints = self.poses[self.pose_names.index(name)]
        self.move_to(joints, goal)
        self.wait_until_settled(joints, goal)
        self.settled_time = self.get_clock().now()
        self.settled_viewpoint = name

