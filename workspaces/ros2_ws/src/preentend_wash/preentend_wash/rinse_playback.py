"""Play the jointly checked trajectory on the two Gazebo controllers."""
import argparse
from dataclasses import dataclass
from functools import partial
import json
from pathlib import Path
from time import monotonic
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from trajectory_msgs.msg import JointTrajectoryPoint


from .rinse_errors import RinseError
from .rinse_speed import ControllerSpeed, FULL_SPEED, MIN_SPEED, SIDES


JOINTS = ("linear_axis_joint", "J1", "J2", "J3", "J4", "J5", "J6")


@dataclass(frozen=True)
class Motion:
    names: tuple
    times: np.ndarray
    positions: np.ndarray
    phase_ends: np.ndarray
    spray: np.ndarray


def read_phase(phase, joint_count):
    times, positions = (np.asarray(phase[key], dtype=float) for key in ("time_s", "positions"))
    if times.ndim != 1 or len(times) < 2 or abs(times[0]) > 1e-8:
        raise ValueError("Expected phase times starting at zero")
    if not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
        raise ValueError("Expected finite increasing phase times")
    if positions.shape != (len(times), joint_count) or not np.isfinite(positions).all():
        raise ValueError("Invalid joint positions")
    if not isinstance(phase["spray"], bool):
        raise ValueError("Expected a Boolean spray flag")
    return times, positions


def load_motion(path):
    return motion_from_document(json.loads(path.read_text()))


def motion_from_document(data):
    names = tuple(data["joint_names"])
    expected = {f"{side}_{joint}" for side in SIDES for joint in JOINTS}
    if set(names) != expected or len(names) != len(expected):
        raise ValueError("Expected both seven-axis arm controllers")
    phases = data["phases"]
    if not phases or not any(p["spray"] is True for p in phases):
        raise ValueError("Expected a motion with working passes")
    times, positions, ends = [], [], []
    for phase in phases:
        phase_times, phase_positions = read_phase(phase, len(names))
        start = ends[-1] if ends else 0.
        skip = bool(ends)
        if skip and not np.allclose(positions[-1][-1], phase_positions[0], atol=1e-6, rtol=0.):
            raise ValueError("Discontinuous joint positions at phase boundary")
        times.append(start + phase_times[skip:])
        positions.append(phase_positions[skip:])
        ends.append(start + phase_times[-1])
    return Motion(names, np.concatenate(times), np.vstack(positions), np.asarray(ends),
                  np.asarray([phase["spray"] for phase in phases]))


def spray_at(motion, seconds):
    if seconds < 0. or seconds >= motion.phase_ends[-1]:
        return False
    return bool(motion.spray[np.searchsorted(motion.phase_ends, seconds, side="right")])


def controller_goal(motion, side, stamp):
    goal = FollowJointTrajectory.Goal()
    trajectory = goal.trajectory
    trajectory.header.stamp = stamp.to_msg()
    indices = [motion.names.index(f"{side}_{joint}") for joint in JOINTS]
    trajectory.joint_names = [motion.names[i] for i in indices]
    for seconds, positions in zip(motion.times, motion.positions[:, indices]):
        trajectory.points.append(JointTrajectoryPoint(
            positions=positions.tolist(), time_from_start=Duration(seconds=seconds).to_msg()))
    return goal


def describe_controller_failure(results):
    reasons = {
        -1: "контроллер отклонил формат траектории",
        -2: "контроллер получил неверный набор осей",
        -3: "время старта уже прошло",
        -4: "отклонение от траектории превысило допуск",
        -5: "ось не достигла конечного положения в пределах допуска",
    }
    labels = {"left": "Левая рука", "right": "Правая рука"}
    messages = [f"{labels[side]} — {reasons.get(code, 'контроллер прервал движение')}"
                for side, (code, _) in results.items() if code != 0]
    return ". ".join(messages) + "." if messages else "Контроллер отменил выполнение маршрута."


def wait(node, condition, timeout, what, interruptible=True):
    deadline = monotonic() + timeout
    while not condition():
        if not rclpy.ok():
            raise RuntimeError(f"ROS stopped while waiting for {what}")
        if monotonic() >= deadline:
            raise RuntimeError(f"Timeout waiting for {what}")
        if hasattr(node, "wait_cycle"):
            node.wait_cycle(interruptible)
        else:
            rclpy.spin_once(node, timeout_sec=.05)


class Playback:
    def __init__(self, node, motion, progress=None, requested_speed=lambda: FULL_SPEED):
        self.node, self.motion = node, motion
        self.progress = progress
        self.state = self.description = None
        self.goals = []
        self.spray = None
        self.contact = None
        self.wet_passes = 0
        self.feedback = {}
        self.started_waiting = None
        self.peak_error = {}
        self.speed = ControllerSpeed(node, requested_speed)
        self.spray_pub = node.create_publisher(Bool, "~/spray_active",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.subscriptions = [
            node.create_subscription(Contacts, "/wash/safety_contacts", self.on_contacts, 10),
            node.create_subscription(JointState, "/joint_states", self.on_state, qos_profile_sensor_data),
            node.create_subscription(String, "/robot_description", self.on_description,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        ]
        self.clients = [ActionClient(node, FollowJointTrajectory,
                        f"/{side}_arm_controller/follow_joint_trajectory") for side in SIDES]

    def on_state(self, msg):
        if set(self.motion.names) <= set(msg.name):
            self.state = msg

    def on_contacts(self, msg):
        if msg.contacts:
            contact = msg.contacts[0]
            self.contact = (contact.collision1.name, contact.collision2.name)

    def contact_error(self):
        barrier = "боковой стенкой" if any("wash_wall" in part for part in self.contact) else "зоной вокруг автомобиля"
        return RinseError(f"Gazebo contact with protective volume: {self.contact}",
                          f"Обнаружен контакт с {barrier}. Вода выключена, движение остановлено.")

    def on_description(self, msg):
        self.description = ET.fromstring(msg.data)

    def check_simulation(self):
        wait(self.node, lambda: self.state is not None and self.description is not None
             and self.node.get_clock().now().nanoseconds > 0
             and self.node.count_publishers("/wash/safety_contacts") > 0,
             90., "Gazebo clock, robot state and contact bridge")
        if self.contact:
            raise self.contact_error()
        plugins = {p.text.strip() for p in self.description.findall("./ros2_control/hardware/plugin")}
        if plugins != {"gz_ros2_control/GazeboSimSystem"}:
            raise RuntimeError("Playback requires GazeboSimSystem")
        if np.max(self.error_at(self.motion.positions[0])) > .005:
            raise RinseError("Gazebo joints do not match the planned start pose",
                             "Роботы сместились относительно начальной точки плана. Пересчитайте маршрут.")

    def error_at(self, expected):
        measured = [self.state.position[self.state.name.index(name)] for name in self.motion.names]
        return abs(np.asarray(measured) - expected)

    def set_spray(self, enabled):
        if enabled != self.spray:
            self.spray_pub.publish(Bool(data=enabled))
            self.wet_passes += int(enabled)
            self.spray = enabled
            self.node.get_logger().info(f"Simulated spray {'ON' if enabled else 'OFF'}")

    def start(self):
        wait(self.node, lambda: all(c.server_is_ready() for c in self.clients), 30., "both controllers")
        wait(self.node, self.speed.ready, 10., "both speed scaling inputs")
        stamp = self.node.get_clock().now() + Duration(seconds=3.)
        pending = [client.send_goal_async(controller_goal(self.motion, side, stamp),
                                          feedback_callback=partial(self.on_feedback, side))
                   for side, client in zip(SIDES, self.clients)]
        try:
            wait(self.node, lambda: all(p.done() for p in pending), 2., "both goal acknowledgments", interruptible=False)
        finally:
            self.goals = [p.result() for p in pending if p.done() and p.result().accepted]
        if len(self.goals) != 2 or self.node.get_clock().now() >= stamp:
            raise RinseError("Both controllers must accept before the scheduled start",
                             "Одна из рук не подтвердила готовность к синхронному старту.")
        self.started_waiting = monotonic()

    def on_feedback(self, side, message):
        sample = message.feedback
        progress = sample.desired.time_from_start
        seconds = progress.sec + progress.nanosec * 1e-9
        stamp = sample.header.stamp
        stamp_seconds = stamp.sec + stamp.nanosec * 1e-9
        self.feedback[side] = (seconds, stamp_seconds, monotonic())
        errors = abs(np.asarray(sample.error.positions))
        self.peak_error[side] = np.maximum(self.peak_error.get(side, 0.), errors)

    def paired_progress(self):
        if len(self.feedback) != len(SIDES):
            return -1., False
        (first, t_first, _), (second, t_second, _) = (self.feedback[side] for side in SIDES)
        first, second = np.minimum([first, second], self.motion.times[-1])
        if abs(first - second) > .10 + abs(t_first - t_second):
            raise RinseError("Controller execution progress diverged",
                             "Руки потеряли согласованность. Вода выключена, движение остановлено.")
        seconds = min(first, second)
        phases = np.searchsorted(self.motion.phase_ends, [first, second], side="right")
        return seconds, bool(phases[0] == phases[1] and spray_at(self.motion, seconds))

    def check_feedback(self, results):
        now = monotonic()
        for side, result in zip(SIDES, results, strict=True):
            _, _, last = self.feedback.get(side, (None, None, self.started_waiting))
            if not result.done() and now - last > 5.:
                raise RinseError(f"No execution feedback from {side}",
                                 "Пропала обратная связь с контроллером. Вода выключена, движение остановлено.")

    def monitor(self, results):
        if self.contact:
            raise self.contact_error()
        seconds, spray = self.paired_progress()
        if any(r.done() and r.result().status != GoalStatus.STATUS_SUCCEEDED for r in results):
            details = {side: (r.result().result.error_code, r.result().result.error_string)
                       for side, r in zip(SIDES, results) if r.done()}
            explanation = describe_controller_failure(details)
            raise RinseError(f"Controller aborted at route progress {seconds:.3f}: {details}. "
                             f"Peak errors: {self.peak_error}", explanation)
        self.check_feedback(results)
        self.speed.update(self.node.get_clock().now().nanoseconds * 1e-9)
        self.set_spray(spray)
        if self.progress:
            self.progress(seconds, self.motion, spray)
        return all(r.done() for r in results)

    def run(self):
        self.check_simulation()
        self.set_spray(False)
        self.start()
        results = [goal.get_result_async() for goal in self.goals]
        wait(self.node, lambda: self.monitor(results),
             self.motion.times[-1] * (FULL_SPEED / MIN_SPEED) * 4 + 120.,
             "complete rinse cycle")
        self.node.get_logger().info(
            f"Both controllers succeeded, {self.wet_passes} spray intervals. Peak joint errors: {self.peak_error}")

    def cancel(self):
        if not rclpy.ok():
            return
        self.set_spray(False)
        terminal = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                    GoalStatus.STATUS_CANCELED)
        pending = [(goal, goal.cancel_goal_async()) for goal in self.goals
                   if goal.status not in terminal]
        wait(self.node, lambda: all(reply.done() for _, reply in pending), 2.,
             "controller cancellation", interruptible=False)
        for goal, reply in pending:
            if not reply.result().goals_canceling and goal.status not in terminal:
                raise RuntimeError("Controller refused to cancel the trajectory")
        results = [goal.get_result_async() for goal, _ in pending]
        wait(self.node, lambda: all(result.done() for result in results), 3.,
             "both controllers to stop", interruptible=False)


    def close(self):
        self.set_spray(False)
        self.speed.close()
        for subscription in self.subscriptions:
            self.node.destroy_subscription(subscription)
        for client in self.clients:
            client.destroy()
        self.node.destroy_publisher(self.spray_pub)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("motion", type=Path)
    args = parser.parse_args(argv)
    motion = load_motion(args.motion)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("rinse_playback", parameter_overrides=[
        rclpy.parameter.Parameter("use_sim_time", value=True)])
    playback = Playback(node, motion)
    try:
        playback.run()
        return 0
    except (RuntimeError, KeyboardInterrupt) as error:
        node.get_logger().error(str(error))
        try:
            playback.cancel()
        except RuntimeError as cancellation_error:
            node.get_logger().error(str(cancellation_error))
        return 1
    finally:
        if rclpy.ok():
            playback.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
