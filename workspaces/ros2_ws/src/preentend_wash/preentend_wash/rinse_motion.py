"""Plan entire rinse strips before planning their dry joint-space connections."""
import argparse
from copy import deepcopy
from dataclasses import replace
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
import rclpy
from geometry_msgs.msg import Pose
from moveit_configs_utils import MoveItConfigsBuilder
from scipy.spatial.transform import Rotation
from moveit_msgs.msg import Constraints, JointConstraint, PlanningSceneComponents
from moveit_msgs.srv import (GetCartesianPath, GetMotionPlan, GetPlanningScene, GetPositionIK,
                             GetPositionFK, GetStateValidity)

from .reference_data import write_json
from .rinse_clearance import fit_wrap, flank_profile, high_wrap
from .rinse_errors import RinseError
from .rinse_kinematics import StrokeKinematics
from .rinse_plan_view import read_plan
from .rinse_reach import call
from .rinse_speed import DEFAULT_SIDE_MODE, SIDE_MODES
from .scan_collision import install
from .wash_cell import TCP_OFFSET


def pose_message(xyz, quat):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = xyz
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = quat
    return pose


def trajectory(message, reverse=False):
    times = np.array([p.time_from_start.sec + 1e-9*p.time_from_start.nanosec for p in message.points])
    positions = np.array([p.positions for p in message.points])
    if reverse and len(times):
        times, positions = times[-1] - times[::-1], positions[::-1]
    if len(times) < 2 or np.any(np.diff(times) <= 0.) or not np.isfinite(positions).all():
        raise RuntimeError("Invalid MoveIt trajectory")
    return list(message.joint_names), times, positions


def join_cartesian_paths(paths):
    if not paths or any(path is None for path in paths):
        return None
    if len(paths) == 1:
        return paths[0]
    (names, first_time, first), (last_names, last_time, last) = paths
    last = last[:, [last_names.index(name) for name in names]]
    if np.max(np.abs(first[-1] - last[0])) > .001:
        return None
    # Both Cartesian searches use the same IK anchor. It is visited once, with water on.
    times = np.r_[first_time, first_time[-1] + last_time[1:] - last_time[0]]
    return names, times, np.vstack((first, last[1:]))


DRY_SCALE = .4
ARMS = ("left", "right")
ARM_GROUPS = tuple(side + "_arm_tcp" for side in ARMS)
SNAKE_SURFACES = ("snake", "snake_wrap", "snake_side")


class PairCollision(RuntimeError):
    def __init__(self, surface, contacts):
        super().__init__(f"{surface}: paired state invalid {contacts}")
        self.between_arms = any(
            first.startswith("left_") and second.startswith("right_")
            or first.startswith("right_") and second.startswith("left_") for first, second in contacts
        )


class UnreachableStroke(RuntimeError):
    def __init__(self, side, stroke):
        super().__init__(f"No continuous {side} pass on {stroke.surface}")
        self.side, self.stroke = side, stroke


class DryConnectionError(RuntimeError):
    def __init__(self, surface, error):
        super().__init__(f"{surface}: {error}")
        self.surface = surface


class PassPlanningError(RinseError):
    def __init__(self, index, original, failure):
        areas = {"wrap": "перед, верх и зад", "side": "боковины", "snake": "непрерывный смыв",
                 "snake_wrap": "верх и торцы", "snake_side": "боковины"}
        area = areas.get(original[0].surface, original[0].surface)
        super().__init__(f"Pass {index}: {failure}", f"Проход {index} ({area}). {planning_detail(failure)}")
        self.strokes = (((failure.side, failure.stroke),) if isinstance(failure, UnreachableStroke)
                        else tuple(zip(ARMS, original, strict=True)))


def planning_detail(failure):
    if isinstance(failure, UnreachableStroke):
        arm = "Левая" if failure.side == "left" else "Правая"
        return f"{arm} рука не может непрерывно пройти рабочую линию."
    if isinstance(failure, DryConnectionError):
        connection = "подвод" if failure.surface == "approach" else "сухой переброс"
        return f"MoveIt не нашёл безопасный {connection}."
    if isinstance(failure, PairCollision):
        return "При проверке положений рук найдено столкновение."
    return str(failure)


def stroke_variants(stroke, side, *, lowest=False):
    yield stroke
    base = Rotation.from_quat(stroke.quaternions)
    tcp = stroke.positions + base.apply(TCP_OFFSET)
    if stroke.surface == "wrap":
        for roll in (-15., 15., -25.):
            rot = base * Rotation.from_euler("x", roll, degrees=True)
            yield replace(stroke, positions=tcp - rot.apply(TCP_OFFSET), quaternions=rot.as_quat())
    if stroke.surface == "side":
        rot = base * Rotation.from_euler("y", -10., degrees=True)
        sign = 1. if side == "left" else -1.
        for offset, lift in ((.025, 0.), (.08, 0.), (.08, .08 if lowest else .035)):
            yield replace(stroke, positions=tcp + [0., sign * offset, lift] - rot.apply(TCP_OFFSET),
                          quaternions=rot.as_quat())
    if stroke.surface in SNAKE_SURFACES:
        for tilt in (8., -8., 15., -15.):
            rot = base * Rotation.from_euler("y", tilt, degrees=True)
            yield replace(stroke, positions=tcp - rot.apply(TCP_OFFSET), quaternions=rot.as_quat())


def retime_pair(paths, lead):
    result = []
    for (names, times, positions), direction in zip(paths, (-1., 1.), strict=True):
        fraction = times / times[-1]
        warped = fraction + direction * lead * np.sin(np.pi * fraction)
        warped[-1] = 1.
        result.append((names, warped * times[-1], positions))
    return result


def limit_rail_speed(names, times, positions, limits, scale=1., cap=np.inf):
    rails = [i for i, name in enumerate(names) if name.endswith("_linear_axis_joint")]
    if not rails:
        return times
    velocities = np.abs(np.diff(positions[:, rails], axis=0)) / np.diff(times)[:, None]
    maximum = np.minimum(cap, scale * np.array([limits[names[i]]["max_velocity"] for i in rails]))
    return times * max(1., np.max(velocities / maximum))


def local_connection(names, start, target, limits, velocity_scale=DRY_SCALE,
                     acceleration_scale=DRY_SCALE):
    delta = np.asarray(target) - start
    if np.max(abs(delta)) < 1e-8:
        return names, np.array([0., .02]), np.vstack((start, target))
    velocity = np.array([limits[n]["max_velocity"] for n in names]) * velocity_scale
    acceleration = np.array([limits[n]["max_acceleration"] for n in names]) * acceleration_scale
    duration = max(.12, np.max(1.88 * abs(delta) / velocity),
                   np.sqrt(np.max(5.78 * abs(delta) / acceleration)))
    unit = np.linspace(0., 1., int(np.ceil(duration / .05)) + 1)
    blend = unit**3 * (10. + unit * (-15. + 6. * unit))
    return names, unit * duration, start + blend[:, None] * delta


def time_joint_samples(positions, times, velocities, accelerations):
    intervals = np.diff(times)
    speeds = np.diff(positions, axis=0) / intervals[:, None]
    padded = np.vstack((np.zeros(speeds.shape[1]), speeds, np.zeros(speeds.shape[1])))
    midpoints = .5 * (np.r_[0., intervals] + np.r_[intervals, 0.])
    accel = np.diff(padded, axis=0) / midpoints[:, None]
    factor = max(1., np.max(abs(speeds) / velocities), np.sqrt(np.max(abs(accel) / accelerations)))
    return (times - times[0]) * factor


def retime_snake(positions, times, velocities, accelerations):
    """Lengthen the intervals that need it, especially at wet right-angle turns."""
    steps = np.diff(positions, axis=0)
    intervals = np.maximum(np.diff(times), np.max(abs(steps) / velocities, axis=1))
    knots = np.arange(len(positions))
    for _ in range(80):
        speeds = steps / intervals[:, None]
        speeds = np.pad(speeds, ((1, 1), (0, 0)))
        half_intervals = .5 * (np.r_[0., intervals] + np.r_[intervals, 0.])
        ratios = abs(np.diff(speeds, axis=0)) / (half_intervals[:, None] * accelerations)
        axis = np.argmax(ratios, axis=1)
        peak = ratios[knots, axis]
        if np.max(peak) <= 1.0001:
            break
        # Slowing the already slower segment can increase the speed jump.
        scale = np.sqrt(np.maximum(1., peak))
        incoming_faster = abs(speeds[:-1][knots, axis]) > abs(speeds[1:][knots, axis])
        before = np.where(incoming_faster, scale, 1.)
        after = np.where(incoming_faster, 1., scale)
        intervals *= np.maximum(after[:-1], before[1:])
    return time_joint_samples(positions, np.r_[0., intervals.cumsum()], velocities, accelerations)


def retime_working_snake(positions, times, velocities, accelerations, requested_duration):
    retained = retime_snake(positions, times, velocities, accelerations)
    if not 0. < requested_duration < times[-1]:
        return retained
    requested = times * (requested_duration / times[-1])
    requested = retime_snake(positions, requested, velocities, accelerations)
    # The local acceleration solver can converge to different valid timings.
    return min((retained, requested), key=lambda timing: timing[-1])


def side_profile(stroke, sign, lower, upper, yaw):
    """Keep the spray centre fixed while turning towards the rail end."""
    base = Rotation.from_quat(stroke.quaternions)
    tcp = stroke.positions + base.apply(TCP_OFFSET)
    # Start steering before the nominal 85 cm carriage offset runs out.
    u = np.clip((tcp[:, 0] - upper + 1.05) / .52, 0., 1.)
    turn = sign * yaw * u**2 * (3. - 2. * u)
    rotation = Rotation.from_euler("z", turn, degrees=True) * base
    xyz = tcp - rotation.apply(TCP_OFFSET)
    rails = np.clip(xyz[:, 0] + .85, lower + .01, upper - .01)
    return xyz, rotation, rails


def side_sections(pair):
    """Keep each end turn intact and allow a dry reconfiguration near mid-car."""
    left, right = pair
    if left.surface != "snake_side" or right.surface != left.surface or len(left.times) != len(right.times):
        return
    x = left.positions[:, 0] + Rotation.from_quat(left.quaternions).apply(TCP_OFFSET)[:, 0]
    span = np.ptp(x)
    if span < 1e-6:
        return
    center = (x.min() + x.max()) / 2
    # Require a substantial excursion between crossings to ignore jitter.
    cuts = [0]
    for i in np.flatnonzero(np.diff(x >= center)):
        cut = i if abs(x[i] - center) < abs(x[i+1] - center) else i+1
        if cut > cuts[-1] and np.max(abs(x[cuts[-1]:cut] - center)) >= .2 * span:
            cuts.append(cut)
    if len(cuts) > 1 and np.max(abs(x[cuts[-1]:] - center)) < .2 * span:
        cuts.pop()
    if len(cuts) == 1:
        return
    cuts.append(len(x) - 1)
    for start, end in zip(cuts, cuts[1:]):
        # Share the boundary pose so no segment of the spray path is skipped.
        section = slice(start, end + 1)
        yield tuple(replace(s, times=s.times[section] - s.times[start],
                            positions=s.positions[section], quaternions=s.quaternions[section]) for s in pair)


def work_lanes(arms):
    lanes = [[stroke for stroke in arm.strokes if stroke.spray] for arm in arms]
    if not lanes[0] or [stroke.surface for stroke in lanes[0]] != [stroke.surface for stroke in lanes[1]]:
        raise ValueError("Expected matching nonempty rinse passes")
    return lanes


class Planner:
    def __init__(self, node, speed_factor=1., transfer_speed_factor=5., *, transfer_group="rinse_arms",
                 side_mode=DEFAULT_SIDE_MODE, planes=None):
        self.node = node
        if side_mode not in SIDE_MODES:
            raise ValueError(f"Unknown side mode: {side_mode}")
        self.side_mode = side_mode
        self.planes = planes
        self.transfer_group = transfer_group
        self.speed_factor = speed_factor
        self.transfer_speed_factor = transfer_speed_factor
        self.rng = np.random.default_rng(17)
        self.fk = node.create_client(GetPositionFK, "/compute_fk")
        self.ik = node.create_client(GetPositionIK, "/compute_ik")
        self.cart = node.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.motion = node.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.valid = node.create_client(GetStateValidity, "/check_state_validity")
        scene = node.create_client(GetPlanningScene, "/get_planning_scene")
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ROBOT_STATE
        self.state = call(node, scene, req).scene.robot_state
        self.seed_state = deepcopy(self.state)
        self.names = list(self.state.joint_state.name)
        self.phases = []
        self.kinematics = {}
        config = Path(get_package_share_directory("preentend_moveit_config")) / "config/joint_limits.yaml"
        self.limits = yaml.safe_load(config.read_text())["joint_limits"]

    @property
    def wet_velocity_scale(self):
        return min(1., .25 * self.speed_factor)

    @property
    def dry_velocity_scale(self):
        return min(1., DRY_SCALE * self.transfer_speed_factor)

    def candidate(self, side, stroke, attempt):
        fractions = ((0., 1., .45, .55, .25, .75, .5)
                     if stroke.surface in SNAKE_SURFACES else (0., 1., .5, .25, .75))
        i = round(fractions[attempt % len(fractions)] * (len(stroke.positions) - 1))
        result = self.anchor_ik(side, stroke, i, attempt, seed_joints=attempt >= len(fractions))
        if result.error_code.val != 1:
            return None
        poses = [pose_message(p, q) for p, q in zip(stroke.positions, stroke.quaternions)]
        paths = []
        if i > 0:
            paths.append(self.cartesian(side, result.solution, poses[i::-1], reverse=True))
            if paths[0] is None:
                return None
        if i < len(poses) - 1:
            paths.append(self.cartesian(side, result.solution, poses[i:], reverse=False))
        return join_cartesian_paths(paths)

    def anchor_ik(self, side, stroke, i, attempt, *, seed_joints, start=None):
        seed = deepcopy(self.state if start is None else start)
        goal = GetPositionIK.Request()
        request = goal.ik_request
        request.group_name = side + "_arm_tcp"
        request.ik_link_name = side + "_end_effector_link"
        request.pose_stamped.header.frame_id = "world"
        request.pose_stamped.pose = pose_message(stroke.positions[i], stroke.quaternions[i])
        request.robot_state = seed
        request.avoid_collisions = True
        request.timeout.nanosec = 120_000_000
        rail = self.names.index(side + "_linear_axis_joint")
        if attempt:
            seed.joint_state.position[rail] = self.tcp_rail_seed(stroke, i)
        if seed_joints:
            for j, name in enumerate(self.names):
                if j != rail and name.startswith(side + "_"):
                    seed.joint_state.position[j] += self.rng.uniform(-2., 2.)
        return call(self.node, self.ik, goal)

    @staticmethod
    def tcp_rail_seed(stroke, index):
        position = stroke.positions[index, 0] + Rotation.from_quat(stroke.quaternions[index]).apply(TCP_OFFSET)[0]
        return float(np.clip(position, -2.7, 2.7))

    def cartesian(self, side, start, poses, reverse):
        req = GetCartesianPath.Request()
        req.group_name, req.link_name = side + "_arm_tcp", side + "_end_effector_link"
        req.start_state = start
        req.header.frame_id = "world"
        req.max_step, req.avoid_collisions = .025, True
        req.max_velocity_scaling_factor = self.wet_velocity_scale
        req.max_acceleration_scaling_factor = .5
        req.waypoints = poses
        result = call(self.node, self.cart, req)
        if result.error_code.val != 1 or result.fraction < 1.:
            return None
        try:
            path = trajectory(result.solution.joint_trajectory, reverse)
        except RuntimeError:
            return None
        if np.max(np.abs(np.diff(path[2], axis=0))) > .4:
            return None
        return path

    def work(self, side, stroke, retry, candidate_limit=8):
        if stroke.surface in SNAKE_SURFACES:
            tracked = self.track_snake(side, stroke, retry)
            if tracked is not None:
                return tracked
        for attempt in range(retry, retry + candidate_limit):
            path = self.candidate(side, stroke, attempt)
            if path is not None:
                return path
        path = self.follow_work_samples(side, stroke, retry)
        if path is not None:
            return path
        raise UnreachableStroke(side, stroke)

    def arm_model(self, side):
        if not self.kinematics:
            config = MoveItConfigsBuilder("preentend", package_name="preentend_moveit_config").robot_description()
            description = config.to_moveit_configs().robot_description["robot_description"]
            self.kinematics = {arm: StrokeKinematics(description, f"{arm}_end_effector_link") for arm in ARMS}
        return self.kinematics[side]

    def track_snake(self, side, stroke, retry):
        model = self.arm_model(side)
        for attempt in (retry, retry + 1):
            step = 1 if attempt % 2 == 0 else -1
            start_index = 0 if step == 1 else len(stroke.positions) - 1
            result = self.anchor_ik(side, stroke, start_index, attempt, seed_joints=retry > 0,
                                    start=self.seed_state)
            if result.error_code.val != 1:
                continue
            seed = result.solution.joint_state
            initial = np.array([seed.position[seed.name.index(n)] for n in model.names])
            path = self.track_from_anchor(side, stroke, model, initial, step)
            if path is not None:
                return path
        return None

    def track_from_anchor(self, side, stroke, model, initial, step):
        xyz, quaternions = stroke.positions[::step], stroke.quaternions[::step]
        tcp_x = xyz[:, 0] + Rotation.from_quat(quaternions).apply(TCP_OFFSET)[:, 0]
        for offset in (0., -.95, .95, -.65, .65, -.35, .35):
            rails = np.clip(tcp_x + offset, model.lower[0], model.upper[0])
            joints = model.track(xyz, quaternions, initial, rails, self.checkpoint)
            if len(joints) != len(xyz) or not self.working_states_valid(side, model.names, joints):
                continue
            joints = joints[::step]
            # Keep both hands on the same station clock until the paired path is timed.
            times = (stroke.times - stroke.times[0]) / self.speed_factor
            return model.names, times, joints
        return None

    def working_states_valid(self, side, names, joints):
        request = GetStateValidity.Request()
        request.group_name = f"{side}_arm_tcp"
        request.robot_state = deepcopy(self.seed_state)
        positions = np.array(request.robot_state.joint_state.position)
        indices = [self.names.index(n) for n in names]
        for row in np.vstack((joints[::3], joints[-1])):
            positions[indices] = row
            request.robot_state.joint_state.position = positions.tolist()
            if not call(self.node, self.valid, request).valid:
                return False
        return True

    def sample_ik(self, side, start, pose, indices, rail, reference, sequential, *, rail_window=.095):
        req = GetPositionIK.Request()
        goal = req.ik_request
        goal.group_name, goal.ik_link_name = side + "_arm_tcp", side + "_end_effector_link"
        goal.pose_stamped.header.frame_id = "world"
        goal.pose_stamped.pose = pose
        goal.avoid_collisions = True
        goal.timeout.nanosec = 25_000_000
        goal.robot_state = deepcopy(start)
        scale = rail_window / .095
        for shift in scale * np.array([0., .02, -.02, .065, -.065, .11, -.11]):
            seed = reference.copy()
            seed[rail] += shift
            goal.robot_state.joint_state.position = seed.tolist()
            result = call(self.node, self.ik, req)
            if result.error_code.val != 1:
                continue
            state = result.solution.joint_state
            result_q = np.array([state.position[state.name.index(n)] for n in self.names])
            delta = abs(result_q - reference)
            if not sequential or (delta[rail] <= rail_window and np.max(delta[indices]) <= .36):
                return result_q
        return None

    def follow_work_samples(self, side, stroke, attempt):
        """Track the same geometric poses while trying nearby redundant rail positions."""
        indices = [i for i, name in enumerate(self.names) if name.startswith(side + "_")]
        names = [self.names[i] for i in indices]
        rail = self.names.index(side + "_linear_axis_joint")
        reverse = attempt % 2 == 1
        order = range(len(stroke.positions) - 1, -1, -1) if reverse else range(len(stroke.positions))
        start = deepcopy(self.state)
        reference = np.array(start.joint_state.position)
        if attempt >= 2:
            reference[indices] += self.rng.uniform(-1.8, 1.8, len(indices))
        rail_window = .095
        if stroke.surface in SNAKE_SURFACES:
            end = order[0]
            reference[rail] = self.tcp_rail_seed(stroke, end)
            rail_window = .15
        positions = []
        for index in order:
            pose = pose_message(stroke.positions[index], stroke.quaternions[index])
            reference = self.sample_ik(side, start, pose, indices, rail, reference, bool(positions),
                                       rail_window=rail_window)
            if reference is None:
                return None
            positions.append(reference[indices])
        positions = np.asarray(positions[::-1] if reverse else positions)
        velocities = self.wet_velocity_scale * np.array([self.limits[n]["max_velocity"] for n in names])
        acceleration = .5 * np.array([self.limits[n]["max_acceleration"] for n in names])
        times = time_joint_samples(positions, stroke.times / self.speed_factor, velocities, acceleration)
        return names, times, positions

    def dry(self, names, target, group="rinse_arms", planner="RRTConnect"):
        req = GetMotionPlan.Request()
        plan = req.motion_plan_request
        plan.group_name, plan.start_state = group, self.state
        plan.allowed_planning_time, plan.num_planning_attempts = 1.25, 1
        plan.planner_id = planner
        plan.max_velocity_scaling_factor = self.dry_velocity_scale
        plan.max_acceleration_scaling_factor = self.dry_velocity_scale
        constraints = Constraints()
        constraints.joint_constraints = [JointConstraint(joint_name=n, position=q,
            tolerance_above=.0001, tolerance_below=.0001, weight=1.) for n, q in zip(names, target)]
        plan.goal_constraints = [constraints]
        result = call(self.node, self.motion, req).motion_plan_response
        if result.error_code.val != 1:
            raise RuntimeError(f"Dry motion: MoveIt {result.error_code.val}")
        path = trajectory(result.trajectory.joint_trajectory)
        # Include the precise target instead of leaving a tolerance-sized gap.
        path[2][-1] = [target[names.index(n)] for n in path[0]]
        return path

    def combine(self, paths, surface, spray, minimum=0., *, lead=0.):
        if lead:
            paths = retime_pair(paths, lead)
        duration = max(minimum, *(t[-1] for _, t, _ in paths))
        knots = np.unique(np.concatenate([t/t[-1]*duration for _, t, _ in paths]))
        knots = knots[np.r_[True, np.diff(knots) > 1e-8]]
        q = np.tile(self.state.joint_state.position, (len(knots), 1))
        for names, times, positions in paths:
            sample = knots/duration * times[-1]
            for name, column in zip(names, positions.T):
                q[:, self.names.index(name)] = np.interp(sample, times, column)
        initial = np.asarray(self.state.joint_state.position)
        if np.max(np.abs(q[0] - initial)) > .001:
            raise RuntimeError("Discontinuous phase start")
        q[0] = initial
        self.check_combined(q, surface, spray)
        knots = self.time_combined(q, knots, surface, spray, minimum, lead)
        self.state.joint_state.position = q[-1].tolist()
        self.phases.append(dict(surface=surface, spray=spray, time_s=knots.tolist(),
                                positions=q.tolist()))

    def time_combined(self, positions, knots, surface, spray, minimum, lead):
        snake = spray and surface in SNAKE_SURFACES
        if lead or snake:
            velocity = self.wet_velocity_scale * np.array([self.limits[n]["max_velocity"] for n in self.names])
            acceleration = .5 * np.array([self.limits[n]["max_acceleration"] for n in self.names])
            if surface in SNAKE_SURFACES:
                # Apply the rail reserve locally, before calculating the acceleration profile.
                velocity[[n.endswith("_linear_axis_joint") for n in self.names]] *= .90
            if snake:
                knots = retime_working_snake(positions, knots, velocity, acceleration, minimum)
            else:
                knots = time_joint_samples(positions, knots, velocity, acceleration)
        if spray:
            return limit_rail_speed(self.names, knots, positions, self.limits, scale=.90)
        return limit_rail_speed(self.names, knots, positions, self.limits, cap=.10 * self.transfer_speed_factor)

    def check_combined(self, q, surface, spray):
        linear_step, angular_step = (.01, .035) if spray else (.005, .016)
        spacing = np.array([linear_step if "linear_axis" in n else angular_step for n in self.names])
        req = GetStateValidity.Request()
        req.robot_state = deepcopy(self.state)
        for a, b in zip(q, q[1:]):
            count = max(1, int(np.ceil(np.max(abs(b-a)/spacing))))
            for fraction in np.linspace(0., 1., count+1):
                req.robot_state.joint_state.position = (a + fraction*(b-a)).tolist()
                result = call(self.node, self.valid, req)
                if not result.valid:
                    contacts = [(c.contact_body_1,c.contact_body_2) for c in result.contacts]
                    raise PairCollision(surface, contacts)

    def combine_wet(self, wet, surface, minimum):
        for lead in (0., .16, -.16, .27, -.27):
            try:
                self.combine(wet, surface, True, minimum, lead=lead)
                return
            except PairCollision as error:
                if not error.between_arms or lead == -.27:
                    raise

    def tcp_positions(self, state):
        links = [f"{side}_end_effector_link" for side in ARMS]
        req = GetPositionFK.Request(fk_link_names=links, robot_state=state)
        req.header.frame_id = "world"
        result = call(self.node, self.fk, req)
        if result.error_code.val != 1 or len(result.pose_stamped) != len(links):
            raise RuntimeError("Could not evaluate transfer TCP with MoveIt FK")
        poses = [item.pose for item in result.pose_stamped]
        rotations = Rotation.from_quat([[p.orientation.x, p.orientation.y, p.orientation.z,
                                         p.orientation.w] for p in poses])
        return np.array([[p.position.x, p.position.y, p.position.z] for p in poses]) + rotations.apply(TCP_OFFSET)

    def transfer_score(self, phase, state):
        joints = np.asarray(phase["positions"])
        limits = np.array([self.limits[n]["max_velocity"] for n in self.names])
        increments = np.abs(np.diff(joints, axis=0)) / limits
        travel = np.r_[0., np.cumsum(increments.max(axis=1))]
        sample = np.unique(np.searchsorted(travel, np.linspace(0., travel[-1], 33)))
        state = deepcopy(state)
        tcp = []
        for q in joints[sample]:
            state.joint_state.position = q.tolist()
            tcp.append(self.tcp_positions(state))
        tcp = np.array(tcp)
        phase["tcp_m"] = tcp.transpose(1, 0, 2).tolist()
        length = np.linalg.norm(np.diff(tcp, axis=0), axis=2).sum(axis=0)
        chord = np.linalg.norm(tcp[-1] - tcp[0], axis=1)
        joint_travel = increments.sum()
        excess = sum(length - chord)
        score = sum(length) + .08 * joint_travel + .035 * phase["time_s"][-1]
        return float(score), bool(excess <= .12 + .20 * sum(chord))

    def transfer_options(self, wet, retry):
        names = [n for arm_names, _, _ in wet for n in arm_names]
        target = np.concatenate([q[0] for _, _, q in wet])
        initial = dict(zip(self.names, self.state.joint_state.position))
        current = np.array([initial[name] for name in names])
        yield lambda: [local_connection(names, current, target, self.limits,
                                        self.dry_velocity_scale, self.dry_velocity_scale)]
        planners = ("RRTConnect", "RRTstar") if retry % 2 == 0 else ("RRTstar", "RRTConnect")
        for planner in planners:
            yield lambda planner=planner: [self.dry(names, target, self.transfer_group, planner)]
        yield lambda: [self.dry(arm_names, q[0], group) for (arm_names, _, q), group
                       in zip(wet, ARM_GROUPS, strict=True)]

    def connect(self, wet, surface, retry):
        initial = deepcopy(self.state)
        count = len(self.phases)
        best = None
        failure = None
        for index, option in enumerate(self.transfer_options(wet, retry)):
            try:
                self.combine(option(), surface, False)
                phase = self.phases[-1]
                cost, compact = self.transfer_score(phase, initial)
                if best is None or cost < best[0]:
                    best = (cost, phase)
            except RuntimeError as error:
                failure = error
            finally:
                self.state = deepcopy(initial)
                del self.phases[count:]
            if index == 0 and best and compact:
                break
        if best:
            _, phase = best
            self.state.joint_state.position = phase["positions"][-1]
            self.phases.append(phase)
            return
        try:
            order = (retry % 2, 1 - retry % 2)
            for arm in order:
                names, _, q = wet[arm]
                start = deepcopy(self.state)
                self.combine([self.dry(names, q[0], ARM_GROUPS[arm])], surface, False)
                self.transfer_score(self.phases[-1], start)
        except RuntimeError as error:
            self.state = initial
            del self.phases[count:]
            raise RuntimeError(f"Dry {surface}: simultaneous ({failure}); sequential ({error})") from error

    def checkpoint(self):
        check = getattr(self.node, "checkpoint", None)
        if check:
            check()

    def pair(self, index, pair, sides, *, lowest=False):
        current = deepcopy(self.state)
        count = len(self.phases)
        variants = [stroke_variants(stroke, side, lowest=lowest) for side, stroke in zip(sides, pair, strict=True)]
        failure = None
        for variant, strokes in enumerate(zip(*variants, strict=True)):
            for retry in (0, 5):
                self.checkpoint()
                try:
                    self.try_pair(index, strokes, sides, retry)
                    return
                except RuntimeError as error:
                    self.state = deepcopy(current)
                    del self.phases[count:]
                    failure = error
                    print(f"Pass {index}, variant {variant+1}, seed {retry}: {error}", flush=True)
        raise failure

    def try_pair(self, index, strokes, sides, retry):
        wet = [self.work(side, stroke, retry) for side, stroke in zip(sides, strokes, strict=True)]
        surface = strokes[0].surface
        requested_time = max(stroke.times[-1] - stroke.times[0] for stroke in strokes)
        connection = "approach" if index == 1 else "transfer"
        minimum = requested_time / self.speed_factor
        if surface == "snake_wrap":
            self.check_wet_endpoints(wet)
        self.checked_pair(wet, connection, surface, retry, minimum)

    def check_wet_endpoints(self, wet):
        instance = GetStateValidity.Request()
        instance.robot_state = deepcopy(self.state)
        for index in (0, -1):
            positions = dict(zip(self.names, self.state.joint_state.position))
            for names, _, configurations in wet:
                positions.update(zip(names, configurations[index]))
            instance.robot_state.joint_state.position = [positions[name] for name in self.names]
            result = call(self.node, self.valid, instance)
            if not result.valid:
                contacts = [(entry.contact_body_1, entry.contact_body_2) for entry in result.contacts]
                raise PairCollision("snake_wrap endpoints", contacts)

    def checked_pair(self, wet, connection, surface, retry, minimum):
        try:
            self.connect(wet, connection, retry)
        except RuntimeError as error:
            if connection != "transfer":
                raise DryConnectionError(connection, error) from error
            # Reconfigure in the known starting pose if the direct transfer is blocked.
            start = self.seed_state.joint_state
            home = dict(zip(start.name, start.position))
            via = [(names, None, [[home[n] for n in names]]) for names, _, _ in wet]
            try:
                self.connect(via, connection, retry)
                self.connect(wet, connection, retry + 1)
            except RuntimeError as via_error:
                raise DryConnectionError(connection, via_error) from via_error
        self.combine_wet(wet, surface, minimum)

    def run(self, arms, progress=None):
        lanes = work_lanes(arms)
        sides = ARMS
        home = dict(zip(self.names, self.state.joint_state.position))
        for index, pair in enumerate(zip(*lanes), 1):
            self.plan_pass(index, pair, sides, lowest=index == len(lanes[0]))
            if progress:
                progress(index, len(lanes[0]), pair[0].surface)
        self.return_home(home, sides)

    def rail_path(self, side, stroke, scale, yaw, pitch):
        model = self.arm_model(side)
        sign = 1. if side == "left" else -1.
        if stroke.surface == "snake_wrap":
            xyz = stroke.positions
            rotation = Rotation.from_quat(stroke.quaternions)
            wrist = xyz - rotation.apply([.075, 0., 0.])
            if pitch is not None:
                scale = 1. - .20 * np.clip((sign*wrist[:, 1] - .75)/.25, 0., 1.)
            rails = np.clip(scale * wrist[:, 0], model.lower[0] + .02, model.upper[0] - .02)
            direction = sign * np.sign(xyz[0, 0])
            seed = [rails[0], -sign*1.55, .8, -.4, 1.55*direction, -1.55, -1.2*direction]
        else:
            if pitch is None:
                xyz, rotation, rails = side_profile(stroke, sign, model.lower[0], model.upper[0], yaw)
            else:
                if isinstance(pitch, tuple):
                    # The two wrists can need different tilt near the upper rail end.
                    pitch, boost = pitch[0 if sign > 0 else 1]
                    x, _, z = stroke.positions.T
                    pitch += boost * np.clip((z - 1.15)/.35, 0., 1.) * np.clip((x - .8)/.7, 0., 1.)
                xyz, rotation = flank_profile(stroke, sign, yaw, pitch, wide=yaw >= 38.,
                                               extra_clearance=scale > 1.)
                rails = np.clip(xyz[:, 0] + .85*scale, model.lower[0] + .01, model.upper[0] - .01)
            seed = [rails[0], -2.7*sign, -.6, -.9, -1.55*sign, -1., -1.3*sign]
        joints = model.track_fixed_rail(xyz, rotation.as_matrix(), np.array(seed), rails, self.checkpoint)
        if joints is None or not self.working_states_valid(side, model.names, joints):
            return None
        return model.names, (stroke.times - stroke.times[0]) / self.speed_factor, joints

    def continuous_sides(self, pair, sides, *, high=False):
        surface = pair[0].surface
        wrap = surface == "snake_wrap"
        profiles = ([(scale, 0., None) for scale in (1., .85, .75)] if wrap else
                    [(1., yaw, None) for yaw in (0., 10., 18., 22.)] +
                    [(1., 0., 18.), (1., 12., 14.), (1., 24., 17.)])
        if high:
            profiles = [(1., 0., -18.)]
        elif not wrap:
            profiles.extend([(.95/.85, 24., 17.), (.95/.85, 32., 13.),
                             (1., 38., 13.), (1., 38., 18.),
                             (1., 38., ((13., 0.), (18., 12.))),
                             (1., 38., ((18., 12.), (13., 0.)))])
        for scale, yaw, pitch in profiles:
            wet = []
            for side, stroke in zip(sides, pair, strict=True):
                path = self.rail_path(side, stroke, scale, yaw, pitch)
                if path is None:
                    break
                wet.append(path)
            if len(wet) != 2:
                continue
            current, count = deepcopy(self.state), len(self.phases)
            try:
                if wrap:
                    self.check_wet_endpoints(wet)
                self.checked_pair(wet, "approach" if wrap else "transfer", surface, 0,
                                  max(t[-1] for _, t, _ in wet))
            except RuntimeError as error:
                self.state = current
                del self.phases[count:]
                print(f"{surface} rail profile rejected: {error}", flush=True)
                continue
            print(f"{surface} continuous, scale={scale}, yaw={yaw}, pitch={pitch}", flush=True)
            return True
        return False

    def plan_pass(self, index, pair, sides, *, lowest=False):
        original = pair
        if pair[0].surface == "snake_wrap" and self.planes is not None:
            pair = tuple(fit_wrap(stroke, self.planes) for stroke in pair)
        if pair[0].surface in ("snake_wrap", "snake_side") and self.side_mode == "egor_v2":
            if self.continuous_sides(pair, sides):
                return
            if pair[0].surface == "snake_wrap" and self.planes is not None:
                high = tuple(fit_wrap(high_wrap(t, sign), self.planes)
                             for t, sign in zip(original, (1., -1.), strict=True))
                if self.continuous_sides(high, sides, high=True):
                    return
            print("Continuous rail profile unavailable, retrying standard planning", flush=True)
        try:
            try:
                self.pair(index, pair, sides, lowest=lowest)
                return
            except UnreachableStroke:
                if self.side_mode == "david_v1":
                    raise
                sections = list(side_sections(pair))
                if not sections:
                    raise
            print(f"Pass {index}: retrying side path in {len(sections)} paired sections", flush=True)
            current, count = deepcopy(self.state), len(self.phases)
            try:
                for section in sections:
                    self.pair(index, section, sides, lowest=lowest)
            except RuntimeError:
                self.state = current
                del self.phases[count:]
                raise
        except RuntimeError as error:
            raise PassPlanningError(index, pair, error) from error


    def return_home(self, home, sides):
        home_paths = []
        for side in sides:
            names = [n for n in self.names if n.startswith(side + "_")]
            home_paths.append((names, None, [[home[n] for n in names]]))
        previous = deepcopy(self.state)
        count = len(self.phases)
        for retry in range(12):
            try:
                self.connect(home_paths, "exit", retry)
                self.hold_at_home()
                return
            except RuntimeError:
                self.state = deepcopy(previous)
                del self.phases[count:]
                if retry == 11:
                    raise


    def hold_at_home(self):
        pose = list(self.state.joint_state.position)
        # Allow the Gazebo position controller to settle before the terminal tolerance check.
        self.phases.append(dict(surface="settle", spray=False, time_s=[0., 1.25],
                                positions=[pose, pose.copy()]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plan", type=Path)
    parser.add_argument("prepared_dir", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    arms, data = read_plan(args.plan)
    rclpy.init()
    node = rclpy.create_node("paired_rinse_motion")
    try:
        local_floor = data["settings"].get("floor_z_m")
        floor_z = 0. if local_floor is None else local_floor + data["vehicle_origin_m"][2]
        planes = install(node, args.prepared_dir, call, floor_z)
        planner = Planner(node, planes=planes)
        planner.run(arms)
        write_json(args.output, dict(executable=False, joint_names=planner.names,
                                     phases=planner.phases))
    finally:
        node.destroy_node()
        rclpy.shutdown()
