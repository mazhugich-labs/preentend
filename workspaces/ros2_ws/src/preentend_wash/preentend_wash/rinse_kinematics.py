"""Follow a Cartesian stroke while using the rail to avoid joint limits."""

from xml.etree import ElementTree as ET

import numpy as np
import PyKDL as kdl
from scipy.spatial.transform import Rotation


def joint_limits(joint):
    limit = joint.find("limit")
    margin = .03 if joint.get("type") == "prismatic" else .08
    return float(limit.get("lower")) + margin, float(limit.get("upper")) - margin


def joint_origin(joint):
    origin = joint.find("origin")
    if origin is None:
        return kdl.Frame()
    xyz = map(float, origin.get("xyz", "0 0 0").split())
    rpy = map(float, origin.get("rpy", "0 0 0").split())
    return kdl.Frame(kdl.Rotation.RPY(*rpy), kdl.Vector(*xyz))


class StrokeKinematics:
    def __init__(self, description, tip):
        robot = ET.fromstring(description)
        parents = {joint.find("child").get("link"): joint for joint in robot.findall("joint")}
        entries = []
        while tip in parents:
            joint = parents[tip]
            entries.append((tip, joint))
            tip = joint.find("parent").get("link")

        names, limits = [], []
        self.chain = kdl.Chain()
        for link, joint in reversed(entries):
            origin = joint_origin(joint)
            name, kind = joint.get("name"), joint.get("type")
            if kind == "fixed":
                axis = kdl.Joint(name, kdl.Joint.Fixed)
            else:
                vector = kdl.Vector(*map(float, joint.find("axis").get("xyz").split()))
                motion = {"prismatic": kdl.Joint.TransAxis, "revolute": kdl.Joint.RotAxis}[kind]
                axis = kdl.Joint(name, origin.p, origin.M * vector, motion)
                names.append(name)
                limits.append(joint_limits(joint))
            self.chain.addSegment(kdl.Segment(link, axis, origin))
        if not names or not names[0].endswith("_linear_axis_joint"):
            raise ValueError(f"No linear axis in Cartesian chain {names}")
        self.names = names
        self.lower, self.upper = np.array(limits).T
        self.fk = kdl.ChainFkSolverPos_recursive(self.chain)
        self.jacobian = kdl.ChainJntToJacSolver(self.chain)
        self.joints = kdl.JntArray(len(names))
        self.jac = kdl.Jacobian(len(names))
        self.frame = kdl.Frame()

    def evaluate(self, positions):
        for index, value in enumerate(positions):
            self.joints[index] = value
        if self.fk.JntToCart(self.joints, self.frame) < 0 or self.jacobian.JntToJac(self.joints, self.jac) < 0:
            raise RuntimeError("Unable to evaluate tool kinematics")
        xyz = np.array([self.frame.p[i] for i in range(3)])
        orientation = np.array([[self.frame.M[i, j] for j in range(3)] for i in range(3)])
        jacobian = np.array([[self.jac[i, j] for j in range(len(positions))] for i in range(6)])
        return xyz, orientation, jacobian

    def follow_pose(self, target, attitude, seed, rail):
        positions = seed
        damping = np.eye(6) * .00003
        for step in range(18):
            xyz, orientation, jacobian = self.evaluate(positions)
            angle = Rotation.from_matrix(attitude @ orientation.T).as_rotvec()
            error = np.r_[target - xyz, .38 * angle]
            if step and np.linalg.norm(error) < .00015:
                return positions
            jacobian[3:] *= .38
            inverse = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + damping, np.eye(6))
            correction = inverse @ error
            rail_step = np.clip(.22 * (rail - positions[0]), -.045, .045) * (.03 if step else 1.)
            # Move the redundant rail in the null space of the tool pose.
            correction -= rail_step * (inverse @ jacobian[:, 0])
            correction[0] += rail_step
            correction /= max(1., np.max(np.abs(correction)) / .12)
            positions = np.clip(positions + correction, self.lower, self.upper)
        return None

    def track_fixed_rail(self, points, attitudes, initial, rails, checkpoint):
        """Solve the six rotary joints along a prescribed carriage profile."""
        q = initial.copy()
        path = []
        for target, attitude, rail in zip(points, attitudes, rails, strict=True):
            checkpoint()
            q[0] = rail
            for _ in range(25):
                xyz, orientation, jacobian = self.evaluate(q)
                error = np.r_[target - xyz, Rotation.from_matrix(attitude @ orientation.T).as_rotvec()]
                if np.linalg.norm(error) < 1e-5:
                    break
                try:
                    delta = np.linalg.solve(jacobian[:, 1:], error)
                except np.linalg.LinAlgError:
                    return None
                q[1:] += delta / max(1., np.max(abs(delta)) / .18)
            else:
                return None
            if not np.all((q >= self.lower) & (q <= self.upper)):
                return None
            if path and np.max(abs(path[-1] - q)) > .25:
                return None
            path.append(q.copy())
        return np.asarray(path)

    def track(self, points, quaternions, initial, rail_targets, checkpoint):
        positions = initial
        path = []
        attitudes = Rotation.from_quat(quaternions).as_matrix()
        for target, attitude, rail in zip(points, attitudes, rail_targets, strict=True):
            checkpoint()
            next_pose = self.follow_pose(target, attitude, positions, rail)
            if next_pose is None or (path and np.max(np.abs(next_pose - positions)) > .25):
                break
            path.append(next_pose)
            positions = next_pose
        return np.asarray(path)
