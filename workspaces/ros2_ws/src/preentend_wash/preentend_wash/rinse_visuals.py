"""Tool frames and scan-clipped spray fans for RViz and Gazebo."""
from threading import Condition, Thread

import numpy as np
from geometry_msgs.msg import Point
from scipy.spatial.transform import Rotation
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray

from .wash_cell import TCP_OFFSET

AXIS_COLORS = ((.95, .13, .12, 1.), (.18, .87, .26, 1.), (.18, .43, 1., 1.))
FAN_TRIANGLES = ((0, 1, 2), (0, 2, 3), (0, 3, 4), (0, 4, 1), (1, 3, 2), (1, 4, 3))


def frame_marker(namespace, kind, color, scale, frame):
    result = Marker(header=Header(frame_id=frame), ns=namespace, type=kind, action=Marker.ADD)
    result.pose.orientation.w = 1.
    result.color.r, result.color.g, result.color.b, result.color.a = color
    result.scale.x, result.scale.y, result.scale.z = scale
    return result


def xyz(position):
    return Point(x=float(position[0]), y=float(position[1]), z=float(position[2]))


def tcp_axes(position, attitude, length=.074):
    tips = position + attitude.apply(np.eye(3) * length)
    return [xyz(point) for tip in tips for point in (position, tip)]


def orientation_marks(arm, label):
    marker = frame_marker(label + "_tcp_axes", Marker.LINE_LIST, (1., 1., 1., 1.),
                          (.0035, 0., 0.), "world")
    colors = [ColorRGBA(r=r, g=g, b=b, a=a) for r, g, b, a in AXIS_COLORS for _ in range(2)]
    for stroke in arm.strokes:
        if not stroke.spray:
            continue
        attitudes = Rotation.from_quat(stroke.quaternions)
        positions = stroke.positions + attitudes.apply(TCP_OFFSET)
        for index in (0, -1):
            marker.points.extend(tcp_axes(positions[index], attitudes[index]))
            marker.colors.extend(colors)
    return marker


def program_targets(arm, label, color):
    marker = frame_marker(label + "_targets", Marker.SPHERE_LIST, (*color, 1.),
                          (.023, .023, .023), "world")
    for stroke in arm.strokes:
        if stroke.spray:
            attitude = Rotation.from_quat(stroke.quaternions[[0, -1]])
            marker.points.extend(xyz(p) for p in stroke.positions[[0, -1]] + attitude.apply(TCP_OFFSET))
    return marker


def transform_components(transform):
    p, q = transform.translation, transform.rotation
    return np.array([p.x, p.y, p.z]), Rotation.from_quat([q.x, q.y, q.z, q.w])


class SprayProjection:
    def __init__(self, caster, nozzles, far):
        self.caster, self.far = caster, far
        self.origins = np.array([nozzle.origin for nozzle in nozzles]) - TCP_OFFSET
        z, y = np.tan(np.deg2rad(nozzles[0].opening_deg) / 2)
        corners = np.array([[1., sy*y, sz*z] for sy, sz in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
        self.rays = np.vstack(([1., 0., 0.], corners / np.linalg.norm(corners, axis=1)[:, None]))

    def triangles(self, transform):
        position, rotation = transform_components(transform)
        origins = np.repeat(self.origins, len(self.rays), axis=0)
        rays = np.tile(self.rays, (len(self.origins), 1))
        depths = self.caster.depths(position + rotation.apply(origins), rotation.apply(rays), self.far)
        triangles = []
        for origin, (center, *corners) in zip(self.origins, depths.reshape(-1, 5)):
            fallback = min(center, self.far) / self.rays[1:, 0]
            corner_depths = np.where(np.isfinite(corners), corners, fallback)
            corners = origin + self.rays[1:] * corner_depths[:, None]
            vertices = np.vstack((origin, corners))
            triangles.extend(vertices[list(face)] for face in FAN_TRIANGLES)
        return np.asarray(triangles).reshape(-1, 3)


class GazeboSpray:
    """Send only local vertices. Gazebo updates the parent transform each render frame."""

    def __init__(self):
        from gz.transport13 import Node

        self.node = Node()
        self.ready = Condition()
        self.pending = None
        self.closed = False
        self.worker = Thread(target=self.publish)
        self.worker.start()

    def draw(self, meshes):
        with self.ready:
            self.pending = meshes
            self.ready.notify()

    def close(self):
        with self.ready:
            self.closed = True
            self.ready.notify()
        self.worker.join()

    def publish(self):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.marker_v_pb2 import Marker_V

        while True:
            with self.ready:
                self.ready.wait_for(lambda: self.pending is not None or self.closed)
                if self.pending is None:
                    return
                meshes, self.pending = self.pending, None
            messages = Marker_V(marker=[gazebo_marker(side, mesh, attachment)
                                            for side, mesh, attachment in meshes])
            self.node.request("/marker_array", messages, Marker_V, Boolean, 50)


def gazebo_marker(side, mesh, attachment):
    from gz.msgs10.marker_pb2 import Marker as GzMarker

    msg = GzMarker(ns="rinse_spray", id=1 if side == "left" else 2)
    if not len(mesh) or attachment is None:
        msg.action = GzMarker.DELETE_MARKER
        return msg
    msg.type = GzMarker.TRIANGLE_LIST
    msg.parent = f"preentend::{side}_J6_link"
    position, rotation = transform_components(attachment)
    for px, py, pz in position + rotation.apply(mesh):
        msg.point.add(x=px, y=py, z=pz)
    for color in (msg.material.ambient, msg.material.diffuse, msg.material.emissive):
        color.r, color.g, color.b, color.a = .12, .60, 1., .26
    msg.lifetime.nsec = 600_000_000
    return msg


class SprayPreview:
    def __init__(self, publisher, projection, gazebo=None):
        self.publisher, self.projection, self.gazebo = publisher, projection, gazebo
        self.visible = False

    def draw(self, poses, enabled):
        if not enabled and not self.visible:
            return
        self.visible = enabled
        markers, meshes = [], []
        for side, (pose, attachment) in zip(("left", "right"), poses, strict=True):
            mesh = self.projection.triangles(pose) if enabled and pose is not None else ()
            marker = frame_marker(f"{side}_spray", Marker.TRIANGLE_LIST, (.12, .60, 1., .28),
                                  (1., 1., 1.), side + "_tcp")
            marker.frame_locked = True
            if len(mesh):
                marker.points = [xyz(point) for point in mesh]
            else:
                marker.action = Marker.DELETE
            markers.append(marker)
            meshes.append((side, mesh, attachment))
        self.publisher.publish(MarkerArray(markers=markers))
        if self.gazebo:
            self.gazebo.draw(meshes)
