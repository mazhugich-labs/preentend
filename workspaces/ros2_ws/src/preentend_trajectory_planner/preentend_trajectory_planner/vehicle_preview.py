"""The RViz marker used for a vehicle mesh from a new or saved scan."""

from geometry_msgs.msg import Point
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker


def vehicle_preview_publisher(node):
    return node.create_publisher(Marker, "/scan/vehicle_model",
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))


def vehicle_marker(vertices=None):
    marker = Marker()
    marker.header.frame_id = "world"
    marker.ns = "vehicle"
    marker.action = Marker.DELETE if vertices is None else Marker.ADD
    marker.type = Marker.POINTS
    marker.pose.orientation.w = 1.
    marker.scale.x = marker.scale.y = .010
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = (.58, .64, .70, .36)
    if vertices is not None:
        marker.points = [Point(x=float(x), y=float(y), z=float(z))
                         for x, y, z in vertices]
    return marker
