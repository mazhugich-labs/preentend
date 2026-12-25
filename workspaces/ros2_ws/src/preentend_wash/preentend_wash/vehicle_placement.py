"""Vehicle poses and SDF geometry shared by the wash UI and scene builders."""
from dataclasses import asdict, dataclass
import math
import os
from pathlib import Path
import re
import xml.etree.ElementTree as ET


CARS = Path(os.environ.get("PREENTEND_CARS_DIR", "/ros2_ws/cars"))


@dataclass(frozen=True)
class VehiclePlacement:
    x: float = 0.
    y: float = 0.
    yaw: float = 0.
    scale: float = 1.

    def __post_init__(self):
        if not all(math.isfinite(v) for v in asdict(self).values()) or not .05 <= self.scale <= 10:
            raise ValueError("Invalid vehicle pose or scale")

    def as_dict(self):
        return asdict(self)


def pose_values(element):
    values = list(map(float, element.findtext("pose", "0 0 0 0 0 0").split()))
    if len(values) != 6 or not all(map(math.isfinite, values)):
        raise ValueError("Invalid SDF pose")
    return values


def default_placement(car):
    x, y, _, _, _, yaw = pose_values(car)
    return VehiclePlacement(x, y, yaw)


def place_car(car, placement):
    """Scale local geometry, then set the model's world pose."""
    pose = car.find("pose")
    values = pose_values(car)
    values[0:2] = [placement.x, placement.y]
    values[5] = placement.yaw
    if pose is None:
        pose = ET.SubElement(car, "pose")
    pose.text = " ".join(map(str, values))
    k = placement.scale
    if k == 1:
        return car
    for link in car.findall("link"):
        for element in [link, *link.findall("visual"), *link.findall("collision")]:
            local = element.find("pose")
            if local is not None:
                p = pose_values(element)
                p[:3] = [v * k for v in p[:3]]
                local.text = " ".join(map(str, p))
        for size in link.findall(".//geometry/box/size"):
            size.text = " ".join(str(float(v) * k) for v in size.text.split())
        for mesh in link.findall(".//geometry/mesh"):
            scale = mesh.find("scale")
            if scale is None:
                scale = ET.SubElement(mesh, "scale")
                scale.text = "1 1 1"
            scale.text = " ".join(str(float(v) * k) for v in scale.text.split())
    return car


def multiply(a, b):
    x, y, z, w = a
    X, Y, Z, W = b
    return (w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X,
            w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z)


def rotate(q, point):
    x, y, z, w = q
    return multiply(multiply(q, (*point, 0.)), (-x, -y, -z, w))[:3]


def quaternion(angles):
    r, p, y = (v / 2 for v in angles)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
            cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy)


def collision_box(car):
    """Return size, world position and XYZW rotation of the vehicle's box."""
    link = car.find("link")
    collision = link.find("collision") if link is not None else None
    if collision is None:
        raise ValueError("Vehicle has no collision box")
    size = list(map(float, collision.findtext("geometry/box/size").split()))
    position = (0., 0., 0.)
    rotation = (0., 0., 0., 1.)
    for element in (car, link, collision):
        p = pose_values(element)
        position = tuple(a+b for a, b in zip(position, rotate(rotation, p[:3])))
        rotation = multiply(rotation, quaternion(p[3:]))
    return size, position, rotation


def fits_scan(car):
    size, center, rotation = collision_box(car)
    for x in (-.5, .5):
        for y in (-.5, .5):
            for z in (-.5, .5):
                corner = rotate(rotation, tuple(a*b for a, b in zip((x, y, z), size)))
                world = tuple(a+b for a, b in zip(corner, center))
                if any(v < lo or v > hi for v, lo, hi in
                       zip(world, (-3., -1.4, -.001), (3.001, 1.401, 2.501))):
                    return False
    return True


def imported_car(name):
    if not re.fullmatch(r"[a-zA-Z0-9_-]+\.stl", name):
        raise ValueError("Invalid imported vehicle name")
    path = CARS / name
    if path.is_symlink() or not path.is_file():
        raise ValueError(f"Imported vehicle not found: {name}")
    from vtkmodules.vtkIOGeometry import vtkSTLReader
    reader = vtkSTLReader()
    reader.SetFileName(str(path))
    reader.Update()
    mesh = reader.GetOutput()
    if not mesh.GetNumberOfPolys():
        raise ValueError("Imported vehicle has no polygons")
    x, X, y, Y, z, Z = mesh.GetBounds()
    size = [X-x, Y-y, Z-z]
    if not all(math.isfinite(v) and v > 0 for v in size):
        raise ValueError("Invalid imported vehicle dimensions")
    car = ET.Element("model", name="car")
    ET.SubElement(car, "static").text = "true"
    link = ET.SubElement(car, "link", name="body")
    visual = ET.SubElement(link, "visual", name="visual")
    mesh = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
    ET.SubElement(mesh, "uri").text = path.resolve().as_uri()
    collision = ET.SubElement(link, "collision", name="collision")
    ET.SubElement(collision, "pose").text = f"0 0 {size[2]/2} 0 0 0"
    box = ET.SubElement(ET.SubElement(collision, "geometry"), "box")
    ET.SubElement(box, "size").text = " ".join(map(str, size))
    return car
