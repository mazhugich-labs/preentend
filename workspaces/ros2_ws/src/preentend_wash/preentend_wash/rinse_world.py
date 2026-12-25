"""Prepare a Gazebo world using the same padded scan as MoveIt."""
from copy import deepcopy
import json
import struct
import xml.etree.ElementTree as ET

import numpy as np

from .scan_collision import envelope
from .scan_geometry import collision_points
from .wash_cell import WALL_POSITIONS, WALL_SIZE
from .vehicle_placement import CARS, VehiclePlacement, imported_car, place_car


def write_stl(path, vertices, triangles):
    with path.open("wb") as stream:
        stream.write(struct.pack("<80sI", b"padded rinse scan", len(triangles)))
        for face in vertices[triangles]:
            cross = np.cross(face[1] - face[0], face[2] - face[0])
            normal = cross / np.linalg.norm(cross)
            stream.write(struct.pack("<12fH", *normal, *face.ravel(), 0))


def add_safety_volume(world, mesh):
    model = ET.SubElement(world, "model", name="wash_safety_volume")
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="surface")
    collision = ET.SubElement(link, "collision", name="padded_scan")
    geometry = ET.SubElement(collision, "geometry")
    ET.SubElement(ET.SubElement(geometry, "mesh"), "uri").text = mesh.as_uri()
    sensor = ET.SubElement(link, "sensor", name="safety_contact", type="contact")
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(ET.SubElement(sensor, "contact"), "collision").text = "padded_scan"


def add_walls(world, *, collision=True, visual=True):
    for index, center in enumerate(WALL_POSITIONS):
        name = f"wash_wall_{index}" if collision else f"wash_wall_{index}_preview"
        model = ET.SubElement(world, "model", name=name)
        ET.SubElement(model, "static").text = "true"
        ET.SubElement(model, "pose").text = " ".join(map(str, (*center, 0, 0, 0)))
        link = ET.SubElement(model, "link", name="panel")
        for shape, enabled in (("collision", collision), ("visual", visual)):
            if enabled:
                item = ET.SubElement(link, shape, name="wall")
                geometry = ET.SubElement(item, "geometry")
                ET.SubElement(ET.SubElement(geometry, "box"), "size").text = " ".join(map(str, WALL_SIZE))
        if visual:
            ET.SubElement(link.find("visual"), "transparency").text = ".65"
        if collision:
            sensor = ET.SubElement(link, "sensor", name="contact", type="contact")
            ET.SubElement(sensor, "always_on").text = "true"
            ET.SubElement(ET.SubElement(sensor, "contact"), "collision").text = "wall"


def car_catalog(models):
    labels = {"car_beetle": "Volkswagen Beetle", "car_golf": "Volkswagen Golf",
              "car_lexus": "Lexus", "car_opel": "Opel", "car_polo": "Volkswagen Polo",
              "car_volvo": "Volvo C30"}
    catalog = {"prius": "Toyota Prius", **{
        path.name: labels.get(path.name, path.name)
        for path in sorted(models.iterdir()) if (path / "model.sdf").is_file()
    }}
    if CARS.is_dir():
        catalog.update({p.name: p.stem for p in sorted(CARS.glob("*.stl"))
                        if p.is_file() and not p.is_symlink()})
    return catalog


def read_car(source, models, name, placement=None):
    if name not in car_catalog(models):
        raise ValueError(f"Модель автомобиля {name!r} не найдена")
    if name == "prius":
        car = ET.parse(source).getroot().find("world/model[@name='car']")
    elif name.endswith(".stl"):
        car = imported_car(name)
    else:
        car = ET.parse(models / name / "model.sdf").getroot().find("model")
    car.set("name", "car")
    return place_car(car, placement) if placement is not None else car


def split_car(car):
    """Use a separate box during scanning so the visible car can stay for washing."""
    guard = deepcopy(car)
    guard.set("name", "scan_guard")
    for link in guard.findall("link"):
        for visual in link.findall("visual"):
            link.remove(visual)
    for link in car.findall("link"):
        for collision in link.findall("collision"):
            link.remove(collision)
    return car, guard


def write_model(model, path):
    root = ET.Element("sdf", version="1.9")
    root.append(model)
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
    return path


def write_world(sdf, directory):
    path = directory / "rinse.sdf"
    sdf.write(path, encoding="utf-8", xml_declaration=True)
    return path


def prepare_scan_world(source, directory, real_time_factor):
    sdf = ET.parse(source)
    world = sdf.getroot().find("world")
    world.find("physics/real_time_factor").text = str(real_time_factor)
    world.remove(world.find("model[@name='car']"))
    add_walls(world, collision=False)
    return write_world(sdf, directory)


def write_wall_models(directory):
    root = ET.Element("sdf")
    add_walls(root, visual=False)
    return [write_model(model, directory / f"{model.get('name')}.sdf") for model in root]


def write_safety_model(prepared_dir, directory):
    mesh = directory / "car_safety.stl"
    write_stl(mesh, *envelope(collision_points(prepared_dir)))
    root = ET.Element("sdf", version="1.9")
    add_safety_volume(root, mesh)
    model = directory / "car_safety.sdf"
    ET.ElementTree(root).write(model, encoding="utf-8", xml_declaration=True)
    return model


def prepare_world(source, prepared_dir, directory, real_time_factor, models=None):
    points = collision_points(prepared_dir)
    mesh = directory / "car_safety.stl"
    write_stl(mesh, *envelope(points))
    sdf = ET.parse(source)
    world = sdf.getroot().find("world")
    world.find("physics/real_time_factor").text = str(real_time_factor)
    world.remove(world.find("plugin[@filename='gz-sim-sensors-system']"))
    car = world.find("model[@name='car']")
    manifest = prepared_dir / "manifest.json"
    data = json.loads(manifest.read_text()) if manifest.is_file() else {}
    vehicle = data.get("vehicle", "prius")
    if models is not None:
        placement = VehiclePlacement(**data["placement"]) if "placement" in data else None
        world.remove(car)
        car = read_car(source, models, vehicle, placement)
        world.append(car)
    split_car(car)
    add_safety_volume(world, mesh)
    add_walls(world)
    return write_world(sdf, directory)
