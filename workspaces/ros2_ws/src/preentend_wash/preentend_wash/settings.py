"""Parse the preparation settings and the simulation operation profiles."""

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml


@dataclass(frozen=True)
class GeometrySettings:
    voxel_m: float
    envelope_cell_m: float
    envelope_quantile: float
    normal_radius_m: float
    min_neighbors: int
    max_roughness: float
    lower_height_fraction: float
    gap_cell_m: float
    report_gap_area_m2: float


@dataclass(frozen=True)
class Settings:
    workspace_min: tuple[float, ...]
    workspace_max: tuple[float, ...]
    geometry: GeometrySettings
    operations: dict


def number(value, name, minimum, maximum=np.inf):
    if type(value) not in (int, float) or not minimum <= value <= maximum or not np.isfinite(value):
        raise ValueError(f"{name}: expected a finite number in [{minimum}, {maximum}]")
    return float(value)


def vector(values, name, size, minimum, maximum=np.inf):
    if not isinstance(values, list) or len(values) != size:
        raise ValueError(f"{name}: expected {size} values")
    return [number(value, name, minimum, maximum) for value in values]


def interval(values, name, minimum, maximum=np.inf):
    start, end = vector(values, name, 2, minimum, maximum)
    if start > end:
        raise ValueError(f"{name}: minimum exceeds maximum")
    return [start, end]


def parse_geometry(data):
    voxel = number(data["voxel_m"], "voxel_m", 0.001)
    neighbors = data["min_neighbors"]
    if type(neighbors) is not int or not 3 <= neighbors <= 32:
        raise ValueError("min_neighbors: expected an integer from 3 to 32")
    return GeometrySettings(
        voxel,
        number(data["envelope_cell_m"], "envelope_cell_m", voxel),
        number(data["envelope_quantile"], "envelope_quantile", 0.5, 1),
        number(data["normal_radius_m"], "normal_radius_m", voxel), neighbors,
        number(data["max_roughness"], "max_roughness", 0.001, 1 / 3),
        number(data["lower_height_fraction"], "lower_height_fraction", 0.01, 0.5),
        number(data["gap_cell_m"], "gap_cell_m", voxel),
        number(data["report_gap_area_m2"], "report_gap_area_m2", 0.000001),
    )


def parse_operation(name, data, medium):
    footprint = data["footprint"]
    shape = footprint["shape"]
    if data["medium"] != medium or shape not in ("flat_fan", "ellipse"):
        raise ValueError(f"{name}: invalid medium or footprint shape")
    profile = {
        "medium": medium,
        "distance_m": interval(data["distance_m"], f"{name}.distance_m", 0.001),
        "incidence_deg": interval(data["incidence_deg"], f"{name}.incidence_deg", 0, 89),
        "speed_m_s": interval(data["speed_m_s"], f"{name}.speed_m_s", 0.001),
        "footprint": {"shape": shape, "opening_deg": vector(footprint["opening_deg"],
                     f"{name}.footprint.opening_deg", 2, 0.1, 179)},
    }
    if name == "foam":
        profile["dwell_s"] = interval(data["dwell_s"], "foam.dwell_s", 0)
    return profile


def load_settings(path: Path):
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        bounds = data["workspace_bounds_m"]
        minimum = vector(bounds["min"], "workspace min", 3, -np.inf)
        maximum = vector(bounds["max"], "workspace max", 3, -np.inf)
        if any(a >= b for a, b in zip(minimum, maximum)):
            raise ValueError("workspace bounds: each minimum must be below its maximum")
        operations = {
            name: parse_operation(name, data["operations"][name], medium)
            for name, medium in (("foam", "foam"), ("rinse", "water"), ("dry", "air"))
        }
        return Settings(tuple(minimum), tuple(maximum), parse_geometry(data["geometry"]), operations)
    except (KeyError, TypeError, yaml.YAMLError) as error:
        raise ValueError(f"Invalid configuration {path}: {error}") from error
