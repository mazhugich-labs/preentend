"""Load scan inputs for wash visualization and collision checks."""

import json
from pathlib import Path

import numpy as np
from preentend_trajectory_planner.mesh_io import read_xyz

from .ply import read_surface_points


def collision_points(directory):
    legacy = directory / "surface.ply"
    if not legacy.is_file():
        points = read_xyz(directory / "merged.ply")
    else:
        info = read_summary(directory / "summary.json")
        if (info["schema_version"], info["frame"], info["units"]) != (1, "world", "m"):
            raise ValueError("Expected prepared scan schema 1 in world coordinates and metres")
        points = read_surface_points(legacy)
        if len(points) != info["surface_voxels"]:
            raise ValueError("Invalid prepared point count")
    if not np.isfinite(points).all():
        raise ValueError("Invalid collision point coordinates")
    return points


def read_summary(path):
    return json.loads(path.read_text(encoding="utf-8"))


def vehicle_mesh_path(directory, configured):
    if configured:
        return Path(configured)
    mesh = directory / "vehicle_mesh.ply"
    summary = directory / "summary.json"
    if mesh.is_file() or not summary.is_file():
        return mesh
    source = read_summary(summary).get("source", "")
    # Scan and prepared folders can be siblings even when the recorded path is in Docker.
    if source:
        scan = Path(source)
        for folder in (scan.parent, directory.parent / scan.parent.name):
            candidate = folder / mesh.name
            if candidate.is_file():
                return candidate
    return mesh
