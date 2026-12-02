"""Prepare the scan and write its geometry plus a machine-readable report."""

from dataclasses import asdict
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from preentend_trajectory_planner.mesh_io import read_xyz

from .ply import write_surface
from .settings import load_settings
from .surface import COLORS, Zone, analyze_surface


def prepare(source: Path, config: Path, output: Path):
    settings = load_settings(config)
    points = read_xyz(source)
    finite = points[np.isfinite(points).all(axis=1)]
    inside = ((finite >= settings.workspace_min) & (finite <= settings.workspace_max)).all(axis=1)
    selected = finite[inside]
    surface = analyze_surface(selected.astype(np.float64), settings.geometry)
    counts = np.bincount(surface.zones, minlength=len(Zone))
    report = {
        "schema_version": 1,
        "source": str(source),
        "frame": "world",
        "units": "m",
        "input_points": len(points),
        "discarded_nonfinite": len(points) - len(finite),
        "discarded_outside_workspace": len(finite) - len(selected),
        "occupied_input_voxels": surface.occupied_voxels,
        "surface_voxels": len(surface.points),
        "zones": {zone.name.lower(): int(counts[zone]) for zone in Zone},
        "zone_legend": {
            zone.name.lower(): {"code": int(zone), "rgb": COLORS[zone].tolist()} for zone in Zone
        },
        "vehicle_frame": {
            "origin_world_m": surface.origin.tolist(),
            "longitudinal_axis_xy": surface.longitudinal_xy.tolist(),
            "dimensions_m_p01_to_p99": surface.dimensions.tolist(),
        },
        "directional_projection_gaps": surface.gaps,
        "workspace_bounds_m": {"min": list(settings.workspace_min), "max": list(settings.workspace_max)},
        "geometry": asdict(settings.geometry),
        "operations": settings.operations,
    }
    output.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output) as staging:
        directory = Path(staging)
        write_surface(directory / "surface.ply", surface)
        (directory / "summary.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        for name in ("surface.ply", "summary.json"):
            (directory / name).replace(output / name)
    return report
