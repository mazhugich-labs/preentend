"""Export the mirrored wash stencil as a paired Cartesian rinse plan."""

import argparse
from dataclasses import dataclass
from functools import partial
import json
from pathlib import Path
import struct
from tempfile import TemporaryDirectory

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
import yaml

from .mesh_io import read_mesh, read_xyz
from .rinse_coverage import evaluate_coverage
from .route_template import STANDOFF_M, mesh_passes, side_silhouette, visible_side_depths
from .scan_envelope import CAR_BUFFER_M, envelope_halfspaces, reserve_side_clearance
from .surface_rays import SurfaceRays


TOOL_CLEARANCE_M = .065
WRAP_TILT_DEG = 15.
ROUTE_REVISION = 9
MIDPLANE_MARGIN_M = .04
WRAP_OUTER_FRACTION = .81
WRAP_RAY_BACKOFF_M = .18
SIDE_STANDOFF_M = .41
SIDE_TOOL_CLEARANCE_M = .28
SIDE_MAX_DEPTH_SLOPE = .30
WRAP_STANDOFF_M = STANDOFF_M - .02


@dataclass(frozen=True)
class RinseProfile:
    outlets: np.ndarray
    tcp_offset: np.ndarray
    distance: tuple
    incidence_deg: float
    half_opening: np.ndarray
    speed: float


def load_rinse_profile(config):
    rinse = yaml.safe_load((config / "simulation.yaml").read_text())["operations"]["rinse"]
    outlets = np.asarray(yaml.safe_load((config / "rinse_nozzles.yaml").read_text())["outlets"]["round"])
    tcp = outlets.mean(axis=0)
    tcp[1] = 0.  # The TCP lies in the tool's center plane, beside the row of outlets.
    opening_z, opening_y = rinse["footprint"]["opening_deg"]
    return RinseProfile(outlets, tcp, tuple(rinse["distance_m"]), rinse["incidence_deg"][1],
                        np.tan(np.deg2rad([opening_y, opening_z]) / 2), np.mean(rinse["speed_m_s"]))


def unit(vectors):
    return vectors / np.linalg.norm(vectors, axis=1, keepdims=True)


def wrap_inward(points):
    tangent = np.gradient(points[:, [0, 2]], axis=0)
    forward = np.sign(points[0, 0] - points[-1, 0])
    return unit(forward * np.column_stack((-tangent[:, 1], np.zeros(len(points)), tangent[:, 0])))


def aim_for_pass(points, surface, side):
    lateral = np.array([0., -side, 0.])
    if surface == "side":
        return np.broadcast_to(lateral, points.shape)
    tilt = np.deg2rad(WRAP_TILT_DEG)
    return np.cos(tilt) * wrap_inward(points) + np.sin(tilt) * lateral


def perpendicular_poses(points, aim, first_wide, tcp_offset):
    tangent = unit(np.gradient(points, axis=0))
    spray = unit(aim - np.sum(aim * tangent, axis=1, keepdims=True) * tangent)
    wide = np.cross(spray, tangent)
    if wide[0] @ first_wide < 0.:
        tangent, wide = -tangent, -wide
    orientation = Rotation.from_matrix(np.stack((spray, tangent, wide), axis=2))
    return points - orientation.apply(tcp_offset), orientation.as_quat()


def poses_for_pass(points, surface, side, tcp_offset, *, side_aim_z=0.):
    first_wide = [0., -side, 0.] if surface == "wrap" else [0., 0., -1.]
    aim = aim_for_pass(points, surface, side) + [0., 0., side_aim_z]
    return perpendicular_poses(points, aim, first_wide, tcp_offset)


def nozzle_pitch(profile):
    footprint = np.ptp(profile.outlets[:, 2]) + 2 * STANDOFF_M * profile.half_opening[1]
    return .55 * footprint


def lane_levels(span, start, end, pitch):
    count = max(2, int(np.ceil(span * abs(end - start) / pitch)) + 1)
    return np.linspace(start, end, count)


def tool_vertices(path):
    with path.open("rb") as stream:
        stream.seek(80)
        count, = struct.unpack("<I", stream.read(4))
        facets = np.fromfile(stream, dtype=[("normal", "<f4", 3), ("points", "<f4", (3, 3)),
                                            ("attribute", "<u2")], count=count)
    if not count or len(facets) != count:
        raise ValueError(f"Invalid binary collision STL: {path}")
    return facets["points"].reshape(-1, 3)


def default_tool_mesh():
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("preentend_description")) / "meshes/end_effector/mock_end_effector.stl"


def centerline_clearance(vertices, tcp_offset):
    return float(np.linalg.norm(vertices - tcp_offset, axis=1).max()) + MIDPLANE_MARGIN_M


def mirrored_points(points, center_y):
    mirrored = points.copy()
    mirrored[:, 1] = 2. * center_y - points[:, 1]
    return mirrored


def wrap_hits_both_sides(points, center_y, surface):
    inward = wrap_inward(points)
    origins = points - WRAP_RAY_BACKOFF_M * inward
    mirror = mirrored_points(origins, center_y)
    hits = []
    for offset in range(0, len(points), 12):
        batch = slice(offset, offset + 12)
        first = surface.depths(origins[batch], inward[batch], .75)
        second = surface.depths(mirror[batch], inward[batch], .75)
        hits.extend(np.isfinite(first) & np.isfinite(second))
    return np.asarray(hits)


def wrap_fit_weight(count):
    step = np.arange(count)
    return np.minimum(np.minimum(step, step[::-1]) / 12., 1.)


def fit_wrap_lane(points, center_y, mesh_samples):
    """Correct standoff in XZ using the closer of the two mirrored 3D surfaces."""
    distance, _ = mesh_samples.query(points)
    mirror_distance, _ = mesh_samples.query(mirrored_points(points, center_y))
    error = np.minimum(distance, mirror_distance) - WRAP_STANDOFF_M
    # Limit local changes and blend the endpoints into the original straight turns.
    correction = np.clip(error, -.06, .10)
    displacement = gaussian_filter1d(correction[:, None] * wrap_inward(points), 5., axis=0, mode="nearest")
    return points + wrap_fit_weight(len(points))[:, None] * displacement


def fit_wrap_width(lane, center_y, surface, inner_y):
    """Retain the modest width adjustment of the original stencil."""
    width = np.full(len(lane), -np.inf)
    for offset in (-.16, -.08, 0., .08, .16):
        test = lane + [0., offset, 0.]
        hits = wrap_hits_both_sides(test, center_y, surface)
        width = np.where(hits, test[:, 1] - center_y, width)
    target_y = np.where(np.isfinite(width), center_y + WRAP_OUTER_FRACTION * width, lane[:, 1])
    correction = np.clip(target_y - lane[:, 1], -.045, 0.)
    displacement = wrap_fit_weight(len(lane)) * gaussian_filter1d(correction, 5., mode="nearest")
    fitted = lane.copy()
    fitted[:, 1] = np.maximum(min(inner_y + .025, lane[0, 1]), lane[:, 1] + displacement)
    return fitted


def orient_wrap(lanes, vertices, center_x):
    """Keep the taller end of the stencil on the taller shoulder of the scan."""
    shoulder = .36 * np.ptp(vertices[:, 0])
    _, roof = side_silhouette(vertices, center_x + np.array([-shoulder, shoulder]))
    if roof[1] > roof[0] + .08:
        return [lane * [-1., 1., 1.] + [2. * center_x, 0., 0.] for lane in lanes]
    return lanes


def fit_wrap_passes(lanes, vertices, faces, center_y):
    shell = SurfaceRays(vertices[faces])
    mesh_samples = cKDTree(vertices)
    inner, *outer = lanes
    fitted = [fit_wrap_lane(fit_wrap_width(lane, center_y, shell, inner[0, 1]), center_y, mesh_samples)
              for lane in outer]
    return [inner, *fitted]


def wet_turn(first, following):
    start, end = first[-1], following[0]
    segments = max(2, int(np.ceil(np.linalg.norm(end - start) / .025)))
    return np.linspace(start, end, segments + 1)[1:-1]


def route_segments(lanes, project):
    segments = [lanes[0]]
    for first, following in zip(lanes[:-1], lanes[1:], strict=True):
        segments.extend((wet_turn(first, following), following))
    if project is None:
        return segments
    cuts = np.cumsum([len(segment) for segment in segments[:-1]])
    return np.split(project(np.concatenate(segments)), cuts)


def serpentine(lanes, surface, side_sign, center_y, profile, project=None):
    segments = route_segments(lanes, project)
    segments = [mirrored_points(section, center_y) if side_sign < 0. else section for section in segments]
    aim_z = -.1763 if surface == "side" else 0.
    rotations = [poses_for_pass(lane, surface, side_sign, profile.tcp_offset, side_aim_z=aim_z)[1]
                 for lane in segments[::2]]
    points, quaternions = [segments[0]], [rotations[0]]
    for turn, following, previous, next_lane in zip(
            segments[1::2], segments[2::2], rotations[:-1], rotations[1:], strict=True):
        weights = np.linspace(0., 1., len(turn) + 2)[1:-1]
        rotation = Slerp([0., 1.], Rotation.from_quat([previous[-1], next_lane[0]]))
        points.extend((turn, following))
        quaternions.extend((rotation(weights).as_quat(), next_lane))
    points = np.concatenate(points)
    distinct = np.r_[True, np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-8]
    return points[distinct], np.concatenate(quaternions)[distinct]


def snake_stroke(lanes, surface, side, center_y, profile, elapsed=0., project=None):
    points, quaternions = serpentine(lanes, surface, side, center_y, profile, project)
    positions = points - Rotation.from_quat(quaternions).apply(profile.tcp_offset)
    seconds = elapsed + np.r_[0., np.linalg.norm(np.diff(points, axis=0), axis=1).cumsum()] / profile.speed
    return dict(surface=f"snake_{surface}", spray=True, time_s=seconds.tolist(), position_m=positions.tolist(),
                quaternion_xyzw=quaternions.tolist())


def snake_strokes(groups, side, center_y, profile, project_side=None):
    wrap, flank = groups["front_top_rear"], groups["side"]
    if not flank:
        raise ValueError("The scan has no continuous side strip")
    wrap_end = wrap[-1][-1, 0]
    if abs(wrap_end - flank[0][-1, 0]) < abs(wrap_end - flank[0][0, 0]):
        flank = [lane[::-1] for lane in flank]
    top = snake_stroke(wrap, "wrap", side, center_y, profile)
    # Wash plans the spray-off transfer between these independent working strokes.
    lateral = snake_stroke(flank, "side", side, center_y, profile, elapsed=top["time_s"][-1], project=project_side)
    return [top, lateral]


def validated_strokes(groups, side, center_y, profile):
    """Retain the individually verified strokes for the regular rinse cycle."""
    result = []
    elapsed = 0.
    for surface, lanes in (("wrap", groups["front_top_rear"]), ("side", groups["side"])):
        for lane in lanes:
            points = lane * [1., side, 1.] + [0., (1. - side) * center_y, 0.]
            spray = aim_for_pass(points, surface, side)
            if surface == "wrap":
                lateral = np.array([0., -side, 0.])
                wide = unit(lateral - np.sin(np.deg2rad(WRAP_TILT_DEG)) * spray)
            else:
                wide = np.broadcast_to([0., 0., -1.], points.shape)
            orientation = Rotation.from_matrix(np.stack((spray, np.cross(wide, spray), wide), axis=2))
            if surface == "wrap":
                orientation = orientation * Rotation.from_euler("x", 25., degrees=True)
            seconds = elapsed + np.r_[0., np.linalg.norm(np.diff(points, axis=0), axis=1).cumsum()] / profile.speed
            result.append(dict(surface=surface, spray=True, time_s=seconds.tolist(),
                               position_m=(points - orientation.apply(profile.tcp_offset)).tolist(),
                               quaternion_xyzw=orientation.as_quat().tolist()))
            elapsed = seconds[-1]
    return result


def limit_side_slope(xz, depth):
    """Limit sideways bends by moving the tool outward where needed."""
    distance = np.r_[0., np.linalg.norm(np.diff(xz, axis=0), axis=1).cumsum()]
    allowance = distance * SIDE_MAX_DEPTH_SLOPE
    forward = np.maximum.accumulate(depth + allowance) - allowance
    backward = np.maximum.accumulate((depth - allowance)[::-1])[::-1] + allowance
    return np.maximum(forward, backward)


def project_side_path(points, vertices, faces, center_y, planes):
    """Follow mesh depth through strips and their wet connections."""
    depths = visible_side_depths(vertices, faces, points[:, [0, 2]])
    result = points.copy()
    fallback = points[:, 1] + SIDE_STANDOFF_M - STANDOFF_M
    projected = np.where(np.isfinite(depths), depths + SIDE_STANDOFF_M, fallback)
    result[:, 1] = gaussian_filter1d(projected, 2.5, mode="nearest")
    guard = result.copy()
    guard[:, 1] = -np.inf
    guard_y = reserve_side_clearance(guard, center_y, planes, SIDE_TOOL_CLEARANCE_M)[:, 1]
    # Smooth the switch from the mesh-based offset to the minimum safe depth.
    safe_depth = np.logaddexp(80. * result[:, 1], 80. * guard_y) / 80.
    result[:, 1] = limit_side_slope(points[:, [0, 2]], safe_depth)
    return result


def build_rinse_plan(vertices, faces, profile, collision_points, *, continuous=False, tool=None):
    low, high = vertices.min(axis=0).astype(float), vertices.max(axis=0).astype(float)
    center = (low + high) / 2.
    pitch = nozzle_pitch(profile)
    levels, snake_settings = {}, {}
    if continuous:
        half_width = (high[1] - low[1]) / 2.
        clearance = centerline_clearance(tool, profile.tcp_offset)
        inner = (clearance + abs(center[1])) / half_width
        if inner >= WRAP_OUTER_FRACTION:
            raise ValueError("The scan is too narrow for parallel strokes with this tool")
        levels = dict(wrap_lanes=lane_levels(half_width, inner, WRAP_OUTER_FRACTION, pitch),
                      side_levels=lane_levels(high[2] - low[2], .88, .22, pitch),
                      horizontal_side=True)
        snake_settings = dict(route_revision=ROUTE_REVISION, lane_pitch_m=pitch, midplane_clearance_m=clearance)
    groups = mesh_passes(vertices, faces, **levels)
    planes, _ = envelope_halfspaces(collision_points, CAR_BUFFER_M)
    project_side = None
    if continuous:
        project_side = partial(project_side_path, vertices=vertices, faces=faces, center_y=center[1], planes=planes)
        wrap = orient_wrap(groups["front_top_rear"], vertices, center[0])
        groups["front_top_rear"] = fit_wrap_passes(wrap, vertices, faces, center[1])
    else:
        groups["side"] = [reserve_side_clearance(lane, center[1], planes, TOOL_CLEARANCE_M)
                          for lane in groups["side"]]
    arms = {name: (snake_strokes(groups, side, center[1], profile, project_side) if continuous
                   else validated_strokes(groups, side, center[1], profile))
            for name, side in (("left", 1.), ("right", -1.))}
    report = evaluate_coverage(vertices, faces, arms, profile)
    return dict(schema_version=1, kind="paired_cartesian_rinse", frame="world",
                pose_of="end_effector_link", arms=arms, vehicle_origin_m=center.tolist(),
                settings={"floor_z_m": None, **snake_settings}, **report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mesh", type=Path)
    parser.add_argument("--config-dir", type=Path)
    parser.add_argument("--scan-cloud", type=Path)
    parser.add_argument("--snake", action="store_true", help="Export the continuous experimental route")
    parser.add_argument("--tool-mesh", type=Path, help="Collision STL in end_effector_link coordinates")
    args = parser.parse_args()
    config = args.config_dir
    from ament_index_python.packages import get_package_share_directory
    if config is None:
        config = Path(get_package_share_directory("preentend_wash")) / "config"
    tool = None
    if args.snake:
        tool = tool_vertices(args.tool_mesh or default_tool_mesh())
    cloud = args.scan_cloud or args.mesh.with_name("merged.ply")
    plan = build_rinse_plan(*read_mesh(args.mesh), load_rinse_profile(config), read_xyz(cloud),
                           continuous=args.snake, tool=tool)
    output = args.mesh.with_name("rinse_snake.json" if args.snake else "rinse_plan.json")
    with TemporaryDirectory(dir=output.parent) as directory:
        temporary = Path(directory) / output.name
        temporary.write_text(json.dumps(plan, indent=2) + "\n")
        temporary.replace(output)
    print(output)
    print(plan["coverage"])


if __name__ == "__main__":
    main()
