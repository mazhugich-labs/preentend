# Surface trajectory planner

`preentend_planner` reads a perception `surface.ply`, fits a box to it, places configurable
pattern boxes on the fitted box's faces, projects drawings onto the mesh, and offsets the
result into Cartesian tool poses. It provides an offline command and `/action_plan_surface`.
It generates geometry: paths have no timing, inverse kinematics or MoveIt execution.
Shared-endpoint entry/exit sections are geometric curves; separate segments still require
separately planned connections.

## Run

Inside the ROS container, after building and sourcing the workspace:

```bash
colcon build --packages-select preentend_planner --symlink-install
source install/setup.bash
ros2 run preentend_planner plan_surface_trajectories \
  --scan-directory /home/ros2_ws/scan_results/scan_<id> --program quick_rinse
# Or use a mesh directly. A perception processing manifest supplies its fixed frame.
ros2 run preentend_planner plan_surface_trajectories \
  --mesh /path/to/surface.ply --config /path/to/patterns.yaml
# Arbitrary meshes without frame metadata require --frame base_link (or another known frame).
```

For a scan directory, the planner reads `post_processing.mesh_path` from a successful scan's
manifest. For direct mesh input it reads the processing manifest beside the mesh. An explicit
frame conflicting with that metadata is rejected; declaring a frame does not transform geometry.
The source mesh and perception outputs are preserved.

The default configuration is `config/vehicle_programs.yaml`, selecting `quick_rinse`.
The earlier left/right/roof/front/rear raster configuration remains available with
`--config /home/ros2_ws/src/preentend_planner/config/surface_patterns.yaml`. This package is
independent of perception execution; launching it does not start a scan or move the robots.

## Vehicle programs and quick_rinse

A program is a set of source paths; mesh gaps can split each into several usable segments.
`quick_rinse` defines **three longitudinal source paths per vehicle half**, mirrored about
the fitted box's longitudinal mid-plane Y=0. Each original source line runs from
`X=-length/2` to `X=+length/2`, with a configured nonnegative distance from the mid-plane
and a signed height above the configured horizontal ground plane. The mirrored half negates
the Y coordinate and mirrors the casting direction. Both halves are projected independently
onto the actual mesh; asymmetries and missing data are retained.

**All bbox drawings on the same half have exactly the same global start and end points.**
Only their roll and casting direction change. The opposite half uses the mirrored pair;
setting `mid_plane_offset: 0` also makes the two halves share the same source line.
Projected surface intersections can have different endpoints. The default vehicle profile's
`shared_endpoints` stage also makes the **final tool paths** share exact positions per half.

The shared start path's drawing plane is parallel to ground (0 degrees), and the shared end
path's plane is parallel to the longitudinal mid-plane (90 degrees). Intermediate, or hidden,
paths use planes rotated about the fitted box's longitudinal X axis. For N hidden paths:

`angle(i) = 90 degrees * i / (N + 1), i = 1..N`.

Thus `hidden_paths: 1` gives `start(0), hidden(45), end(90)` on each half. Three hidden paths
give `0, 22.5, 45, 67.5, 90` degrees. The denominator counts the intervals between the shared
endpoints; this keeps the requested three-path case at 45 degrees. The signed fitted-box roll
is negative on the left half and positive on the right, with outward casting normals.

```yaml
path_family:
  plugin: preentend_planner.families:MirroredLongitudinal
  parameters:
    ground_plane_z: 0.0
    point_spacing: 0.025
    projection_clearance: 0.10
    endpoints: {mid_plane_offset: 0.70, ground_plane_offset: 0.925}
program: quick_rinse
programs:
  quick_rinse: {hidden_paths: 1}
  # Example future program using the exact same first and last paths:
  more_passes: {hidden_paths: 3}
```

The common endpoint definition belongs to the family and cannot be overridden by individual
programs. A new longitudinal program only changes `hidden_paths`, so the shared source lines,
projection boxes and resulting start/end tool paths stay identical for the same mesh/settings.
Select another program with `--program more_passes`, or the action goal's `program` field.

The offsets are constant for every roll, including hidden paths. They are geometric source-line
offsets, separate from the final tool standoff `tool.offset_z`. Tool poses use mesh normals
projected onto each path's ray plane in the default vehicle profile. The earlier per-path
`start`, `end` and `intermediate_offsets` parameters
are replaced by the single `endpoints` mapping.

`ground_plane_z` is a height in the input mesh's fixed frame, not the fitted box's bottom.
This family requires an upright fitted box; use `yaw_pca` or `axis_aligned`. Source endpoints
in the ground-referenced fitted frame are exactly
`(-length/2, +/-mid_plane_offset, ground_plane_offset)` and
`(+length/2, +/-mid_plane_offset, ground_plane_offset)`. The drawing origin and its global
endpoints stay fixed as the plane rolls about this longitudinal line. To avoid starting rays
inside the mesh, the projector shifts **only the ray origins** outward along the casting
normal beyond the rotated box support by `projection_clearance`. The source drawing is never
shifted. Depth covers the fitted mesh box, and each path gets its own rotated casting box;
its `drawing_frame` can be inside the box while `casting_frame` is on its outer face.

Output pattern records identify `program`, `side`, `role`, `path_index`, angle/roll, offsets,
original endpoints (`source_line_ground`, `source_line_fitted`, `source_line` in the mesh frame),
the projection shift, and the pattern box's mesh-frame and fitted-frame poses.
`source_paths.ply` and `drawings.ply` show the fixed source lines (roll variants overlap).
`casting_lines.ply` separately previews the shifted ray origins. `source_path_count` counts
configured source paths, while `segment_count`
counts usable pieces after mesh projection. `PathFamily` API version 1 allows future
`module:Class` generators to produce `PatternSpec` frames and drawings; existing explicit
`patterns` profiles continue to use the same projection and tool-pose pipeline.

## Coordinate conventions

All dimensions and offsets are metres; angles are radians; quaternions are XYZW.
`bbox.method: yaw_pca` keeps the input frame's Z axis vertical and aligns X with the major
horizontal vertex PCA axis. Its X sign is deterministic. Alternatives are `axis_aligned` and
`pca` (three-dimensional PCA). Degenerate PCA axes fall back to the input axes. These are fitted
boxes, not globally minimum-volume boxes. They are independent of perception's collision box.

In an explicit `patterns` profile, each pattern selects a face of this fitted box. The face frame's Z points outward; X/Y form
a right-handed drawing plane:

| Face | Drawing X (U) | Drawing Y (V) | Outward Z |
|---|---|---|---|
| `+z` | fitted +X | fitted +Y | fitted +Z |
| `-z` | fitted +X | fitted -Y | fitted -Z |
| `+x` | fitted +Y | fitted +Z | fitted +X |
| `-x` | fitted -Y | fitted +Z | fitted -X |
| `+y` | fitted -X | fitted +Z | fitted +Y |
| `-y` | fitted +X | fitted +Z | fitted -Y |

The drawing origin starts at that face's centre. `box.offset: [u,v,z]` translates it in the
unrolled face frame; signed Z means outward/inward. `box.roll` rotates the drawing frame about
local X. The drawing occupies the pattern box's +Z face, and rays travel along its local -Z.
`box.size: [width,height,depth]` gives full dimensions; the box extends from drawing Z=0 to
Z=-depth. Each `null` fits the corresponding mesh-box dimension; automatic depth also includes
the absolute Z translation and 5 cm clearance. Translation is applied before local roll.

```yaml
patterns:
  - name: left_detail
    face: +y
    box:
      size: [2.0, 0.8, 1.2]
      offset: [0.2, 0.1, 0.15]
      roll: -0.15
    drawing:
      plugin: preentend_planner.patterns:Raster
      parameters: {line_spacing: 0.10, point_spacing: 0.025, margin: 0.04}
    tool:
      offset_z: 0.12
      roll: 0.1
```

`tool.offset_z` is applied **after** projection, along the selected normal direction by default.
With unconstrained outward normals, positive is away from the surface, negative is into it.
`tool.offset_direction: pattern_z` instead offsets along the rolled drawing frame's +Z axis.
It is independent of the pattern box's translation.

The vehicle profile sets `tool.normal_constraint: ray_plane`. For each hit's unit mesh
normal `n` and that pattern's drawing Y axis `v`, the tool direction is
`normalize(n - dot(n, v) * v)`. This keeps normals and standoff in pattern **XZ**, the plane
swept by a longitudinal source line and its casting rays. Each such source line has a constant
drawing Y coordinate. Its surface path and offset tool path therefore lie in the same plane.
The green end paths cast horizontally at 90 degrees, so their planes are parallel to ground;
blue start paths cast vertically, and orange hidden paths use intermediate planes.
The curves follow the surface within those planes; they need not be straight.
For other drawings, XZ is still the selected constraint plane, but strokes with varying
drawing Y do not have this planarity guarantee.
Raycasting and mesh intersection points stay the same.
The projected direction drives both `orientation: surface_normal` and
`offset_direction: surface_normal`; setting `normal_constraint: none` restores full mesh normals
(the default for older profiles). Explicit patterns can override this setting individually.
The earlier `normal_constraint: drawing_plane` option remains available: it removes the
normal's component along drawing Z, constraining it to pattern XY. Its standoff can leave
the ray plane and its normal projection vanishes on surfaces parallel to the drawing plane.

`tool.min_projected_normal` rejects near-zero projection lengths before normalization
(0.001 in the vehicle profile, 0.000001 if omitted). A normal perpendicular to the selected
constraint plane has a zero projection: these samples split the path, with no arbitrary fallback.
The manifest records `degenerate_projected_normal`; an entirely rejected required pattern
fails planning. Projected-normal angle jumps split paths as well as mesh-normal jumps.
The standoff is a distance along the projected direction, not a guaranteed perpendicular
clearance from the mesh. Fixed pattern orientation plus pattern-Z standoff needs no projected
normal and does not reject hits for this reason. Original `surface_normals` and effective
`tool_normals` are both preserved in `trajectories.json`.

Tool +Z points opposite the selected normal, tool X follows the path tangent, and tool Y
completes a right-handed frame. `tool.roll` adds a signed rotation about this tool X axis.
The normal constraint is applied before this extra roll; keep roll zero to keep tool Z in
the selected constraint plane.
`tool.orientation: pattern` keeps the tool orientation fixed to the pattern box, with tool +Z
pointing along the projection direction; the same additional tool roll still applies.
Quaternions have continuous signs within each segment. This geometric orientation must be
related to the real robot TCP before execution.

## Drawings and projection

`Raster` supports `line_spacing`, `point_spacing`, `margin`, `axis: x|y`, `serpentine`, and
`connect_rows`. Rows are separate strokes by default; serpentine alternates their directions.
`connect_rows: true` samples the connecting edge as part of the drawing and requires serpentine.

`Polylines` lets a pattern carry its own drawing:

```yaml
drawing:
  plugin: preentend_planner.patterns:Polylines
  parameters:
    coordinates: normalized  # [-1,+1] maps to the full pattern-box face; alternative: metres
    point_spacing: 0.02
    strokes:
      - [[-0.8, -0.8], [0.8, -0.8], [0.8, 0.8], [-0.8, 0.8], [-0.8, -0.8]]
      - [[-0.5, 0], [0.5, 0]]
```

Custom drawings implement `preentend_planner.patterns.Drawing` API version 1 and
`draw(width, height, limit)`, returning a list of independent N-by-2 arrays in metres, within
the face's half extents. Select any installed `module:Class` in YAML; there is no fixed registry.

Projection uses Open3D's nearest ray hit, constrained by the pattern box's depth. By default,
back-facing or grazing triangles are rejected. `allow_backfaces: true` accepts either winding
and faces normals toward the drawing. Outward mesh winding is preferable: rejecting backfaces
also helps prevent a ray through a missing front surface from accepting the opposite wall.
`normal_method: interpolated` uses barycentric vertex normals; `triangle` uses face normals.

No-hit/depth/incidence failures split paths. So do changes of connected mesh component,
excessive surface or offset-point distance (`max_jump`), and normal changes exceeding
`max_normal_angle`. Segments shorter than `min_segment_points` are dropped. Tests are made at
the configured sample spacing; they do not prove continuous swept-tool collision clearance
between samples. No interpolation is added across rejected samples. `require_all_patterns`
defaults to true: an entirely unusable pattern fails the plan with its name and diagnostics.
Set it false to export usable patterns while leaving others empty.

## Path postprocessing

The vehicle profile enables an outward envelope after projection and before final pose
generation. Mirror/body occlusion can make the nearest ray hit jump abruptly even on a
connected surface. `PlanarEnvelope` turns each longitudinal stroke's projected profile into
a gradual outward detour around such protrusions, rather than averaging through them.
It operates independently on each pattern and drawing stroke, in the same XZ ray plane;
the green paths therefore remain horizontal.

```yaml
postprocessing:
  plugin: preentend_planner.postprocessing:PlanarEnvelope
  parameters:
    point_spacing: 0.02
    max_slope: 1.0
    smoothing_distance: 0.08
    max_gap: 0.15
    max_depth_jump: 0.8
```

Nearby raw segments are joined only when their longitudinal gap is at most `max_gap`, their
depth difference is at most `max_depth_jump`, and they belong to the same connected mesh
component. Large gaps and different components remain separate. The method requires straight
longitudinal source strokes, `tool.normal_constraint: ray_plane`, and nonnegative standoff.
Both travel directions are supported. Other drawing types can select another postprocessor
or omit this stage.

The method constructs a slope-limited outer profile, rounds it with a Gaussian along X,
and lifts it outward to retain the protrusion rather than cutting its corner. `max_slope`
is outward-height change per longitudinal metre, and `smoothing_distance` is the rounding
scale in metres. `tool.offset_z` becomes a minimum clearance from the **sampled projected
profile**, with conservative extra standoff on rounded detours. It is not a full-mesh or robot
collision check. Point spacing is also bounded by `projection.max_jump`; excessive final
normal changes fail with guidance to increase smoothing. Tool normals are recomputed from
the smooth profile and orientations regenerated, preserving quaternion sign continuity.

Corrected positions are inferred geometry. With this stage enabled, `surface_points` and
`surface_normals` identify the nearest supporting **original mesh hit**, while `tool_normals`
describe the corrected profile. The per-waypoint `source_segment_indices` and
`source_waypoint_indices` reference those original paths within the same pattern/stroke.
`inferred` flags changed positions and `postprocessed` identifies corrected paths.
`trajectories.json` retains exact inputs in `raw_trajectories`; `raw_tool_paths.ply` previews
them separately. `surface_paths.ply` still shows raw mesh intersections and `tool_paths.ply`
shows the corrected output. Per-stroke manifest diagnostics record bridge counts, raw/final
counts and maximum displacement. The action and retained ROS topics publish corrected paths.

Omit `postprocessing` or set it to `null` to retain the original split paths. A replacement
implements `preentend_planner.postprocessing.PathPostprocessor` API version 1 and
`process(paths, axes, tool, settings, limit, check) -> (paths, diagnostics)`; select any
installed `module:Class` in YAML. Inputs are independent raw segments from one drawing stroke.
Outputs supply positions, unit tool normals and supporting surface arrays. The engine checks
finite arrays, waypoint budgets, position/normal jumps and regenerates final orientations.

## Shared final endpoints

After per-path postprocessing, the vehicle profile joins each side's paths at common
start/end positions using **actual mesh contours**. Every ray plane on that side intersects
along the configured source line. Rays along that line locate front/rear surface intersections;
the common tool positions sit just beyond them at the requested mesh clearance. Their lateral
position and height still come from the family's `endpoints` configuration.

```yaml
shared_endpoints:
  method: mesh_section
  extension: 0.6
  blend_distance: 0.4
  point_spacing: 0.02
  clearance: 0.1
  normal_smoothing_distance: 0.04
  position_smoothing_distance: 0.03
  max_standoff_increase: 0.3
```

`mesh_section` intersects mesh triangles with each path's ray plane and traces a connected
contour on its outward side. This follows vertical bumper faces and curved caps, including
parts that cannot be represented as a height function along X. Each connector's guide points
lie on the triangle mesh, with a standoff for the tool. They blend into the existing processed
profile; the middle of that profile is retained. Tool directions follow smoothed in-plane
section normals and blend into the existing path's tool directions. Positions match exactly
across paths on the same side, while orientations remain specific to each path's plane.
Green paths, including their new endpoint sections, remain horizontal.

`extension` is now the ray-search margin beyond the source bbox and the maximum offset
allowed when placing common tool anchors. It is **not** a fixed path extension in this method.
`blend_distance` controls the changed section inside each end of the existing path.
`clearance` is a sampled TCP-to-mesh distance for the changed endpoint sections, using at least
`tool.offset_z`. A bounded extra standoff (`max_standoff_increase`) may be added when needed
for a concave contour; it fails if the distance cannot be satisfied. Missing end caps or
disconnected section graphs fail instead of falling back to floating caps or straight chords.
`normal_smoothing_distance` rounds orientation changes along the section.
`position_smoothing_distance` locally rounds TCP offset-curve cusps at small concave details;
the recorded mesh guide remains on the surface and clearance is checked after rounding.
Triangle sections
are joined within `section_tolerance` (default 0.000001 m). Waypoint, graph size, position-jump
and normal-angle limits are enforced. These checks do not model the robot or its tool volume.
`extension` must exceed clearance. Any unresolved interior gaps remain separate: only the first
segment's start and last segment's end are aligned.

This stage requires the mirrored longitudinal family and increasing paths in its ray planes;
the default `PlanarEnvelope` supplies these. Omit `shared_endpoints` or set it to `null` to
disable alignment. Both manifests and trajectory output record `shared_endpoints.sides`
with common tool and surface positions, plus per-path counts and checked clearances.
Each trajectory's `endpoint_sections` records the true mesh guides, offset positions and
normals. `endpoint_surface_paths.ply` previews the guides on the mesh. Endpoint samples in the
main `surface_points` array come from these mesh sections; raw projection indices are -1 for
the new samples. The retained ROS paths and RViz markers include the surface-following sections.

The earlier synthetic-cap behavior remains available explicitly as `method: extension`.
That method places anchors a fixed `extension` beyond the bbox and eases through free space;
it is retained as the default for older profiles that omit `method`.

## Outputs and ROS action

Results go to `<scan_directory>/trajectories/plan_<id>/`, or
`<mesh_directory>/trajectories/plan_<id>/` for direct mesh input. Override the parent directory
with `--output-directory` or the action goal's `output_directory`.

- `trajectories.json`: fixed frame/stamp, fitted-box pose/size, each pattern's box and drawing
  frame, and separate segments containing offset positions, tool quaternions, surface hits
  and normals. Indices identify the pattern, original stroke and resulting segment.
- `pattern_boxes.ply`: line-set preview of fitted and pattern boxes.
- `drawings.ply`: drawings before projection; `surface_paths.ply`: accepted mesh-surface paths;
  `tool_paths.ply`: final offset paths. These PLY files contain edges, not triangle meshes.
- `manifest.json`: exact configuration, pattern diagnostics, rejection/split counts, status
  and totals. `request.json`, `events.jsonl` and action `worker.log` record invocation/progress.

```bash
ros2 launch preentend_planner surface_planner.launch.py config_file:=/path/to/patterns.yaml
ros2 action send_goal /action_plan_surface preentend_planner/action/PlanSurface \
  "{scan_directory: /home/ros2_ws/scan_results/scan_<id>, return_paths: true}" --feedback
```

Goals accept exactly one `mesh_path` or `scan_directory`, optional `frame_id`, `config_file`, `program`,
`output_directory`, and `return_paths`. File paths and counts are always returned. With
`return_paths: true`, each `SurfacePath` contains its pattern/stroke/segment IDs and a
`nav_msgs/Path` of tool poses. Their header stamps identify the source data, not execution times.

After a successful plan, the node publishes the complete `preentend_planner/SurfaceTrajectories`
message on `/surface_plan/trajectories`: source header/frame, selected program, input mesh,
trajectory file and every independent `SurfacePath`. This publication is independent of the
action's `return_paths` flag. `/surface_plan/markers` contains a `visualization_msgs/MarkerArray`
for RViz, with a separate line strip for each segment. Boundary/hidden paths have distinct
colors. Both topics use reliable, transient-local QoS with depth 1, so subscribers opening
after planning receive the last complete successful result. A failed or canceled request
keeps that prior successful visualization. Marker updates clear stale segments before
displaying the new plan. One request runs at a time; overlapping requests are rejected. Cancel, timeout
(`max_planning_seconds`, default 120), and node shutdown stop the native worker before releasing
the action. The offline command runs directly. Open3D CPU dependencies are shared with the
existing perception container environment; no additional pip installation is required.

## Bringup and control panel

`preentend_bringup/preentend.launch.py` starts the planning action alongside perception.
Choose **Planning** in the control panel's Programs dropdown, then **Start**. It uses the
latest successful perception scan containing a processed mesh from the scan configuration's
`output_directory`; failed/incomplete scans and missing meshes are skipped. The readiness
message identifies the selected scan. No valid scan disables Start until one becomes available.
Planning progress appears in the panel, and Stop cancels planning, including native workers.
Program selection and car changes stay disabled while either program is active.

Bringup accepts `planning_config:=/path/to/programs.yaml` and optional
`planning_program:=quick_rinse`. An empty planning program uses the profile's selection.
The panel also accepts ROS parameters `scan_config_file`, `scan_output_directory`,
`planning_scan_directory` (to choose a specific completed scan), and `planning_program`.
Successful scans completed through the panel are also remembered, including output paths
outside the default scan directory.

The included RViz configuration enables **Surface trajectories**, a MarkerArray display
subscribing to `/surface_plan/markers` with transient-local durability. Fitted/pattern boxes
are available under that display's `pattern_boxes` namespace and hidden by default. To view
trajectories in another RViz instance, add a MarkerArray display for that topic with Reliable
reliability and Transient Local durability. Poses are Cartesian tool targets; joint-space
MoveIt execution and timing remain separate from this surface planning pipeline.

```bash
colcon test --packages-select preentend_planner --output-on-failure
```

Projection API reference: [Open3D RaycastingScene](https://www.open3d.org/docs/release/python_api/open3d.t.geometry.RaycastingScene.html).
