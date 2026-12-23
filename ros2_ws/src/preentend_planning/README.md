# Preentend planning

`prepare_trajectory_planning_service` reads a reconstructed car mesh and returns
geometry for the next trajectory-planning stages. It exposes
`/prepare_trajectory_planning` with `preentend_planning/srv/PrepareTrajectoryPlanning`.

```bash
colcon build --symlink-install --packages-up-to preentend_bringup
source install/setup.bash
ros2 launch preentend_bringup preentend.launch.py

ros2 service call /prepare_trajectory_planning \
  preentend_planning/srv/PrepareTrajectoryPlanning "{job_id: job_1, scan_id: scan_1}"
```

The input is `<jobs_folder>/<job_id>/<scan_id>/mesh.ply`. The service returns
parameters directly; it does not split/write meshes or update the planning
scene. Bringup starts the node; the behavior tree calls it through the queued wash planner.
Each request reloads the input, without caching geometry. Requests run sequentially.

## Response

| Field | Meaning |
| --- | --- |
| `status`, `message` | Success and diagnostic text; geometry is valid only on success |
| `header.frame_id` | Mesh `comment frame_id:` value, or configured `mesh_frame` fallback |
| `header.stamp` | Computation time, not scan acquisition time |
| `bbox_pose` | Box center and normalized quaternion in the mesh frame |
| `bbox_size` | Full length, width, height in meters, in the box's local XYZ axes |
| `plane_origin` | Box center, expressed in the mesh frame |
| `plane_normal` | Unit box Y axis, directed toward robot 1 |
| `plane_offset` | `d` in `plane_normal.dot(point) + d = 0` |

The **longitudinal** plane contains the box's length (X) and height (Z) axes.
It bisects the box's width, producing left/right working halves. It does not
cut the car into front/rear portions. Positive signed distance belongs to
robot 1, negative distance to robot 2. Box orientation is right-handed: local
X is longitudinal, Y points toward robot 1, and Z follows `up_direction`.
For a finite collision divider, its in-plane dimensions would be box length
and height, extended with appropriate working clearance by a later task.

## Fitting and configuration

The fit is an **upright PCA-oriented bounding box**, using the same axis
convention as perception's mesh segmentation. Exact triangle surface-area
moments in the plane perpendicular to `up_direction` determine the longitudinal
axis. This avoids biases from uneven vertex density. Bounds are the minimum
and maximum projections of all referenced mesh vertices onto the resulting
axes, so the box encloses the triangle surface. Its center is the midpoint of
the bounds, not the mesh centroid. Unused vertices do not change the result.
This is not a minimum-volume box search or a free-roll/pitch fit: the configured
up direction fixes its vertical axis. Yaw rotations and translations are handled.

Only the car should be present. Nearly symmetric footprints, ambiguous robot
side assignment, degenerate meshes, and negligible box dimensions return an
error. The input may be ASCII or binary PLY, with nondegenerate triangles;
a closed surface is not required. Coordinates stay in the input frame, without
TF. The metadata and geometry are read from one opened file, so an atomic
replacement of the source during a request cannot mix two versions.

`config/trajectory_planning_preparation.yaml` contains startup-only settings:

| Parameter | Bundled value |
| --- | --- |
| `jobs_folder` | `/home/ros2_ws/jobs` |
| `mesh_frame` | `base_link`, only when frame metadata is absent |
| `up_direction` | `[0.0, 0.0, 1.0]` in the input frame |
| `robot_1_side_direction` | `[0.0, 1.0, 0.0]` in the input frame |
| `minimum_axis_ratio` | `1.1`, ratio of principal horizontal standard deviations |
| `minimum_box_extent` | `1.0e-6` meters, on every box dimension |

Set the same jobs folder as reconstruction. Job and scan IDs must be nonempty
single path components with letters, digits, underscores, hyphens, or dots,
without a leading dot. Paths escaping the configured root are rejected.
Edit settings and restart the node; live updates are explicitly rejected.

```bash
ros2 launch preentend_planning prepare_trajectory_planning_service.launch.py \
  planning_preparation_config:=/path/to/trajectory_planning_preparation.yaml
ros2 launch preentend_bringup preentend.launch.py \
  planning_preparation_config:=/path/to/trajectory_planning_preparation.yaml
```

## Initial wash surface paths

`plane_slice_plan_wash_service` exposes `/plane_slice_plan_wash` with
`preentend_planning/srv/PlaneSlicePlanWash`. Bringup starts it alongside preparation.
It accepts only `job_id` and `scan_id`. The positive finite `width_max` startup
parameter (default `0.3` meters, in `config/plane_slice_plan_wash.yaml`) determines
the number of equal surface-spacing gaps and intermediate fan-plane paths on
each robot's half.

```bash
ros2 service call /plane_slice_plan_wash preentend_planning/srv/PlaneSlicePlanWash \
  "{job_id: job_1, scan_id: scan_1}"
```

The node calls `/prepare_trajectory_planning`, reads that scan's `mesh.ply`,
and works in the returned box/plane coordinates. It returns `status`,
`message`, `header`, ordered `SurfacePath` messages, and two `PathSpacing`
records. Paths are returned as matching pairs, ordered bottom to top: robot 1
and robot 2 at index 0 (`lower_boundary`), both at index 1, ..., both at index N
(`longitudinal_boundary`).
Each path contains `robot_id`, `name`, frame-coordinate `points`, its polyline
`length`, its gap `index`, the corresponding `reference_distance`, and unit
`plane_normal` / `plane_offset` for its cutting plane. Distances are in meters;
plane parameters use the response frame and satisfy `n.dot(point) + d = 0`.
The original `points` remain on the mesh. Matching `normals` contain smoothed
outward unit surface normals, and `tool_poses` contain standoff TCP positions
and orientations. `tool_length` is the sampled TCP-position polyline length;
`length` remains the mesh-section length. There is no timing, IK, collision
validation, or robot execution yet.

For each robot, first construct the two boundary **plane-section edges of the mesh**:

1. Intersect the mesh with the offset XZ plane: box `Y = +y_offset` for robot 1
   and `Y = -y_offset` for robot 2. Keep the connected upper contour above
   `z_offset`, from front to rear. This is `longitudinal_boundary`; every point
   stays in that offset XZ plane.
2. Intersect the mesh with the horizontal XY plane at `z_offset`. Keep the
   contour in box `Y >= y_offset` for robot 1, or `Y <= -y_offset` for robot 2.
   This is `lower_boundary`. Select the arc with the largest longitudinal span
   whose two endpoints meet that Y boundary.

The two contours must share their front and rear endpoints at the intersection
of the offset XZ and horizontal XY planes. They are returned as separate paths,
both oriented front to rear. The longitudinal contour is selected to connect
those same endpoints. Missing connections or offsets outside the car return an
error; unrelated contour components are not stitched together. Each half uses
its actual mesh geometry. Sampling only subdivides the section segments and
preserves their corners. Boundary and intermediate trajectories are mesh-plane
intersection edges. No roof waypoint is used to construct them, and no cut/cap
meshes are saved.

### Width and intermediate paths

1. Intersect both boundary paths with **bbox X=0**, the transverse section at
   the car's longitudinal midpoint (bbox X is length, Y is lateral). Use the
   upper intersection on the longitudinal path and the outer intersection on
   the lower path.
2. Compute the shortest surface geodesic between those points on the original
   mesh, and require it to stay in the working half above `z_offset`. Using the
   original topology avoids artificial cut-edge degeneracies. This geodesic is
   only the spacing reference; it is
   not one of the returned cutting trajectories. A true geodesic can drift
   from X=0 on an asymmetric surface; X=0 selects its endpoints.
3. For the two reference lengths `L1` and `L2`, use the common count
   `N = ceil(max(L1, L2) / width_max)`. Each robot uses its own exact spacing
   `d = Li / N`, so both sides stay within `width_max`. These are **N gaps**,
   hence **N−1 intermediate paths** and **N+1 total paths per robot**.
   Asymmetric halves therefore have matching counts. If `width_max` exceeds
   both lengths, N is one and no intermediate path is added.
4. Traverse the geodesic from the lower XY boundary toward the upper XZ boundary
   and sample accumulated surface distance at `i*d`, i=0…N.
   Each internal sample plus the shared front and rear boundary endpoints
   defines a cutting plane. Slice the actual mesh with that plane and retain
   the arc through the sample connecting those same endpoints.

Each `PathSpacing` record returns `robot_id`, `reference_length`,
`interval_count`, `spacing`, and the N+1 `sample_points` in the response frame.
Each path's index and `reference_distance` identify its sample, measured from
the lower boundary (index 0, distance 0) toward the longitudinal boundary (index N, distance L). The reported
spacing is exact along the reference geodesic, and no larger than `width_max`;
it is not a uniform-distance guarantee over the whole car. Fan paths meet at
the shared front/rear endpoints on each half. Both robots use their own actual
surface length with the same gap count. Matching indices correspond to the same
fraction `i/N` of each reference, rather than necessarily the same plane angle. Samples that cannot define distinct ordered fan planes,
a reference that leaves the working half, or cuts that cannot connect the
required endpoints through their anchor return an error rather than a partial
or duplicated path set.

`z_offset` is measured **from the mesh origin**, along the prepared box's up
direction. With current scans in `base_link` and up `[0,0,1]`, it is simply
`base_link` Z, not an offset from the box bottom or center. `y_offset` is the
positive distance from the longitudinal separating plane, in meters.
`front_at_positive_x` selects which end of the prepared box is called front;
its default is positive X. No automatic semantic front/rear classification is
performed. Keep jobs folders, frame fallback, and preparation axes consistent
between the two nodes.

### Tool poses, interpolation, and normals

For each surface sample P, the returned tool position is
`P + tool_offset * normal`. `tool_offset` is a nonnegative distance in meters
along the smoothed outward normal. `tool_poses`, `normals`, and `points` have the
same length and index correspondence. Offset poses can leave the original
cutting plane; plane parameters and spacing anchors refer to the source mesh.
The offset is a normal displacement, not a certified clearance from all mesh
features. Surface-space `width_max` spacing and the number of fan planes do
not change when the tool offset changes.

`point_spacing` controls the maximum interpolation gap in meters for both
surface points and TCP positions. Section corners and triangle crossings are
preserved, so sample spacing is a maximum, not a promise of uniform samples.
Additional points are inserted where normal rotation increases the TCP travel
distance. Interpolated normals use spherical interpolation, keeping the offset
magnitude and angle limits consistent. The old `sample_spacing` parameter is
accepted as a startup alias; specifying both names with different values is
rejected.

Normals are estimated with area-weighted vertex normals and barycentric
interpolation at the nearest mesh triangle. Globally reversed winding on a
closed mesh is corrected for outward normals. Open meshes rely on their
provided winding. A moving arc-length window smooths the normal field. Before the offset,
normal estimates and each smoothing pass obey these bbox-frame constraints:

- Lower XY boundary: normals stay parallel to bbox XY (zero bbox Z component).
- Upper XZ boundary: normals stay parallel to bbox XZ (zero bbox Y component).
- Every path's first and last sample: normals stay parallel to both bbox XY
  and the longitudinal mid-plane XZ, so all endpoint normals lie along bbox X.

Endpoint corrections taper into the neighboring field over
`normal_smoothing_radius` using a smooth arc-length weight, while the endpoints
remain pinned. The two transition regions are capped at half the path length
so they do not overlap. Setting the radius to zero applies a hard endpoint
projection; angular interpolation still bounds adjacent changes.

Projected directions are normalized. If projection vanishes, an outward radial
direction in the allowed plane supplies a deterministic fallback. These are
constrained tool directions, which may differ from the raw surface normals.
Spherical interpolation adds samples as needed to bound the angle between neighboring normals by
`max_normal_step_angle` (radians, default 10 degrees). Set the smoothing radius
or iteration count to zero to disable the window filter; the angular limit
still applies.

Tool +Z points toward the surface by default (`-normal`). Set
`tool_z_points_to_surface: false` to use the outward direction instead. Tool X
is the offset TCP-path tangent projected into the smoothed tangent plane. Its
longitudinal projection is **positive for robot 1** and **negative for robot 2**,
using bbox X. Near a perpendicular tangent, strict polarity can cause a 180°
heading reversal at a body bulge. `heading_blend_threshold` blends X toward the
preferred longitudinal direction projected into the tangent plane in this
region. Its default `0.3` applies when the tangent's absolute longitudinal
projection is below 0.3; set it to `0.0` for strict tangent alignment everywhere.
A normal parallel to bbox X makes that reference vanish, including the pinned
endpoints of every path. The heading then uses a continuous guide orthogonal
to both the normal and bbox X, with extra angular samples across the blend
region. The guide keeps its direction across cross-product sign changes. This preserves the
normal-plane constraints, longitudinal projection sign and tool Z while avoiding
a heading reversal at that singularity. Tool Y completes a right-handed frame. Quaternion signs are kept in the
same hemisphere along each path. The original front/rear sample order is
retained; tool X can oppose traversal depending on `front_at_positive_x` and the assigned robot.

### RViz

The single `/planning/wash_paths` topic publishes a reliable, transient-local
`visualization_msgs/msg/MarkerArray`. Bringup's RViz config enables **Wash Surface
Paths**. In an existing RViz session, add a **MarkerArray** display, select this
topic, and set its durability to **Transient Local**. Late subscribers receive
the last result. Lines show the offset TCP positions and transition from
green/blue at the lower XY boundary to yellow/orange at the upper XZ
boundary; intermediate planes use the intervening colors. Colored spheres
mark TCP endpoints, and white spheres show the surface spacing anchors.
With `show_tool_frames`, red/green/blue segments show tool XYZ axes and white
segments show outward surface normals at every `pose_marker_stride` samples. Markers use the mesh frame and latest
TF. The next request replaces all previous markers; a failed request clears
stale paths and returns an empty path array.

`config/plane_slice_plan_wash.yaml` contains startup-only parameters:

| Parameter | Bundled value | Meaning |
| --- | --- | --- |
| `jobs_folder`, `mesh_frame` | `/home/ros2_ws/jobs`, `base_link` | Shared input root and fallback frame |
| `preparation_service` | `/prepare_trajectory_planning` | Preparation client endpoint |
| `preparation_timeout` | `10.0` seconds | Wall-clock discovery/response deadline |
| `workspace_divider_padding_x` | `0.5` meters | Extension at each bbox X end |
| `workspace_divider_padding_z` | `0.5` meters | Extension above the bbox top; bottom stays fixed |
| `y_offset`, `z_offset` | `0.2`, `0.4` meters | Signed-side gap and mesh-origin cut height |
| `front_at_positive_x` | `false` | Path direction in prepared box coordinates |
| `width_max` | `0.3` meters | Maximum reference-geodesic gap for both paired path sets |
| `point_spacing` | `0.05` meters | Maximum surface/TCP sample gap, preserving section turns |
| `tool_offset` | `0.1` meters | Outward displacement from each surface point |
| `tool_z_points_to_surface` | `true` | Tool +Z points toward the surface |
| `normal_smoothing_radius` | `0.12` meters | Arc-length smoothing window radius |
| `normal_smoothing_iterations` | `2` | Window filter passes, 0–50 |
| `max_normal_step_angle` | `0.1745329252` radians | Maximum adjacent-normal angle (10 degrees) |
| `heading_blend_threshold` | `0.3` | Near-perpendicular heading regularization; 0 gives strict tangents |
| `show_tool_frames` | `true` | Publish tool axes and surface normals |
| `pose_marker_stride` | `10` | Samples between displayed frames |
| `pose_axis_length`, `normal_marker_length` | `0.06`, `0.08` meters | RViz vector lengths |
| `geometry_tolerance` | `1.0e-7` meters | Clipping/geometry consistency tolerance |
| `marker_width` | `0.015` meters | RViz line width |
| `max_mesh_faces` | `200000` | Input triangle budget |
| `max_path_points` | `200000` | Sample budget per path |
| `max_paths_per_robot` | `128` | Total paths including both boundaries |
| `max_total_path_points` | `500000` | Combined response point budget |
| `max_reference_faces` | `25000` | Original mesh triangle budget for the geodesic solver |

Calls are serialized. Preparation responses run on a separate callback group,
with a two-thread executor so the client can complete while the planner callback
waits. An input file change during preparation is rejected. The synchronous diagnostic service does not edit the scene. The queued interface below applies its workspace divider before exposing any paths. Neither mode writes mesh files.
Budget checks bound input size and output sampling, but are not strict peak
memory or execution-time limits for the geometric algorithms.

```bash
# With the preparation node already running:
ros2 launch preentend_planning plane_slice_plan_wash_service.launch.py \
  plane_slice_plan_wash_config:=/path/to/plane_slice_plan_wash.yaml

# Or override the planner config in the complete bringup:
ros2 launch preentend_bringup preentend.launch.py \
  plane_slice_plan_wash_config:=/path/to/plane_slice_plan_wash.yaml
```


### Incremental path queue

The scan tree uses three services on the same planner node:

| Endpoint | Type in `preentend_planning/srv` | Operation |
| --- | --- | --- |
| `/plane_slice_plan_wash/start` | `StartWashPathPlan` | Accept `job_id`, `scan_id`; return an ownership `plan_id` immediately |
| `/plane_slice_plan_wash/read` | `ReadWashPaths` | Read a currently available batch or query production status |
| `/plane_slice_plan_wash/clear` | `ClearWashPathPlan` | Cancel production, await its termination, remove its divider, and discard the session |

Only one session exists at a time, including completed or failed sessions.
Clear it before starting another. The original `/plane_slice_plan_wash`
service remains a synchronous diagnostic interface and is unavailable while a
queue session exists.

The two reference preparations run concurrently. At each bottom-to-top index,
both mesh sections and their complete tool poses are computed concurrently,
using separate geometry state. The producer waits for both, validates the
combined point budget, and atomically appends the pair before starting the next
index. A failure in either side publishes neither member of that pair. Both
ready counts are always equal; per-robot reads remain independent.
The producer does not wait for a consumer. Existing geometry/path/point budgets
bound the retained data; there is no eviction. Sessions and cursors are in memory
and do not survive planner restart.

Read with `robot_id: 3` to get complete matching pairs in one response, or
`robot_id: 1` / `2` for a single robot. Start with `cursor: 0` and
`max_paths: 1..128`. In paired mode, `max_paths` counts pairs and the response
contains interleaved `[robot_1/index_i, robot_2/index_i, ...]` paths; otherwise
it counts individual robot paths. The response includes the common `header`
and `next_cursor`, which always counts pair indices, never flattened messages. An empty successful response while `state: running` means to
poll again later, not end of stream. `finished` means production terminated and
the requested robot cursor reached its tail. A status-only read uses
`robot_id: 0` and returns both robot counts without reading paths. With an empty `plan_id`, this status-only query discovers the current session token, `job_id`, and `scan_id`; verify the IDs before attaching a consumer. It also permits explicit recovery after an orchestrator restart.

Reads never dequeue or advance server state: repeating a cursor replays the
same prefix. A motion-planning consumer should retain its old cursor until it
has successfully stored the resulting joint-motion plan, then use
`next_cursor`. Deduplicate by `(plan_id, robot_id, path.index)` if retrying a
motion-planning operation. The two robots maintain independent cursors.
`status: false` with `state: failed` or `canceled` invalidates the entire session,
including previously fetched paths; consumers must stop using that session.
No automatic robot execution is added by this queue.

```bash
ros2 service call /plane_slice_plan_wash/start preentend_planning/srv/StartWashPathPlan \
  "{job_id: job_1, scan_id: scan_manual}"
# Replace PLAN_ID with the returned token. During the BT workflow it is also
# published as wash_plan_id on /orchestrator/status.
ros2 service call /plane_slice_plan_wash/read preentend_planning/srv/ReadWashPaths \
  "{plan_id: PLAN_ID, robot_id: 3, cursor: 0, max_paths: 1}"
ros2 service call /plane_slice_plan_wash/clear preentend_planning/srv/ClearWashPathPlan \
  "{plan_id: PLAN_ID}"
```

Queue mode applies `workspace_divider_config` (default `workspace_divider`)
through `apply_collision_configs_service` before exposing paths. Its named
finite XZ-wall template lives in perception's `collision_configs.yaml`.
The wall follows the car's fitted box orientation and longitudinal mid-plane.
Its length is `bbox_size.x + 2 * workspace_divider_padding_x`; its height is
`bbox_size.z + workspace_divider_padding_z`. Both padding values are
nonnegative meters and default to `0.5`. X padding extends both ends equally;
Z padding extends only the top. The wall center shifts by half the Z padding
along box +Z so its bottom edge remains at the bbox bottom. These are box axes,
so the same bounds apply to a translated or rotated car. For a 4 m long, 1 m
high box, the default wall is 5 m long and 1.5 m high.

The planner supplies the dimensions using `use_plane_size`, and the shifted
placement using `reference_pose`. The template's thickness (default 0.01 m)
and local XZ orientation remain in `collision_configs.yaml`; its nominal
length/width are overridden for queued wash planning. Reserve this config name for the queue owner;
a separate manual apply/undo can defeat its scene-state tracking.

`apply_workspace_divider` defaults to true; set it false for geometry-only
queue use. `collision_config_timeout` defaults to 10 seconds. Apply/undo endpoints
are configurable. A failed apply prevents path publication. Clear waits for
active geometry and scene requests before undoing the divider. Failed cleanup
retains ownership for retry; successful repeated Clear is idempotent. Explicit
Reset performs this cleanup; process exit cancels production but does not
implicitly undo scene objects.
