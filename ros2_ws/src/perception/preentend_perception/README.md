Build and source the package and its consumers:

```bash
colcon build --symlink-install --packages-up-to preentend_bringup
source install/setup.bash
```

When upgrading from the old separate reconstruction services, remove the old
`build/preentend_perception` and `install/preentend_perception` directories in
`ros2_ws` before rebuilding. This prevents removed executables, generated
interfaces and launch files from remaining in an existing install. Restart
bringup after sourcing the rebuilt workspace.

Bringup also starts `/capture_point_clouds`, using
`preentend_perception/srv/CapturePointClouds`:

```bash
ros2 service call /capture_point_clouds preentend_perception/srv/CapturePointClouds \
  "{job_id: job_1, scan_id: scan_1, capture_id: capture_1}"
```

Each identifier must be a single path component
containing letters, digits, underscores, hyphens, or dots, and cannot begin with
a dot. The response contains `bool status`, `string message`, and
`string[] cloud_ids`, ordered as `job_1/scan_1/capture_1_robot_1` and
`job_1/scan_1/capture_1_robot_2`. IDs omit the `.pcd` extension.

The service waits for clouds received after the request begins **and** stamped
strictly after its ROS timestamp. It keeps the newest qualifying cloud from
each topic until both are available; it does not synchronize their timestamps.
Each is transformed into `target_frame` using TF at its own timestamp, then
saved to `<jobs_folder>/<job_id>/<scan_id>/<capture_id>_robot_N.pcd`.
PCD files use binary encoding, preserve point fields and organization, and
include frame and original timestamp in header comments. XYZ and any normals
are transformed. Cameras and service must use the same clock (`use_sim_time`
in simulation); unstamped or stale clouds cannot satisfy a capture.

Configure `config/capture_point_clouds.yaml`:

| Parameter | Default |
| --- | --- |
| `jobs_folder` | `/home/ros2_ws/jobs` in the bundled config |
| `target_frame` | `base_link` |
| `cloud_topics` | Both `/camera/robot_N/depth/points/self_filtered` topics, robot 1 first |
| `capture_timeout` | `10.0` seconds to receive both fresh clouds |
| `transform_timeout` | `2.0` seconds per cloud for its timestamped transform |

Timeouts use wall time, so a paused simulation returns an error. On any failure,
`status` is false, `message` explains the error, and `cloud_ids` is empty.
Both files are staged before being published in the scan directory; errors
remove any files published by the failed request. Existing filenames are
rejected without overwriting them. Multiple captures share a scan directory;
use a new `capture_id` to capture again. Capture requests run sequentially.
In Docker, set `jobs_folder` to a mounted directory to retain files on the host.

To launch only capture, or override its configuration in bringup:

```bash
ros2 launch preentend_perception capture_point_clouds_service.launch.py \
  capture_config:=/path/to/capture_point_clouds.yaml use_sim_time:=false
ros2 launch preentend_bringup preentend.launch.py \
  capture_config:=/path/to/capture_point_clouds.yaml
```

Bringup also starts `/fuse_point_clouds`, using
`preentend_perception/srv/FusePointClouds`:

```bash
ros2 service call /fuse_point_clouds preentend_perception/srv/FusePointClouds \
  "{job_id: job_1, scan_id: scan_1}"
```

The service reads the non-hidden `.pcd` files directly inside
`<jobs_folder>/<job_id>/<scan_id>/`, combines their points, and downsamples
using cubic voxels. It writes one centroid per occupied voxel to
`<jobs_folder>/<job_id>/<scan_id>/fused.pcd`. The response contains `status`,
`message` (including input file/point and output point counts), and
`cloud_id: job_1/scan_1/fused` without the extension. Previous `fused.pcd` is
excluded from the input; rerunning fusion replaces it after the new output is
fully written. Input captures are preserved. Failures return false and an empty
cloud ID, leaving the previous fused result intact.

Configure `jobs_folder` and positive finite `leaf_size` (metres, default `0.01`)
in `config/fuse_point_clouds.yaml`. Set the same jobs folder as capture.
`leaf_size` can also be updated while the node runs:

```bash
ros2 param set /fuse_point_clouds_service leaf_size 0.02
```

The next `/fuse_point_clouds` request uses the accepted value, with one fixed
leaf size throughout that request. Nonpositive, nonfinite, and non-double
updates are rejected, preserving the previous value.

PCD input may be binary, ASCII, or binary compressed. Files must have matching
field schemas and already share a coordinate frame. Captured frame metadata
is checked for agreement and retained in the output; PCD files with no frame
metadata are accepted together under the same-frame assumption. Nonfinite XYZ
points are omitted. Numeric attributes are averaged within each voxel
(integer averages truncate); packed RGB/RGBA colors are averaged per channel.
Float32/float64 XYZ, additional numeric fields, and counted fields are retained.
The output is an unorganized binary PCD. Empty scans, invalid files, mixed
frames/schemas, or scans without finite XYZ points return an error.

To run fusion separately or override its config in bringup:

```bash
ros2 launch preentend_perception fuse_point_clouds_service.launch.py \
  fuse_config:=/path/to/fuse_point_clouds.yaml
ros2 launch preentend_bringup preentend.launch.py \
  fuse_config:=/path/to/fuse_point_clouds.yaml
```

Surface reconstruction is provided by one node, `surface_reconstruction_service`,
with one endpoint, `/surface_reconstruction`:

```bash
ros2 service call /surface_reconstruction preentend_perception/srv/SurfaceReconstruction \
  "{job_id: job_1, scan_id: scan_1}"
```

The node reads `<jobs_folder>/<job_id>/<scan_id>/fused.pcd` and runs the complete
chain in its own process: **morphological shrink wrap → signed distance field →
curvature smoothing → triangle mesh extraction**. It saves `mesh.ply` by default.
The response contains `status`, `message` (stage/error or mesh counts), and
`mesh_id: job_1/scan_1/mesh`, without `.ply`; failures return an empty ID.
Capture and fusion precede reconstruction. No other reconstruction services
are required or exposed.

Input PCDs may be binary, ASCII or binary-compressed, with scalar float32 or
float64 XYZ. Nonfinite points are discarded. The final binary little-endian PLY
stores double-precision XYZ and uint32 triangle indices. It preserves the cloud
frame in a `comment frame_id:` entry and records the input's relative ID in a
`source_cloud` comment. There is no TF transformation during reconstruction.
The SDF transform retains the input frame, and temporary rebasing preserves
local detail at large world positions. Colors/normals are not transferred.

Intermediates stay in a private temporary directory inside the scan folder and
are removed after success or failure. Only the completed final mesh is published,
using atomic replacement. A failed stage preserves the previous completed mesh
and reports its name in the response. Calls are serialized and reload the
current `fused.pcd`; they do not reuse old meshes or SDF files.

Configure all stages in `config/surface_reconstruction.yaml`:

| Setting | Meaning |
| --- | --- |
| `jobs_folder` | Shared scan storage root; bundled value `/home/ros2_ws/jobs` |
| `output_filename` | Final PLY basename, default `mesh.ply` |
| `morphological.*` | Morphological voxel size, sphere level, fitting and resource budgets |
| `sdf.voxel_size` | Distance-field voxel size in metres, default `0.05` |
| `sdf.exterior_band_width`, `sdf.interior_band_width` | Narrow-band widths in voxels, default `3.0` |
| `smoothing.algorithm` | `mean_curvature` (default), `laplacian`, or `gaussian` |
| `smoothing.iterations` | Number of filter steps, default `5`, valid range 1–1000 |
| `smoothing.kernel_width` | Gaussian kernel radius in voxels, default `1`, valid range 1–8 |
| `meshing.isovalue` | Surface distance to extract, default `0.0` |
| `meshing.adaptivity` | Polygon reduction, from `0.0` (full detail) to `1.0` |
| `max_active_voxels` | Active voxel limit for smoothing and final extraction |

Reconstruction is fixed to `MorphologicalShrinkWrap`. Its voxel size and the
SDF voxel size are independent; both are `0.05` metres in the bundled config.
See [the morphology notes](docs/morphological_shrink_wrap.md) for the method,
parameters and numerical limits. SDF bands must be at least three voxels wide,
or `kernel_width + 1` for Gaussian if larger. Smoothing may shrink surfaces and
remove small features; it does not preserve volume. The SDF uses negative-inside,
positive-outside distances, clamped outside its narrow band. Meshing isovalues
must lie inside the resolved band. Resource budgets are checks between steps,
not strict peak-memory limits.

**All processing and storage settings are startup-only.** Live updates are
rejected, including the morphology backend's cached settings. Edit this node's
config and restart it:

```bash
ros2 launch preentend_perception surface_reconstruction_service.launch.py \
  surface_reconstruction_config:=/path/to/surface_reconstruction.yaml
```

Bringup accepts the same `surface_reconstruction_config` override. The behavior
tree calls this service after fusion, alongside OctoMap loading, and waits for
both before reporting scan completion. Keep the shared jobs folder and
`output_filename: mesh.ply` for the standard scan artifact.

The internal stages live under `src/surface_reconstruction/`. Algorithm
libraries remain registered in `surface_reconstruction_plugins.xml`, with the
public `SurfaceReconstruction` backend interface in
`include/preentend_perception/surface_reconstruction.hpp`. Morphological shrink
wrap is used by the production node. Alpha wrapping, cooperative evolutions
and spherical-grid wrapping remain library backends for experimentation; their
geometry/configuration tests invoke a test-only probe directly, without old
ROS service APIs. The probe is not installed. Details are in
[cooperative evolutions](docs/cooperative_evolutions.md) and
[spherical-grid wrapping](docs/spherical_grid_wrapping.md).

Bringup starts `pcd_to_moveit_octomap_service` with two services:

```bash
ros2 service call /pcd_to_moveit_octomap/add \
  preentend_perception/srv/AddPcdToMoveitOctomap \
  "{job_id: job_1, scan_id: scan_1}"

ros2 service call /pcd_to_moveit_octomap/remove \
  preentend_perception/srv/RemovePcdFromMoveitOctomap "{}"
```

Both return `bool status` and `string message`. Add reads
`<jobs_folder>/<job_id>/<scan_id>/fused.pcd`, marks its finite XYZ samples as
occupied OctoMap voxels, and applies the map through MoveIt's
`/apply_planning_scene`. The input file is preserved. No free-space ray tracing
is performed because a fused scan does not have one sensor origin. Unobserved
space stays unknown; this creates occupied surface voxels, not a filled solid.
PCD ASCII/binary/binary-compressed encodings, float32/float64 XYZ, and additional
fields are supported. Nonfinite points are skipped; a scan without finite XYZ
or with finite points outside OctoMap's coordinate range is rejected.

After a successful add, every further add is rejected until remove succeeds,
including an add for another scan. Add/remove callbacks are serialized. Input
errors, service unavailability before sending, and explicit rejection of an add
allow a retry. A failed removal keeps the add lock. Remove has an empty request
and is idempotent: it also clears the scene map when this node has no active
scan. Both operations send planning-scene diffs and preserve ordinary collision
objects, attached objects, robot state and other scene settings.

If a sent update times out, the result is unknown. Its retained future blocks
both mutations until MoveIt replies, preventing a delayed add from racing a
removal or a delayed removal from deleting a newly added map. Retry remove
after the reply arrives. A late successful removal unlocks add; a late successful
add keeps it locked. If MoveIt never replies, this instance remains blocked;
restart the service and clear the scene before adding again. The lock is held
in the running node, not persisted across process restarts.

Configure `config/pcd_to_moveit_octomap.yaml`:

| Parameter | Default | Meaning |
| --- | --- | --- |
| `jobs_folder` | `/home/ros2_ws/jobs` in bundled config | Shared capture/fusion storage |
| `resolution` | `0.05` | Finest occupied voxel side length in metres |
| `cloud_frame` | `base_link` | Assumed frame only when the PCD has no `# frame_id:` comment |
| `apply_planning_scene_service` | `/apply_planning_scene` | MoveIt update endpoint |
| `service_timeout` | `5.0` | Wall-clock service/update timeout in seconds, up to 3600 |

The PCD frame comment takes priority over `cloud_frame`. Coordinates are sent
in that frame with an identity OctoMap pose; MoveIt must know its transform to
the planning frame. These parameters are read-only after startup; edit the
config and restart the node. Timeouts use wall time even with paused sim time.
OctoMap has one world map in a planning scene: add replaces any existing map,
and remove clears that map. Other nodes or live occupancy-map updaters can
replace it independently; use this service as its writer while loading scans.

To launch separately or override the config in bringup:

```bash
ros2 launch preentend_perception pcd_to_moveit_octomap_service.launch.py \
  pcd_octomap_config:=/path/to/pcd_to_moveit_octomap.yaml
ros2 launch preentend_bringup preentend.launch.py \
  pcd_octomap_config:=/path/to/pcd_to_moveit_octomap.yaml
```

Named planning-scene collision configurations are stored in
`config/collision_configs.yaml`. Bringup starts `update_planning_scene_service`,
which exposes `/apply_collision_configs_server` and `/undo_collision_configs_server`.
Both use `preentend_perception/srv/CollisionConfigs` and accept one or more names:

```bash
ros2 service call /apply_collision_configs_server \
  preentend_perception/srv/CollisionConfigs \
  "{config_names: [wash_bay_walls, ceiling]}"

ros2 service call /undo_collision_configs_server \
  preentend_perception/srv/CollisionConfigs \
  "{config_names: [wash_bay_walls, ceiling]}"
```

One node hosts these two service servers. Both send diffs to MoveIt's single
`/apply_planning_scene` endpoint: apply sends `ADD` collision objects and undo
sends `REMOVE` objects. The launch parameter `apply_planning_scene_service`
selects that upstream MoveIt endpoint; it does not limit the node to one server.

Each named config contains a frame and one or more finite rectangular planes.
Set `length` along the plane's local X axis and `width` along local Y, in metres.
The optional `origin` is its centre in the config frame, and `rpy` specifies
roll/pitch/yaw in radians; both default to `[0.0, 0.0, 0.0]`.
The local normal is +Z. MoveIt represents each rectangle as a thin collision
box, with positive `thickness` along local Z (default `0.01` metres, extending
equally to both sides of the plane). All dimensions must be positive and finite.
Position and orientation are specified using `origin`/`rpy`:

```yaml
collision_configs:
  example_boundaries:
    frame: world
    shapes:
      - type: plane
        length: 7.0
        width: 5.4
        thickness: 0.01
      - type: plane
        length: 7.0
        width: 5.4
        origin: [0.0, 0.0, 4.2]
        rpy: [0.0, 0.0, 0.0]
```

Each plane has a separate scene object ID,
`preentend/collision_configs/<encoded_config_name>/plane_<index>` (zero-based;
`/` and `%` in config names are escaped).
Reapplying a config replaces its planes; undoing its name removes the entire
group. IDs remain stable across node restarts for the same definitions.
Configs load and validate at startup and are applied on request.

An empty name list or any unknown name rejects the request before updating
MoveIt. Repeated names in a request are deduplicated. Each valid request sends
one diff to MoveIt's `/apply_planning_scene` service. The response includes
`success` and `message`; success requires MoveIt's acknowledgement. A timeout
reports an unknown scene result, since MoveIt may still finish the request.

To start only the scene service, with optional config and endpoint overrides:

```bash
ros2 launch preentend_perception update_planning_scene_service.launch.py \
  collision_configs_file:=/path/to/collision_configs.yaml \
  apply_planning_scene_service:=/apply_planning_scene service_timeout:=5.0
```

Bringup starts `mesh_segmentation_service`, exposing `/mesh_segmentation` with
`preentend_perception/srv/MeshSegmentation`:

```bash
ros2 service call /mesh_segmentation preentend_perception/srv/MeshSegmentation \
  "{job_id: job_1, scan_id: scan_1}"
```

It reads `<jobs_folder>/<job_id>/<scan_id>/mesh.ply` and writes
`robot_1_mesh.ply` and `robot_2_mesh.ply` in the same directory. The response has
`bool status`, `string message`, and `string[] mesh_ids`, ordered as
`job_1/scan_1/robot_1_mesh` and `job_1/scan_1/robot_2_mesh` without extensions.
Errors return false and empty IDs. Both outputs are staged before replacing
existing files; ordinary write errors preserve the previous pair. Replacement
of two separate files is not atomic across a process/system crash. The source
mesh is preserved. Requests run sequentially.

The longitudinal direction is the largest principal axis of the surface
projected onto the ground plane. PCA uses exact triangle surface-area moments,
so uneven triangulation does not bias the direction. A vertical plane parallel
to this axis splits the midpoint of the mesh's lateral bounds, handling a car
that is rotated or translated in its frame. This estimates a longitudinal
center plane, rather than equal surface area for asymmetric cars. Nearly round
or otherwise ambiguous shapes fail instead of selecting an arbitrary axis.
Only the car should be present in the input; large extraneous geometry can
change the inferred direction and bounds.

Crossing triangles are clipped at the plane, with shared intersection vertices
and preserved face winding. The outputs contain the original exterior surface
with an **open seam**, without caps or interior surfaces. Fully coplanar faces
belong to robot 1. Binary little-endian PLY outputs contain double XYZ and
triangle indices plus `frame_id` and `source_mesh` comments. Other vertex/face
attributes are not copied. Input PLY may be ASCII or binary and must contain
valid nondegenerate triangles; a closed mesh is not required. Coordinates stay
in the input frame, without applying TF.

Configure `config/mesh_segmentation.yaml` (startup-only parameters):

| Parameter | Default |
| --- | --- |
| `jobs_folder` | `/home/ros2_ws/jobs` in the bundled config |
| `input_filename` | `mesh.ply` |
| `up_direction` | `[0.0, 0.0, 1.0]` in the input frame |
| `robot_1_side_direction` | `[0.0, 1.0, 0.0]`; robot 2 gets the opposite side |
| `minimum_axis_ratio` | `1.1`, ratio of principal horizontal standard deviations |
| `plane_tolerance` | `1.0e-9` meters, vertices within this distance snap to the plane |

Robot assignment matches the current robot bases at positive/negative Y.
Directions can be changed for another cell or mesh frame. The response message
also includes the inferred plane origin and normal pointing toward robot 1.
The node is available in bringup but is currently called explicitly, after
surface reconstruction; it is not an additional behavior-tree stage.

```bash
ros2 launch preentend_perception mesh_segmentation_service.launch.py \
  mesh_segmentation_config:=/path/to/mesh_segmentation.yaml
ros2 launch preentend_bringup preentend.launch.py \
  mesh_segmentation_config:=/path/to/mesh_segmentation.yaml
```


Named collision-config applies can optionally set `use_reference_pose: true`,
`reference_frame`, and a normalized `reference_pose`. Shape poses remain local
to the named template, and each object's root pose becomes this placement in
the supplied frame. Config names and object IDs remain unchanged, so undo
continues to use names alone. With the default false flag, existing placement
behavior is unchanged. The wash planner uses this to align the finite
`workspace_divider` template with the fitted car box.

Capture skips fresh zero-point frames while waiting for both cameras. If only empty frames arrive, it times out with the affected robot names and commits no PCDs. Clouds with no finite XYZ samples are also rejected before either file is committed.

Collision-config applies can also set `use_plane_size: true` with positive finite
`plane_length` and `plane_width` in meters. This resizes each selected plane's
local XY rectangle while retaining its thickness, local pose and stable object
ID. It does not modify stored templates; ordinary applies retain configured
dimensions. Undo still requires only config names. The queued wash planner uses
this override to size its divider from the fitted bbox and X/Z padding.
