Build and source the package:

```bash
colcon build --symlink-install --packages-up-to preentend_perception
source install/setup.bash
```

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

Bringup starts `/reconstruct_surface`, using
`preentend_perception/srv/ReconstructSurface`:

```bash
ros2 service call /reconstruct_surface preentend_perception/srv/ReconstructSurface \
  "{job_id: job_1, scan_id: scan_1}"
```

It reads `<jobs_folder>/<job_id>/<scan_id>/fused.pcd`, passes its finite XYZ
points to the selected algorithm plugin, validates the triangle mesh, and saves
`<jobs_folder>/<job_id>/<scan_id>/mesh.ply`. The response contains `status`,
`message` (algorithm, input point count, vertex and triangle counts), and
`mesh_id: job_1/scan_1/mesh` without the extension. The binary little-endian PLY
stores double-precision XYZ vertices and triangular faces, with the input frame
in a `comment frame_id:` header entry when available. It contains geometry;
point colors and other attributes are not transferred to the mesh.
The fused PCD is preserved. Reruns replace the mesh after a complete write;
failed requests leave the previous mesh intact and return an empty mesh ID.
Requests run sequentially.

Select the plugin and configure it in `config/reconstruct_surface.yaml`:

```yaml
reconstruct_surface_service:
  ros__parameters:
    jobs_folder: /home/ros2_ws/jobs
    algorithm_plugin: preentend_perception/CgalAlphaWrapping
    algorithm:
      alpha: 0.1
      offset: 0.01
```

These are startup parameters: restart the node after changing them.
`jobs_folder` must match capture/fusion. The first plugin uses CGAL's point-set
Alpha Wrapping with positive finite `algorithm.alpha` and `algorithm.offset`
in metres. Alpha controls the size of features that can be resolved; smaller
values generally retain more detail and increase computation. Offset controls
the distance of the enclosing surface from the points. The plugin deduplicates
points, requires at least four distinct finite points, and checks for a
nonempty closed triangle mesh. Planar inputs are supported, and point normals
are not required. Reconstruction runs on request and can take time for large
clouds or fine parameters.

The second plugin, `preentend_perception/CooperativeEvolutions`, implements
Lu and Liu's cooperative inner/outer mesh evolution and central surface
fitting. Select `config/reconstruct_surface_cooperative_evolutions.yaml` using
the same launch argument below. Its parameters, seed placement, numerical
choices, and experimental limitations are documented in
[cooperative_evolutions.md](docs/cooperative_evolutions.md).

`preentend_perception/MorphologicalShrinkWrap` is an experimental implementation
of Suriyababu, Vuik and Möller's morphological shrink-wrap pipeline (2023).
It uses CGAL advancing-front triangulation, solid-angle inside/outside
classification, OpenVDB voxel dilation/erosion and surface extraction, then
point projection and smoothing. Select
`config/reconstruct_surface_morphological_shrink_wrap.yaml`; the existing
default plugin remains Alpha Wrapping. The topological sphere level controls
how many voxel layers are dilated to close holes. Successful results are
checked for a single closed, non-self-intersecting, genus-zero mesh by default.
See [morphological_shrink_wrap.md](docs/morphological_shrink_wrap.md) for the
paper mapping, parameters, substitutions and limitations.

`preentend_perception/SphericalGridWrapping` implements the contracting-sphere
surface extraction in Nieto Bastida and Lin's spray-painting paper (2023).
It finds the first cloud contact along each spherical-grid direction and stops
adjacent vertices after a configurable delay to limit penetration into openings.
Only the external, contracting branch is implemented. Select
`config/reconstruct_surface_spherical_grid_wrapping.yaml`. It can return open
surface patches; set `algorithm.require_closed: true` when a closed result is
needed for `/mesh_to_sdf`. Sphere placement, parameters and numerical choices
are described in [spherical_grid_wrapping.md](docs/spherical_grid_wrapping.md).

To launch only reconstruction or override its config in bringup:

```bash
ros2 launch preentend_perception reconstruct_surface_service.launch.py \
  reconstruction_config:=/path/to/reconstruct_surface.yaml
ros2 launch preentend_bringup preentend.launch.py \
  reconstruction_config:=/path/to/reconstruct_surface.yaml
```

Bringup also starts `/mesh_to_sdf`, using `preentend_perception/srv/MeshToSdf`:

```bash
ros2 service call /mesh_to_sdf preentend_perception/srv/MeshToSdf \
  "{job_id: job_1, scan_id: scan_1}"
```

It reads `<jobs_folder>/<job_id>/<scan_id>/mesh.ply`, converts the closed
triangle mesh with OpenVDB, and saves `<jobs_folder>/<job_id>/<scan_id>/sdf.vdb`.
The response contains `status`, `message` (triangle count, active voxel count,
and voxel size), and `sdf_id: job_1/scan_1/sdf` without `.vdb`; failures return
an empty ID. ASCII and binary PLY inputs are supported, including the
double-precision binary mesh produced by `/reconstruct_surface`. Nonfinite,
degenerate, open, and self-intersecting meshes are rejected. The input mesh is
preserved. Successful reruns atomically replace `sdf.vdb`; failed requests
preserve the previous file and remove temporary output. Requests are serialized.

The file contains one `FloatGrid` named `sdf`, with grid class `LEVEL_SET`.
Distances are in metres, negative inside and positive outside. This is a
**narrow-band** signed distance field: beyond the configured bands, values
saturate at `-interior_band_width * voxel_size` inside and
`+exterior_band_width * voxel_size` outside. They are not exact far-field
distances. The grid's transform maps indices into the original mesh frame;
its origin is the mesh bounding-box centre. Mesh coordinates are temporarily
rebased during conversion to preserve local detail at large world positions.
The PLY `comment frame_id:` entry, when present, is retained as grid metadata
`frame_id`. Other metadata includes `source_mesh` (relative mesh ID),
`distance_units`, `sign_convention`, `voxel_size`, and both band widths.
Normals, vertex colors, and other mesh attributes are not transferred.

Configure the node in `config/mesh_to_sdf.yaml`:

| Parameter | Default | Meaning |
| --- | --- | --- |
| `jobs_folder` | `/home/ros2_ws/jobs` in bundled config | Shared storage directory; read-only after startup |
| `voxel_size` | `0.01` | Positive finite voxel length in metres |
| `exterior_band_width` | `3.0` | Exterior band width in voxels, at least 1 |
| `interior_band_width` | `3.0` | Interior band width in voxels, at least 1 |

The three numeric parameters accept live updates through `ros2 param set`;
each request uses one snapshot of their current values. Invalid updates are
rejected. For example:

```bash
ros2 param set /mesh_to_sdf_service voxel_size 0.02
ros2 launch preentend_perception mesh_to_sdf_service.launch.py \
  sdf_config:=/path/to/mesh_to_sdf.yaml
ros2 launch preentend_bringup preentend.launch.py \
  sdf_config:=/path/to/mesh_to_sdf.yaml
```

`jobs_folder` must match capture, fusion, and reconstruction. Smaller voxels
and wider bands increase computation and memory usage. The OpenVDB development
dependency (`libopenvdb-dev`) is already included in the Dockerfile.

The public plugin interface is
`include/preentend_perception/surface_reconstruction.hpp`.
Implement `preentend_perception::SurfaceReconstruction` in a shared library:
`configure(rclcpp::Node&, const std::string&)` declares the algorithm's
parameters below the supplied `algorithm` prefix, and
`reconstruct(const std::vector<Point3>&)` returns a `TriangleMesh` containing
vertices and zero-based triangle indices. Throw a `std::exception` on failure.
The interface uses standard C++ geometry containers; CGAL types remain inside
the CGAL plugin. The service handles PCD loading, output validation, and PLY IO
for every algorithm.

In a separate plugin package, find `preentend_perception` and `pluginlib`, link
the plugin target to
`preentend_perception::surface_reconstruction_interface`, and export the class
with `PLUGINLIB_EXPORT_CLASS(YourAlgorithm,
preentend_perception::SurfaceReconstruction)`. Register a plugin XML using
`pluginlib_export_plugin_description_file(preentend_perception your_plugins.xml)`
and install the shared library into `lib`. The XML's `base_class_type` is
`preentend_perception::SurfaceReconstruction`; use its class `name` as
`algorithm_plugin`. Select another plugin in config without changing the
service or its request type. The bundled
`surface_reconstruction_plugins.xml` and `src/plugins/cgal_alpha_wrapping/cgal_alpha_wrapping.cpp`
provide the complete registration example.

Preentend bringup includes the camera filtering pipeline. To run the pipeline
separately with robot TF and the simulation clock available:

```bash
ros2 launch preentend_perception point_cloud_filter.launch.py
```

For each robot (`N` is `1` or `2`), independent nodes run these stages:

1. `box_containment_filter` reads `/camera/robot_N/depth/points` and publishes
   `/camera/robot_N/depth/points/box_filtered`, keeping only points inside the box.
2. The existing `robot_self_filter` reads that cropped cloud and publishes
   `/camera/robot_N/depth/points/self_filtered`, removing either robot's collision
   geometry using the shared `config/robot_self_filter.yaml`.

The shared self-filter YAML uses `/**: ros__parameters:`. The launch expands
`{robot}` in its parameter keys and string values separately for each camera:

```yaml
    self_see_links:
      # Keep the shared names list containing links from both robots.
      "{robot}_camera_link":
        shadow: false
```

For `robot_1_self_filter`, this disables shadows for `robot_1_camera_link`;
`robot_2_camera_link` keeps the default `shadow: true`. The second filter applies
the inverse assignment. Containment filtering remains active for both cameras.

Both box nodes share `config/box_containment_filter.yaml`. Its parameters are
read at startup:

| Parameter | Meaning | Default |
| --- | --- | --- |
| `box.size` | Full X/Y/Z lengths in metres, all positive | `[6.0, 3.0, 2.5]` |
| `box.origin` | Box centre in `box.frame`, metres | `[0.0, 0.0, 1.3]` |
| `box.frame` | TF frame defining the box pose | `base_link` |
| `box.rpy` | Roll/pitch/yaw in radians in that frame | `[0.0, 0.0, 0.0]` |
| `transform_timeout` | TF wait timeout in seconds | `0.1` |
| `max_queue_size` | Input queue depth | `1` |

The box node accepts float32 XYZ point fields, preserves all other fields and
the input header, and publishes a compact cloud in the original cloud frame.
It includes points on the box boundaries and rejects nonfinite points.
Containment uses TF at the cloud timestamp; missing transforms cause that
cloud to be dropped. The self-filter uses its own camera sensor frame and
expands the robot description from `preentend_description`.

The box executable also runs independently on remappable `cloud_in`/`cloud_out` topics:

```bash
ros2 run preentend_perception box_containment_filter --ros-args \
  -r cloud_in:=/points -r cloud_out:=/points/box_filtered \
  -p box.frame:=base_link -p use_sim_time:=true
```

Debug collision markers are available on `/perception/robot_N/collision_shapes`.
Box edges are published once at startup as a `visualization_msgs/Marker` on
`/perception/box_edges`. The pipeline enables marker publication only on the
first box node because both cameras use the same box. In RViz, add a **Marker**
display for this topic and set its **Durability Policy** to **Transient Local** to receive
the saved marker when opening RViz later. The marker contains all 12 edges,
uses the configured box pose and frame, and follows that frame through TF.
The standalone box executable publishes the same marker on `box_edges` by
default; set `publish_box_edges:=false` to disable visualization for that node.

The pipeline launch accepts `filter_config:=/path/to/self_filter.yaml`,
`box_filter_config:=/path/to/box.yaml`,
`description_file:=/path/to/robot.urdf.xacro`, and `use_sim_time:=false` overrides.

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
