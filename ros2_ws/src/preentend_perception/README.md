# Scan processing

The Perception program runs scan acquisition followed by surface post-processing. After the
last target has been captured, averaged, fused and committed to the planning scene,
`/action_scan` calls `/action_process_scan` with that scan's recorded per-topic averages.
It then replaces the approximate collision box with occupied voxels, and reports success
only after MoveIt accepts that final scene update. Processing stages remain configurable
through `processing_config:=/path/to/profile.yaml` in bringup.

All outputs stay within the same scan directory. Acquisition keeps `stage_n_tM.pcd`,
`stage_n.pcd` and `manifest.json` at the root; processing exports each stage's PCD and any
mesh under `<scan_directory>/processing/process_<timestamp>_<id>/`, e.g. `01_downsample.pcd`,
`03_normals.pcd`, `04_reconstruct.ply`. The scan manifest links the processing run, status,
processed cloud and mesh paths. Its `acquisition_status` distinguishes a completed scan
from a later processing failure. Original acquisition files remain available on failure or Stop.

The control panel displays processing progress and stays active through both phases. Stop
cancels the current phase and waits for the processing worker to stop before releasing the
scan. `Scan.Result` retains the acquisition `final_cloud_path` and `fused_cloud`, and adds
`processing_output_directory`, `processed_cloud_path` and `mesh_path` for processed output.

For acquisition alone, launch with `post_processing_enabled:=false`. The scan node also
accepts `post_processing_timeout` (wall seconds, default 660); the processor's own timeout
defaults to 600 seconds. The processing action is available separately for existing scans
and does not move the robots or change the planning scene.

## Final collision geometry

During acquisition, `scan_bbox` remains a single approximate box, updated after each viewpoint.
At the end, `/service_collision_voxels` voxelizes the final `processed.pcd` in the scan's fixed
frame. If post-processing is disabled, it uses the final cumulative scan cloud instead.
One planning-scene diff removes `scan_bbox` and installs the occupied OctoMap. The action waits
for that update to succeed. A voxelization failure leaves the box in place and aborts the action;
a rejected scene update also prevents a success result.

Configure the final map in `config/scan.yaml`:

```yaml
collision_voxels:
  resolution: 0.05  # metres per cell; independent of scan fusion voxel_size
  max_voxels: 200000
```

Only cells containing finite surface points are occupied. The runner does not fill the
estimated bounding box or cast rays that clear other occupied cells. The limit counts unique
occupied cells, not every cell in the box; exceeding it gives a clear error without removing
the box. Reduce detail by increasing `resolution`, or raise `max_voxels` (up to 1,000,000).
The service accepts up to 2,000,000 input points and rejects coordinates outside OctoMap's
range at the requested resolution. Duplicate samples share one cell.

The scan directory also contains `collision_voxels.pcd` (cell centres) and
`collision_octomap.cdr` (serialized `octomap_msgs/Octomap`). `manifest.json` records the source
cloud, resolution, occupied count, files and whether the scene accepted the update under
`final_collision`. These artifacts are written before applying the map and remain useful if
the scene rejects it; check `final_collision.applied` before treating the logged map as active.

The pipeline uses MoveIt's world OctoMap slot. Each new scan clears the previous map while
installing its initial box, using MoveIt's
[explicit OctoMap scene-diff convention](https://github.com/moveit/moveit2/blob/jazzy/moveit_core/planning_scene/src/planning_scene.cpp).
Unrelated collision objects and robot state are preserved. The existing RViz configuration
already enables scene geometry and occupied-voxel rendering.

## Run on a saved scan

Inside the ROS container, after sourcing the workspace:

```bash
ros2 run preentend_perception process_scan \
  --scan-directory /home/ros2_ws/scan_results/scan_20261210T180702Z_c77f026a
```

This reads the per-topic averages from **completed targets** in `manifest.json`, applies the
recorded containment box, combines them, and downsamples at 2 cm. It does not use the already
sparse `stage_n.pcd` fusions or alter the saved scan. New results go under
`<scan_directory>/processing/process_<timestamp>_<id>/`.

To compare a different pipeline:

```bash
ros2 run preentend_perception process_scan \
  --scan-directory /home/ros2_ws/scan_results/scan_20261210T180702Z_c77f026a \
  --config /home/ros2_ws/src/preentend_perception/config/processing_poisson.yaml
```

For arbitrary PCD files already in one fixed frame:

```bash
ros2 run preentend_perception process_scan \
  --cloud /path/view1.pcd --cloud /path/view2.pcd --frame base_link \
  --output-directory /home/ros2_ws/processing_results
```

Input supports binary/uncompressed and ASCII PCD with scalar FLOAT32 XYZ and optional packed
RGB/RGBA. Other input fields are not processed. Non-finite XYZ points are discarded. Files do
not carry ROS frame IDs, so `--frame` declares their common frame; this pipeline does not
register or transform clouds. Saved scan inputs retain their recorded frame and newest timestamp.
For `--cloud` inputs, add a `CropBox` plugin if a point ROI is needed.

## Configure or replace stages

`config/processing.yaml` defines an ordered list of stage plugins. Changing a method is a YAML
change; the runner has no built-in-method registry. Disable a stage with `enabled: false`,
reorder it, or substitute another importable `module:Class` and its parameters.

```yaml
- name: normals
  plugin: preentend_perception.processing.normals:KNNNormals
  parameters:
    neighbors: 30
    orientation: consistent_outward
- name: reconstruct
  plugin: preentend_perception.processing.reconstruction:Poisson
  parameters:
    depth: 9
    threads: 4
    density_quantile: 0.01
    max_source_distance: 0.15
```

The supplied profiles are:

| Profile | Normals | Reconstruction | Intended use |
|---|---|---|---|
| `processing.yaml` | Radius-limited hybrid neighborhood | Screened Poisson (ball pivoting alternative is commented in YAML) | Surface reconstruction followed by bounded small-hole patches |
| `processing_poisson.yaml` | K nearest neighbors | Screened Poisson | Global completion, with low-density and distant vertices trimmed |

Available plugins, under `preentend_perception.processing`:

| Module/class | Main parameters |
|---|---|
| `filters:VoxelDownsample` | `voxel_size` |
| `filters:StatisticalOutliers` | `neighbors`, `std_ratio` |
| `filters:RadiusOutliers` | `radius`, `min_neighbors` |
| `filters:CropBox` | `origin`, `size`, optional `frame` |
| `normals:HybridNormals` | `radius`, `max_neighbors`, orientation settings |
| `normals:KNNNormals` | `neighbors`, orientation settings |
| `reconstruction:BallPivoting` | `radii` |
| `reconstruction:Poisson` | `depth`, `scale`, `threads`, `density_quantile`, `max_source_distance` |
| `holes:PlanarHoleFill` | `max_diameter`, `planarity_tolerance`, `max_boundary_vertices` |
| `sampling:TaubinSmooth` | `iterations` |
| `sampling:UniformSample` | `spacing`, `seed` |

Normal orientation can be `consistent`, `consistent_outward`, `outward`, or `viewpoint`.
The last requires `viewpoint: [x,y,z]`. Consistent modes use tangent-plane propagation;
`consistent_outward` additionally flips the entire field to point predominantly away from
the cloud centroid. This is a useful vehicle-shell heuristic, not a guarantee for concave geometry.
`orientation_neighbors` configures the propagation neighborhood.

`PlanarHoleFill` finds closed, consistently wound manifold boundary loops. It only patches loops
whose full 3D diameter and departure from a fitted plane meet the limits. Patches are triangulated
in that local plane's projection, using existing boundary vertices. Large, nonplanar, degenerate,
self-intersecting or nonmanifold boundaries are left alone. There is no global watertightness
promise. Increasing the diameter can cap real openings as well as missing observations.

Poisson may infer broad unsupported regions. `max_source_distance` trims **vertices** farther
than the configured distance from the input; `density_quantile` trims vertices with low
reconstruction support. Inspect the exported distances and surface before using completion
as an accurate model. This version does not implement MLS polynomial fitting or learned completion.

Sampling uses a fixed random seed and area-weighted barycentric samples. `spacing²` is the
target surface area per sample, not a minimum separation. A sampled point is derived geometry,
regardless of its distance to input data.

Top-level `max_input_points`, `max_output_points`, and `max_mesh_triangles` limit inputs and
stage outputs. `save_intermediate: true` additionally exports a cloud and any mesh after each
stage. It is false by default for standalone processing; the automatic scan pipeline forces
it on through the processing goal's `save_intermediate: true`. Stage timing/statistics are
always recorded, including the exported stage filenames. Native algorithms
can allocate memory before output limits are checked; the action adds a wall-time limit.

## Outputs

- `measured.pcd`: finite input points before processing, cropped by the recorded scan ROI
  when present, including observations from overlapping views. It remains separate from estimated geometry.
- `processed.pcd`: current pipeline cloud, normally the sampled surface. Contains XYZ,
  normals/RGB when present, and `source_distance` in metres to the nearest measured point.
  This distance indicates support proximity, **not reconstruction accuracy or confidence**.
- `surface.ply`: reconstructed mesh with normals and colors when available.
- `surface_attributes.npz`: mesh vertices/triangles, per-vertex `source_distance`, and per-face
  `is_hole_patch`. The latter marks only triangles added by the bounded-hole plugin, not all
  inferred geometry; Poisson triangles are reconstructed even when this flag is false.
- `sample_is_hole_patch.npy`: when sampling is used, a mask corresponding to `processed.pcd`
  samples that came from those added triangles.
- `manifest.json`: exact pipeline configuration, input files/frame/timestamp, stage statistics,
  timings, status and output paths.
- `request.json`, `events.jsonl`, and (for action runs) `worker.log`: invocation and progress.

## ROS action

Standalone:

```bash
ros2 launch preentend_perception action_process_scan.launch.py \
  pipeline_config:=/path/to/processing.yaml
ros2 action send_goal /action_process_scan preentend_perception/action/ProcessScan \
  "{scan_directory: /home/ros2_ws/scan_results/scan_20261210T180702Z_c77f026a}" --feedback
```

Bringup accepts `processing_config:=/path/to/profile.yaml`. `action_scan.launch.py` also accepts
`processing_config`. A goal can override the default with its own `pipeline_config`.

Goals accept exactly one of `scan_directory` or `clouds[]`. Message inputs must already be in
a common, nonempty fixed frame. Output paths are always returned; set `return_geometry: true`
to also return the `PointCloud2` and `shape_msgs/Mesh` in the action result. The mesh frame is
that of `processed_cloud`. Geometry transfer can be large, so it is off by default.
Set `save_intermediate: true` to export every stage even when disabled in the profile.

One processing goal runs at a time; overlapping goals are rejected. Each goal runs in a separate
worker process, so cancel, timeout, and node shutdown can stop native reconstruction without
waiting for a cooperative Python callback. Node parameters: `worker_threads` (default 4),
`max_processing_seconds` (600), `pipeline_config`, and `output_directory`. The offline command
runs directly, so the ROS action is preferable when bounded cancellation is required.

## Add a plugin

Install a Python module through your own package and implement `processing.api.Stage`:

```python
import open3d as o3d
from preentend_perception.processing.api import Stage

class MyNormals(Stage):
    requires = frozenset({'cloud'})

    def __init__(self, neighbors=30):
        self.neighbors = neighbors

    def run(self, state, context):
        state.cloud.estimate_normals(
            o3d.geometry.KDTreeSearchParamKNN(knn=self.neighbors))
        state.cloud.normalize_normals()
        state.cloud.orient_normals_consistent_tangent_plane(self.neighbors)
        state.mesh, state.patch_triangles = None, None
        return {'neighbors': self.neighbors}
```

Select `your_package.your_module:MyNormals` in YAML. Plugins receive request-local
`ProcessingState` (`cloud`, read-only `measured`, `header`, optional `mesh`, `patch_triangles`,
`metadata`) and `StageContext` (limits and `progress(message)`). Open3D geometry is the interchange
format; a plugin may use another library internally. `requires` can contain `cloud`, `normals`,
`mesh`. Return a JSON-serializable statistics dictionary and raise an exception on failure.
Use `state.replace_cloud(...)` after changing cloud positions; it invalidates stale normals,
mesh and sampling metadata. A mesh-producing plugin calls `state.replace_mesh(...)`.
The runner validates geometry after every stage. Keep sampling last when a cloud sampled from
the final mesh is desired. Configuration imports Python code and must come from trusted sources.

## Dependencies and validation

The container image installs `requirements-processing.txt` (Open3D CPU 0.19, NumPy 1.x).
Pip dependencies live in `/opt/preentend-processing`, exposed through `PYTHONPATH` to
the system Python used by ROS entry points. Debian-managed packages remain intact.
For another environment, install that requirements file into the Python environment used by ROS.
No additional dependency installation is needed in the current development container.

```bash
colcon build --packages-select preentend_perception --symlink-install
colcon test --packages-select preentend_perception \
  --ctest-args -R 'test_processing$|test_action_process_scan$' --output-on-failure
```

Algorithm references: [Open3D reconstruction](https://www.open3d.org/docs/release/tutorial/geometry/surface_reconstruction.html)
and [Open3D normal estimation/orientation](https://www.open3d.org/docs/release/tutorial/geometry/pointcloud.html).
