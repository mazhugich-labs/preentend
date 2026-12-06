# Scan perception

The scan coordinator runs named plans for the MoveIt `robots` group. After each
joint target succeeds, it captures a fresh `PointCloud2` from each listed camera
in the order listed in the cameras mapping. It retains each original capture and records the TF at its capture
timestamp. After all plan steps are complete, the processing server uses those
recorded transforms to align and fuse the clouds, then runs the processing
pipeline. It retries motion, capture, and TF failures using the configured limits. If MoveIt does not confirm that a
motion has stopped, the coordinator refuses further goals until it is restarted
and the robot state has been resolved.

## Configuration and launch

Fill in `config/scan_coordinator.yaml`, `config/scan_plans.yaml`, and
`config/processing_pipeline.yaml`. The coordinator reads the latter two from
the installed package by default. Some template values are placeholders and must
be replaced before use. In particular:

- The plans file maps camera names to `PointCloud2` topics and plan names to
  ordered steps. Each step is a mapping from joint names to explicit positions.
  After every step, all cameras are captured in the order listed in the cameras
  mapping. Positions and tolerance use the joint's units.
- The coordinator loads `config/scan_plans.yaml` and
  `config/processing_pipeline.yaml` from the installed `custom_perception`
  package. The optional `plans_file` parameter can select a different plan path
  relative to that package directory. The processing pipeline always comes from
  `config/processing_pipeline.yaml`. If you edit source
  files, rebuild the package or use a symlink install for those changes to appear
  in the installed package, then restart the coordinator to reload them. The other coordinator parameters select the global
  target frame, output root, retry limits, and timeouts. `motion_settle_time`
  sets the elapsed wall-clock delay in seconds after each successful motion;
  it defaults to `0.0`. Captures must be stamped after the delay ends. Retry counts are
  additional attempts; timeouts are in seconds. Set `use_sim_time` consistently
  for the coordinator and processing server when running with simulated time.
- The processing pipeline is an ordered YAML list of plugins and options. The
  provided pipeline downsamples, smooths and estimates normals, reconstructs a
  mesh, then validates it. The normals plugin requires a viewpoint expressed in
  the target frame. It is an XYZ position, in metres, used to flip each normal
  toward that position; it is not the smoothing radius or an extra camera pose.
  For a surface observed from one side, a point outside the surface near the
  observing camera is a reasonable starting point. For scans taken from several
  sides, one viewpoint can orient some normals incorrectly; choose a different
  normals plugin or pipeline if consistent outward normals are needed.

Build `custom_perception` after changing its ROS interfaces, then source the
workspace's `install/setup.bash` in each terminal that starts a node. Restart both
the coordinator and processing server after rebuilding. In particular, an error
saying `ProcessScans_Request` has no `transforms` field means that an older
generated service interface is being loaded.

Start the motion system, cameras and TF publishers, then launch both perception
nodes with the filled-in parameter file:

```sh
ros2 launch custom_perception scan_perception.launch.py params_file:=/absolute/path/to/scan_coordinator.yaml
```

Send a `custom_perception/action/RunScan` goal to `run_scan` with a `plan_name`.
The action returns status, a message and the run directory, and sends feedback
for motion, captures, transforms and processing stages. Only one scan goal runs
at a time. Cancelling during an active PCL processing call waits for that call
to finish before completing cancellation; processing cannot be interrupted in
the middle of a stage.

## Artifacts

Each accepted run creates a unique directory under `output_directory`. Its
`manifest.yaml` records the plan, target frame, pipeline, captures and final run
status. Individual captures and their capture-time transforms are serialized ROS
`PointCloud2` and `TransformStamped` messages in `.cdr` files. The processing server saves `fused_raw.pcd`, stage outputs (`.pcd` for
clouds and `.ply` for meshes), `processing.yaml`, and a mesh validation report.
Artifacts produced before a failure or cancellation are retained.

`ValidateMesh` allows boundary edges and reports their count; it rejects invalid
faces, non-finite face vertices, zero-area triangles and edges shared by more than
two faces. `ValidateClosedMesh` requires every edge to be shared by two polygons.
Neither check establishes freedom from self-intersections or all other defects.
`ProcessScans` reports successful open meshes with `status: true` and
`mesh_is_closed: false`. Reconstruction can create surfaces in unobserved areas.

The processing stage API is defined in
`include/custom_perception/processing_stage.hpp`. Stages are pluginlib plugins;
each declares its input and output data type, validates its settings, and saves
its output. Pipelines must end with a mesh validation plugin. Add a plugin to try
another reconstruction method without changing the coordinator.

The existing `get_fused_point_clouds` service remains available independently.
It accepts clouds, a target frame, and a leaf size, and returns a transformed,
fused and downsampled XYZ cloud.

## Processing plugin options

The stages and their `options` are defined together in the single
`config/processing_pipeline.yaml`. To switch reconstructors, replace the
`custom_perception/GP3` stage with the commented Poisson or Membrane stage in
that file, or vice versa. Both accept the output of `MovingLeastSquares`; membrane can also
follow `Voxel` directly if smoothing and normals are not needed. Poisson requires
a cloud with normals. Unknown option names and incompatible stages fail pipeline
validation before the robots move.

- **Voxel:** `leaf_size` is the cubic voxel side length in metres.
- **MovingLeastSquares:** `search_radius` is the smoothing neighborhood in metres;
  `viewpoint` is the XYZ location in the target frame used to orient normals;
  optional `polynomial_order` defaults to PCL's value of 2.
- **Membrane:** `voxel_m` is the target shell resolution in metres. Optional
  `base_quantile` selects the scan's Z quantile for the inferred base (default
  0.0005); `floor_height` specifies a target-frame Z height instead. Set only
  one of these. `contact_quantile` chooses the exterior radial contact quantile
  (default 0.85); both quantiles must be between 0 and 1. `polish_limit_m` limits polishing displacement (default 0.015;
  0 disables polishing). `fairing_bandwidth_m` controls the local fairing radius;
  omitted, it uses an adaptive value capped at 0.12 m.
- **Poisson:** `depth` is required. Optional `samples_per_node`, `point_weight`,
  `scale`, `min_depth`, `solver_divide`, and `iso_divide` are passed to PCL.
  When omitted, PCL defaults apply. Large depth values can consume significant
  resources; depth 16 failed on the saved scan.
- **GP3:** requires a cloud with normals. `search_radius` limits the maximum
  triangle edge length in metres; `mu` multiplies the local nearest-neighbour
  distance to adapt the search to point density. `max_nearest_neighbors` controls
  the number of neighbours considered. `max_surface_angle`, `min_triangle_angle`,
  and `max_triangle_angle` are in radians. `normal_consistency` should be true
  only when input normal orientations are consistent. The configured radius is a
  starting point, not a guarantee that every triangle covers observed surface.
  GP3 discards degenerate faces, duplicate faces, and additional faces that
  would make an edge non-manifold; counts are written to `stage_N_gp3_stats.txt`.
  Discarding faces can create extra holes.
- **ValidateMesh:** takes no options and allows boundary edges while rejecting
  invalid faces and non-manifold edges.
- **ValidateClosedMesh:** takes no options and additionally requires every edge
  to be shared by two polygons.

The membrane assumes a roughly radial vehicle exterior and uses the lower extent
of the observed scan as its base unless `floor_height` is supplied. It can bridge
missing regions and round off concavities; it does not recover the measured shape
of an unseen underside. The implementation is adapted from
`preentend_trajectory_planner` (BSD-3-Clause) and requires Python NumPy and SciPy.
