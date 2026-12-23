Build the package and its workspace dependencies, then launch the simulation:

```bash
colcon build --symlink-install --packages-up-to preentend_bringup
source install/setup.bash
ros2 launch preentend_bringup preentend.launch.py
```

## Planning pipelines and planner chains

Select pipelines at launch without editing Python or creating a YAML file for
every combination:

```bash
# CHOMP creates the initial path, then STOMP refines it.
ros2 launch preentend_bringup preentend.launch.py planning_pipelines:="chomp+stomp"

# Offer OMPL and the chain in RViz; use the chain for the orchestrator as well.
ros2 launch preentend_bringup preentend.launch.py \
  planning_pipelines:="ompl,chomp+stomp" default_planning_pipeline:=chomp_stomp

# Give a chain an explicit name; OMPL can also seed STOMP.
ros2 launch preentend_bringup preentend.launch.py \
  planning_pipelines:="ompl,refine=chomp+stomp,ompl+stomp" \
  default_planning_pipeline:=refine
```

`planning_pipelines` is comma-separated. Each entry is `[alias=]stage[+stage]`;
stages execute from left to right. Without an alias, stages joined with `_`
form the pipeline ID (`chomp_stomp`, `ompl_stomp`). Single entries such as
`ompl,chomp,stomp` expose independent planners. The default is `ompl` when
loaded, otherwise the first pipeline; `default_planning_pipeline` overrides it
by **pipeline ID**. The selected default is passed to MoveGroup, RViz, and the
orchestrator. In bringup it overrides `planning_pipeline` from the orchestrator
config. Standalone orchestrator launch preserves that config setting unless
its new `planning_pipeline` launch argument is supplied.

Each stage loads `<stage>_planning.yaml` from `planning_config_dir`, whose
default is the installed MoveIt config package's `config/` directory. Override
that directory for tuned presets; provide every selected stage's file there.
A preset must export exactly one planner plugin. Settings are deep-merged in
stage order, with later values taking precedence. Request adapters come from
the first preset and run once before planning. Response adapters and timing
settings come from the final preset and run once after the complete chain.
Each successful planner's trajectory becomes the next planner's seed through
MoveIt's trajectory constraints. A failed stage aborts the chain. Seeded STOMP uses the incoming trajectory's
waypoint count; its `num_timesteps` setting applies when STOMP creates its own
initial trajectory.

For this workspace's MoveIt 2.12, STOMP supports consuming that seed. CHOMP
supports joint-space goals as the initial planner, but does not consume this
seed as a downstream planner; OMPL also does not refine it. Therefore
`chomp+stomp` and `ompl+stomp` are supported, while `ompl+chomp`, `stomp+chomp`,
and downstream OMPL are rejected. Duplicate plugins within a chain are also
rejected. All loaded CHOMP presets must share optimizer settings because this
CHOMP implementation reads the fixed `chomp.*` namespace. The composer supplies
that namespace even when the chain has a custom ID.

Malformed selections, missing presets, and unavailable planner exports fail
before any simulation processes start. TrajOpt still requires a compatible ROS 2
plugin and an adapted preset; the optional template is not auto-loaded. Use an
empty MoveIt `planner_id` for the chain's default behavior. Allowed planning time
is passed to each stage; CHOMP uses its own `planning_time_limit`. The complete
chain can take longer than one stage's budget, so adjust orchestrator motion
deadlines accordingly. CHOMP's current termination implementation does not interrupt an optimization already in
progress, so Stop may remain pending until that stage finishes.

The launch starts Gazebo, spawns Preentend, bridges the clock and camera topics,
publishes the robot transforms, loads ros2_control controllers, and starts
MoveIt's move_group, RViz, and both camera self-filters from
`preentend_perception/launch/point_cloud_filter.launch.py` after the controllers
are ready. Filtered clouds are published on
`/camera/robot_N/depth/points/self_filtered` for robots 1 and 2, after the
independent box containment stage on `/camera/robot_N/depth/points/box_filtered`.
All simulation nodes use simulation time.
The behavior tree scans the car, fuses the captures, and runs complete surface
reconstruction in parallel with OctoMap loading. It reports completion after
both succeed. Reconstruction settings are supplied through
`surface_reconstruction_config`; RViz displays the resulting planning scene.
Bringup also starts `update_planning_scene_service` for applying or undoing
named plane configurations through `/apply_collision_configs_server` and
`/undo_collision_configs_server`. Definitions are in perception's
`config/collision_configs.yaml`; pass config names in each service request.
The Gazebo plugin provides the controller manager. The combined
`preentend_controller` and joint state broadcaster start active; the individual
robot controllers start inactive so MoveIt can switch them as needed.

Bringup starts `/capture_point_clouds` to save fresh filtered clouds from both
cameras in a common frame. Configure the storage folder, frame, topics, and
timeouts with `capture_config:=/path/to/capture_point_clouds.yaml`; defaults
are in perception's `config/capture_point_clouds.yaml`. Requests use
`preentend_perception/srv/CapturePointClouds` with `job_id`, `scan_id`,
and `capture_id`. Files use `<job_id>/<scan_id>/<capture_id>_robot_N.pcd`.
See the perception README for the response IDs.
Bringup also starts `/fuse_point_clouds` to combine and voxel-downsample the
PCD captures of a scan into `fused.pcd`. Requests use
`preentend_perception/srv/FusePointClouds` with `job_id` and `scan_id`.
Set its jobs folder and voxel leaf size with
`fuse_config:=/path/to/fuse_point_clouds.yaml` (defaults in perception's config).
Bringup starts `surface_reconstruction_service`, exposing `/surface_reconstruction`
with `preentend_perception/srv/SurfaceReconstruction` (`job_id`, `scan_id`). It
runs morphological shrink wrap → SDF conversion → curvature smoothing → mesh
extraction inside one process and writes `mesh.ply`. The behavior tree calls
this endpoint after fusion, in parallel with OctoMap loading, and waits for
both before reporting scan completion. All stage/storage settings are in
`surface_reconstruction_config:=/path/to/surface_reconstruction.yaml`. Keep
`output_filename: mesh.ply` for the standard scan artifact. The superseded per-stage
nodes and launch/config arguments have been removed.

Bringup also starts `mesh_segmentation_service`, exposing `/mesh_segmentation`
with `preentend_perception/srv/MeshSegmentation` (`job_id`, `scan_id`). Call it
after reconstruction to split `mesh.ply` along its estimated longitudinal
center plane, accounting for car rotation. It saves `robot_1_mesh.ply` on the
positive-Y side and `robot_2_mesh.ply` on the opposite side and returns their
relative IDs without extensions. Override storage, input filename, and side/up
directions with `mesh_segmentation_config:=/path/to/mesh_segmentation.yaml`.
Segmentation is available for explicit calls; the scan behavior tree still
continues with queued wash-path production after reconstruction and OctoMap loading. See the perception README
for clipping and configuration details.

Bringup starts `prepare_trajectory_planning_service` from `preentend_planning`.
Call `/prepare_trajectory_planning` with
`preentend_planning/srv/PrepareTrajectoryPlanning` (`job_id`, `scan_id`) after
reconstruction to obtain an upright oriented box and its longitudinal
left/right separating plane directly in the response. It reads `mesh.ply`,
preserves the source, and does not change the planning scene. Configure its
jobs folder, frame fallback, and up/side directions through
`planning_preparation_config:=/path/to/trajectory_planning_preparation.yaml`.
The scan tree invokes this step through queued wash-path production after reconstruction. See the
[planning guide](../preentend_planning/README.md) for geometry conventions.

Bringup also starts `plane_slice_plan_wash_service`, exposing `/plane_slice_plan_wash`
with `preentend_planning/srv/PlaneSlicePlanWash` (`job_id`, `scan_id`).
It calls preparation and first constructs two mesh-section boundaries per robot: the offset
XZ-plane contour at `Y = ±y_offset` above `z_offset`, and the horizontal XY-plane
contour at `z_offset`. Configure Y/height offsets and sampling
with `plane_slice_plan_wash_config:=/path/to/plane_slice_plan_wash.yaml`; the
planner's `width_max` parameter controls coverage spacing (default 0.3 m). The single
`/planning/wash_paths` MarkerArray topic is enabled in the included RViz config
as **Wash Surface Paths**. The scan tree starts the incremental queue after reconstruction and waits for production. Reset clears the queue and removes its fitted workspace divider. Joint-motion consumers can fetch paths while slicing continues. `width_max` adds intermediate fan-plane sections: a transverse
surface geodesic gives each half a length Li; both use
N=ceil(max(L1,L2)/width_max) equal gaps and N−1 interior paths per half. Each new cutting plane uses the common front/rear endpoints and a
geodesic sample at distance i*L/N. See the planning guide for counts, metadata,
height, and plane-section conventions. `tool_offset` supplies normal standoff,
`point_spacing` bounds surface/TCP sampling gaps, and normal filtering plus an
adjacent-angle limit smooths tool +Z. Each robot receives paths bottom to top:
XY boundary first, XZ boundary last. Before standoff, lower-boundary normals
are projected into bbox XY, upper-boundary normals into bbox XZ, and all path
endpoint normals along bbox X (parallel to both XY and the mid-plane XZ). Tool X has positive bbox-X projection for
robot 1 and negative for robot 2. RViz displays the resulting TCP paths and
sampled tool frames; the response retains the source section points.

Bringup starts `pcd_to_moveit_octomap_service` to load a scan's `fused.pcd` as
MoveIt's world OctoMap. Call `/pcd_to_moveit_octomap/add` with
`preentend_perception/srv/AddPcdToMoveitOctomap` and `job_id`/`scan_id`.
Another add is rejected until `/pcd_to_moveit_octomap/remove` succeeds;
its type is `preentend_perception/srv/RemovePcdFromMoveitOctomap` and its request
is empty. Configure storage, voxel resolution, frame fallback and the MoveIt
endpoint with `pcd_octomap_config:=/path/to/pcd_to_moveit_octomap.yaml`.
Ordinary collision objects remain in the scene. See the perception README for
timeout handling and the shared world-OctoMap behavior.

Bringup also starts the behavior tree orchestrator, car manager and Qt control
panel from `preentend_orchestrator`. The panel selects/spawns/deletes a single
car and provides Start, Stop/Resume and Reset. Start applies `scan_config`,
executes the four SRDF viewpoints and captures, returns home while fusing, then
adds the OctoMap while running the complete point-cloud-to-mesh pipeline. Stop cancels active motion;
Resume replans the interrupted target while retaining completed captures.
Reset clears the OctoMap and `scan_config` before allowing another scan.
See [the orchestrator README](../orchestrator/preentend_orchestrator/README.md) for
service interfaces, cancellation behavior and configuration.
Use `control_panel:=false` to omit the desktop panel, or `orchestrator:=false`
to omit all orchestration processes. Override `orchestrator_config` and
`cars_config` for endpoint/motion settings and Gazebo world/car pose settings.

RViz's `arguments=["-d", ...]` line in `launch/preentend.launch.py` is commented
out. Uncomment it to use the included `config/preentend.rviz` configuration.

Gazebo runs headless by default, with camera rendering enabled. To also disable RViz:

```bash
ros2 launch preentend_bringup preentend.launch.py rviz:=false control_panel:=false
```

To enable the Gazebo GUI, pass `gz_args:="-r -v 3"`.

Pass `world:=/absolute/path/to/world.sdf` to select another Gazebo world.

The camera mount is fixed to `eef_link` independently of `eef_tcp`. Editing the tool coordinate convention therefore keeps the physical cameras and existing scan viewpoints aligned.

Corresponding wash paths are computed concurrently and published as atomic pairs.
The synchronous response is interleaved by pair index; queued reads with
`robot_id: 3` return both robot paths together, with `max_paths` counting pairs.
