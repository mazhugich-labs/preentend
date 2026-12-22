Build the package and its workspace dependencies, then launch the simulation:

```bash
colcon build --symlink-install --packages-up-to preentend_bringup
source install/setup.bash
ros2 launch preentend_bringup preentend.launch.py
```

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
finishes after reconstruction and OctoMap loading. See the perception README
for clipping and configuration details.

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
See [the orchestrator README](../preentend_orchestrator/README.md) for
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
