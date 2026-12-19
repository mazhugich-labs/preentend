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
Bringup starts `/reconstruct_surface` to reconstruct `mesh.ply` from the scan's
`fused.pcd`. Requests use `preentend_perception/srv/ReconstructSurface` with
`job_id` and `scan_id`. The default plugin is CGAL Alpha Wrapping; select the
algorithm and its parameters using
`reconstruction_config:=/path/to/reconstruct_surface.yaml`.
Bringup also starts `/mesh_to_sdf` to convert the scan's closed `mesh.ply` into
an OpenVDB narrow-band signed distance field, saved as `sdf.vdb` alongside it.
Requests use `preentend_perception/srv/MeshToSdf` with `job_id` and `scan_id`.
Configure the shared jobs folder, voxel size in metres, and interior/exterior
band widths in voxels with `sdf_config:=/path/to/mesh_to_sdf.yaml`.
Voxel size and band widths can also be updated through ROS parameters for the
next request. See the perception README for distance conventions and metadata.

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
adds the OctoMap while reconstructing the surface. Stop cancels active motion;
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
