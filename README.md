# Preentend Simulation

## About

Preentend is a simulation project for a touchless car wash: two industrial robots travel on parallel linear axes and carry washing tools around a vehicle. The workspace brings together robot descriptions, motion planning, control, and simulation for developing the robotic system.

## Software stack

- ROS 2 Jazzy and xacro for robot descriptions and launch files.
- MoveIt 2 and RViz for motion planning and visualization.
- ros2_control and ROS 2 controllers for joint control.
- Gazebo Sim and ROS–Gazebo integration for physics simulation.
- Docker Compose and colcon for the development environment and workspace build.

## Overview

- `ros2_ws/src/preentend_description` — assembles the two robots, linear axes, and tools; provides robot-specific joint limits and a visualization launch.
- `ros2_ws/src/preentend_ros2_control` — defines control interfaces, initial positions, controllers, and a mock hardware launch.
- `ros2_ws/src/preentend_gazebo` — spawns the system in Gazebo with simulated control and a clock bridge.
- `ros2_ws/src/preentend_moveit_config` — provides planning groups, collision matrix generation and caching, planning configuration, and MoveIt launches.
- `ros2_ws/src/miscellaneous` — reusable FANUC and KUKA robot descriptions, mock linear axis, tool, and RGB-D camera descriptions, and KUKA resources.
- `docker/` and `docker-compose.yaml` — the container image and runtime configuration; `scripts/` contains Compose helpers.

## Installation

The supplied container setup targets Linux with Docker, Docker Compose, an X11 display, an NVIDIA GPU, and the NVIDIA Container Toolkit. Gazebo and RViz need access to the display; the Compose configuration also passes through `/dev/dri`.

From the repository root:

```sh
cp .env.example .env
source scripts/setup_env.sh
bash scripts/compose_up.sh
bash scripts/compose_exec.sh
```

Inside the container, build and source the workspace:

```sh
cd /home/ros2_ws
source /opt/ros/jazzy/setup.bash
bash build.sh
source source.sh
```

Source the ROS and workspace setup files in each new container shell. From the repository root, run `source scripts/setup_env.sh` and `bash scripts/compose_down.sh` to stop the container.

## Quick reference

Run commands below in a sourced container shell. Bringup starts Gazebo,
ros2_control, MoveIt, RViz, perception services, the behavior-tree orchestrator,
and the car control panel:

```bash
ros2 launch preentend_bringup preentend.launch.py

# Without desktop windows; Gazebo still renders the depth cameras.
ros2 launch preentend_bringup preentend.launch.py rviz:=false control_panel:=false

# Enable Gazebo's GUI (the default is headless).
ros2 launch preentend_bringup preentend.launch.py gz_args:="-r -v 3"

# Compose a CHOMP → STOMP chain and use it for scan motions.
ros2 launch preentend_bringup preentend.launch.py planning_pipelines:="chomp+stomp"

# Offer several pipelines and explicitly choose the default.
ros2 launch preentend_bringup preentend.launch.py \
  planning_pipelines:="ompl,chomp+stomp" default_planning_pipeline:=chomp_stomp

# List all launch arguments.
ros2 launch preentend_bringup preentend.launch.py --show-args
```

Chain stages run left to right; `chomp+stomp` becomes pipeline ID
`chomp_stomp`. Use `alias=chomp+stomp` to name a chain. MoveGroup, RViz, and the
orchestrator share the selected default. The current supported seed consumers
are STOMP after CHOMP or OMPL; downstream CHOMP/OMPL are rejected. See the
[bringup pipeline guide](ros2_ws/src/preentend_bringup/README.md#planning-pipelines-and-planner-chains)
for custom presets, adapter order, and version-specific limits.

### Scan workflow and controls

Choose a car in the panel. Drag the top view to move the car and scroll to
rotate it. The numeric fields set X and Y in metres and yaw in degrees
(counterclockwise). **Scale** multiplies all three dimensions before Spawn
(0.05–10, step 0.05). For example, 1.50 enlarges a 2.93 m vehicle to about
4.40 m. Selecting another model resets Scale to 1.00. The drawing represents the model bounds, with the marked
end pointing along model +X. Some models face the opposite way.
The dashed rectangle shows the default 5 × 2.5 m scan area in `base_link`.
Orange indicates that the bounds exceed the default scan volume (height 2.5 m).
The scan planes and cropping box stay fixed. A warning does not check robot clearance.

To add a vehicle, copy a Z-up **STL** or **OBJ** into `ros2_ws/` on the host.
Click **Import STL / OBJ…**, select it under `/home/ros2_ws`, and choose the
source units. The importer centres the geometry, places its lowest point on
the floor and aligns the longer horizontal axis with X. It saves a new STL
under `ros2_ws/cars/` without textures or materials. This directory persists
across restarts and is ignored by Git. Like the stock cars, imports are static
visuals for depth cameras without a physical collision body.

Press **Spawn**, enter the job/scan IDs and press **Start**. To reposition
a spawned car, use **Delete**, adjust the preview and spawn it again.
Only one car can be spawned at a time. The scan runs:

1. Apply `scan_config` collision boundaries.
2. Move the combined robot group through SRDF states `viewpoint1`–`viewpoint4`,
   capturing both cameras after each successful motion.
3. Run these branches concurrently: return `home` and undo `scan_config`; fuse
   the captured clouds.
4. After both branches finish, run OctoMap loading and complete surface
   reconstruction concurrently.
5. Start queued plane-slice wash-path production, apply the fitted workspace
   divider, and report completion when all Cartesian paths are ready.

Reconstruction runs **morphological shrink wrap → SDF conversion → curvature
smoothing → mesh extraction** in one node. Mesh segmentation is available as
an explicit service call after reconstruction; it is not yet a tree stage.
The workflow finishes with scan artifacts, a planning-scene OctoMap and divider,
and replayable Cartesian wash paths. Joint-motion planning and wash execution
remain separate stages.

**Stop** cancels active MoveGroup motion and waits for started service calls to
finish. **Resume** replans the interrupted target from the current robot state
and retains completed work. **Reset** drains active operations, removes the
wash-path queue and its divider, clears the OctoMap, and undoes any outstanding `scan_config`; it preserves files and the
spawned car. Use a fresh scan ID for each new run because captures do not
overwrite existing files. The panel prepares a new scan ID after Reset.

The same controls are available without the panel:

```bash
ros2 service call /orchestrator/cars/list preentend_orchestrator/srv/ListCars '{}'
ros2 service call /orchestrator/cars/spawn preentend_orchestrator/srv/SpawnCar \
  "{car: car_008, x: 0.1, y: -0.05, yaw: 0.05, scale: 1.0}"  # metres, yaw in radians
ros2 service call /orchestrator/start preentend_orchestrator/srv/StartScan \
  "{job_id: job_1, scan_id: scan_001}"
ros2 service call /orchestrator/stop std_srvs/srv/Trigger '{}'
ros2 service call /orchestrator/resume std_srvs/srv/Trigger '{}'
ros2 service call /orchestrator/reset std_srvs/srv/Trigger '{}'
ros2 service call /orchestrator/cars/delete std_srvs/srv/Trigger '{}'

# Commands acknowledge acceptance; this topic reports progress and completion.
ros2 topic echo /orchestrator/status
```

Car changes are allowed when the workflow is inactive. See the
[orchestrator guide](ros2_ws/src/orchestrator/preentend_orchestrator/README.md)
for cancellation, timeout handling, custom trees, and command responses.

### Perception services

Bringup starts all of these servers. The types below belong to
`preentend_perception/srv/`. Use individual calls when the orchestrator is
inactive, so manual processing and scene edits do not race the scan workflow.

| Endpoint | Service type | Request | Result |
| --- | --- | --- | --- |
| `/capture_point_clouds` | `CapturePointClouds` | `job_id`, `scan_id`, `capture_id` | Two fresh clouds transformed into the target frame; `cloud_ids` |
| `/fuse_point_clouds` | `FusePointClouds` | `job_id`, `scan_id` | Downsampled `fused.pcd`; `cloud_id` |
| `/surface_reconstruction` | `SurfaceReconstruction` | `job_id`, `scan_id` | Complete reconstruction pipeline; `mesh_id` |
| `/mesh_segmentation` | `MeshSegmentation` | `job_id`, `scan_id` | Two longitudinal exterior halves; `mesh_ids` |
| `/pcd_to_moveit_octomap/add` | `AddPcdToMoveitOctomap` | `job_id`, `scan_id` | Load `fused.pcd` into MoveIt's world OctoMap |
| `/pcd_to_moveit_octomap/remove` | `RemovePcdFromMoveitOctomap` | Empty | Clear the world OctoMap and unlock the next add |
| `/apply_collision_configs_server` | `CollisionConfigs` | `config_names` array | Add the named collision configurations |
| `/undo_collision_configs_server` | `CollisionConfigs` | `config_names` array | Remove the named collision configurations |

File-processing and OctoMap services return `status` and `message` plus any
output IDs. Collision-config services return `success` and `message`. File IDs
are relative to `jobs_folder`, omit the extension, and list robot 1 before
robot 2 when returning a pair.

```bash
# Capture one fresh pair after positioning the robots. Repeat at other viewpoints
# with distinct capture IDs before fusion to build a complete scan.
ros2 service call /capture_point_clouds preentend_perception/srv/CapturePointClouds \
  "{job_id: job_1, scan_id: scan_manual, capture_id: capture_1}"
ros2 service call /fuse_point_clouds preentend_perception/srv/FusePointClouds \
  "{job_id: job_1, scan_id: scan_manual}"
ros2 service call /surface_reconstruction preentend_perception/srv/SurfaceReconstruction \
  "{job_id: job_1, scan_id: scan_manual}"
ros2 service call /mesh_segmentation preentend_perception/srv/MeshSegmentation \
  "{job_id: job_1, scan_id: scan_manual}"

ros2 service call /pcd_to_moveit_octomap/add \
  preentend_perception/srv/AddPcdToMoveitOctomap \
  "{job_id: job_1, scan_id: scan_manual}"
ros2 service call /pcd_to_moveit_octomap/remove \
  preentend_perception/srv/RemovePcdFromMoveitOctomap '{}'

ros2 service call /apply_collision_configs_server \
  preentend_perception/srv/CollisionConfigs "{config_names: [scan_config]}"
ros2 service call /undo_collision_configs_server \
  preentend_perception/srv/CollisionConfigs "{config_names: [scan_config]}"
```

Another OctoMap add is rejected until removal succeeds. Collision configurations
can contain several finite rectangular planes; applying or undoing a name
updates the whole configuration.

Segmentation estimates the longitudinal direction using surface-area-weighted
PCA in the ground plane, then cuts halfway between the lateral bounds. It
handles a translated or slightly rotated car. By default, robot 1 receives
the +Y-facing half and robot 2 the opposite half. Crossing triangles are
clipped, leaving an open seam without caps. The input should contain only the
car; ambiguous longitudinal directions are rejected.

### Trajectory planning preparation

Bringup also starts `/prepare_trajectory_planning` from `preentend_planning`:

```bash
ros2 service call /prepare_trajectory_planning \
  preentend_planning/srv/PrepareTrajectoryPlanning \
  "{job_id: job_1, scan_id: scan_manual}"
```

It reads the scan's `mesh.ply` and returns `status`, `message`, a frame header,
`bbox_pose`, `bbox_size`, `plane_origin`, `plane_normal`, and `plane_offset`.
The upright oriented box's local XYZ axes are length, width toward robot 1,
and up. Its full dimensions are in meters. The separating plane passes through
the box center along its length/height axes, splitting left/right halves;
its unit normal points toward robot 1 and satisfies `n.dot(point) + offset = 0`.
Surface-area-weighted PCA handles yaw and uneven triangulation. No mesh files
or scene objects are changed. This step is available for explicit calls and
is called by the queued wash planner after reconstruction in the behavior tree. See the
[planning guide](ros2_ws/src/preentend_planning/README.md) for the response and
axis/frame conventions.

### Initial surface paths

Bringup starts `/plane_slice_plan_wash` (`preentend_planning/srv/PlaneSlicePlanWash`):

```bash
ros2 service call /plane_slice_plan_wash preentend_planning/srv/PlaneSlicePlanWash \
  "{job_id: job_1, scan_id: scan_manual}"
```

The planner calls preparation and first constructs two position-only boundary paths per robot:
an offset XZ-plane mesh edge at `Y = ±y_offset`, cropped above `z_offset`, and
the horizontal XY-plane cut-contour edge at `z_offset`.
Their endpoints lie at the corresponding `+y_offset` / `-y_offset`. From boundary
points at bbox X=0, each half supplies a reference geodesic length Li. Both use
`N=ceil(max(L1,L2)/width_max)` equal gaps, with spacing `Li/N`, producing N−1
intermediate plane-section paths per robot.
Each new plane passes through the common endpoints and its geodesic sample.
Height is measured from the mesh origin (`base_link` for current scans).
Counts, exact reference spacing, anchors, and plane parameters are returned.
Paths are published for RViz as one transient-local
MarkerArray on `/planning/wash_paths`, enabled in the bundled RViz config.
Configure offsets, sampling, and `width_max` (default 0.3 m) through
`plane_slice_plan_wash_config`. Both synchronous and queued planning requests
contain only `job_id` and `scan_id`. See the
[planning guide](ros2_ws/src/preentend_planning/README.md#initial-wash-surface-paths)
for geometry conventions. Returned `tool_poses` apply `tool_offset` along
smoothed, plane-constrained normals. Paths are generated bottom to top (XY
boundary first, XZ boundary last). Boundary normals stay in their corresponding
planes and all endpoint normals stay along bbox X (parallel to XY and the
mid-plane XZ) before applying the offset.
Tool X follows the TCP path with positive bbox-X
projection for robot 1 and negative for robot 2; tool +Z points toward the
surface by default. `point_spacing` limits both surface and TCP sample gaps.
RViz shows the offset paths, tool frames, and normals. IK, timing, collision
validation, and execution remain separate tasks.

The behavior tree uses the incremental `/plane_slice_plan_wash/start`, `/read`,
and `/clear` services after reconstruction. Start returns a `plan_id` (also
published as `wash_plan_id` on `/orchestrator/status`); each robot can read
batches using an independent replayable cursor while later pairs are computed.
Matching paths are computed concurrently and committed together; use
`robot_id: 3` to read both paths of each pair in one response.
The planner first applies the fitted finite `workspace_divider` collision
config, sized to the bbox side plus configurable X/Z padding (0.5 m at each
X end and 0.5 m above the top by default). Reset cancels production, clears both queues, and removes the divider.
See the [queue protocol](ros2_ws/src/preentend_planning/README.md#incremental-path-queue)
for request examples and consumer semantics.

### Files and topics

The bundled storage root is `/home/ros2_ws/jobs` (`ros2_ws/jobs` on the host).
Keep `jobs_folder` consistent across perception configs. For each scan:

```text
<jobs_folder>/<job_id>/<scan_id>/
├── <capture_id>_robot_1.pcd
├── <capture_id>_robot_2.pcd
├── fused.pcd
├── mesh.ply
├── robot_1_mesh.ply       # After an explicit segmentation call
└── robot_2_mesh.ply
```

The reconstruction node removes its intermediate SDFs and meshes after the
request. The final mesh retains the input coordinate frame; reconstruction
and segmentation do not apply TF transforms.

| Topic | Contents |
| --- | --- |
| `/camera/robot_N/depth/points` | Raw camera cloud, `N = 1, 2` |
| `/camera/robot_N/depth/points/box_filtered` | Points inside the shared containment box |
| `/camera/robot_N/depth/points/self_filtered` | Robot-filtered clouds used for capture |
| `/perception/box_edges` | Shared containment-box edges for RViz |
| `/planning/wash_paths` | Boundary/intermediate paths, endpoints, and spacing samples for RViz |
| `/orchestrator/status` | Workflow state, active tasks, and enabled controls |

### Configuration

Bringup accepts the following config overrides:

| Launch argument | Config file | Main settings |
| --- | --- | --- |
| `capture_config` | [capture_point_clouds.yaml](ros2_ws/src/perception/preentend_perception/config/capture_point_clouds.yaml) | Jobs folder, topics, target frame, timeouts |
| `fuse_config` | [fuse_point_clouds.yaml](ros2_ws/src/perception/preentend_perception/config/fuse_point_clouds.yaml) | Jobs folder, voxel leaf size (bundled `0.025` m) |
| `surface_reconstruction_config` | [surface_reconstruction.yaml](ros2_ws/src/perception/preentend_perception/config/surface_reconstruction.yaml) | Morphology, SDF, smoothing, meshing, storage |
| `mesh_segmentation_config` | [mesh_segmentation.yaml](ros2_ws/src/perception/preentend_perception/config/mesh_segmentation.yaml) | Input mesh, up direction, robot side assignment |
| `planning_preparation_config` | [trajectory_planning_preparation.yaml](ros2_ws/src/preentend_planning/config/trajectory_planning_preparation.yaml) | Jobs folder, fallback frame, box up/side directions |
| `plane_slice_plan_wash_config` | [plane_slice_plan_wash.yaml](ros2_ws/src/preentend_planning/config/plane_slice_plan_wash.yaml) | XZ/XY section offsets, sampling, marker settings |
| `pcd_octomap_config` | [pcd_to_moveit_octomap.yaml](ros2_ws/src/perception/preentend_perception/config/pcd_to_moveit_octomap.yaml) | Jobs folder, frame fallback, OctoMap resolution |
| `orchestrator_config` | [orchestrator.yaml](ros2_ws/src/orchestrator/preentend_orchestrator/config/orchestrator.yaml) | Endpoints, planning group, motion settings, deadlines |
| `cars_config` | [cars.yaml](ros2_ws/src/orchestrator/preentend_orchestrator/config/cars.yaml) | Gazebo world, car pose, entity name |

```bash
ros2 launch preentend_bringup preentend.launch.py \
  mesh_segmentation_config:=/absolute/path/to/mesh_segmentation.yaml

# Accepted live updates affect the next fusion request.
ros2 param set /fuse_point_clouds_service leaf_size 0.02
```

Reconstruction and segmentation settings are startup-only; edit their config
and restart the node. Choose reconstruction smoothing from `mean_curvature`,
`laplacian`, and `gaussian`. Named collision shapes live in
[collision_configs.yaml](ros2_ws/src/perception/preentend_perception/config/collision_configs.yaml).
See the [perception guide](ros2_ws/src/perception/preentend_perception/README.md)
and [bringup guide](ros2_ws/src/preentend_bringup/README.md) for detailed behavior
and standalone launches.

## TODO: trajectory planning and execution

- [x] Expose the reconstructed mesh's oriented box and longitudinal separating
  plane through a planning-preparation service.
- [x] Call planning preparation from the behavior tree through queued wash-path production.
- [ ] Integrate mesh segmentation into the behavior tree after reconstruction.
- [ ] Save the separating plane, car axes, bounds, and frame as structured scan
  metadata for consistent planning, mirroring, and scene updates.
- [x] Add a finite separating wall aligned with that plane to the planning
  scene, sized for the car and working envelope; remove it during Reset.
- [ ] Define expandable planning services/actions and saved artifacts for
  atomic tasks: **plan → smooth → solve IK → optimize/time-parameterize →
  validate → execute**, with clear inputs, results, and failure handling.
- [ ] Generate surface-coverage paths on robot 1's assigned half using normals,
  configurable tool standoff, spray angle, pass spacing/overlap, and coverage
  masks; include approach, departure, and transitions between passes.
- [ ] Smooth paths while preserving coverage, standoff, and tool orientation;
  check them against the original surface after smoothing.
- [ ] Mirror Cartesian paths across the inferred separating plane for robot 2.
  Construct valid tool rotations after reflection, and check mirrored targets
  against the second half's actual geometry for asymmetric cars.
- [ ] Solve each robot's targets with the configured BioIK plugin, including
  its linear axis. Seed from previous solutions to preserve continuity;
  report unreachable poses and support replanning instead of skipping them.
- [ ] Optimize joint motion and assign timing within joint, velocity, and
  acceleration limits while maintaining the required tool travel speed.
- [ ] Validate the complete paired trajectories for self, car, bay, divider,
  and inter-robot collisions, including motion between waypoints and timing
  differences. Verify clearance with the current planning scene.
- [ ] Execute through MoveIt/ros2_control with feedback, synchronized robot
  timing where needed, cancellation, and recovery. Resume from the actual
  stopped state and track completed coverage to avoid restarting whole passes.
- [ ] Add configurable operation recipes: quick water rinse, thorough rinse,
  foam, dwell, rinse, air drying, and wax. Each operation should select its
  tool settings, speed, standoff, overlap, and number of passes; reuse paths
  only when their geometry and constraints remain valid.
- [ ] Add tool on/off control and ensure Stop, failure, and Reset turn off
  active tools while preserving enough state for recovery.
- [ ] Visualize paths, normals, the divider, reachability, and coverage in
  RViz. Test the full pipeline on several car models, small rotations, and
  offsets, including unreachable regions and interrupted execution.
