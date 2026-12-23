# Preentend orchestrator

`preentend_orchestrator` runs an editable BehaviorTree.CPP tree using the
workspace's **BehaviorTree.ROS2** package. A Qt desktop panel controls the tree
and manages cars in Gazebo. Bringup enables the scan workflow. Nothing moves until **Start** is pressed.

Build the new package and its workspace dependencies, then source the overlay:

```bash
cd /home/ros2_ws
colcon build --symlink-install --packages-up-to preentend_bringup
source install/setup.bash
ros2 launch preentend_bringup preentend.launch.py
```

Bringup starts the orchestrator, car manager and panel by default. Use
`control_panel:=false` for operation without a desktop, or `orchestrator:=false`
to omit all three processes. With simulation/perception already running:

```bash
ros2 launch preentend_orchestrator orchestrator.launch.py gui:=true
```

Bringup's `planning_pipelines` / `default_planning_pipeline` arguments compose
and select a pipeline for MoveGroup, RViz, and this orchestrator. For example,
`planning_pipelines:="chomp+stomp"` uses the CHOMP → STOMP chain for scan motions.
Bringup forwards the selected pipeline ID as `planning_pipeline`, overriding
that field in `orchestrator_config`. With standalone orchestrator launch, the
argument defaults to empty and preserves the config file's selection; explicitly
set `planning_pipeline:=chomp_stomp` to override it. The selected pipeline must
already be loaded by MoveGroup. Chain stages can each consume their planning
time budget; allow sufficient motion/cancellation deadlines. The installed
CHOMP plugin cannot promptly interrupt an in-progress optimization, so Stop can
remain pending until CHOMP finishes.

The panel needs the container's existing X11/display access, like RViz. Its Qt
dependency is `python_qt_binding` (already provided by Jazzy desktop). The
orchestrator uses wall time so Stop, cancellation and service deadlines still
work when the simulator clock is paused. Motion goals use MoveIt's current
robot state and do not supply wall-clock sensor timestamps.

## Scan tree

`behavior_trees/scan.xml` defines `Scan` and `Reset`. All node/service/action
names and motion settings are in `config/orchestrator.yaml`.

```mermaid
flowchart TD
  Start --> Apply[Apply scan_config]
  Apply --> Scan[viewpoint1 → capture 1 → viewpoint2 → capture 2<br/>→ viewpoint3 → capture 3 → viewpoint4 → capture 4]
  Scan --> Home[Move home → undo scan_config]
  Scan --> Fuse[Fuse point clouds]
  Home --> Barrier[Wait for both]
  Fuse --> Barrier
  Barrier --> Octomap[Add fused cloud as OctoMap]
  Barrier --> Mesh[Point cloud → morphological wrap → SDF<br/>→ curvature smoothing → mesh.ply]
  Octomap --> Ready[Wait for both]
  Mesh --> Ready
  Ready --> Paths[Start wash path queue and apply fitted divider]
  Paths --> Wait[Wait for path production; robot planners can read concurrently]
  Wait --> Done[Scan completed; queues retained]
```

The four named states and `home` come directly from the installed
`preentend_moveit_config/config/preentend.srdf`, for group `preentend`.
Each MoveGroup goal plans **and executes**; captures only follow successful
execution. Both robots move together. The default velocity/acceleration scales
are 0.2. `srdf_file` and `planning_group` can be overridden at startup; the five
states are validated before the command services become available.

The return-home/undo branch runs concurrently with fusion. Next,
OctoMap loading and the complete `/surface_reconstruction` pipeline run concurrently,
after both earlier branches succeed. The `SurfaceReconstruction` leaf sends `job_id`
and `scan_id` once; the processing node performs morphology, SDF conversion,
curvature smoothing and mesh extraction internally. The scan completes
after the OctoMap and processed mesh succeed, followed by successful wash-path production. The leaves use
asynchronous ROS requests; `ParallelAll`
keeps tracking every started branch. A failed operation stops progression,
cancels active motion and drains other requests before entering `failed`.
There is no automatic retry of calls that write files or modify the scene.

Captures use IDs `1`–`4`, producing
`<jobs_folder>/<job_id>/<scan_id>/<capture_id>_robot_<i>.pcd`. Storage paths and
processing remain configured in the perception nodes. The complete mesh
pipeline uses `preentend_perception/config/surface_reconstruction.yaml`, passed to
bringup as `surface_reconstruction_config`. The standard output is
`mesh.ply` in the scan directory. The `endpoints.surface_reconstruction`
setting selects the single reconstruction service. Start must use a fresh scan
directory: capture services deliberately
refuse to overwrite files. The panel generates a new scan ID after Reset.

## Stop, Resume and Reset

**Stop** requests cancellation of this orchestrator's current MoveGroup goal.
The state remains `pausing` until the action reaches a terminal result and all
started service calls return. Resume is disabled while cancellation is pending.
The tree stays in memory at its current leaf; completed captures and parallel
branches stay completed. A ROS service request cannot be canceled, so an
in-flight capture, fusion or complete point-cloud-to-mesh processing finishes
while pausing. Its successful result is retained; Resume does not rerun it.

**Resume** replans the interrupted motion to the same SRDF target using the
current robot state. It then continues the scan. If the motion completed just
before Stop, that successful result is retained. This is task-level resume;
the canceled trajectory itself is not continued from its old time index.
MoveIt's cancellation path must work with the active trajectory controller.
This panel is an operational stop, not an emergency stop.

**Reset** can be requested while running, paused, completed or failed. It first
stops motion and drains pending service calls, then cancels/clears the wash-path queue and removes its divider. It next clears the MoveIt OctoMap
and undoes `scan_config` if its successful apply has not already been undone.
A successful undo after returning home is remembered, so Reset skips that
second removal. Interrupted scans still clean up their outstanding config;
a failed undo remains pending for the next Reset attempt. Only acknowledged successful
cleanup returns the system to `idle`, permitting a new Start. A cleanup failure
leaves the system `failed`; Reset can be retried. Reset retains captured files,
the mesh and the spawned car, and does not move the robot home.

`motion_timeout` and `cancel_timeout` use a steady clock. Exceeding either
requests a stop and prevents Resume; the action is still tracked until its
terminal result arrives. A late goal acceptance is also canceled before any
new motion is allowed. A lost action result leaves the state `pausing` rather
than claiming the robot stopped.
`goal_response_timeout` also bounds nonblocking discovery of service/action
servers before sending a request. Stop remains available during that wait.

`service_timeout` defaults to 600 seconds. A service timeout has unknown side
effects: it marks the run failed, cancels other motion and disables Reset/new
scans in that process. Resolve the remote operation and clear any resulting
OctoMap/scan config before restarting the orchestrator. There is deliberately
no blind retry that could duplicate captures or allow a late add after Reset.
Increase this timeout when the combined morphology/SDF/smoothing/meshing call
can take longer than the configured service deadline.

The in-memory checkpoint and collision-config tracking do not survive process
restarts. Cleanup of configs left by a previous process requires an explicit
call to the collision-config undo service. On termination the
orchestrator requests cancellation and allows up to ten seconds for pending
operations; shutdown does not automatically clear the scene.

## ROS interfaces

| Endpoint | Type | Request |
|---|---|---|
| `/orchestrator/start` | `preentend_orchestrator/srv/StartScan` | `job_id`, `scan_id` |
| `/orchestrator/stop` | `std_srvs/srv/Trigger` | empty |
| `/orchestrator/resume` | `std_srvs/srv/Trigger` | empty |
| `/orchestrator/reset` | `std_srvs/srv/Trigger` | empty |
| `/orchestrator/cars/list` | `preentend_orchestrator/srv/ListCars` | empty |
| `/orchestrator/cars/spawn` | `preentend_orchestrator/srv/SpawnCar` | `car` model directory name |
| `/orchestrator/cars/delete` | `std_srvs/srv/Trigger` | empty |

`StartScan` returns `status`, `message`; Trigger returns `success`, `message`.
Commands acknowledge acceptance. Observe the reliable, transient-local
`/orchestrator/status` (`OrchestratorStatus`) for actual completion, active
leaves and enabled controls. All control endpoints follow the node namespace.
Perception/MoveIt endpoint names are independently configurable.

```bash
ros2 service call /orchestrator/start preentend_orchestrator/srv/StartScan \
  "{job_id: job_1, scan_id: scan_5}"
ros2 service call /orchestrator/stop std_srvs/srv/Trigger '{}'
ros2 service call /orchestrator/resume std_srvs/srv/Trigger '{}'
ros2 service call /orchestrator/reset std_srvs/srv/Trigger '{}'
```

Registered leaves: `CollisionConfigs` (endpoint chosen by `service_name`, with
`operation="apply"` or `operation="undo"` to track acknowledged changes),
`CapturePointClouds`, `FusePointClouds`, `SurfaceReconstruction`, `AddOctomap`,
`RemoveOctomap`, `StartWashPathPlan`, `WaitWashPathPlan`, `ClearWashPathPlan`, and the `MoveToState` MoveGroup action client. The default scan
tree uses this single reconstruction leaf; per-stage reconstruction clients
have been removed. Service leaves extend `BT::RosServiceNode`; `MoveToState`
extends `BT::RosActionNode` and owns its goal/cancel/result futures to verify
terminal cancellation. `RunGate` wraps each leaf to retain its response while
paused. The exported `orchestrator_bt_nodes` library and header provide
`registerServiceNodes`, `registerMotionNode` and shared `RunContext` for reuse.
Custom trees must keep unique leaf names, wrap operations with `RunGate` and
drain active operations before halting/replacing the tree.
Collision-config cleanup leaves can set `skip_if_not_applied="true"` to skip
an undo when this process has no acknowledged apply left to remove.

## Cars

The dropdown is populated from `car_descriptions/models/*/model.sdf` through
the car manager. Gazebo Transport queries `/world/<world_name>/scene/info`
before spawning, then calls `/create` with `allow_renaming=false`. Any existing
`gazebo_car` or model named after an installed car blocks another spawn,
including after restarting the manager. A local lock also covers the interval
before Gazebo's scene reflects a spawn request. Delete clears the car; a
failed/unknown spawn retains the lock until Delete. The panel disables model
selection/Spawn while a car exists. Car edits are refused while the workflow
is running, pausing, paused or resetting.

`config/cars.yaml` configures startup settings: `world_name` (default `preentend_world`), entity
name, and `x/y/z/yaw` in `pose_frame` (`base_link` by default). A current TF to
`world_frame` is required. Gazebo calls have a bounded timeout. Bringup adds
the car models to Gazebo's resource path before launching the server. When
using another Gazebo launch, include `car_descriptions/models` in the server's
`GZ_SIM_RESOURCE_PATH` too. `orchestrator.launch.py` accepts `cars_config` and
`orchestrator_config`; custom world files must use a matching `world_name`.

Tests run against isolated ROS/Gazebo Transport peers and exercise actual BT
ticks, MoveGroup goal/cancel/result handling, service ordering and parallelism,
checkpointed Stop/Resume, cleanup, car guards and the Qt panel offscreen.
The real-MoveIt integration test runs an isolated `move_group` with a mock
FollowJointTrajectory controller, verifies controller cancellation, and checks
that the resumed trajectory starts at the stopped joint position.


## Wash-path production

After reconstruction and OctoMap insertion, `StartWashPathPlan` starts
`/plane_slice_plan_wash/start` using only the scan IDs. Coverage spacing is
controlled by the planner's `width_max` parameter in `plane_slice_plan_wash.yaml`
(default 0.3 m). The start leaf stores the returned token as blackboard
`wash_plan_id` and
in `/orchestrator/status.wash_plan_id`. `WaitWashPathPlan` polls production
status at most every 100 ms using `/plane_slice_plan_wash/read`, without
consuming either robot's queue. Completion means all Cartesian surface paths
are ready; joint-motion planning and wash execution are separate consumers.

The planner applies the fitted finite `workspace_divider` config before any
paths become available. Its dimensions follow the bbox XZ side, extended by
`workspace_divider_padding_x` at both X ends and `workspace_divider_padding_z`
at the top only (both default 0.5 m in the planner config). Future robot-planning BT branches can run beside
`WaitWashPathPlan`, fetch batches using the shared plan token and independent
robot cursors (or `robot_id: 3` for paired batches), and start planning joint motion while later sections are still
being produced. See the [queue protocol](../../preentend_planning/README.md#incremental-path-queue).
External consumers should honor the orchestrator's running/paused/resetting
state and session failures; reading the queue itself does not authorize motion.

Stop retains the session and prevents tree progression. Remote path production
can finish while paused; Resume queries the same session rather than starting
another. Reset calls `ClearWashPathPlan` before other scene cleanup, cancels
unfinished production, and awaits divider removal. A cleanup rejection keeps
the token for another Reset attempt. A failed status-only read can be reset;
an ambiguous timed-out scene-changing request still follows the existing
unknown-result policy. Queue state is not persisted across process restarts.

Wash path production commits matching robot 1/robot 2 indices together. Both
use the larger required gap count, while each keeps its own reference spacing.
Endpoint normals are constrained along bbox X before applying standoff.
