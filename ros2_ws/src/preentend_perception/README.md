# Perception operations

This package provides a BehaviorTree.CPP workflow and coarse-grained ROS 2
operations. The tree is `behavior_trees/scan_and_reconstruct.xml`; its ROS action
and service clients are implemented in `src/bt_nodes.hpp`, and
`src/perception_tree.cpp` runs the tree. Start it alongside
MoveIt, Gazebo, camera publishers and joint state feedback:

```sh
colcon build --packages-up-to preentend_perception
source install/setup.bash
ros2 launch preentend_perception perception.launch.py
```

Run this launch **instead of**, not alongside, `preentend_control/scan.launch.py`:
both provide the compatibility `/scan` action and service and the
`/surface_reconstruction` service. It reads the existing
`preentend_control/config/scan.yaml`, including its configured viewpoints,
camera topics and motion tolerances. Reconstruction settings are in this
package's `config/surface_reconstruction.yaml`; the output directory defaults
to the workspace `src/pcd`. To override it when launching reconstruction
separately, use `output_directory:=/path/to/pcd`.

To execute the full behavior tree:

```sh
ros2 action send_goal /perception/run preentend_perception/action/RunPerception \
  "{accumulate: true, save_surface: true}" --feedback
```

The tree iterates the configured viewpoints, finalizes the scan, reconstructs
its surface, then publishes and optionally saves it. The result includes both
clouds and the saved path. An optional goal `viewpoints` can reorder the
configured viewpoints, but must contain every configured viewpoint once.
`accumulate: false` uses only the new scan; `save_surface: false` publishes
without writing a PCD. Canceling the action halts the active motion or capture
and discards a staged scan when possible. ROS services cannot be canceled once
sent, so an in-flight finalize, reconstruction or save may still complete.
The tree executor tries to discard a known session after failure or cancellation;
a late start-session response is also discarded. The `tree_file` launch argument
selects a different BehaviorTree.CPP XML file using these registered leaves.

The operation implementations are in `perception_operations/motion.py`,
`capture.py`, and `session.py`, and `src/surface_reconstruction.cpp`.
`scripts/perception_pipeline` hosts the ROS endpoints and the legacy scan action.
The current ROS integration is implemented directly with `rclcpp_action` and
`rclcpp` clients; it does not depend on the separate BehaviorTree.ROS2 package.

## Composable workflow

1. Call `/perception/start_session` (`StartSession`) and retain `session_id`.
   Only one session or scan can run at a time.
2. For each configured viewpoint, send `/perception/move_viewpoint`
   (`MoveViewpoint`) with the session ID and viewpoint name. It plans, executes,
   then waits for fresh feedback showing that the robot has settled at target.
3. Send `/perception/capture_viewpoint` (`CaptureViewpoint`) with the same ID
   and viewpoint. It waits for fresh camera data after settling, transforms
   each cloud at its timestamp, removes nonfinite points, and stages the result.
   Capture can be retried after failure. A viewpoint is committed only when
   every camera has provided a nonempty cloud; duplicate captures are rejected.
4. Call `/perception/finalize_scan` (`FinalizeScan`). All configured viewpoints
   must be present. It returns and publishes the fused cloud on `/scan/points`.
   `accumulate: true` also commits it to the in-memory accumulated scan;
   `false` returns only the current session and leaves that accumulation alone.
   Use `/perception/discard_session` to discard an incomplete session.
5. Call `/perception/reconstruct_surface` (`ReconstructSurface`) with the fused
   cloud. It returns MLS points with normals without publishing or writing.
6. Call `/perception/publish_surface` (`PublishSurface`) with that result.
   It publishes on `/scan/surface`; with `save: true`, it also writes a PCD and
   returns its path. Saving is attempted before publication.

The two movement/capture operations are cancellable ROS actions. Finalization,
reconstruction and publishing use services: the tree calls them asynchronously,
since MLS and file writes can take time. ROS services cannot be
canceled once running. The current interfaces carry point clouds directly;
large data transfers and copies should be measured before choosing a shared
cloud store or handles for production. Sessions and accumulated clouds are
in-memory and lost on restart. Ensure no other controller moves the robots
between the successful move and capture operations.

The old `/scan` Trigger service and action still perform a complete scan and
publish the accumulated cloud. The old `/surface_reconstruction` Trigger
service reconstructs the latest published fused cloud, saves it and publishes
it. They are compatibility workflows; do not mix `/scan` with an active
composable session. `PointCloud2` surface data contains normals, not triangles.
