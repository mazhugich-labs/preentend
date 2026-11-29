# Capture point cloud action

The `/capture_point_cloud` action moves the MoveIt `robots` group through configured joint poses,
captures fresh clouds after each move, fuses the snapshots, estimates normals,
and saves a binary PCD file on the action server's machine.

Before starting, edit `config/capture_point_cloud.yaml`:

- `group_name` defaults to `robots`. `joint_names` lists the joints controlled
  by the group, in the order used by each pose.
- List pose names in visit order in `pose_names`. For each name, set
  `poses.<name>.positions` to one position per joint, in `joint_names` order.
  Revolute joints use radians; the linear axes use meters. The included home
  state is an example; add or replace poses to suit the robot and scene.
- Set `output_directory` to an existing absolute directory. Each accepted goal
  uses the local date `DD-MM-YY` as its session ID and the local start time
  `HH-MM-SS` as its scan ID. Successful scans are saved as
  `<output_directory>/<session_id>/<scan_id>.pcd`. If an ID is already in use,
  a numeric suffix is added to the scan ID to avoid overwriting an earlier scan.

These parameters, along with the timeouts, tolerances, and motion scaling
factors, are read at startup. Configure the input topics and target frame in
`config/snapshot_preprocessor.yaml`, the voxel size in
`config/snapshot_postprocessor.yaml`, and the normal neighborhood in
`config/estimate_normals.yaml`.

Gazebo bringup starts the action, its perception services, and the point cloud
preprocessor alongside MoveIt:

```bash
ros2 launch preentend_bringup moveit_gazebo.launch.py
```

For a separate MoveIt setup, start the camera sources, point cloud preprocessor,
and MoveIt filtered cloud publishers, then start the action and its three
perception services:

```bash
ros2 launch preentend_perception capture_point_cloud.launch.py
```

For Gazebo with simulation time, add `use_sim_time:=true`. Each launch argument
named `<node_name>_config` can override its corresponding config path.

Start a run with an empty action goal and print feedback:

```bash
ros2 action send_goal --feedback /capture_point_cloud \
  preentend_perception/action/CapturePointCloud '{}'
```

Feedback reports `session_id`, `scan_id`, `stage`, `current_pose` (one-based, or zero before motion),
`total_poses`, `snapshots_captured` (completed poses), and `message`. Stages are
`waiting_for_dependencies`, `moving`, `settling`, `snapshot`, `snapshot_captured`, `fusing`,
`estimating_normals`, and `saving`. The result reports success, a message, the
saved file path, session and scan IDs, and the number of captured poses. Failed
or canceled goals also return their IDs but create no scan file; their scan IDs
are not reused within the running server. The date changes at local midnight;
restarting the server on the same day continues using that date directory. Only
one goal runs at a time.
Cancellation requests are forwarded to MoveIt during motion; the action waits
for the motion to finish or cancel before reporting cancellation.

After motion completes, the action waits `settle_time` wall-clock seconds
(default 1.0; set to 0.0 to skip the pause). Every input topic must then provide
a cloud with a timestamp later than the end of that pause before the pose is
considered captured. All nodes and camera stamps must
use the same clock. The snapshot timeout fails the goal if fresh clouds do not
arrive. Each sensor may have a different capture timestamp; the clouds are not
time-synchronized. Normal estimates are oriented away from the cloud centroid; this is approximate
for concave surfaces and partial views, and estimates can be NaN for degenerate
neighborhoods. PCD does not store the ROS frame
ID or timestamp; record the configured target frame separately when consuming the
file.
