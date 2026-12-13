# Coordinated wash action

`/action_wash` plans bottom-to-top surface passes for both robots, plans the approach
and collision-free transfers between passes, then executes the complete joint trajectory
through one MoveIt ExecuteTrajectory request.
It requires the vehicle collision octomap from Perception. Configuration is in `config/wash.yaml`.

The native `/build_wash_trajectory` action performs paired IK, full-scene collision checks
including interpolated joint states, time parameterization and Cartesian speed limiting.
The wash action never executes partial IK paths. Stop cancels its active child action and
waits for the result; an unconfirmed cancellation locks new wash requests.

## Control panel and inputs

Bringup launches both wash nodes. Select **Wash → Start** to execute. The panel reuses the
latest successful Planning output for the selected scan/program. If there is no suitable
surface plan, Wash calls `/action_plan_surface` first. Perception must have populated the
current MoveIt vehicle octomap; a saved surface-plan file alone does not populate that scene.

```bash
ros2 action send_goal /action_wash preentend_wash/action/Wash \
  "{trajectories_path: '/home/ros2_ws/scan_results/scan_<id>/trajectories/plan_<id>/trajectories.json'}" --feedback
# Or generate the surface plan as the first wash stage:
ros2 action send_goal /action_wash preentend_wash/action/Wash \
  "{scan_directory: '/home/ros2_ws/scan_results/scan_<id>', program: quick_rinse}" --feedback
```

Supply exactly one input. `output_directory` optionally overrides the run's parent directory.
Only successful surface plans are accepted; unresolved split segments or unmatched endpoints
are rejected, rather than connected through unknown geometry.

## Ordering and coordinated motion

Robot 1 defaults to the fitted box's left side, robot 2 to its right. Both begin at the
front endpoint of the lowest path (90-degree/horizontal section), then traverse successively
higher paths until the roof path (0 degrees). Travel alternates front-to-rear and rear-to-front.
`front_endpoint: start` means the source line's negative fitted-X end; choose `end` for the
opposite vehicle orientation. `robot_1_side` and `robot_2_side` can swap assignments.

With `tcp_y_tangent: true` (default), physical TCP **+Y points in the direction of
travel** on every washing pass. Tangents are estimated from arc-length derivatives
of the final sampled positions, after serpentine reversal. Reversing a pass changes
the TCP frame. The native action receives `lock_orientation: true`, disabling axial
IK freedom for that goal even if `allow_axial_rotation` is enabled. Both robots
advance through each surface pass together, resampled to matching phase lengths.

For the modeled sprayer, TCP +X is the spray axis. Its reference surface direction
is projected perpendicular to the travel tangent so a rigid orthonormal frame can
satisfy +Y alignment. A tangent and surface normal that are already perpendicular
retain the original spray direction. Other mounts preserve the calibrated angle
between their spray axis and +Y. Degenerate stationary passes or spray directions
parallel to travel are rejected. Sharp changes in travel direction can require
large wrist rotations and can make previously feasible paths unreachable; collision
and joint-limit checks remain mandatory. Alignment is imposed at sampled Cartesian
poses within the configured IK orientation tolerance; interpolated joint motion
approximates the Cartesian reference.

This policy applies to surface passes. Free-space approaches and joint-space
transfers retain MoveGroup's orientation planning. At a stop, travel direction is
undefined; endpoint orientations use the adjacent pass's one-sided tangent.
Set `tcp_y_tangent: false` to restore the previous orientation policy, which keeps
source orientations when reversing a pass and permits axial IK adjustment.
By default, `allow_reposition_between_passes: true` lets MoveGroup plan joint motion between
the previous pass's end state and the next pass's start state. The TCP may leave the surface
during these transfers, giving the arm room to change wrist posture. Surface passes keep
their points and use the orientation policy above. All passes and transfers form one 14-joint trajectory.

Set `allow_reposition_between_passes: false` to require fixed-TCP orientation transitions
at shared endpoints. This mode requires a continuous IK branch through the entire program;
a locally reachable next pass can still require a posture change that this mode prevents.

`tcp_rotation_rpy` maps the geometric tool frame onto the physical TCP. The modeled sprayer's
forward axis is TCP +X, while surface planning points geometric +Z into the surface, so the
default correction is `[0, -pi/2, 0]`. This changes orientation only. Replace it when changing
the physical tool; use zeros for a tool whose actual forward axis is already +Z.

The native planner keeps several posture alternatives per arm through each pass
(`ik_search_width`). `ik_diversity_weight` keeps them spread across rail and arm postures.
It generates arm paths independently, then checks complete path pairs against the original
planning scene and allowed-collision matrix, including robot-robot collisions enabled there.
With `tcp_y_tangent: false` and `allow_axial_rotation: true`, it transports the tool frame along the surface normal
and searches rotation around the spray axis. TCP positions and spray direction stay fixed;
tool roll can vary independently of the drawing tangent. Set `allow_axial_rotation` to
`false` to retain the complete mounted surface-plan frame in that legacy mode.
Tangent mode always locks the complete physical TCP frame.

`first_ik_attempts`, `local_ik_timeout`, and `path_planning_attempts` bound the search.
When normal candidates fail, finer rail/roll seeds use `recovery_ik_timeout` to search narrow
feasible regions around the wrist.
`axial_rotation_step` controls local roll alternatives; `max_axial_rotation` bounds their
periodic angle relative to each nominal pose. `preferred_wrist_distance` and `wrist_distance_weight`
guide track placement toward a comfortable shoulder-to-wrist reach. `normal_track_weight`
also favors approaching along the spray direction as it turns around the vehicle.
`joint_margin_weight` discourages paths that drift into hard joint limits;
`preferred_self_clearance` / `self_clearance_weight` prefer more room around the arm and
carrier. These are search preferences, separate from the mandatory collision checks.
`planning_timeout` bounds each native pass search and retiming (default 300 seconds). The wash-specific track IK weight is configured under
`robot_description_kinematics`; it does not change scanning or MoveGroup's configuration.

Joint jumps, joint limits, and full-scene collisions are checked for both arms together,
including interpolated joint states and the configured allowed-collision matrix. No failed
attempt commands motion. A genuinely unreachable path or tool/body collision still aborts
planning with the failing waypoint and available collision details.
The final timing uses a scalar path-speed profile constrained by both TCPs and the joint
velocity/acceleration limits. Slow corners affect their local portion of the route. The
controller's cubic interpolation is checked for joint limits, TCP speed and collisions.

The entire wash must be planned before any motion is commanded. Combined MoveGroup requests
plan the initial approach and subsequent transfers with `plan_only: true`. Each transfer
starts from the preceding pass's planned end state. `transfer_planning_retries` bounds
replanning if MoveIt rejects a transfer or its timed result. The approach, passes, transfers and short
holds are submitted as **one ExecuteTrajectory request** to `/preentend_controller`.
MoveIt manages activation of the controller, which bringup initially loads inactive.
This package executes joint motion only; it does not operate water valves or pumps.

## Absolute Cartesian speed

Set `cartesian_speed` in `config/wash.yaml` in **metres per second**. It applies to both
TCPs throughout the complete motion, including approaches and transfers. `angular_speed`
is the separate orientation-speed limit in **radians per second**. Defaults are 0.20 m/s
and 1.0 rad/s. Both robots remain synchronized, so a shorter path or a joint/acceleration
limit can require a lower actual speed. Timing includes acceleration and deceleration.

After loading the updated nodes, change the next run's target without restarting:

```bash
ros2 param set /action_wash cartesian_speed 0.30
ros2 param set /action_wash angular_speed 1.0
```

Speeds are captured when Wash starts. `velocity_scaling` and `acceleration_scaling` are
additional joint-limit ceilings (greater than 0 and at most 1, defaults 1.0), rather than Cartesian speed commands.
The final timing and measured peak TCP speeds are logged in the wash manifest.

## Outputs and visualization

Runs are saved to `<scan>/wash/wash_<id>/` when the source belongs to a scan. Other inputs
default to a wash directory beside their plan. Files include `manifest.json`,
`cartesian_routes_nominal.json`, `cartesian_routes.json` (with the executed pass orientation policy), and the complete `joint_trajectory.json` / `joint_trajectory.cdr`
(the latter serializes `moveit_msgs/RobotTrajectory`). The manifest distinguishes planning
failure, whether execution started, cancellation and successful execution. `pass_<n>.cdr`
and `transfer_<n>.cdr` retain intermediate planned segments; `joint_trajectory.*` contains
the final timing used for execution. In `cartesian_routes.json`, phases marked
`reposition` contain endpoint orientation references; their actual joint-space motion is in
`joint_trajectory.*` and the MoveIt preview.

Reliable transient-local topics retain:

- `/wash/cartesian_trajectories`: two merged Cartesian routes, published after merging even if IK later fails.
- `/wash/markers`: RViz **Wash trajectories** display, cyan for robot 1 and magenta for robot 2.
- `/wash/joint_trajectory`: the timed approach and wash, published only once full motion planning succeeds.
- `/display_planned_path`: MoveIt preview of the same complete planned motion.

The preview remains available after a canceled or failed execution; action status and the
run manifest report whether motion actually completed. Use **Stop** in the control panel to
cancel the current child action. Cancellation waits for a terminal result before admitting
another wash; if transport cannot confirm termination, new requests remain rejected.


## Offline validation

The tests use isolated ROS domains and a simulated controller; they do not move Gazebo.
To validate a saved surface plan and its vehicle map with real MoveIt planning:

```bash
ROS_DOMAIN_ID=105 \
PREENTEND_WASH_SAVED_PLAN=/path/to/trajectories.json \
PREENTEND_WASH_SAVED_OCTOMAP=/path/to/collision_octomap.cdr \
OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 \
python3 -m pytest -s src/preentend_wash/test/test_moveit_execution.py
```

Run from the sourced ROS workspace. Results and planned segments are kept in pytest's
temporary directory. The simulated controller accepts the final combined trajectory only
after every pass and transfer has been planned.
