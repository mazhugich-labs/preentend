# Preentend planning

`prepare_trajectory_planning_service` reads a reconstructed car mesh and returns
geometry for the next trajectory-planning stages. It exposes
`/prepare_trajectory_planning` with `preentend_planning/srv/PrepareTrajectoryPlanning`.

```bash
colcon build --symlink-install --packages-up-to preentend_bringup
source install/setup.bash
ros2 launch preentend_bringup preentend.launch.py

ros2 service call /prepare_trajectory_planning \
  preentend_planning/srv/PrepareTrajectoryPlanning "{job_id: job_1, scan_id: scan_1}"
```

The input is `<jobs_folder>/<job_id>/<scan_id>/mesh.ply`. The service returns
parameters directly; it does not split/write meshes or update the planning
scene. Bringup starts the node, but the behavior tree does not yet call it.
Each request reloads the input, without caching geometry. Requests run sequentially.

## Response

| Field | Meaning |
| --- | --- |
| `status`, `message` | Success and diagnostic text; geometry is valid only on success |
| `header.frame_id` | Mesh `comment frame_id:` value, or configured `mesh_frame` fallback |
| `header.stamp` | Computation time, not scan acquisition time |
| `bbox_pose` | Box center and normalized quaternion in the mesh frame |
| `bbox_size` | Full length, width, height in meters, in the box's local XYZ axes |
| `plane_origin` | Box center, expressed in the mesh frame |
| `plane_normal` | Unit box Y axis, directed toward robot 1 |
| `plane_offset` | `d` in `plane_normal.dot(point) + d = 0` |

The **longitudinal** plane contains the box's length (X) and height (Z) axes.
It bisects the box's width, producing left/right working halves. It does not
cut the car into front/rear portions. Positive signed distance belongs to
robot 1, negative distance to robot 2. Box orientation is right-handed: local
X is longitudinal, Y points toward robot 1, and Z follows `up_direction`.
For a finite collision divider, its in-plane dimensions would be box length
and height, extended with appropriate working clearance by a later task.

## Fitting and configuration

The fit is an **upright PCA-oriented bounding box**, using the same axis
convention as perception's mesh segmentation. Exact triangle surface-area
moments in the plane perpendicular to `up_direction` determine the longitudinal
axis. This avoids biases from uneven vertex density. Bounds are the minimum
and maximum projections of all referenced mesh vertices onto the resulting
axes, so the box encloses the triangle surface. Its center is the midpoint of
the bounds, not the mesh centroid. Unused vertices do not change the result.
This is not a minimum-volume box search or a free-roll/pitch fit: the configured
up direction fixes its vertical axis. Yaw rotations and translations are handled.

Only the car should be present. Nearly symmetric footprints, ambiguous robot
side assignment, degenerate meshes, and negligible box dimensions return an
error. The input may be ASCII or binary PLY, with nondegenerate triangles;
a closed surface is not required. Coordinates stay in the input frame, without
TF. The metadata and geometry are read from one opened file, so an atomic
replacement of the source during a request cannot mix two versions.

`config/trajectory_planning_preparation.yaml` contains startup-only settings:

| Parameter | Bundled value |
| --- | --- |
| `jobs_folder` | `/home/ros2_ws/jobs` |
| `mesh_frame` | `base_link`, only when frame metadata is absent |
| `up_direction` | `[0.0, 0.0, 1.0]` in the input frame |
| `robot_1_side_direction` | `[0.0, 1.0, 0.0]` in the input frame |
| `minimum_axis_ratio` | `1.1`, ratio of principal horizontal standard deviations |
| `minimum_box_extent` | `1.0e-6` meters, on every box dimension |

Set the same jobs folder as reconstruction. Job and scan IDs must be nonempty
single path components with letters, digits, underscores, hyphens, or dots,
without a leading dot. Paths escaping the configured root are rejected.
Edit settings and restart the node; live updates are explicitly rejected.

```bash
ros2 launch preentend_planning prepare_trajectory_planning_service.launch.py \
  planning_preparation_config:=/path/to/trajectory_planning_preparation.yaml
ros2 launch preentend_bringup preentend.launch.py \
  planning_preparation_config:=/path/to/trajectory_planning_preparation.yaml
```
