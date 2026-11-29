# Normal estimation service

Start the service after building and sourcing the workspace:

```bash
ros2 launch preentend_perception estimate_normals.launch.py
```

The launch file reads `config/estimate_normals.yaml`; pass
`config_file:=/absolute/path/to/config.yaml` for another parameter file.
`k_neighbors` is the number of nearest points used for each normal estimate
(default 20, minimum 3). It is read at startup.

Call `/estimate_normals` using the `preentend_perception/srv/EstimateNormals`
service. Put a `sensor_msgs/msg/PointCloud2` in `request.cloud`. The response
contains `success`, `message`, and `cloud`. On success the output preserves the
input points, fields, frame, timestamp and organization, and adds `normal_x`,
`normal_y`, `normal_z`, and `curvature` fields. It can consume the output from
`/snapshot_postprocessor`.

Normals are oriented away from the centroid of the finite input points. This
works for convex or roughly star-shaped models, but concave surfaces, partial
views, and background points can make the outward direction ambiguous. An estimate
may be NaN for non-finite points or insufficient or degenerate neighborhoods;
the response cloud is marked non-dense. Inputs must be little-endian, have valid
float32 XYZ fields and at least three finite points, and must not already contain
normal or curvature fields.
