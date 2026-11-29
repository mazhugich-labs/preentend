# Scan split polygon

Gazebo bringup starts `scan_split_polygon`. To start it separately after building
and sourcing the workspace:

```bash
ros2 launch preentend_perception scan_split_polygon.launch.py
```

Select the most recently modified saved scan with an empty request:

```bash
ros2 service call /select_scan_split preentend_perception/srv/SelectScanSplit '{}'
```

The search covers PCD files directly inside each session directory. The response
message identifies the selected file. To select a specific scan instead, provide
the session and scan IDs returned by the capture action:

```bash
ros2 service call /select_scan_split preentend_perception/srv/SelectScanSplit \
  "{session_id: '28-11-26', scan_id: '14-30-07'}"
```

The service reads `<scan_directory>/<session_id>/<scan_id>.pcd` and estimates
the model's long axis from the finite points' horizontal distribution. The
vertical polygon follows that axis and passes through the point-cloud centroid;
its longitudinal and vertical bounds cover the finite points, with padding. It
is an estimate of the model-aligned XZ plane, not a physical center of mass.
Asymmetric coverage, background points, or an almost round scan can make the
estimated axis or center inaccurate. A scan with no unique horizontal long axis
is rejected. A failed selection leaves the previous polygon active.

The node immediately publishes the selected `geometry_msgs/msg/PolygonStamped`
on `/scan_split_polygon`, then republishes it with the current stamp at the
configured rate. The Gazebo RViz configuration includes a Polygon display for
this topic. For another RViz setup, add a Polygon display and select the topic;
use reliable QoS and transient-local durability to receive the latest polygon.

Stop publishing and clear the current selection with:

```bash
ros2 service call /stop_scan_split std_srvs/srv/Trigger '{}'
```

The stop call publishes one empty polygon to replace the retained message, then
stops periodic publication. Selecting a scan starts publication again. Calling
stop when no polygon is selected succeeds without publishing another message.

Configure `scan_directory`, `frame_id`, `publish_frequency`, and `padding` in
`config/scan_split_polygon.yaml`. `scan_directory` must match the capture
pipeline's `output_directory`. PCD files do not store a ROS frame, so `frame_id`
must match the frame in which the scans were captured (the snapshot
preprocessor's `target_frame`). For standalone use, pass a different YAML file
with `config_file:=/absolute/path/to/config.yaml`.
