# Snapshot postprocessor

Start the service after building and sourcing the workspace:

```bash
ros2 launch preentend_perception snapshot_postprocessor.launch.py
```

The launch file reads `config/snapshot_postprocessor.yaml`; pass
`config_file:=/absolute/path/to/config.yaml` to use another ROS parameter file.
Set `voxel_size` to the positive voxel edge length in meters. The parameter is
read at startup.

The `/snapshot_postprocessor` service has type
`preentend_perception/srv/SnapshotPostprocessor`. Set `request.clouds` to a list
of `sensor_msgs/msg/PointCloud2` messages. For example, in an rclpy client:

```python
from preentend_perception.srv import SnapshotPostprocessor

request = SnapshotPostprocessor.Request()
request.clouds = [first_cloud, second_cloud]
future = client.call_async(request)
```

The response contains `success`, `message`, and the fused, voxel-downsampled
`cloud`. All inputs must use the same nonempty frame and compatible point fields;
this service does not transform clouds. The result has that frame and the newest
input timestamp. Empty requests, invalid cloud layouts, differing frames, and
incompatible fields return a failure response.
