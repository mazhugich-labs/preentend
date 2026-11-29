# Point cloud preprocessor

Start the preprocessor after building and sourcing the workspace:

```bash
ros2 launch preentend_perception pc2_preprocessor.launch.py
```

The launch file loads `config/pc2_preprocessor.yaml`. To use another ROS parameter
file, pass `config_file:=/absolute/path/to/config.yaml`.

`input_topics` and `output_topics` are equally sized lists; entries at the same
index form a pair. Each cloud is transformed to `target_frame` at its capture
time and cropped to a box centered at `(0, 0, bbox_size[2] / 2)` in that frame.
`bbox_size` contains positive X, Y, Z dimensions in meters. Points on the box
boundary are included, and other point fields are preserved.

Each topic pair is processed independently, so clouds from different inputs can
be transformed and filtered in parallel.

`publish_frequency` sets the maximum processing rate in Hz for each output. At
each timer tick, the latest unprocessed cloud for each input is used; a cloud is
not published repeatedly. If its transform is unavailable, it is retried until
a newer cloud arrives. Both input and output use sensor-data QoS. Parameters are
read at startup; restart the node after changing the configuration.
