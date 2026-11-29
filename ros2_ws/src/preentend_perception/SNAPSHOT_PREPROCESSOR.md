# Snapshot preprocessor

Start the service after building and sourcing the workspace:

```bash
ros2 launch preentend_perception snapshot_preprocessor.launch.py
```

The launch file loads `config/snapshot_preprocessor.yaml`. Pass
`config_file:=/absolute/path/to/config.yaml` to use another ROS parameter file.
Set `input_topics` to the topics to capture and `target_frame` to the desired
output frame. Parameters are read at startup.
The default inputs are the two MoveIt filtered camera clouds.

Call the service with an empty request:

```bash
ros2 service call /snapshot_preprocessor preentend_perception/srv/SnapshotPreprocessor '{}'
```

The response contains `success`, `message`, and `clouds`. The clouds are the
latest messages received on the configured topics, in the same order, each
transformed to `target_frame` at its original timestamp. A missing cloud or
unavailable transform causes a failure response instead of a partial result. Inputs use sensor-data QoS. The service does not
synchronize clouds or check their age; repeated requests may use the same data.

Pass the `clouds` array to `/snapshot_postprocessor` for fusion and
downsampling. That service requires all clouds to use the same frame.
