# Preentend control

Launch the robot simulation, scan action server, processing server, and control
window together:

```sh
ros2 launch preentend_bringup control.launch.py
```

Gazebo runs headlessly by default, as in `moveit_gazebo.launch.py`. Pass
`headless:=false` to show the Gazebo GUI. The control window and the RViz window
still require a graphical display in either mode.

The control window discovers models installed in `car_descriptions`, spawns the
selected model at the same origin and orientation used by that package's spawn
launch, and removes a selected detected car. It checks the Gazebo scene before
each operation and refuses to spawn when it finds `gazebo_car`, a known model
name, or a model using a car mesh from `car_descriptions` (even under a custom
entity name). If the scene cannot be checked, spawning is refused.

Choose a scan plan and press **Run scan** to send it to `/run_scan`. Feedback
shows the phase, current step and camera source. The progress bar counts
completed plan steps plus processing, rather than estimating time. **Cancel
scan** requests cancellation; as in `custom_perception`, a processing call
already in progress must finish before cancellation completes.

By default, the launch uses the installed `custom_perception` scan parameters.
Pass `scan_params_file:=/absolute/path/to/scan_coordinator.yaml` to select another
parameter file. Plans and the processing pipeline are read using the coordinator's
configuration; restart the launch after editing them.
