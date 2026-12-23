# Preentend MoveIt configuration

Planning pipeline presets:

| Pipeline | Config | Availability |
| --- | --- | --- |
| OMPL | `config/ompl_planning.yaml` | Current bringup default |
| CHOMP | `config/chomp_planning.yaml` | Installed via `moveit_planners_chomp` |
| STOMP | `config/stomp_planning.yaml` | Installed via `moveit_planners_stomp` |
| TrajOpt | `config/optional/trajopt_planning.yaml` | Template requiring a compatible ROS 2 plugin; not installed |

The existing `moveit_planners` runtime dependency includes CHOMP and STOMP.
Their presets apply to `robot_1`, `robot_2`, and `preentend` without per-group
copies. They use MoveIt 2 request/response adapters and the same conservative
TOTG path tolerance as the OMPL preset. These are starting settings, not tuned
coverage-path optimizers.

## Loading and selecting a pipeline

Bringup composes pipelines dynamically from these presets:

```bash
ros2 launch preentend_bringup preentend.launch.py \
  planning_pipelines:="ompl,chomp+stomp" default_planning_pipeline:=chomp_stomp
```

This exposes OMPL and a CHOMP → STOMP chain, and selects the chain for MoveGroup,
RViz, and the orchestrator. Use `planning_pipelines:="ompl,chomp,stomp"` for
independent pipelines, or `planning_pipelines:="refine=ompl+stomp"` for a named
chain. `planning_config_dir` selects a directory of tuned per-stage presets.
See the [bringup guide](../../preentend_bringup/README.md#planning-pipelines-and-planner-chains)
for syntax, merging rules, defaults, and supported chain orders. No Python edits
are needed to select planners. Rebuild/source after adding configuration files,
and restart bringup after changing startup settings.

Select a loaded pipeline in RViz or set `MotionPlanRequest.pipeline_id` to its
ID; use an empty `planner_id` for the default behavior. When launching the
orchestrator independently, its `planning_pipeline` setting must name a pipeline
already loaded by MoveGroup.

CHOMP's `planning_time_limit`, iteration limits, clearance, and cost weights
control its optimization. STOMP's `num_timesteps`, iteration limits, rollout
counts, and cost weights control sampling/optimization. STOMP's `delta_t` is
used for its cost calculations; final timing is assigned by the response
adapter. When STOMP follows another planner, the seed's waypoint count overrides
`num_timesteps`. STOMP also honors the request's allowed planning time; CHOMP
uses its `planning_time_limit` setting.

## TrajOpt availability

The installed MoveIt 2 Jazzy 2.12.4 distribution exports no TrajOpt planner
plugin. Its [upstream planner sources](https://github.com/moveit/moveit2/tree/2.12.4/moveit_planners)
also have no TrajOpt implementation. A YAML file cannot provide that plugin.
The optional preset combines the current pipeline adapter schema with settings
from the [legacy MoveIt TrajOpt interface](https://github.com/moveit/moveit/blob/noetic-devel/moveit_planners/trajopt/src/trajopt_interface.cpp).
It has not been validated against a ROS 2 port.

The template lives in `config/optional/` so automatic pipeline discovery does
not include an unavailable plugin. After supplying a compatible ROS 2
`planning_interface::PlannerManager` plugin, verify its exported class name,
parameter namespace/schema, goal-term handling, and collision costs. Then place
the adapted file at `config/trajopt_planning.yaml`, load the `trajopt` pipeline
explicitly, and rebuild/source/restart. The template's unnamed-goal term ends
at timestep 59; update it if the waypoint count changes. Named constraints
need matching terms if the chosen port retains the legacy naming convention.

`geometric::TrajOpt` is not a standard OMPL planner type. An entry with that
name in `ompl_planning.yaml` does not install or activate a TrajOpt pipeline;
use the separate interface once a compatible implementation is available.
