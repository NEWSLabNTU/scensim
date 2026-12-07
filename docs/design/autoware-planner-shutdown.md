# Autoware 1.5.0 planner plugin shutdown crash

## Problem and evidence

On Autoware 1.5.0, `manual_lane_change_handler` can complete a scenario and then segfault
while its ROS node is being destroyed. The isolated executable also reproduces the crash
when stopped with SIGINT, without CARLA or a running scenario.

The debugger stack ends in `rclcpp::CallbackGroup::~CallbackGroup`. The indirect call's
vtable address belonged to `libautoware_mission_planner_universe_lanelet2_plugins.so` before
shutdown; that library's mapping was absent at the fault. The handler loads `DefaultPlanner`,
which creates subscriptions on the node. Together with the preload/withdrawal comparison,
this supports a plugin lifetime problem: node-owned callback resources outlive the plugin's
loaded code.

The optional [setup script](../../scripts/autoware_shutdown_setup.bash) adds the planner
library to `LD_PRELOAD`, keeping it loaded until process exit. Enable it through the pilot's
`overlays` list as described in [the setup guide](../how-to/your-autoware.md#experimental-planner-shutdown-workaround).
The existing compiled Autoware overlay remains in use.

## Standalone reproduction

Load ROS Humble and your Autoware 1.5.0 setup. Save this as `repro.params.yaml`:

```yaml
/**:
  ros__parameters:
    check_footprint_inside_lanes: true
    consider_no_drivable_lanes: false
    enable_correct_goal_pose: false
    front_overhang: 0.807
    goal_angle_threshold_deg: 45.0
    left_overhang: 0.248
    map_frame: map
    max_steer_angle: 0.7
    rear_overhang: 0.98
    right_overhang: 0.248
    use_sim_time: false
    vehicle_height: 1.488
    wheel_base: 3.005
    wheel_radius: 0.37
    wheel_tread: 1.667
    wheel_width: 0.235
```

Start the node, wait for initialization, then press Ctrl-C:

```bash
ROS_DOMAIN_ID=54 ros2 run autoware_manual_lane_change_handler \
  autoware_manual_lane_change_handler_node --ros-args --params-file repro.params.yaml
```

For the workaround comparison, start a fresh shell with the same ROS and Autoware setup,
source the script, and repeat the command:

```bash
source /path/to/scensim/scripts/autoware_shutdown_setup.bash
ROS_DOMAIN_ID=54 ros2 run autoware_manual_lane_change_handler \
  autoware_manual_lane_change_handler_node --ros-args --params-file repro.params.yaml
```

For withdrawal, use another fresh shell with the original setup and no workaround. The
recorded experiments invoked the installed node executable directly and checked its return
code; `ros2 run` above provides the equivalent package entry point. Check the node's own
signal/exit report when using a launcher.

## Recorded validation on December 6 and 7, 2026

Environment: ROS Humble, NEWSLab Autoware 1.5.0, CARLA 0.9.16, Town01, tesla_model3,
scensim profile, and the existing compiled Autoware overlay. Installed scensim was
`edd57b397acd30ddd801e3f247061ed1f54e3a17+dirty`; checkout was `bff58f83979c` plus this
workaround. These runs exercised the existing installation with the new setup script,
without rebuilding the entire checkout.

| Test | Observation |
|---|---|
| Isolated handler, baseline | SIGSEGV on all 3 stops |
| Isolated handler, preload | Exit 0 on all 3 stops |
| Isolated handler, withdrawal | SIGSEGV on all 3 stops |
| Full smoke scenario, baseline | Scenario passed; handler segfaulted during shutdown |
| Full smoke scenario, setup enabled | Scenario passed; handler exited 0 |
| play_launch, 3 smoke scenarios in one stack | 3 passed; 80 pilot exit records, all 0 |
| Native ros2 launch, 1 smoke scenario | Passed; 80 pilot exit records, all 0 |
| Native ros2 launch, 3 smoke scenarios in one stack | 3 passed; 80 pilot exit records, all 0 |
| play_launch, 9 pedestrian variants with RViz and CARLA chase view | All variants completed; no SIGSEGV/SIGABRT; RViz main window answered 168/168 probes |

The pedestrian suite varied trigger distance (10, 15, 20 m) and walking speed (0.8, 1.2,
1.6 m/s). Two variants passed and seven reported pedestrian collisions, with no scenario
execution errors. This run assessed stability across variants, rather than driving safety.
Of its 81 pilot exit records, 74 were exit 0 and seven were SIGTERM, including RViz; none
were SIGSEGV, SIGABRT, or SIGKILL. Main-window probes took at most 180.48 ms. The earlier
startup window had timeouts; the main window did not.

Six shutdown SIGSEGVs previously observed with native ros2 launch did not recur in the
preloaded smoke runs. The isolated handler has the direct debugger and withdrawal evidence;
other containers' individual lifetime paths have not been established.

## Scope and tradeoff

The setup is opt-in and checks for Autoware 1.5.0. Its environment is inherited by the
launcher and all pilot child processes, with either play_launch or native ros2 launch;
it is not restricted to the handler process. The library remains loaded for the lifetime
of those processes. Existing `LD_PRELOAD` entries are preserved, and repeated sourcing
does not add the same library twice.

The script reports a nonzero status for an unsupported release or missing library. The
current pilot environment wrapper continues after an extra setup script returns nonzero,
so confirm the selected-library message in the pilot log to verify activation. This option
does not change that wrapper policy.

The changes provide a scensim-side workaround. An Autoware-side ownership/unload-order fix
would address the underlying lifecycle directly and could eventually retire the workaround.
