# ros2_control_safety

Hardware-independent safety layer for **ros2_control** (ROS 2 Jazzy). Independent of
OpenShell, Dora and Agnocast; usable by any ros2_control user.

| Package | Content |
|---|---|
| `safety_interfaces` | `SafetyFrame` (the `T` of `filters::FilterBase<T>`), decisions/event codes, `SafetyFilter` base |
| `safety_model` | Joint limits from URDF + `<ros2_control>` min/max + `joint_limits.<joint>.*` params (tighten only) |
| `safety_filters` | pluginlib `filters::FilterBase<safety_interfaces::SafetyFrame>` plugins |
| `safety_controllers` | `safety_controllers/SafetyController` (ChainableControllerInterface), safe stop strategies |
| `safety_msgs` | `SafetyStatus` / `SafetyEvent`: structured execution feedback |
| `safety_test_assets` | test URDF, TEST-ONLY raw value injector controller |
| `safety_tests` | controller_manager + mock hardware integration tests |

## Usage

Put the SafetyController between the trajectory controller and the hardware:

```yaml
controller_manager:
  ros__parameters:
    update_rate: 100
safety_controller:
  ros__parameters:
    type: safety_controllers/SafetyController
    joints: [joint1, joint2]
    command_interfaces: [position]          # claim ALL command interfaces of the joints
    state_interfaces: [position, velocity]
    ingress:                                # trusted command receipt time (watchdog/freshness)
      topics: [/arm_controller/joint_trajectory]
      types: [trajectory_msgs/msg/JointTrajectory]
    filter_chain:                           # ros/filters layout
      filter1: {name: finite, type: safety_filters/FiniteValueFilter}
      filter2: {name: range, type: safety_filters/RangeLimitFilter}
      filter3: {name: velocity, type: safety_filters/VelocityLimitFilter}
      filter4: {name: watchdog, type: safety_filters/WatchdogFilter, params: {timeout_ms: 300.0}}
arm_controller:
  ros__parameters:
    type: joint_trajectory_controller/JointTrajectoryController
    joints: [joint1, joint2]
    command_joints: [safety_controller/joint1, safety_controller/joint2]
    command_interfaces: [position]
    state_interfaces: [position, velocity]
```

Spawn `safety_controller` before the upstream controllers (they need its reference interfaces).

## SafetyController parameters

| Parameter | Default | Meaning |
|---|---|---|
| `joints` | — | joints handled (order of reference interfaces) |
| `command_interfaces` | `[position]` | position / velocity / acceleration / effort |
| `state_interfaces` | `[position, velocity]` | position required for position commands |
| `filter_chain.filterN.{name,type,params}` | — | filter plugins, numbered without gaps |
| `mandatory_filters` | `[safety_filters/FiniteValueFilter]` | configure fails if missing |
| `max_consecutive_rejects` | 10 | REJECT → SAFE_STOP escalation |
| `reject_hold_tolerance` | 0 (off) | max distance between held command and measured position |
| `latch_safe_stop` | true | SAFE_STOP latched until `~/reset_safe_stop` (std_srvs/Trigger) |
| `safe_stop.type` | `safety_controllers/HoldPositionStop` | pluginlib `safety_controllers::SafeStopStrategy` |
| `safe_stop.effort_mode` | `hold` | HoldPositionStop: `hold` or `zero` effort |
| `verify_model_limits` | true | mandatory final check of model limits (position/velocity/effort, position rate) |
| `ingress.topics/types/stamped` | `[]` | topics whose receipt time / header stamp feed watchdog/freshness |
| `overrun_tolerance`, `safe_stop_on_overrun` | 0.5, false | control period supervision |
| `diagnostics_rate` | 10 Hz | `/diagnostics` and `~/status` (DiagnosticArray, `last_event` = most severe event of the window) |
| `status_rate` | 10 Hz | `~/safety_status` (`safety_msgs/SafetyStatus`): window decision, executed command stamp, events with requested/applied values; also published immediately on escalation to REJECT / SAFE_STOP |
| `joint_limits.<joint>.*` | — | standard joint_limits params, can only tighten URDF limits |

## Filters

| Plugin | Params | Default action |
|---|---|---|
| `FiniteValueFilter` | `check_state`, `on_command_violation`, `on_state_violation` | reject / safe_stop |
| `RangeLimitFilter` | `interfaces`, `on_violation`, `margin`, `min`, `max`, `require_limits` | clamp |
| `RateLimitFilter` | `interface`, `max_rate` (scalar or per joint), `on_violation` | clamp |
| `VelocityLimitFilter` | `max_velocity` (tighten), `on_violation` | clamp |
| `WatchdogFilter` | `timeout_ms`, `require_initial_command`, `on_timeout` | safe_stop |
| `FreshnessFilter` | `max_age_ms`, `max_future_ms`, `require_stamp`, `on_violation` | reject |
| `TrackingErrorFilter` | `max_position_error`, `violation_cycles`, `on_violation` | safe_stop |

Decisions: ALLOW < MODIFY < REJECT < SAFE_STOP (the most severe wins). REJECT keeps the
previous command only if it is still valid; persistent rejects escalate to SAFE_STOP.
Further filters of the catalog (acceleration/jerk/torque/workspace/collision/CBF/...) are
future work (Phase 6).

## Writing a filter

```cpp
class MyFilter : public safety_interfaces::SafetyFilter {
  bool configure() override;                                   // read params (getParam)
  bool configure_model(const RobotModel &, const std::vector<std::string> &) override;
  bool update(const SafetyFrame & in, SafetyFrame & out) override {
    safety_filters::pass_through(in, out);                     // supports in-place
    // modify out.commands[k].value[j]; out.report(Decision::MODIFY, EventCode::..., j);
    return true;                                               // false => FILTER_FAILURE/SAFE_STOP
  }
};
PLUGINLIB_EXPORT_CLASS(MyFilter, filters::FilterBase<safety_interfaces::SafetyFrame>)
// CMake: pluginlib_export_plugin_description_file(filters my_filters.xml)
```

No allocation and no blocking I/O in `update()`; buffers are sized in `configure_model()`.

## Build & test

```bash
colcon build --cmake-args -GNinja --packages-up-to safety_tests
colcon test --packages-select safety_model safety_filters safety_controllers safety_tests
```

> Software safety filters are not a certified functional safety function. Keep an
> independent emergency stop on real robots.
