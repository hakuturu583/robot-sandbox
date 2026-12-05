# openshell_openarm_example

OpenArm v2.0 **bimanual** (body + left/right arm + pinch grippers) reference example for the
OpenShell Robot Runtime.

* Official description is **included**, not copied (`description/openarm_wrapper.urdf.xacro`
  includes `openarm_description/assets/robot/openarm_v2.0/urdf/openarm_v20.urdf.xacro`,
  official preset `default_bimanual`, `use_fake_hardware:=true` → `mock_components/GenericSystem`;
  the body ZED camera needs `zed_description`, pinned in `openarm.repos`).
* `config/controllers.yaml`: JTCs (`{left,right}_arm_controller`, `{left,right}_gripper_controller`)
  chained into one `safety_controller`, which exclusively claims position/velocity/effort of all
  16 joints.
* `config/runtime.yaml`: OpenShell Robot Runtime configuration (sandboxes, Dora transport).
* `dora/`: `observation.py` / `command.py` (Dora ROS 2 bridge, trusted side), `agent.py`
  (deterministic demo application, untrusted side), `dataflow.yaml` (generated, robot side).
* MuJoCo simulation: `launch/sim.launch.py`, `description/openarm_sim.urdf.xacro`,
  `config/controllers_sim.yaml`, `sim/openarm_pick_place.xml.in` (scene with a table and two
  cubes), apps `dora/pick_place_agent.py` / `dora/claude_pick_place.py` (section 2c).

Pinned sources: [`../openarm.repos`](../openarm.repos).

## 1. ROS 2 only (no containers)

```bash
mkdir -p ws/src && cd ws/src
git clone <this repo> robot-sandbox
vcs import . < robot-sandbox/examples/openarm/openarm.repos && rm -rf openarm_ros2   # + zed_description
cd .. && source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -GNinja
source install/setup.bash
ros2 launch openshell_openarm_example mock.launch.py            # rviz:=true for RViz
ros2 control list_controllers
ros2 topic echo /safety_controller/status
colcon test --packages-select openshell_openarm_example         # bringup / limits / watchdog
```

Send a trajectory (the watchdog expects a command stream; a single message moves the arm
until the 500 ms watchdog latches a safe stop):

```bash
ros2 topic pub -r 20 /right_arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [openarm_right_joint1, openarm_right_joint2, openarm_right_joint3, openarm_right_joint4,
    openarm_right_joint5, openarm_right_joint6, openarm_right_joint7],
    points: [{positions: [0.3, 0.2, 0.1, 0.4, -0.2, 0.1, 0.3], time_from_start: {sec: 2}}]}"
ros2 service call /safety_controller/reset_safe_stop std_srvs/srv/Trigger   # trusted reset
```

## 2. Full demo: Application Sandbox ⇄ Dora ⇄ ROS 2 Sandbox (containers)

From the repository root:

```bash
# images: published on GHCR (ghcr.io/hakuturu583/robot-sandbox/...) and pulled by `up`;
# or build them: tools/build_images.sh [--ca-bundle <ca.crt>]
(cd openshell-robot && cargo build)

CFG=examples/openarm/openshell_openarm_example/config/runtime.yaml
openshell-robot/target/debug/openshell-robot up $CFG       # control -> bridge -> application
docker logs -f rsb-openarm-application-1                    # agent scenario (JSON lines)
openshell-robot/target/debug/openshell-robot status $CFG
openshell-robot/target/debug/openshell-robot down $CFG
```

The demo agent (both arms): STEP 1 ready pose → STEP 2 right elbow beyond its limit (clamped)
→ STEP 3 left arm jump in 0.3 s (slowed to 1 rad/s) → STEP 4 corrupted messages (rejected)
→ STEP 5 stops sending while moving home (watchdog safe stop, robot freezes).
Video with RViz: `tools/rviz/record_rviz.py` (see `tools/rviz/README.md`).

Automated: `tests/run_e2e.sh` (E2E + isolation), `tests/perf/run_perf.py` (performance).

## 2b. Claude controls the robot (Claude Agent SDK)

`dora/claude_agent.py` is a Dora node in the Application Sandbox built on the
[Claude Agent SDK](https://code.claude.com/docs/en/agent-sdk) (`claude-agent-sdk`, formerly
Claude Code SDK). Claude gets three in-process MCP tools and nothing else (no shell, files
or web tools: `tools=[]`, `permission_mode="dontAsk"`, `setting_sources=[]`):

| Tool | What Claude gets back |
|---|---|
| `get_robot_state` | joint positions of both arms, safety decision/events, recent command acks |
| `move_arm(arm, positions[7], duration_s)` | `outcome` (`reached` / `limited` / `rejected` / `safe_stop`), final positions, rejection reasons, safety events with requested vs applied values |
| `hold` | both arms hold their current pose |

The node streams the current goals at 20 Hz over Dora; joint/speed limits, validation and
the watchdog stay on the trusted side (if the agent process dies, the robot stops).

```bash
export ANTHROPIC_API_KEY=...     # passed through (application.secret_env), never written to files
CFG=examples/openarm/openshell_openarm_example/config/runtime_claude.yaml
openshell-robot/target/debug/openshell-robot up $CFG
docker logs -f rsb-openarm-claude-application-1      # task, Claude's text, tool calls/results
```

Change the task with `RSB_TASK` (and model / effort with `RSB_CLAUDE_MODEL`,
`RSB_CLAUDE_EFFORT`) in `runtime_claude.yaml`. The app needs egress to the Claude API
(`network: egress`); in production restrict egress with an OpenShell network policy.
`test/test_claude_agent.py` runs the node end to end without credentials against a
scripted mock of the Messages API (`test/claude_mock/`).

## 2c. Pick-and-place in the MuJoCo simulation

The ROS 2 Sandbox runs a physics simulation instead of mock hardware:
[`mujoco_ros2_control`](https://github.com/ros-controls/mujoco_ros2_control) (RoboStack
binary 0.1.2) simulates the **official OpenArm v2.0 MJCF** (enactic/openarm_mujoco, included,
not copied) on its pedestal with a table, a red and a blue 40 mm cube and two goal markers.
The command path is unchanged: JTCs -> `safety_controller` (same filter chain) -> MuJoCo
position actuators.

```
Application Sandbox (no network, no ROS)        ROS 2 Sandbox (trusted)
  pick_place_agent.py                             Dora bridge
    IK (official MJCF as kinematic model)   ===>   arm / gripper JTCs -> SafetyController
    streams joint setpoints (20 Hz)                  -> MujocoSystemInterface (physics 1 kHz)
  <== joint_states, object_states,           <===  FreeJointStatePublisherPlugin (cube poses)
      safety_status, command_ack                   sim services (reset, teleport): NOT bridged
```

```bash
CFG=examples/openarm/openshell_openarm_example/config/runtime_sim.yaml
openshell-robot/target/debug/openshell-robot up $CFG
docker logs -f rsb-openarm-sim-application-1          # steps of both arms (JSON lines)
```

`pick_place_agent.py` moves both arms at the same time: the right arm puts the red cube on
the red goal, the left arm the blue cube on the blue goal (change with `RSB_PICK_PLACE`).
Per arm: open -> above -> pre-grasp -> approach -> close (checks that the fingers stalled on
the cube) -> lift (checks the cube went up) -> carry over the goal, **corrected by the
observed cube-in-gripper offset** -> lower -> release -> up -> back -> home, then checks the
cube's final position. Result in the test runs: both cubes within 5 mm of their goal.

**Claude does it** - `runtime_claude_sim.yaml` runs `dora/claude_pick_place.py` (Claude Agent
SDK) with the tools `get_scene`, `move_gripper_to(arm, x, y, z)`, `set_gripper(arm,
open|close)` and `go_home(arm)`; IK runs on the application side:

```bash
export ANTHROPIC_API_KEY=...
openshell-robot/target/debug/openshell-robot up examples/openarm/openshell_openarm_example/config/runtime_claude_sim.yaml
docker logs -f rsb-openarm-claude-sim-application-1
```

ROS 2 only (no containers): `vcs import` also clones `openarm_mujoco` (see `openarm.repos`),
then `OPENARM_MUJOCO_DIR=<checkout> ros2 launch openshell_openarm_example sim.launch.py`.

Notes:
* Time: the simulator runs on simulation time (`/clock`). Commands are stamped on the
  robot's clock, which the application estimates from observation stamps
  (`rsb_dora.clock`); the trusted command adapter follows `/clock` for its staleness check.
* `controllers_sim.yaml` only overrides what the simulator needs: position-only command
  interfaces (MuJoCo position actuators), `use_sim_time`, the object pose publisher and
  `interpolate_from_desired_state` for the streamed setpoints.
* MuJoCo's position actuators sag under gravity (no gravity compensation); the application
  corrects it in gripper (TCP) space from the measured joint states.
* The simulator's camera plugin needs EGL (GPU) and disables itself in these containers.
* Tests: `test/test_pick_place.py`, `test/test_claude_pick_place.py` (scripted mock of the
  Messages API, no credentials). Video: `tools/sim_video/record_sim.py`.

## 2d. Claude picks and places from camera images (no object ground truth)

`runtime_claude_vision_sim.yaml` runs `dora/claude_vision_pick_place.py`. The object poses
(`/sim/object_states`) are **not** bridged: the application gets the robot's head camera
(`camera_head_left` of the official model, 1280x720 RGB, 2 Hz), rendered on the trusted
side by mujoco_ros2_control's CameraPlugin. Claude's tools:

| Tool | What Claude gets back |
|---|---|
| `get_camera_image` | the latest head camera image (PNG) |
| `pixel_to_table(u, v, z=0.42)` | world point where the pixel's ray meets the plane z (camera pose and field of view from the robot model; no object information) |
| `get_scene` | goal regions, grippers, safety state - no object positions |
| `move_gripper_to`, `set_gripper`, `go_home` | as in 2c |

```bash
export ANTHROPIC_API_KEY=...
openshell-robot/target/debug/openshell-robot up examples/openarm/openshell_openarm_example/config/runtime_claude_vision_sim.yaml
docker logs -f rsb-openarm-claude-vision-sim-application-1
```

Notes:
* The simulator renders the cameras with EGL, so the trusted control process gets the GPU
  (`robotics.control.gpu: true`). Needs the NVIDIA Container Toolkit and a host driver whose
  GL/EGL user-space libraries match the kernel module (otherwise the toolkit does not inject
  `libEGL_nvidia` and the plugin logs `Failed to initialize EGL context`).
* The head cameras sit inside the ZED housing mesh; the scene's `znear` (4 cm) keeps the
  housing out of the images.
* One run with Claude Fable 5.2 placed both cubes within 5 mm of the goal centres
  (about 7 minutes, ~2 USD); it is more expensive than 2c because of the images.

## 3. Through OpenShell

See [`../../../openshell-robot/README.md`](../../../openshell-robot/README.md) and
`tests/run_openshell_gateway.sh`.

## 4. Real hardware (NOT tested in this repository)

```bash
ros2 launch openshell_openarm_example hardware.launch.py confirm_real_hardware:=true \
  right_can_interface:=can0 left_can_interface:=can1
```

Requires `openarm_hardware` + `openarm_can` (see `openarm.repos`), and before any motion:
a clear workspace, an independent emergency stop within reach, the manufacturer's
initialisation procedure, robot-specific limits reviewed (the values in `controllers.yaml`
are mock-hardware examples, **not** validated safety settings), and explicit approval by
the responsible administrator. In `runtime.yaml` give the CAN device only to the control
process (`robotics.control.devices`).
