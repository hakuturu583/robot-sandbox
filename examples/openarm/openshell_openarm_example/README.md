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
# images (add --secret id=ca_bundle,src=<ca.crt> behind a TLS-intercepting proxy)
docker build -f openshell-robot/docker/Dockerfile.ros2-base.robostack -t rsb/ros2-base:jazzy openshell-robot/docker
docker build -f examples/openarm/openshell_openarm_example/docker/Dockerfile.robotics -t rsb/openarm-robotics:jazzy .
docker build -f examples/openarm/openshell_openarm_example/docker/Dockerfile.application -t rsb/openarm-application:latest .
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
