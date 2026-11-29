# RViz visualisation (development only)

`Dockerfile.viz` adds RViz2 + Mesa (software OpenGL) to the robotics image. The viewer joins
the **ROS 2 Sandbox** (trusted side) network/IPC namespace; it is never part of the
Application Sandbox.

* solid robot: values written to the hardware command interfaces (after the SafetyController)
* orange translucent arms: the pose the AI agent requested (goal of the latest trajectory on
  `/{left,right}_arm_controller/joint_trajectory`, i.e. what came out of the Dora bridge),
  drawn only while it differs from the real arm (second robot_state_publisher with TF prefix
  `requested/` + MESH_RESOURCE markers)

```bash
docker build -f tools/rviz/Dockerfile.viz -t rsb/openarm-viz:jazzy tools/rviz
# live, against a running robot sandbox (X display required):
docker run --rm --network container:rsb-openarm-robot-control-1 --ipc container:rsb-openarm-robot-control-1 \
  -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix -v $PWD/tools/rviz:/viz:ro \
  rsb/openarm-viz:jazzy ros2 launch /viz/viz.launch.py
# headless recording of the demo scenario with step panel (Xvfb :99 1920x1080, ffmpeg, Pillow):
Xvfb :99 -screen 0 1920x1080x24 &
python3 tools/rviz/record_rviz.py /tmp/rviz      # -> /tmp/rviz/openarm_bimanual_demo.mp4
```
