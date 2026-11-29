# Demo video

Records a real run of the OpenArm demo scenario (containers) and renders a video from the
recorded data (headless environments have no RViz):

```bash
pip install matplotlib numpy   # + ffmpeg
python3 tools/demo_video/record_demo.py /tmp/demo     # needs the images + openshell-robot CLI
python3 tools/demo_video/render_demo.py /tmp/demo /tmp/demo/openarm_demo.mp4
```

The arm pose is computed by forward kinematics from the URDF rendered in the robotics image.
Grey ghost = pose requested by the JointTrajectoryController (reference interfaces), solid =
values written to the hardware command interfaces (controller_manager introspection),
colored by the SafetyController decision.
