# Pick-and-place video (MuJoCo)

`record_sim.py` records the MuJoCo pick-and-place sample (`config/runtime_sim.yaml`) and
renders an explanatory video:

1. runs the real stack (Application Sandbox → Dora → SafetyController → mujoco_ros2_control),
2. records joint states, object poses and the safety decision on the trusted side and the
   agent's step events (application logs),
3. replays the recording into the same MuJoCo scene offscreen and composes 1920x1080 frames
   with a step panel (Japanese), then encodes `pick_place.mp4`.

The video is a replay of recorded states (rendering does not run inside the sandboxes:
there is no GPU/EGL there).

```bash
Xvfb :97 -screen 0 1920x1080x24 &
pip install mujoco==3.15.0 pillow
git clone https://github.com/enactic/openarm_mujoco /tmp/openarm_mujoco   # pinned commit in openarm.repos
DISPLAY=:97 MUJOCO_GL=glfw OPENARM_MUJOCO_DIR=/tmp/openarm_mujoco \
  python3 tools/sim_video/record_sim.py /tmp/simvid          # RERENDER=1: render only
```
