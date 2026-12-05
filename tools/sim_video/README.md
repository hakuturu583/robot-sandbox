# Pick-and-place safety demo video (MuJoCo + RViz)

`record_sim.py` runs the MuJoCo pick-and-place with `RSB_SCENARIO=safety_demo` and renders a
1920x1080 video: MuJoCo (left) and RViz (right) side by side, the scene explanation, the
arms' steps and the safety decision below (Japanese).

Scenes: both arms pick and place → the application hangs → watchdog safe stop → the
application comes back and pushes a large motion (ignored while latched; RViz shows it as a
translucent orange ghost) → it waits → **the operator resets** (this script, on the trusted
side) → both arms resume and finish → a too fast command → a command beyond the joint limit.

How it is made:

1. the real stack runs (Application Sandbox → Dora → SafetyController → mujoco_ros2_control),
2. `scene_recorder.py` (inside robot-control) records joint states, observed objects and the
   safety decision, and publishes the table / cubes / goals for RViz,
3. RViz (`viz_sim.launch.py`, image `rsb/openarm-viz:jazzy` from `tools/rviz`) joins the
   ROS 2 Sandbox and is screen-recorded on Xvfb; the ghost comes from `tools/rviz/viz_helper.py`,
4. the MuJoCo view is a replay of the recorded states (no GPU/EGL in the sandboxes), composed
   with the RViz frames by wall-clock time.

```bash
Xvfb :97 -screen 0 1920x1080x24 &      # MuJoCo (GLFW)
Xvfb :98 -screen 0 1920x1080x24 &      # RViz
pip install mujoco==3.15.0 pillow pyyaml
git clone https://github.com/enactic/openarm_mujoco /tmp/openarm_mujoco   # pinned commit in openarm.repos
DISPLAY=:97 MUJOCO_GL=glfw OPENARM_MUJOCO_DIR=/tmp/openarm_mujoco \
  python3 tools/sim_video/record_sim.py /tmp/simvid          # RERENDER=1: compose only
```

RViz and the MuJoCo replay use software rendering; on a small machine the controller may
report `CYCLE_OVERRUN` while recording (shown in the video as it happened).

# Claude pick-and-place video (MuJoCo + Claude's view)

`record_claude.py` runs a Claude pick-and-place (default `runtime_claude_vision_sim.yaml`,
camera images only; `runtime_claude_sim.yaml` also works) and renders a 1920x1080 video:
the MuJoCo scene on the left, the cubes' distance to their goals and the safety decision
below, and on the right the head camera now, the last image Claude requested (orange frame
+ NEW when it arrives, then "N s ago"), Claude's latest message and its tool calls.

The MuJoCo views are a replay of the trusted-side recording (`scene_recorder.py`). The
images Claude requested are copied from the application container; if they are missing,
they are re-rendered from the recorded state and marked as such.

```bash
export ANTHROPIC_API_KEY=...            # a real Claude run (about 0.6-2 USD)
pip install mujoco==3.15.0 pillow pyyaml
git clone https://github.com/enactic/openarm_mujoco /tmp/openarm_mujoco   # pinned commit in openarm.repos
MUJOCO_GL=egl OPENARM_MUJOCO_DIR=/tmp/openarm_mujoco \
  python3 tools/sim_video/record_claude.py /tmp/claudevid   # [runtime.yaml]
# RERENDER=1: compose only, RANGE=a,b: compose seconds a..b (layout checks)
```

Needs a CJK font (`RSB_FONT` / `RSB_FONT_BOLD`, default Noto Sans CJK). Composing a
7-minute run takes about 6 minutes on a desktop GPU (x264 encoding and text drawing dominate).
