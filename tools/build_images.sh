#!/bin/bash
# Build the robot-sandbox images locally, with the same names as the published ones
# (ghcr.io/hakuturu583/robot-sandbox/<name>), in dependency order.
#
#   tools/build_images.sh [all|base|robotics|apps] [--ca-bundle <ca.crt>]   (any order)
#
# Images:
#   ros2-base:jazzy                        ROS 2 Jazzy + ros2_control (RoboStack)
#   openarm-robotics:jazzy                 ROS 2 Sandbox: safety controller, OpenArm, MuJoCo, Dora bridge
#   openarm-application:latest             Application Sandbox: Dora + demo agent
#   openarm-application-sim:latest         + MuJoCo (IK) + pick-and-place agents
#   openarm-application-claude:latest      + Claude Agent SDK (mock sample)
#   openarm-application-claude-sim:latest  sim + Claude Agent SDK
# The images are also published by .github/workflows/images.yml; pulling them is enough
# to run the examples (`openshell-robot up` pulls missing images).
set -euo pipefail
cd "$(dirname "$0")/.."
REG=${RSB_REGISTRY:-ghcr.io/hakuturu583/robot-sandbox}
E=examples/openarm/openshell_openarm_example/docker
WHAT=all
ARGS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --ca-bundle) ARGS+=(--secret "id=ca_bundle,src=$2"); shift 2 ;;
    all|base|robotics|apps) WHAT=$1; shift ;;
    *) echo "usage: $0 [all|base|robotics|apps] [--ca-bundle <ca.crt>]" >&2; exit 2 ;;
  esac
done
b() { echo "== $*" >&2; docker build "${ARGS[@]}" "$@"; }

if [ "$WHAT" = all ] || [ "$WHAT" = base ]; then
  b -f openshell-robot/docker/Dockerfile.ros2-base.robostack -t "$REG/ros2-base:jazzy" openshell-robot/docker
fi
if [ "$WHAT" = all ] || [ "$WHAT" = robotics ]; then
  b -f $E/Dockerfile.robotics --build-arg "ROS2_BASE=$REG/ros2-base:jazzy" \
    -t "$REG/openarm-robotics:jazzy" .
fi
if [ "$WHAT" = all ] || [ "$WHAT" = apps ]; then
  b -f $E/Dockerfile.application -t "$REG/openarm-application:latest" .
  b -f $E/Dockerfile.application.sim --build-arg "APPLICATION_IMAGE=$REG/openarm-application:latest" \
    -t "$REG/openarm-application-sim:latest" .
  b -f $E/Dockerfile.application.claude --build-arg "APPLICATION_IMAGE=$REG/openarm-application:latest" \
    -t "$REG/openarm-application-claude:latest" .
  b -f $E/Dockerfile.application.claude --build-arg "APPLICATION_IMAGE=$REG/openarm-application-sim:latest" \
    -t "$REG/openarm-application-claude-sim:latest" .
fi
