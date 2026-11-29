#!/bin/bash
# Container end-to-end + isolation tests for the OpenArm example.
# Prerequisites: docker (with compose), images rsb/openarm-robotics:jazzy,
# rsb/openarm-application{,-claude,-sim}:latest (see README), `cargo build` in openshell-robot.
# Tests whose application image is missing are skipped.
set -euo pipefail
cd "$(dirname "$0")/.."
(cd openshell-robot && cargo build -q -p robot-runtime)
T=examples/openarm/openshell_openarm_example/test
python3 -m pytest -v -p no:cacheprovider "$T/test_dora_bridge.py" "$T/test_isolation.py" "$T/test_claude_agent.py" \
  "$T/test_pick_place.py" "$T/test_safety_demo.py" "$T/test_claude_pick_place.py" "$@"
