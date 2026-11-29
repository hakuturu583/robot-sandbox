#!/bin/bash
# Integration with a REAL OpenShell gateway + CLI (built from source):
#   gateway --(UDS gRPC)--> openshell-robot-driver --(docker compose)--> robot sandbox
# Usage: OPENSHELL_BIN=/path/to/openshell/target/debug tests/run_openshell_gateway.sh
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT=$PWD
: "${OPENSHELL_BIN:?set OPENSHELL_BIN to the directory containing openshell and openshell-gateway}"
W=$(mktemp -d /tmp/rsb-gw.XXXXXX)
PORT=${PORT:-18080}
(cd openshell-robot && cargo build -q -p robot-compute-driver -p robot-runtime)
DRIVER=$ROOT/openshell-robot/target/debug/openshell-robot-driver

cat > "$W/driver.yaml" <<YAML
state_dir: $W/state
allow_driver_config: true
up_timeout_s: 300
default_robot: openarm
robots:
  openarm: $ROOT/examples/openarm/openshell_openarm_example/config/runtime.yaml
YAML
sed "s|/run/openshell/robot.sock|$W/robot.sock|" openshell-robot/config/gateway.example.toml > "$W/gw.toml"

cleanup() {
  set +e
  [ -n "${GW_PID:-}" ] && kill "$GW_PID" 2>/dev/null
  [ -n "${DRV_PID:-}" ] && kill -INT "$DRV_PID" 2>/dev/null
  for d in "$W"/state/*/; do
    [ -f "$d/compose.yaml" ] && docker compose -p "osr-$(basename "$d")" -f "$d/compose.yaml" down -t 20 >/dev/null 2>&1
  done
  wait 2>/dev/null
}
trap cleanup EXIT

"$DRIVER" --config "$W/driver.yaml" --socket "$W/robot.sock" > "$W/driver.log" 2>&1 & DRV_PID=$!
for _ in $(seq 50); do [ -S "$W/robot.sock" ] && break; sleep 0.2; done
"$OPENSHELL_BIN/openshell-gateway" --config "$W/gw.toml" --port "$PORT" --disable-tls \
  --compute-driver robot --db-url "sqlite:$W/gateway.db?mode=rwc" > "$W/gateway.log" 2>&1 & GW_PID=$!
for _ in $(seq 100); do curl -s -o /dev/null "http://127.0.0.1:$PORT" && break; sleep 0.3; done

export HOME=$W/home XDG_CONFIG_HOME=$W/home/.config
OS="$OPENSHELL_BIN/openshell"
$OS gateway add "http://127.0.0.1:$PORT" --name robot-dev >/dev/null 2>&1 || true
$OS --gateway robot-dev gateway info || { echo "gateway info failed"; cat "$W/gateway.log" | tail -30; exit 1; }

echo "== create sandbox"
T0=$(date +%s)
$OS --gateway robot-dev sandbox create --name rsb-demo --detach \
  --driver-config-json '{"robot":{"robot":"openarm"}}' --timeout "${CREATE_TIMEOUT:-300}" 2>&1 | tail -5 || true
echo "== wait for Ready"
for _ in $(seq ${READY_POLLS:-120}); do
  OUT=$($OS --gateway robot-dev sandbox list 2>&1 || true)
  echo "$OUT" | grep -q -iw "ready" && break
  sleep 2
done
echo "$OUT"
if echo "$OUT" | grep -qiw ready; then GW_READY=1; else GW_READY=0; fi
echo "gateway phase Ready: $GW_READY (after $(( $(date +%s) - T0 )) s)"
# Known limitation (OpenShell 659b45f): the gateway accepts the driver's Ready condition
# (logged as phase Provisioning -> Ready) but keeps the sandbox in Provisioning until an
# OpenShell supervisor session accepts the effective configuration. No supervisor runs
# in robot sandboxes yet, see docs/test-report.md.
grep -c "old_phase=Provisioning new_phase=Ready" "$W/gateway.log" | sed 's/^/driver-reported Ready transitions seen by gateway: /'

docker ps --filter label=openshell.ai/sandbox-name=rsb-demo --format '{{.Names}} {{.Status}}'

echo "== agent scenario through the OpenShell-managed sandbox"
APP=$(docker ps -q --filter label=openshell.ai/sandbox-name=rsb-demo --filter label=ai.openshell.robot/role=application)
for _ in $(seq 60); do
  docker logs "$APP" 2>&1 | grep -q scenario_complete && break; sleep 1
done
docker logs "$APP" 2>&1 | grep -oE '"event": "[a-z_]+"[^}]{0,120}' | head -12

echo "== delete sandbox"
$OS --gateway robot-dev sandbox delete rsb-demo 2>&1 | tail -2
for _ in $(seq 60); do
  [ -z "$(docker ps -q --filter label=openshell.ai/sandbox-name=rsb-demo)" ] && break; sleep 1
done
REMAIN=$(docker ps -q --filter label=openshell.ai/sandbox-name=rsb-demo | wc -l)
echo "containers remaining: $REMAIN"
[ "$REMAIN" = 0 ]
if [ "$GW_READY" = 1 ]; then echo "OPENSHELL_GATEWAY_E2E_OK"; else echo "OPENSHELL_GATEWAY_E2E_PARTIAL (create/robot scenario/delete OK, gateway phase not Ready)"; fi
