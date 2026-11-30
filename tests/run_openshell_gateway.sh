#!/bin/bash
# Integration with a REAL OpenShell gateway + CLI (built from source).
#
# MODE=supervisor (default): the Application Sandbox runs under the OpenShell sandbox
#   runtime with an OpenShell supervisor, created by OpenShell's own docker compute driver:
#     gateway --(UDS gRPC)--> openshell-robot-driver --(compose)--> ROS 2 Sandbox (trusted)
#                                    \--(UDS gRPC)--> openshell-driver-docker --> app + supervisor
#   Expected: phase Ready (supervisor session + configuration accepted), exec works.
# MODE=legacy: the robot driver starts the application container itself (no supervisor).
#
# Needs: OPENSHELL_BIN = directory with openshell, openshell-gateway (and, for
# MODE=supervisor, openshell-driver-docker and openshell-supervisor), all from the same
# OpenShell revision; OPENSHELL_SANDBOX_BIN = statically linked (musl) openshell-sandbox
# (cargo build --target x86_64-unknown-linux-musl -p openshell-sandbox).
# Usage: OPENSHELL_BIN=... OPENSHELL_SANDBOX_BIN=... tests/run_openshell_gateway.sh
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT=$PWD
: "${OPENSHELL_BIN:?set OPENSHELL_BIN to the directory containing openshell and openshell-gateway}"
MODE=${MODE:-supervisor}
W=$(mktemp -d /tmp/rsb-gw.XXXXXX)
PORT=${PORT:-18080}
(cd openshell-robot && cargo build -q -p robot-compute-driver -p robot-runtime)
DRIVER=$ROOT/openshell-robot/target/debug/openshell-robot-driver
OS="$OPENSHELL_BIN/openshell"

cleanup() {
  set +e
  [ -n "${GW_PID:-}" ] && kill "$GW_PID" 2>/dev/null
  [ -n "${DRV_PID:-}" ] && kill -INT "$DRV_PID" 2>/dev/null
  [ -n "${DOCKER_DRV_PID:-}" ] && kill "$DOCKER_DRV_PID" 2>/dev/null
  for d in "$W"/state/*/; do
    [ -f "$d/compose.yaml" ] && docker compose -p "osr-$(basename "$d")" -f "$d/compose.yaml" down -t 20 >/dev/null 2>&1
  done
  docker ps -aq --filter "name=--rsb-demo-" | xargs -r docker rm -f >/dev/null 2>&1
  wait 2>/dev/null
}
trap cleanup EXIT

cat > "$W/driver.yaml" <<YAML
state_dir: $W/state
allow_driver_config: true
up_timeout_s: 300
default_robot: openarm
robots:
  openarm: $ROOT/examples/openarm/openshell_openarm_example/config/runtime.yaml
YAML
sed "s|/run/openshell/robot.sock|$W/robot.sock|" openshell-robot/config/gateway.example.toml > "$W/gw.toml"

if [ "$MODE" = supervisor ]; then
  : "${OPENSHELL_SANDBOX_BIN:?set OPENSHELL_SANDBOX_BIN to the static (musl) openshell-sandbox}"
  echo "== supervisor image + JWT keys"
  mkdir -p "$W/supimg"
  cp "$OPENSHELL_BIN/openshell-supervisor" "$W/supimg/"
  cat > "$W/supimg/Dockerfile" <<'EOF'
FROM ubuntu:24.04
COPY --chmod=0555 openshell-supervisor /openshell-supervisor
USER 65534:65534
HEALTHCHECK --interval=30s --timeout=5s --start-period=60s --retries=3 \
    CMD ["/openshell-supervisor", "health", "--socket", "/run/openshell/health.sock"]
ENTRYPOINT ["/openshell-supervisor"]
EOF
  SUP_IMAGE=${SUPERVISOR_IMAGE:-rsb/openshell-supervisor:test}
  docker build -q -t "$SUP_IMAGE" "$W/supimg" >/dev/null
  "$OPENSHELL_BIN/openshell-gateway" generate-certs --output-dir "$W/tls" >/dev/null 2>&1
  cat >> "$W/gw.toml" <<TOML

[openshell.gateway.gateway_jwt]
signing_key_path = "$W/tls/jwt/signing.pem"
public_key_path = "$W/tls/jwt/public.pem"
kid_path = "$W/tls/jwt/kid"
gateway_id = "robot-dev"
TOML
  cat > "$W/docker.toml" <<TOML
supervisor_bin = "$OPENSHELL_SANDBOX_BIN"
supervisor_image = "$SUP_IMAGE"
image_pull_policy = "if_not_present"
sandbox_label = "openshell"
app_armor_profile = "Unconfined"
enable_bind_mounts = true
TOML
  echo "application_driver: {socket: $W/docker.sock}" >> "$W/driver.yaml"
  "$OPENSHELL_BIN/openshell-driver-docker" --bind-socket "$W/docker.sock" --config "$W/docker.toml" \
    --gateway-bind "127.0.0.1:$PORT" \
    --admission-config-json '{"allow_driver_config":true,"resource_admission":{"enabled":false,"required_labels":{}}}' \
    > "$W/docker-driver.log" 2>&1 & DOCKER_DRV_PID=$!
  for _ in $(seq 50); do [ -S "$W/docker.sock" ] && break; sleep 0.2; done
fi

"$DRIVER" --config "$W/driver.yaml" --socket "$W/robot.sock" > "$W/driver.log" 2>&1 & DRV_PID=$!
for _ in $(seq 50); do [ -S "$W/robot.sock" ] && break; sleep 0.2; done
"$OPENSHELL_BIN/openshell-gateway" --config "$W/gw.toml" --port "$PORT" --disable-tls \
  --compute-driver robot --db-url "sqlite:$W/gateway.db?mode=rwc" > "$W/gateway.log" 2>&1 & GW_PID=$!
for _ in $(seq 100); do curl -s -o /dev/null "http://127.0.0.1:$PORT" && break; sleep 0.3; done

export HOME=$W/home XDG_CONFIG_HOME=$W/home/.config
$OS gateway add "http://127.0.0.1:$PORT" --name robot-dev >/dev/null 2>&1 || true
$OS --gateway robot-dev gateway info || { echo "gateway info failed"; tail -30 "$W/gateway.log"; exit 1; }

echo "== create sandbox ($MODE)"
T0=$(date +%s)
$OS --gateway robot-dev sandbox create --name rsb-demo --detach --no-tty \
  --driver-config-json '{"robot":{"robot":"openarm"}}' --timeout "${CREATE_TIMEOUT:-300}" 2>&1 | tail -5 || true
echo "== wait for Ready"
for _ in $(seq ${READY_POLLS:-120}); do
  OUT=$($OS --gateway robot-dev sandbox get rsb-demo 2>&1 || true)
  echo "$OUT" | grep -q "Phase: Ready" && break
  sleep 2
done
echo "$OUT" | grep -E "Phase|Ready|Configuration" | head -6
if echo "$OUT" | grep -q "Phase: Ready"; then GW_READY=1; else GW_READY=0; fi
echo "gateway phase Ready: $GW_READY (after $(( $(date +%s) - T0 )) s)"

if [ "$MODE" = supervisor ]; then
  APP=$(docker ps -q --filter "name=--rsb-demo-" | while read -r c; do
    docker inspect -f '{{.Name}}' "$c" | grep -qv supervisor && echo "$c"; done | head -1)
  echo "== exec through the supervisor"
  EXEC=$($OS --gateway robot-dev sandbox exec rsb-demo -- sh -c \
    'id -u; grep -E "^(CapEff|NoNewPrivs|Seccomp):" /proc/self/status; ls /run/rsb-link; touch /opt/rsb/x 2>&1 | head -1' 2>&1 || true)
  echo "$EXEC"
  EXEC_OK=0
  echo "$EXEC" | grep -q "link.sock" && echo "$EXEC" | grep -q "CapEff:.0000000000000000" && EXEC_OK=1
else
  APP=$(docker ps -q --filter label=openshell.ai/sandbox-name=rsb-demo --filter label=ai.openshell.robot/role=application)
  EXEC_OK=1
fi
docker ps --format '{{.Names}} {{.Status}}' | grep -E "rsb-demo|osr-" || true

echo "== agent scenario through the OpenShell-managed sandbox"
# Under the OpenShell runtime the main process output is not the container log: read the
# agent's own result file through exec (it is also evidence that exec works).
agent_events() {
  if [ "$MODE" = supervisor ]; then
    $OS --gateway robot-dev sandbox exec rsb-demo -- cat /tmp/agent_results.jsonl 2>/dev/null || true
  else
    docker logs "$APP" 2>&1 || true
  fi
}
for _ in $(seq 90); do
  if agent_events | grep -q scenario_complete; then break; fi; sleep 1
done
agent_events | grep -oE '"event": "[a-z_]+"[^}]{0,120}' | head -12 || true
SCEN_OK=0; if agent_events | grep -q scenario_complete; then SCEN_OK=1; fi
if [ "$SCEN_OK" = 0 ]; then
  echo "-- application log (tail)"; docker logs "$APP" 2>&1 | grep -v "Provider file" | tail -25 || true
fi

if [ -n "${KEEP:-}" ]; then   # debugging: keep everything until $W/release exists
  echo "KEEP: state in $W (touch $W/release to continue)"
  while [ ! -f "$W/release" ]; do sleep 2; done
fi
echo "== delete sandbox"
$OS --gateway robot-dev sandbox delete rsb-demo 2>&1 | tail -2
for _ in $(seq 90); do
  [ -z "$(docker ps -q --filter label=openshell.ai/sandbox-name=rsb-demo; docker ps -q --filter name=--rsb-demo-)" ] && break; sleep 1
done
REMAIN=$( (docker ps -q --filter label=openshell.ai/sandbox-name=rsb-demo; docker ps -q --filter name=--rsb-demo-) | wc -l)
echo "containers remaining: $REMAIN"
echo "ready=$GW_READY exec=$EXEC_OK scenario=$SCEN_OK remaining=$REMAIN"
# MODE=legacy cannot reach Ready (no supervisor: configuration admission stays pending).
if [ "$MODE" = legacy ]; then GW_READY_REQUIRED=0; else GW_READY_REQUIRED=1; fi
if { [ "$GW_READY" = 1 ] || [ "$GW_READY_REQUIRED" = 0 ]; } && [ "$EXEC_OK" = 1 ] && \
   [ "$SCEN_OK" = 1 ] && [ "$REMAIN" = 0 ]; then
  echo "OPENSHELL_GATEWAY_E2E_OK ($MODE)"
else
  echo "OPENSHELL_GATEWAY_E2E_FAILED ($MODE)"; exit 1
fi
