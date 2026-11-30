# openshell-robot

OpenShell extension and runtime for robot sandboxes (Rust workspace + Python Dora link).

| Crate / dir | Binary | Purpose |
|---|---|---|
| `crates/robot-config` | — | `runtime.yaml` schema + validation (isolation invariants, profiles) |
| `crates/dora-integration` | — | generates robot/app Dora dataflows and the link policy |
| `crates/robot-runtime` | `openshell-robot` | renders a Docker Compose project and drives it (`docker compose`) |
| `crates/robot-compute-driver` | `openshell-robot-driver` | OpenShell external compute driver `robot` (gRPC over UDS) |
| `python/rsb_dora` | `rsb-link-server`, `rsb-link-client` | Dora link over a Unix socket, ROS message Arrow schemas, robot clock estimate (`clock.py`) |
| `docker/` | — | ROS 2 Jazzy base images (RoboStack, apt) |
| `config/` | — | example driver / gateway configuration |

## CLI

```bash
cargo build
openshell-robot validate <runtime.yaml>
openshell-robot render   <runtime.yaml> --state-dir .runtime    # compose.yaml, dataflows, policy
openshell-robot up       <runtime.yaml> [--timeout 300]
openshell-robot status   <runtime.yaml>
openshell-robot down     <runtime.yaml>
openshell-robot dora-gen <runtime.yaml> --side robot|app|policy
```

## runtime.yaml (v1)

See `examples/openarm/openshell_openarm_example/config/runtime.yaml`. Main sections:
`application` (image, gpu, network none|egress, resources), `robotics` (image, ros2,
`control` = trusted control process launch / required controllers / devices / resources,
`launch` = extra ROS 2 nodes, agnocast, realtime), `transport` (Dora observations and
commands with rate/size limits), `safety` (required controller), `profiles`.
`robotics.ros2.use_sim_time: true` tells the trusted command adapter that the robot runs on
simulation time (it then follows `/clock` for its staleness check; see `runtime_sim.yaml`).
`application.secret_env` lists host variables (e.g. `ANTHROPIC_API_KEY`) passed through to
the application container by compose; they are never written into generated files.
`transport.feedback.command_ack` (default true) adds the `command_ack` observation: one
admission ack per command message (link / adapter stage, accepted or rejected + reason,
correlated by header.stamp/frame_id). Commands may list `joints` for validation.
Safety *algorithm* settings are deliberately not here: they are in the standard
ros2_control controller YAML.

Rejected by validation: application hardware/ROS 2 access, docker socket or /dev mounts,
`safety.required: false`, exposing `/controller_manager/*` or the safety controller's
topics, external DDS or app volumes in `production`, non-private Agnocast IPC.

## OpenShell compute driver

```bash
openshell-robot-driver --config driver.yaml --socket /run/openshell/robot.sock
openshell-gateway --config gateway.toml ...      # compute_driver = "robot"
openshell sandbox create --name demo --detach \
  --driver-config-json '{"robot":{"robot":"openarm"}}'
openshell sandbox delete demo
```

`config/driver.example.yaml`, `config/gateway.example.toml`. The ROS 2 Sandbox comes from
operator-registered robots only. `allow_driver_config` must be identical in driver and
gateway configuration (it is part of the admission policy acknowledgement).

With `application_driver: {socket: ...}` in driver.yaml the Application Sandbox is created by
OpenShell's own docker compute driver (`openshell-driver-docker`, unmodified,
`config/docker-driver.example.toml`): the application runs under the OpenShell sandbox
runtime and supervisor, so the sandbox reaches phase Ready and `openshell sandbox exec` works.
The robot driver starts the trusted side first and passes the application only the Dora link
directory and dataflow files as mounts. Without it, the robot driver starts the application
container itself (no supervisor: the gateway phase does not settle on Ready). Details:
`docs/architecture.md` §5.1, `tests/run_openshell_gateway.sh`.

## Tests

```bash
cargo fmt --all -- --check && cargo clippy --all-targets -- -D warnings && cargo test
PYTHONPATH=python pytest python/tests
```
