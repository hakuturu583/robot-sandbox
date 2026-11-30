//! OpenShell Robot Runtime: turns a validated `runtime.yaml` into a Docker Compose project
//! (standard `docker compose`, no custom orchestrator) and drives its lifecycle.
//!
//! Topology (one compose project per robot sandbox):
//!
//! ```text
//!  network "ros" (internal, no route out)      no network / egress only
//!  +---------------- ROS 2 Sandbox ----------------+   +-- Application Sandbox --+
//!  | robot-control  (trusted control process)      |   | application              |
//!  |   ros2_control_node + SafetyController + HW   |   |   dora run app dataflow  |
//!  |   devices, RT caps (only here)                |   |   cap_drop ALL, ro rootfs|
//!  | robot-bridge   (net+ipc ns of robot-control)  |   |                          |
//!  |   dora run robot dataflow (ROS2 bridge, link) |<->|  link client             |
//!  | robot-nodes-N  (optional extra ROS 2 nodes)   |UDS|                          |
//!  +-----------------------------------------------+   +--------------------------+
//! ```
//!
//! The only thing shared between the sandboxes is a directory holding the link Unix
//! socket. There is no IP route between them, so DDS, the Dora coordinator, the
//! controller_manager services and the Agnocast shared memory are unreachable from the
//! application at the OS level. Start order: control (healthy = safety controller active)
//! -> bridge (healthy = link socket listening) -> application. Compose stops in reverse
//! order, so the trusted control process is stopped last and performs its safe stop.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::Command;

use anyhow::{bail, Context, Result};
use dora_integration::paths;
use robot_config::{AppNetwork, LaunchFile, Resources, RuntimeConfig};
use serde_yaml::{Mapping, Value};

pub const ROLE_LABEL: &str = "ai.openshell.robot/role";
pub const PROJECT_LABEL: &str = "ai.openshell.robot/project";

#[derive(Debug, Clone, Default)]
pub struct RenderOptions {
    /// Compose project name (default: "rsb-<name>").
    pub project: Option<String>,
    /// Directory where generated files are written (bind-mounted read-only).
    pub state_dir: PathBuf,
    /// Extra labels for every container (e.g. OpenShell sandbox id).
    pub labels: BTreeMap<String, String>,
    /// Extra environment for the application container.
    pub app_env: BTreeMap<String, String>,
    /// The Application Sandbox is created by someone else (e.g. OpenShell's docker
    /// compute driver with the OpenShell supervisor): render only the trusted services.
    pub external_application: bool,
}

#[derive(Debug, Clone)]
pub struct Plan {
    pub project: String,
    pub state_dir: PathBuf,
    pub files: Vec<(String, String)>,
}

impl Plan {
    pub fn compose_file(&self) -> PathBuf {
        self.state_dir.join("compose.yaml")
    }
}

fn v<T: Into<Value>>(x: T) -> Value {
    x.into()
}

fn seq<I: IntoIterator<Item = S>, S: Into<String>>(items: I) -> Value {
    Value::Sequence(items.into_iter().map(|s| Value::String(s.into())).collect())
}

fn map(pairs: Vec<(&str, Value)>) -> Value {
    let mut m = Mapping::new();
    for (k, val) in pairs {
        m.insert(v(k), val);
    }
    Value::Mapping(m)
}

fn put(m: &mut Mapping, k: &str, val: Value) {
    m.insert(v(k), val);
}

fn launch_cmd(l: &LaunchFile) -> Vec<String> {
    let mut c = vec![
        "ros2".into(),
        "launch".into(),
        l.package.clone(),
        l.file.clone(),
    ];
    c.extend(l.arguments.iter().map(|(k, val)| format!("{k}:={val}")));
    c
}

fn apply_resources(m: &mut Mapping, r: &Resources) {
    if let Some(c) = r.cpus {
        put(m, "cpus", v(c));
    }
    if let Some(mem) = &r.memory {
        put(m, "mem_limit", v(mem.as_str()));
    }
    if let Some(cs) = &r.cpuset {
        put(m, "cpuset", v(cs.as_str()));
    }
    if let Some(p) = r.pids_limit {
        put(m, "pids_limit", v(p));
    }
}

/// Hardening shared by every container: no capabilities, no privilege escalation,
/// read-only root filesystem with tmpfs for scratch space.
fn harden(m: &mut Mapping, home: &str, extra_caps: &[&str]) {
    put(m, "cap_drop", seq(["ALL"]));
    if !extra_caps.is_empty() {
        put(m, "cap_add", seq(extra_caps.iter().copied()));
    }
    put(m, "security_opt", seq(["no-new-privileges:true"]));
    put(m, "read_only", v(true));
    put(
        m,
        "tmpfs",
        seq(["/tmp:mode=1777".to_string(), format!("{home}:mode=1777")]),
    );
    put(m, "init", v(true));
}

fn labels(opts: &RenderOptions, project: &str, role: &str) -> Value {
    let mut m = Mapping::new();
    for (k, val) in &opts.labels {
        m.insert(v(k.as_str()), v(val.as_str()));
    }
    m.insert(v(ROLE_LABEL), v(role));
    m.insert(v(PROJECT_LABEL), v(project));
    Value::Mapping(m)
}

fn env_map(pairs: impl IntoIterator<Item = (String, String)>) -> Value {
    let mut m = Mapping::new();
    for (k, val) in pairs {
        m.insert(v(k), v(val));
    }
    Value::Mapping(m)
}

/// Command of the application container: the configured one, or run the generated
/// application dataflow.
pub fn app_command(cfg: &RuntimeConfig) -> Vec<String> {
    if cfg.application.command.is_empty() {
        dora_run(paths::APP_DATAFLOW)
    } else {
        cfg.application.command.clone()
    }
}

/// Read-only files and the link directory the application needs, as
/// (host path, container path, writable). The host paths are in the plan's state dir.
pub fn app_mounts(state_dir: &Path) -> Vec<(PathBuf, &'static str, bool)> {
    vec![
        (
            state_dir.join("app_dataflow.yaml"),
            paths::APP_DATAFLOW,
            false,
        ),
        (
            state_dir.join("link_policy.json"),
            paths::LINK_POLICY,
            false,
        ),
        (state_dir.join("link"), paths::LINK_DIR, true),
    ]
}

/// Shell snippet: copy the read-only dataflow to /tmp (Dora writes its logs next to the
/// dataflow file) and run it.
fn dora_run(df: &str) -> Vec<String> {
    vec![
        "sh".into(),
        "-c".into(),
        format!("cp {df} /tmp/dataflow.yaml && exec dora run /tmp/dataflow.yaml"),
    ]
}

pub fn render(cfg: &RuntimeConfig, opts: &RenderOptions) -> Result<Plan> {
    cfg.validate()?;
    let project = opts
        .project
        .clone()
        .unwrap_or_else(|| format!("rsb-{}", cfg.name));
    let state = opts
        .state_dir
        .canonicalize()
        .unwrap_or_else(|_| opts.state_dir.clone());
    let sd = state.display().to_string();
    let link_dir = format!("{sd}/link");
    let r = &cfg.robotics;
    let ros_env = |extra: Vec<(String, String)>| {
        let mut e: Vec<(String, String)> = vec![
            ("ROS_DOMAIN_ID".into(), r.ros2.domain_id.to_string()),
            ("RMW_IMPLEMENTATION".into(), r.ros2.rmw.clone()),
        ];
        if r.agnocast.enabled {
            if let Some(h) = &r.agnocast.heaphook {
                e.push(("LD_PRELOAD".into(), h.clone()));
            }
        }
        e.extend(extra);
        env_map(e)
    };

    let mut services = Mapping::new();

    // ---------------------------------------------------------------- robot-control
    let mut ctl = Mapping::new();
    put(&mut ctl, "image", v(r.image.as_str()));
    put(&mut ctl, "command", seq(launch_cmd(&r.control.launch)));
    put(
        &mut ctl,
        "environment",
        ros_env(vec![(
            "RSB_REQUIRED_CONTROLLERS".into(),
            r.control.required_controllers.join(","),
        )]),
    );
    if cfg.external_dds() {
        // Development only (validated): let host ROS 2 tools see the robot graph.
        put(&mut ctl, "network_mode", v("host"));
    } else {
        put(&mut ctl, "networks", seq(["ros"]));
    }
    put(&mut ctl, "ipc", v("shareable"));
    put(&mut ctl, "shm_size", v(r.dora_nodes.shm_size.as_str()));
    let rt_caps: &[&str] = if r.realtime.enabled {
        &["SYS_NICE"]
    } else {
        &[]
    };
    harden(&mut ctl, "/home/rsb", rt_caps);
    if r.realtime.enabled {
        put(
            &mut ctl,
            "ulimits",
            map(vec![
                ("rtprio", v(r.realtime.rtprio as i64)),
                ("memlock", map(vec![("soft", v(-1)), ("hard", v(-1))])),
            ]),
        );
    }
    let mut devices: Vec<String> = r.control.devices.clone();
    if r.agnocast.enabled {
        devices.push("/dev/agnocast".into());
    }
    if !devices.is_empty() {
        put(&mut ctl, "devices", seq(devices));
    }
    apply_resources(&mut ctl, &r.control.resources);
    put(
        &mut ctl,
        "healthcheck",
        map(vec![
            (
                "test",
                seq([
                    "CMD",
                    "/opt/rsb/entrypoint.sh",
                    "python3",
                    "/opt/rsb/healthcheck.py",
                ]),
            ),
            ("interval", v("3s")),
            ("timeout", v("15s")),
            ("retries", v(60)),
            ("start_period", v("5s")),
        ]),
    );
    put(&mut ctl, "stop_signal", v("SIGINT"));
    put(
        &mut ctl,
        "stop_grace_period",
        v(format!("{}s", r.control.stop_grace_period_s)),
    );
    put(&mut ctl, "labels", labels(opts, &project, "robot-control"));
    services.insert(v("robot-control"), Value::Mapping(ctl));

    let ros_member = |svc: &mut Mapping| {
        put(svc, "network_mode", v("service:robot-control"));
        put(svc, "ipc", v("service:robot-control"));
        put(
            svc,
            "depends_on",
            map(vec![(
                "robot-control",
                map(vec![("condition", v("service_healthy"))]),
            )]),
        );
    };

    // ---------------------------------------------------------------- robot-bridge
    let mut br = Mapping::new();
    put(&mut br, "image", v(r.image.as_str()));
    put(&mut br, "command", seq(dora_run(paths::ROBOT_DATAFLOW)));
    put(&mut br, "environment", ros_env(vec![]));
    ros_member(&mut br);
    harden(&mut br, "/home/rsb", &[]);
    put(
        &mut br,
        "volumes",
        seq([
            format!("{sd}/robot_dataflow.yaml:{}:ro", paths::ROBOT_DATAFLOW),
            format!("{sd}/link_policy.json:{}:ro", paths::LINK_POLICY),
            format!("{link_dir}:{}", paths::LINK_DIR),
        ]),
    );
    apply_resources(&mut br, &r.resources);
    put(
        &mut br,
        "healthcheck",
        map(vec![
            ("test", seq(["CMD", "test", "-S", paths::LINK_SOCKET])),
            ("interval", v("2s")),
            ("timeout", v("5s")),
            ("retries", v(60)),
        ]),
    );
    put(&mut br, "stop_signal", v("SIGINT"));
    put(&mut br, "labels", labels(opts, &project, "robot-bridge"));
    services.insert(v("robot-bridge"), Value::Mapping(br));

    // ---------------------------------------------------------------- robot-nodes-N
    for (i, l) in r.launch.iter().enumerate() {
        let mut n = Mapping::new();
        put(&mut n, "image", v(r.image.as_str()));
        put(&mut n, "command", seq(launch_cmd(l)));
        put(&mut n, "environment", ros_env(vec![]));
        ros_member(&mut n);
        harden(&mut n, "/home/rsb", &[]);
        apply_resources(&mut n, &r.resources);
        put(&mut n, "stop_signal", v("SIGINT"));
        put(&mut n, "labels", labels(opts, &project, "robot-nodes"));
        services.insert(v(format!("robot-nodes-{i}")), Value::Mapping(n));
    }

    // ---------------------------------------------------------------- application
    let a = &cfg.application;
    let mut app = Mapping::new();
    put(&mut app, "image", v(a.image.as_str()));
    let cmd = app_command(cfg);
    put(&mut app, "command", seq(cmd));
    let mut env: BTreeMap<String, String> = a.environment.clone();
    env.extend(opts.app_env.clone());
    let mut env_value = env_map(env);
    if let Value::Mapping(m) = &mut env_value {
        // `NAME:` without a value = compose passes the variable through from the host.
        for k in &a.secret_env {
            m.insert(v(k.as_str()), Value::Null);
        }
    }
    put(&mut app, "environment", env_value);
    match a.network {
        AppNetwork::None => put(&mut app, "network_mode", v("none")),
        AppNetwork::Egress => put(&mut app, "networks", seq(["egress"])),
    }
    put(&mut app, "ipc", v("private"));
    put(&mut app, "shm_size", v(a.shm_size.as_str()));
    harden(&mut app, "/home/agent", &[]);
    let mut vols = vec![
        format!("{sd}/app_dataflow.yaml:{}:ro", paths::APP_DATAFLOW),
        format!("{sd}/link_policy.json:{}:ro", paths::LINK_POLICY),
        format!("{link_dir}:{}", paths::LINK_DIR),
    ];
    vols.extend(a.volumes.iter().cloned());
    put(&mut app, "volumes", seq(vols));
    if a.gpu {
        put(
            &mut app,
            "deploy",
            map(vec![(
                "resources",
                map(vec![(
                    "reservations",
                    map(vec![(
                        "devices",
                        Value::Sequence(vec![map(vec![
                            ("driver", v("nvidia")),
                            ("count", v("all")),
                            ("capabilities", seq(["gpu"])),
                        ])]),
                    )]),
                )]),
            )]),
        );
    }
    apply_resources(&mut app, &a.resources);
    put(
        &mut app,
        "depends_on",
        map(vec![(
            "robot-bridge",
            map(vec![("condition", v("service_healthy"))]),
        )]),
    );
    put(&mut app, "stop_grace_period", v("5s"));
    put(&mut app, "labels", labels(opts, &project, "application"));
    if !opts.external_application {
        services.insert(v("application"), Value::Mapping(app));
    }

    // ---------------------------------------------------------------- top level
    let mut networks = Mapping::new();
    if !cfg.external_dds() {
        networks.insert(v("ros"), map(vec![("internal", v(true))]));
    }
    if a.network == AppNetwork::Egress {
        networks.insert(v("egress"), map(vec![("driver", v("bridge"))]));
    }
    let compose = map(vec![
        ("name", v(project.as_str())),
        ("services", Value::Mapping(services)),
        ("networks", Value::Mapping(networks)),
    ]);
    let compose_yaml = format!(
        "# GENERATED by openshell-robot from runtime.yaml - do not edit.\n{}",
        serde_yaml::to_string(&compose)?
    );

    let files = vec![
        ("compose.yaml".to_string(), compose_yaml),
        (
            "robot_dataflow.yaml".to_string(),
            dora_integration::robot_dataflow(cfg),
        ),
        (
            "app_dataflow.yaml".to_string(),
            dora_integration::app_dataflow(cfg),
        ),
        (
            "link_policy.json".to_string(),
            serde_json::to_string_pretty(&dora_integration::link_policy(cfg))?,
        ),
    ];
    Ok(Plan {
        project,
        state_dir: state,
        files,
    })
}

pub fn write(plan: &Plan) -> Result<()> {
    std::fs::create_dir_all(&plan.state_dir)?;
    for (name, content) in &plan.files {
        std::fs::write(plan.state_dir.join(name), content)
            .with_context(|| format!("writing {name}"))?;
    }
    let link = plan.state_dir.join("link");
    std::fs::create_dir_all(&link)?;
    // The bridge (uid rsb) creates the socket, the application (another uid) connects.
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&link, std::fs::Permissions::from_mode(0o1777))?;
    }
    Ok(())
}

/// Host prerequisites that cannot be expressed in compose.
pub fn preflight(cfg: &RuntimeConfig) -> Result<()> {
    if cfg.robotics.agnocast.enabled && !Path::new("/dev/agnocast").exists() {
        bail!("robotics.agnocast.enabled but /dev/agnocast is missing (load the agnocast kernel module on the host)");
    }
    for d in &cfg.robotics.control.devices {
        if !Path::new(d).exists() {
            bail!("device {d} does not exist on this host");
        }
    }
    Ok(())
}

fn compose(plan_project: &str, compose_file: &Path, args: &[&str]) -> Result<std::process::Output> {
    let mut cmd = Command::new("docker");
    cmd.arg("compose")
        .arg("-p")
        .arg(plan_project)
        .arg("-f")
        .arg(compose_file)
        .args(args);
    let out = cmd.output().context("failed to run `docker compose`")?;
    Ok(out)
}

fn check(out: std::process::Output, what: &str) -> Result<String> {
    if !out.status.success() {
        bail!(
            "{what} failed: {}",
            String::from_utf8_lossy(&out.stderr).trim()
        );
    }
    Ok(String::from_utf8_lossy(&out.stdout).to_string())
}

/// Start (or update) the project and wait until every service is healthy/running.
pub fn up(plan: &Plan, wait_timeout_s: u32) -> Result<()> {
    let t = wait_timeout_s.to_string();
    let out = compose(
        &plan.project,
        &plan.compose_file(),
        &[
            "up",
            "-d",
            "--wait",
            "--wait-timeout",
            t.as_str(),
            "--remove-orphans",
        ],
    )?;
    check(out, "docker compose up").map(|_| ())
}

/// Stop in reverse dependency order: application, bridge, then the trusted control
/// process (which writes its hold command on SIGINT).
pub fn down(project: &str, compose_file: &Path, timeout_s: u32) -> Result<()> {
    let t = timeout_s.to_string();
    let out = compose(
        project,
        compose_file,
        &["down", "--timeout", t.as_str(), "--remove-orphans"],
    )?;
    check(out, "docker compose down").map(|_| ())
}

pub fn stop(project: &str, compose_file: &Path) -> Result<()> {
    check(
        compose(project, compose_file, &["stop"])?,
        "docker compose stop",
    )
    .map(|_| ())
}

pub fn start(project: &str, compose_file: &Path, wait_timeout_s: u32) -> Result<()> {
    let t = wait_timeout_s.to_string();
    check(
        compose(
            project,
            compose_file,
            &["up", "-d", "--wait", "--wait-timeout", t.as_str()],
        )?,
        "docker compose up",
    )
    .map(|_| ())
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ServiceState {
    pub service: String,
    pub state: String,
    pub health: String,
}

/// `docker compose ps` for the project (all services, including stopped ones).
pub fn status(project: &str, compose_file: &Path) -> Result<Vec<ServiceState>> {
    let out = check(
        compose(project, compose_file, &["ps", "--all", "--format", "json"])?,
        "docker compose ps",
    )?;
    let mut res = Vec::new();
    for line in out.lines().filter(|l| !l.trim().is_empty()) {
        // Compose v2 prints one JSON object per line (older versions: one array).
        let vals: Vec<serde_json::Value> = if line.trim_start().starts_with('[') {
            serde_json::from_str(line)?
        } else {
            vec![serde_json::from_str(line)?]
        };
        for val in vals {
            res.push(ServiceState {
                service: val["Service"].as_str().unwrap_or_default().to_string(),
                state: val["State"].as_str().unwrap_or_default().to_string(),
                health: val["Health"].as_str().unwrap_or_default().to_string(),
            });
        }
    }
    Ok(res)
}

/// Overall readiness: every expected service running, and healthy where a healthcheck exists.
pub fn is_ready(states: &[ServiceState], expected: &[&str]) -> bool {
    expected.iter().all(|s| {
        states.iter().any(|st| {
            st.service == *s
                && st.state == "running"
                && (st.health.is_empty() || st.health == "healthy")
        })
    })
}

pub fn expected_services(cfg: &RuntimeConfig) -> Vec<String> {
    let mut s = trusted_services(cfg);
    s.push("application".into());
    s
}

/// Services of the ROS 2 Sandbox (trusted side) only.
pub fn trusted_services(cfg: &RuntimeConfig) -> Vec<String> {
    let mut s = vec!["robot-control".to_string(), "robot-bridge".to_string()];
    s.extend((0..cfg.robotics.launch.len()).map(|i| format!("robot-nodes-{i}")));
    s
}

#[cfg(test)]
mod external_app_tests {
    use super::*;

    #[test]
    fn external_application_renders_only_the_trusted_side() {
        let cfg = RuntimeConfig::from_yaml(include_str!(
            "../../../../examples/openarm/openshell_openarm_example/config/runtime.yaml"
        ))
        .unwrap();
        let dir = tempfile::tempdir().unwrap();
        let plan = render(
            &cfg,
            &RenderOptions {
                state_dir: dir.path().into(),
                external_application: true,
                ..Default::default()
            },
        )
        .unwrap();
        let compose = &plan
            .files
            .iter()
            .find(|(n, _)| n == "compose.yaml")
            .unwrap()
            .1;
        let c: Value = serde_yaml::from_str(compose).unwrap();
        assert!(c["services"].get("application").is_none());
        assert!(c["services"].get("robot-control").is_some());
        assert!(c["services"].get("robot-bridge").is_some());
        let m = app_mounts(dir.path());
        assert_eq!(m[2].1, "/run/rsb-link");
        assert!(m[2].2 && !m[0].2);
        assert_eq!(
            trusted_services(&cfg),
            vec!["robot-control", "robot-bridge"]
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const EXAMPLE: &str =
        include_str!("../../../../examples/openarm/openshell_openarm_example/config/runtime.yaml");

    fn rendered() -> (RuntimeConfig, serde_yaml::Value) {
        let cfg = RuntimeConfig::from_yaml(EXAMPLE).unwrap();
        let plan = render(
            &cfg,
            &RenderOptions {
                state_dir: "/tmp/rsb-test".into(),
                ..Default::default()
            },
        )
        .unwrap();
        let compose: serde_yaml::Value = serde_yaml::from_str(&plan.files[0].1).unwrap();
        (cfg, compose)
    }

    #[test]
    fn application_is_isolated() {
        let (_, c) = rendered();
        let app = &c["services"]["application"];
        assert_eq!(app["network_mode"], "none");
        assert_eq!(app["ipc"], "private");
        assert_eq!(app["cap_drop"][0], "ALL");
        assert_eq!(app["read_only"], true);
        assert!(app.get("devices").is_none());
        assert!(app.get("privileged").is_none());
        let vols: Vec<&str> = app["volumes"]
            .as_sequence()
            .unwrap()
            .iter()
            .map(|x| x.as_str().unwrap())
            .collect();
        assert!(vols.iter().all(|v| !v.contains("docker.sock")));
        assert!(vols.iter().any(|v| v.ends_with(":/run/rsb-link")));
    }

    #[test]
    fn ros_network_is_internal_and_not_shared_with_app() {
        let (_, c) = rendered();
        assert_eq!(c["networks"]["ros"]["internal"], true);
        assert_eq!(c["services"]["robot-control"]["networks"][0], "ros");
        assert_eq!(
            c["services"]["robot-bridge"]["network_mode"],
            "service:robot-control"
        );
        assert_eq!(
            c["services"]["robot-bridge"]["ipc"],
            "service:robot-control"
        );
        assert!(c["services"]["application"].get("networks").is_none());
    }

    #[test]
    fn start_order_is_control_bridge_app() {
        let (_, c) = rendered();
        assert_eq!(
            c["services"]["robot-bridge"]["depends_on"]["robot-control"]["condition"],
            "service_healthy"
        );
        assert_eq!(
            c["services"]["application"]["depends_on"]["robot-bridge"]["condition"],
            "service_healthy"
        );
        assert_eq!(c["services"]["robot-control"]["stop_signal"], "SIGINT");
    }

    #[test]
    fn devices_only_for_control() {
        let mut cfg = RuntimeConfig::from_yaml(EXAMPLE).unwrap();
        cfg.robotics.control.devices = vec!["/dev/ttyACM0".into()];
        cfg.robotics.realtime.enabled = true;
        cfg.robotics.control.resources.cpuset = Some("0-1".into());
        let plan = render(
            &cfg,
            &RenderOptions {
                state_dir: "/tmp/x".into(),
                ..Default::default()
            },
        )
        .unwrap();
        let c: serde_yaml::Value = serde_yaml::from_str(&plan.files[0].1).unwrap();
        assert_eq!(c["services"]["robot-control"]["devices"][0], "/dev/ttyACM0");
        assert_eq!(c["services"]["robot-control"]["cpuset"], "0-1");
        assert_eq!(c["services"]["robot-control"]["cap_add"][0], "SYS_NICE");
        for s in ["robot-bridge", "application"] {
            assert!(
                c["services"][s].get("devices").is_none(),
                "{s} must not get devices"
            );
            assert!(c["services"][s].get("cap_add").is_none());
        }
    }

    #[test]
    fn secret_env_is_passed_through_not_written() {
        let mut cfg = RuntimeConfig::from_yaml(EXAMPLE).unwrap();
        cfg.application.secret_env = vec!["ANTHROPIC_API_KEY".into()];
        let plan = render(
            &cfg,
            &RenderOptions {
                state_dir: "/tmp/x".into(),
                ..Default::default()
            },
        )
        .unwrap();
        let c: serde_yaml::Value = serde_yaml::from_str(&plan.files[0].1).unwrap();
        assert!(c["services"]["application"]["environment"]["ANTHROPIC_API_KEY"].is_null());
        for (_, content) in &plan.files[1..] {
            assert!(
                !content.contains("ANTHROPIC_API_KEY"),
                "secret name leaked into a generated file"
            );
        }
        cfg.application.secret_env = vec!["bad-name".into()];
        assert!(cfg.validate().is_err());
    }

    #[test]
    fn gpu_only_for_application() {
        let mut cfg = RuntimeConfig::from_yaml(EXAMPLE).unwrap();
        cfg.application.gpu = true;
        let plan = render(
            &cfg,
            &RenderOptions {
                state_dir: "/tmp/x".into(),
                ..Default::default()
            },
        )
        .unwrap();
        let c: serde_yaml::Value = serde_yaml::from_str(&plan.files[0].1).unwrap();
        assert_eq!(
            c["services"]["application"]["deploy"]["resources"]["reservations"]["devices"][0]
                ["driver"],
            "nvidia"
        );
    }

    #[test]
    fn ready_logic() {
        let st = |s: &str, state: &str, h: &str| ServiceState {
            service: s.into(),
            state: state.into(),
            health: h.into(),
        };
        let all = vec![
            st("robot-control", "running", "healthy"),
            st("robot-bridge", "running", "healthy"),
            st("application", "running", ""),
        ];
        assert!(is_ready(
            &all,
            &["robot-control", "robot-bridge", "application"]
        ));
        let bad = vec![
            st("robot-control", "running", "starting"),
            st("robot-bridge", "running", "healthy"),
            st("application", "running", ""),
        ];
        assert!(!is_ready(
            &bad,
            &["robot-control", "robot-bridge", "application"]
        ));
    }
}
