//! OpenShell external compute driver "robot".
//!
//! The gateway (configured with `compute_driver = "robot"` and
//! `[openshell.drivers.robot] socket_path = ...`) talks to this trusted process over a
//! Unix socket. For every OpenShell sandbox the driver provisions a *robot sandbox*:
//! the caller's image becomes the untrusted Application Sandbox, the operator-registered
//! robot configuration provides the trusted ROS 2 Sandbox (control process, bridge).
//! Containers are managed through the host container runtime with `docker compose`
//! (no Docker-in-Docker).
//!
//! Callers can only *select* an operator-registered robot by name
//! (`--driver-config-json '{"robot":{"robot":"openarm"}}'`); they cannot pass devices,
//! ROS settings, Dora exposure or safety settings.

use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};
use std::pin::Pin;
use std::sync::Arc;
use std::time::Duration;

use anyhow::{anyhow, bail, Context, Result};
use robot_config::RuntimeConfig;
use robot_runtime::{RenderOptions, ServiceState};
use serde::{Deserialize, Serialize};
use tokio::sync::{broadcast, Mutex};
use tokio_stream::Stream;
use tonic::{Request, Response, Status};

/// Generated code; module nesting mirrors the proto packages (openshell.<x>.v1).
#[allow(
    clippy::doc_lazy_continuation,
    clippy::doc_overindented_list_items,
    clippy::large_enum_variant
)]
pub mod proto {
    pub mod openshell {
        pub mod compute {
            pub mod v1 {
                tonic::include_proto!("openshell.compute.v1");
            }
        }
        pub mod extension {
            pub mod v1 {
                tonic::include_proto!("openshell.extension.v1");
            }
        }
        pub mod sandbox {
            pub mod v1 {
                tonic::include_proto!("openshell.sandbox.v1");
            }
        }
        pub mod datamodel {
            pub mod v1 {
                tonic::include_proto!("openshell.datamodel.v1");
            }
        }
        pub mod options {
            pub mod v1 {
                tonic::include_proto!("openshell.options.v1");
            }
        }
    }
}

pub mod pb {
    pub use super::proto::openshell::compute::v1 as compute;
    pub use super::proto::openshell::extension::v1 as extension;
}

use pb::compute::compute_driver_server::ComputeDriver;
use pb::compute::*;

pub const DRIVER_NAME: &str = "robot";
pub const IMPLEMENTATION: &str = "openshell-robot/compute";
pub const CONTRACT_CAPABILITY: &str = "openshell.compute.contract";
pub const MANAGED_BY_LABEL: &str = "openshell.ai/managed-by";
pub const SANDBOX_ID_LABEL: &str = "openshell.ai/sandbox-id";
pub const SANDBOX_NAME_LABEL: &str = "openshell.ai/sandbox-name";

// ------------------------------------------------------------------------ operator config

/// Operator configuration of the driver (trusted, not caller-controlled).
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct DriverConfig {
    pub state_dir: PathBuf,
    /// Must match `[openshell.drivers.robot] allow_driver_config` of the gateway.
    #[serde(default)]
    pub allow_driver_config: bool,
    /// Robot name -> runtime.yaml registered by the operator.
    pub robots: BTreeMap<String, PathBuf>,
    pub default_robot: String,
    /// Seconds to wait for a robot sandbox to become healthy.
    #[serde(default = "default_up_timeout")]
    pub up_timeout_s: u32,
}

fn default_up_timeout() -> u32 {
    300
}

impl DriverConfig {
    pub fn load(path: &Path) -> Result<Self> {
        let c: DriverConfig = serde_yaml::from_str(&std::fs::read_to_string(path)?)?;
        if !c.robots.contains_key(&c.default_robot) {
            bail!("default_robot '{}' is not in robots", c.default_robot);
        }
        for (name, p) in &c.robots {
            RuntimeConfig::load(p).with_context(|| format!("robot '{name}'"))?;
        }
        Ok(c)
    }

    /// The acknowledgement the gateway compares byte-for-byte with its own configuration
    /// (`v1:` + serde_json of DriverAdmissionConfig with default resource admission).
    pub fn admission_policy(&self) -> String {
        format!(
            "v1:{{\"allow_driver_config\":{},\"resource_admission\":{{\"enabled\":true,\
             \"required_labels\":{{\"openshell.ai/sandbox-attachable\":\"true\",\
             \"openshell.ai/sandbox-attachable-workspace\":\"${{workspace}}\"}}}}}}",
            self.allow_driver_config
        )
    }
}

/// Caller-provided `template.driver_config.robot` (gateway strips the outer key).
#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CallerConfig {
    #[serde(default)]
    pub robot: Option<String>,
}

// ------------------------------------------------------------------------ backend

/// Container lifecycle backend (docker compose in production, fake in tests).
pub trait Backend: Send + Sync + 'static {
    fn up(&self, plan: &robot_runtime::Plan, timeout_s: u32) -> Result<()>;
    fn stop(&self, project: &str, compose: &Path) -> Result<()>;
    fn start(&self, project: &str, compose: &Path, timeout_s: u32) -> Result<()>;
    fn down(&self, project: &str, compose: &Path) -> Result<()>;
    fn status(&self, project: &str, compose: &Path) -> Result<Vec<ServiceState>>;
}

pub struct ComposeBackend;

impl Backend for ComposeBackend {
    fn up(&self, plan: &robot_runtime::Plan, timeout_s: u32) -> Result<()> {
        robot_runtime::up(plan, timeout_s)
    }
    fn stop(&self, project: &str, compose: &Path) -> Result<()> {
        robot_runtime::stop(project, compose)
    }
    fn start(&self, project: &str, compose: &Path, timeout_s: u32) -> Result<()> {
        robot_runtime::start(project, compose, timeout_s)
    }
    fn down(&self, project: &str, compose: &Path) -> Result<()> {
        robot_runtime::down(project, compose, 30)
    }
    fn status(&self, project: &str, compose: &Path) -> Result<Vec<ServiceState>> {
        robot_runtime::status(project, compose)
    }
}

// ------------------------------------------------------------------------ state

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Lifecycle {
    Provisioning,
    Running,
    Stopped,
    Failed,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Record {
    pub id: String,
    pub name: String,
    pub namespace: String,
    pub workspace: String,
    pub robot: String,
    pub project: String,
    pub state_dir: PathBuf,
    pub expected: Vec<String>,
    pub lifecycle: Lifecycle,
    pub message: String,
}

impl Record {
    fn compose_file(&self) -> PathBuf {
        self.state_dir.join("compose.yaml")
    }
}

pub struct RobotDriver {
    pub cfg: DriverConfig,
    backend: Arc<dyn Backend>,
    records: Mutex<HashMap<String, Record>>,
    /// Last published Ready condition per sandbox (to emit only changes).
    published: Mutex<HashMap<String, (String, String)>>,
    events: broadcast::Sender<WatchSandboxesEvent>,
}

pub fn sanitize(id: &str) -> String {
    let s: String = id
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() {
                c.to_ascii_lowercase()
            } else {
                '-'
            }
        })
        .collect();
    s.trim_matches('-').chars().take(40).collect()
}

fn struct_to_json(s: &prost_types::Struct) -> serde_json::Value {
    use prost_types::value::Kind;
    fn val(v: &prost_types::Value) -> serde_json::Value {
        match &v.kind {
            Some(Kind::NullValue(_)) | None => serde_json::Value::Null,
            Some(Kind::NumberValue(n)) => serde_json::json!(n),
            Some(Kind::StringValue(s)) => serde_json::json!(s),
            Some(Kind::BoolValue(b)) => serde_json::json!(b),
            Some(Kind::StructValue(s)) => struct_to_json(s),
            Some(Kind::ListValue(l)) => {
                serde_json::Value::Array(l.values.iter().map(val).collect())
            }
        }
    }
    serde_json::Value::Object(s.fields.iter().map(|(k, v)| (k.clone(), val(v))).collect())
}

/// Kubernetes-style CPU quantity ("2", "500m") -> cores.
fn parse_cpu(q: &str) -> Option<f64> {
    let q = q.trim();
    if q.is_empty() {
        return None;
    }
    if let Some(m) = q.strip_suffix('m') {
        return m.parse::<f64>().ok().map(|v| v / 1000.0);
    }
    q.parse().ok()
}

/// Kubernetes-style memory quantity ("1Gi", "512Mi", "1G") -> docker ("1g", "512m").
fn parse_mem(q: &str) -> Option<String> {
    let q = q.trim();
    if q.is_empty() {
        return None;
    }
    for (suf, d) in [
        ("Gi", "g"),
        ("Mi", "m"),
        ("Ki", "k"),
        ("G", "g"),
        ("M", "m"),
        ("K", "k"),
    ] {
        if let Some(n) = q.strip_suffix(suf) {
            return n.parse::<u64>().ok().map(|n| format!("{n}{d}"));
        }
    }
    q.parse::<u64>().ok().map(|n| format!("{n}b"))
}

impl RobotDriver {
    pub fn new(cfg: DriverConfig, backend: Arc<dyn Backend>) -> Result<Arc<Self>> {
        std::fs::create_dir_all(&cfg.state_dir)?;
        let (tx, _) = broadcast::channel(256);
        let mut records = HashMap::new();
        // Recover sandboxes after a driver restart.
        for e in std::fs::read_dir(&cfg.state_dir)?.flatten() {
            let p = e.path().join("record.json");
            if let Ok(s) = std::fs::read_to_string(&p) {
                if let Ok(r) = serde_json::from_str::<Record>(&s) {
                    records.insert(r.id.clone(), r);
                }
            }
        }
        Ok(Arc::new(Self {
            cfg,
            backend,
            records: Mutex::new(records),
            published: Mutex::new(HashMap::new()),
            events: tx,
        }))
    }

    fn persist(r: &Record) {
        let _ = std::fs::create_dir_all(&r.state_dir);
        let _ = std::fs::write(
            r.state_dir.join("record.json"),
            serde_json::to_string_pretty(r).unwrap_or_default(),
        );
    }

    /// Build the robot runtime configuration for a sandbox request. Only the
    /// application side is influenced by the caller.
    pub fn plan_for(
        &self,
        sb: &DriverSandbox,
    ) -> Result<(RuntimeConfig, robot_runtime::Plan, String)> {
        let spec = sb.spec.as_ref().ok_or_else(|| anyhow!("missing spec"))?;
        let tmpl = spec.template.clone().unwrap_or_default();
        let caller: CallerConfig = match &tmpl.driver_config {
            Some(s) if !s.fields.is_empty() => {
                if !self.cfg.allow_driver_config {
                    bail!("caller driver config is disabled for the robot driver");
                }
                serde_json::from_value(struct_to_json(s)).context("invalid robot driver config")?
            }
            _ => CallerConfig::default(),
        };
        let robot = caller
            .robot
            .unwrap_or_else(|| self.cfg.default_robot.clone());
        let path =
            self.cfg.robots.get(&robot).ok_or_else(|| {
                anyhow!("unknown robot '{robot}' (not registered by the operator)")
            })?;
        let mut rc = RuntimeConfig::load(path)?;
        rc.name = format!("osr-{}", sanitize(&sb.id));
        if !tmpl.image.trim().is_empty() {
            rc.application.image = tmpl.image.clone();
        }
        if !spec.command.is_empty() {
            rc.application.command = spec.command.clone();
        }
        if let Some(res) = &tmpl.resources {
            if let Some(c) = parse_cpu(&res.cpu_limit) {
                rc.application.resources.cpus = Some(c);
            }
            if let Some(m) = parse_mem(&res.memory_limit) {
                rc.application.resources.memory = Some(m);
            }
        }
        if let Some(gpu) = spec
            .resource_requirements
            .as_ref()
            .and_then(|r| r.gpu.as_ref())
        {
            rc.application.gpu = gpu.count.unwrap_or(1) > 0;
        }
        // OpenShell bind mounts of the registered robot are operator-owned; never let a
        // caller add volumes (application.volumes stays as registered).
        rc.validate()?;

        let mut labels: BTreeMap<String, String> = tmpl.labels.clone().into_iter().collect();
        labels.insert(MANAGED_BY_LABEL.into(), "openshell-robot".into());
        labels.insert(SANDBOX_ID_LABEL.into(), sb.id.clone());
        labels.insert(SANDBOX_NAME_LABEL.into(), sb.name.clone());
        labels.insert("openshell.ai/sandbox-attachable".into(), "true".into());
        labels.insert(
            "openshell.ai/sandbox-attachable-workspace".into(),
            sb.workspace.clone(),
        );
        let mut app_env: BTreeMap<String, String> = tmpl.environment.clone().into_iter().collect();
        app_env.extend(spec.environment.clone());
        // Never forward the gateway token into the untrusted application: no supervisor
        // runs there, so it has no use for it.
        app_env.retain(|k, _| !k.starts_with("OPENSHELL_SANDBOX_TOKEN"));

        let dir = self.cfg.state_dir.join(sanitize(&sb.id));
        std::fs::create_dir_all(&dir)?;
        let plan = robot_runtime::render(
            &rc,
            &RenderOptions {
                project: Some(rc.name.clone()),
                state_dir: dir,
                labels,
                app_env,
            },
        )?;
        Ok((rc, plan, robot))
    }

    fn conditions(r: &Record, states: &[ServiceState]) -> (String, String, String) {
        let exp: Vec<&str> = r.expected.iter().map(|s| s.as_str()).collect();
        match r.lifecycle {
            // Reason strings must be in the gateway's transient list while not terminal.
            Lifecycle::Provisioning => (
                "False".into(),
                "ContainerStarting".into(),
                r.message.clone(),
            ),
            Lifecycle::Failed => (
                "False".into(),
                "ProvisioningFailed".into(),
                r.message.clone(),
            ),
            Lifecycle::Stopped => (
                "False".into(),
                "Stopped".into(),
                "robot sandbox stopped".into(),
            ),
            Lifecycle::Running => {
                if robot_runtime::is_ready(states, &exp) {
                    (
                        "True".into(),
                        "RobotSandboxReady".into(),
                        "safety controller active, bridge and application running".into(),
                    )
                } else if !robot_runtime::is_ready(states, &["robot-control"]) {
                    (
                        "False".into(),
                        "HealthcheckStarting".into(),
                        "trusted control process (safety controller) not healthy yet".into(),
                    )
                } else {
                    (
                        "False".into(),
                        "DependenciesNotReady".into(),
                        format!("application not running: {states:?}"),
                    )
                }
            }
        }
    }

    fn to_proto(r: &Record, ready: (String, String, String)) -> DriverSandbox {
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default();
        DriverSandbox {
            id: r.id.clone(),
            name: r.name.clone(),
            namespace: r.namespace.clone(),
            workspace: r.workspace.clone(),
            spec: None,
            status: Some(DriverSandboxStatus {
                name: r.name.clone(),
                instance_id: r.project.clone(),
                conditions: vec![DriverCondition {
                    r#type: "Ready".into(),
                    status: ready.0,
                    reason: ready.1,
                    message: ready.2,
                    transition_time: Some(prost_types::Timestamp {
                        seconds: now.as_secs() as i64,
                        nanos: 0,
                    }),
                }],
                ..Default::default()
            }),
        }
    }

    /// Current snapshot of one sandbox (queries the container runtime).
    pub async fn snapshot(self: &Arc<Self>, r: &Record) -> DriverSandbox {
        let backend = self.backend.clone();
        let (p, f) = (r.project.clone(), r.compose_file());
        let states = tokio::task::spawn_blocking(move || backend.status(&p, &f))
            .await
            .ok()
            .and_then(|x| x.ok())
            .unwrap_or_default();
        Self::to_proto(r, Self::conditions(r, &states))
    }

    async fn publish(self: &Arc<Self>, r: &Record) {
        let sb = self.snapshot(r).await;
        let cond = sb
            .status
            .as_ref()
            .map(|s| s.conditions[0].clone())
            .unwrap_or_default();
        let key = (cond.status.clone(), cond.reason.clone());
        let mut pubd = self.published.lock().await;
        if pubd.get(&r.id) != Some(&key) {
            pubd.insert(r.id.clone(), key);
            let _ = self.events.send(WatchSandboxesEvent {
                payload: Some(watch_sandboxes_event::Payload::Sandbox(
                    WatchSandboxesSandboxEvent { sandbox: Some(sb) },
                )),
            });
        }
    }

    /// Background status poller feeding WatchSandboxes.
    pub fn spawn_poller(self: &Arc<Self>, every: Duration) {
        let me = self.clone();
        tokio::spawn(async move {
            loop {
                let records: Vec<Record> = me.records.lock().await.values().cloned().collect();
                for r in records {
                    me.publish(&r).await;
                }
                tokio::time::sleep(every).await;
            }
        });
    }

    async fn set_lifecycle(self: &Arc<Self>, id: &str, l: Lifecycle, msg: &str) -> Option<Record> {
        let mut recs = self.records.lock().await;
        let r = recs.get_mut(id)?;
        r.lifecycle = l;
        r.message = msg.to_string();
        Self::persist(r);
        Some(r.clone())
    }

    fn capabilities(&self) -> GetCapabilitiesResponse {
        GetCapabilitiesResponse {
            driver_name: DRIVER_NAME.into(),
            driver_version: env!("CARGO_PKG_VERSION").into(),
            default_image: String::new(),
            gateway_manages_lifecycle: false,
            supports_sandbox_authentication: false,
            // Readiness = safety controller active + bridge + application running. There
            // is no OpenShell supervisor inside the robot sandbox (see docs).
            driver_reports_runtime_readiness: true,
            resource_capabilities: Some(ResourceCapabilities {
                cpu: Some(CpuResourceCapabilities {
                    limit_supported: true,
                }),
                memory: Some(MemoryResourceCapabilities {
                    limit_supported: true,
                }),
                gpu: Some(GpuResourceCapabilities {
                    default_selection_supported: true,
                    count_selection_supported: false,
                }),
            }),
            rootfs_tar_staging_dir: String::new(),
            rootfs_tar_max_bytes: 0,
            extension: Some(pb::extension::PeerMetadata {
                protocol_version: Some(pb::extension::ProtocolVersion { major: 1, minor: 0 }),
                implementation_name: IMPLEMENTATION.into(),
                implementation_version: env!("CARGO_PKG_VERSION").into(),
                supported_capabilities: vec![CONTRACT_CAPABILITY.into()],
                required_capabilities: vec![CONTRACT_CAPABILITY.into()],
            }),
            resource_admission_policy: self.cfg.admission_policy(),
        }
    }
}

fn st(e: anyhow::Error) -> Status {
    Status::failed_precondition(format!("{e:#}"))
}

type WatchStream = Pin<Box<dyn Stream<Item = Result<WatchSandboxesEvent, Status>> + Send>>;

#[tonic::async_trait]
impl ComputeDriver for Arc<RobotDriver> {
    async fn get_capabilities(
        &self,
        _r: Request<GetCapabilitiesRequest>,
    ) -> Result<Response<GetCapabilitiesResponse>, Status> {
        Ok(Response::new(self.capabilities()))
    }

    async fn authenticate_sandbox(
        &self,
        _r: Request<AuthenticateSandboxRequest>,
    ) -> Result<Response<AuthenticateSandboxResponse>, Status> {
        Err(Status::unimplemented(
            "sandbox authentication is not supported",
        ))
    }

    async fn validate_sandbox_create(
        &self,
        r: Request<ValidateSandboxCreateRequest>,
    ) -> Result<Response<ValidateSandboxCreateResponse>, Status> {
        let sb = r
            .into_inner()
            .sandbox
            .ok_or_else(|| Status::invalid_argument("missing sandbox"))?;
        self.plan_for(&sb)
            .map_err(|e| Status::invalid_argument(format!("{e:#}")))?;
        Ok(Response::new(ValidateSandboxCreateResponse {}))
    }

    async fn get_sandbox(
        &self,
        r: Request<GetSandboxRequest>,
    ) -> Result<Response<GetSandboxResponse>, Status> {
        let id = r.into_inner().sandbox_id;
        let rec = self.records.lock().await.get(&id).cloned();
        match rec {
            Some(rec) => Ok(Response::new(GetSandboxResponse {
                sandbox: Some(self.snapshot(&rec).await),
            })),
            None => Err(Status::not_found(format!("sandbox {id} not found"))),
        }
    }

    async fn list_sandboxes(
        &self,
        _r: Request<ListSandboxesRequest>,
    ) -> Result<Response<ListSandboxesResponse>, Status> {
        let recs: Vec<Record> = self.records.lock().await.values().cloned().collect();
        let mut out = Vec::new();
        for r in recs {
            out.push(self.snapshot(&r).await);
        }
        Ok(Response::new(ListSandboxesResponse { sandboxes: out }))
    }

    async fn create_sandbox(
        &self,
        r: Request<CreateSandboxRequest>,
    ) -> Result<Response<CreateSandboxResponse>, Status> {
        let sb = r
            .into_inner()
            .sandbox
            .ok_or_else(|| Status::invalid_argument("missing sandbox"))?;
        if self.records.lock().await.contains_key(&sb.id) {
            return Err(Status::already_exists(format!("sandbox {} exists", sb.id)));
        }
        let (rc, plan, robot) = self.plan_for(&sb).map_err(st)?;
        robot_runtime::preflight(&rc).map_err(st)?;
        robot_runtime::write(&plan).map_err(st)?;
        let rec = Record {
            id: sb.id.clone(),
            name: sb.name.clone(),
            namespace: sb.namespace.clone(),
            workspace: sb.workspace.clone(),
            robot,
            project: plan.project.clone(),
            state_dir: plan.state_dir.clone(),
            expected: robot_runtime::expected_services(&rc),
            lifecycle: Lifecycle::Provisioning,
            message: "starting ROS 2 sandbox (control -> bridge -> application)".into(),
        };
        RobotDriver::persist(&rec);
        self.records
            .lock()
            .await
            .insert(rec.id.clone(), rec.clone());
        self.publish(&rec).await;

        let me = self.clone();
        let timeout = self.cfg.up_timeout_s;
        tokio::spawn(async move {
            let backend = me.backend.clone();
            let res = tokio::task::spawn_blocking(move || backend.up(&plan, timeout)).await;
            let (l, msg) = match res {
                Ok(Ok(())) => (Lifecycle::Running, String::new()),
                Ok(Err(e)) => (Lifecycle::Failed, format!("{e:#}")),
                Err(e) => (Lifecycle::Failed, e.to_string()),
            };
            if let Some(r) = me.set_lifecycle(&rec.id, l, &msg).await {
                me.publish(&r).await;
            }
        });
        Ok(Response::new(CreateSandboxResponse {
            runtime_identity: String::new(),
        }))
    }

    async fn stop_sandbox(
        &self,
        r: Request<StopSandboxRequest>,
    ) -> Result<Response<StopSandboxResponse>, Status> {
        let id = r.into_inner().sandbox_id;
        let rec = self
            .records
            .lock()
            .await
            .get(&id)
            .cloned()
            .ok_or_else(|| Status::not_found(id.clone()))?;
        let backend = self.backend.clone();
        let (p, f) = (rec.project.clone(), rec.compose_file());
        tokio::task::spawn_blocking(move || backend.stop(&p, &f))
            .await
            .map_err(|e| Status::internal(e.to_string()))?
            .map_err(st)?;
        if let Some(r) = self.set_lifecycle(&id, Lifecycle::Stopped, "").await {
            self.publish(&r).await;
        }
        Ok(Response::new(StopSandboxResponse {}))
    }

    async fn start_sandbox(
        &self,
        r: Request<StartSandboxRequest>,
    ) -> Result<Response<StartSandboxResponse>, Status> {
        let id = r.into_inner().sandbox_id;
        let rec = self
            .records
            .lock()
            .await
            .get(&id)
            .cloned()
            .ok_or_else(|| Status::not_found(id.clone()))?;
        let backend = self.backend.clone();
        let (p, f, t) = (
            rec.project.clone(),
            rec.compose_file(),
            self.cfg.up_timeout_s,
        );
        tokio::task::spawn_blocking(move || backend.start(&p, &f, t))
            .await
            .map_err(|e| Status::internal(e.to_string()))?
            .map_err(st)?;
        if let Some(r) = self.set_lifecycle(&id, Lifecycle::Running, "").await {
            self.publish(&r).await;
        }
        Ok(Response::new(StartSandboxResponse {
            runtime_identity: String::new(),
        }))
    }

    async fn suspend_sandbox(
        &self,
        _r: Request<SuspendSandboxRequest>,
    ) -> Result<Response<SuspendSandboxResponse>, Status> {
        Err(Status::unimplemented(
            "suspend/resume is not supported for robot sandboxes",
        ))
    }

    async fn delete_sandbox(
        &self,
        r: Request<DeleteSandboxRequest>,
    ) -> Result<Response<DeleteSandboxResponse>, Status> {
        let id = r.into_inner().sandbox_id;
        let rec = self.records.lock().await.get(&id).cloned();
        let Some(rec) = rec else {
            return Ok(Response::new(DeleteSandboxResponse { deleted: false }));
        };
        let backend = self.backend.clone();
        let (p, f) = (rec.project.clone(), rec.compose_file());
        tokio::task::spawn_blocking(move || backend.down(&p, &f))
            .await
            .map_err(|e| Status::internal(e.to_string()))?
            .map_err(st)?;
        self.records.lock().await.remove(&id);
        self.published.lock().await.remove(&id);
        let _ = std::fs::remove_dir_all(&rec.state_dir);
        let _ = self.events.send(WatchSandboxesEvent {
            payload: Some(watch_sandboxes_event::Payload::Deleted(
                WatchSandboxesDeletedEvent { sandbox_id: id },
            )),
        });
        Ok(Response::new(DeleteSandboxResponse { deleted: true }))
    }

    type WatchSandboxesStream = WatchStream;

    async fn watch_sandboxes(
        &self,
        _r: Request<WatchSandboxesRequest>,
    ) -> Result<Response<Self::WatchSandboxesStream>, Status> {
        let mut rx = self.events.subscribe();
        let recs: Vec<Record> = self.records.lock().await.values().cloned().collect();
        let mut initial = Vec::new();
        for r in recs {
            initial.push(WatchSandboxesEvent {
                payload: Some(watch_sandboxes_event::Payload::Sandbox(
                    WatchSandboxesSandboxEvent {
                        sandbox: Some(self.snapshot(&r).await),
                    },
                )),
            });
        }
        let stream = async_stream(initial, move || {
            let fut = async move {
                loop {
                    match rx.recv().await {
                        Ok(ev) => return Some((ev, rx)),
                        Err(broadcast::error::RecvError::Lagged(_)) => continue,
                        Err(broadcast::error::RecvError::Closed) => return None,
                    }
                }
            };
            fut
        });
        Ok(Response::new(Box::pin(stream)))
    }

    async fn ensure_workspace(
        &self,
        _r: Request<EnsureWorkspaceRequest>,
    ) -> Result<Response<EnsureWorkspaceResponse>, Status> {
        Err(Status::unimplemented(
            "workspaces are not used by the robot driver",
        ))
    }

    async fn delete_workspace(
        &self,
        _r: Request<DeleteWorkspaceRequest>,
    ) -> Result<Response<DeleteWorkspaceResponse>, Status> {
        Err(Status::unimplemented(
            "workspaces are not used by the robot driver",
        ))
    }
}

/// Initial snapshots followed by broadcast events.
fn async_stream<F, Fut>(
    initial: Vec<WatchSandboxesEvent>,
    first: F,
) -> impl Stream<Item = Result<WatchSandboxesEvent, Status>> + Send
where
    F: FnOnce() -> Fut + Send + 'static,
    Fut: std::future::Future<
            Output = Option<(
                WatchSandboxesEvent,
                broadcast::Receiver<WatchSandboxesEvent>,
            )>,
        > + Send
        + 'static,
{
    let (tx, rx) = tokio::sync::mpsc::channel(64);
    tokio::spawn(async move {
        for ev in initial {
            if tx.send(Ok(ev)).await.is_err() {
                return;
            }
        }
        let Some((ev, mut brx)) = first().await else {
            return;
        };
        if tx.send(Ok(ev)).await.is_err() {
            return;
        }
        loop {
            match brx.recv().await {
                Ok(ev) => {
                    if tx.send(Ok(ev)).await.is_err() {
                        return;
                    }
                }
                Err(broadcast::error::RecvError::Lagged(_)) => continue,
                Err(broadcast::error::RecvError::Closed) => return,
            }
        }
    });
    tokio_stream::wrappers::ReceiverStream::new(rx)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn admission_policy_matches_gateway_default_serialization() {
        let c = DriverConfig {
            state_dir: "/tmp".into(),
            allow_driver_config: false,
            robots: BTreeMap::new(),
            default_robot: "x".into(),
            up_timeout_s: 1,
        };
        // Exactly serde_json::to_string(&DriverAdmissionConfig::default()) of the gateway.
        assert_eq!(
            c.admission_policy(),
            r#"v1:{"allow_driver_config":false,"resource_admission":{"enabled":true,"required_labels":{"openshell.ai/sandbox-attachable":"true","openshell.ai/sandbox-attachable-workspace":"${workspace}"}}}"#
        );
    }

    #[test]
    fn quantities() {
        assert_eq!(parse_cpu("500m"), Some(0.5));
        assert_eq!(parse_cpu("2"), Some(2.0));
        assert_eq!(parse_mem("1Gi").as_deref(), Some("1g"));
        assert_eq!(parse_mem("512Mi").as_deref(), Some("512m"));
        assert_eq!(parse_mem(""), None);
        assert_eq!(sanitize("Abc_123/x"), "abc-123-x");
    }
}
