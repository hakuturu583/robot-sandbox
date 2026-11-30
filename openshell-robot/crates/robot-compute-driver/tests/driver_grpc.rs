//! gRPC-level tests of the robot compute driver over a Unix socket (fake container backend).

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use hyper_util::rt::TokioIo;
use robot_compute_driver::driver::pb::compute::compute_driver_client::ComputeDriverClient;
use robot_compute_driver::driver::pb::compute::compute_driver_server::ComputeDriverServer;
use robot_compute_driver::driver::pb::compute::*;
use robot_compute_driver::driver::{AppDriverConfig, Backend, DriverConfig, RobotDriver};
use robot_runtime::ServiceState;
use tokio::net::{UnixListener, UnixStream};
use tokio_stream::wrappers::UnixListenerStream;
use tokio_stream::StreamExt;
use tonic::transport::{Channel, Endpoint, Uri};

#[derive(Default)]
struct Fake {
    up: Mutex<HashMap<String, bool>>,
    calls: Mutex<Vec<String>>,
}

impl Backend for Fake {
    fn up(&self, plan: &robot_runtime::Plan, _t: u32) -> anyhow::Result<()> {
        self.calls
            .lock()
            .unwrap()
            .push(format!("up {}", plan.project));
        self.up.lock().unwrap().insert(plan.project.clone(), true);
        Ok(())
    }
    fn stop(&self, p: &str, _c: &Path) -> anyhow::Result<()> {
        self.calls.lock().unwrap().push(format!("stop {p}"));
        self.up.lock().unwrap().insert(p.into(), false);
        Ok(())
    }
    fn start(&self, p: &str, _c: &Path, _t: u32) -> anyhow::Result<()> {
        self.calls.lock().unwrap().push(format!("start {p}"));
        self.up.lock().unwrap().insert(p.into(), true);
        Ok(())
    }
    fn down(&self, p: &str, _c: &Path) -> anyhow::Result<()> {
        self.calls.lock().unwrap().push(format!("down {p}"));
        self.up.lock().unwrap().remove(p);
        Ok(())
    }
    fn status(&self, p: &str, _c: &Path) -> anyhow::Result<Vec<ServiceState>> {
        let running = *self.up.lock().unwrap().get(p).unwrap_or(&false);
        let s = |svc: &str, h: &str| ServiceState {
            service: svc.into(),
            state: if running {
                "running".into()
            } else {
                "exited".into()
            },
            health: h.into(),
        };
        Ok(vec![
            s("robot-control", "healthy"),
            s("robot-bridge", "healthy"),
            s("application", ""),
        ])
    }
}

fn example() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../../examples/openarm/openshell_openarm_example/config/runtime.yaml")
}

async fn start(dir: &Path, allow: bool) -> (ComputeDriverClient<Channel>, Arc<Fake>, PathBuf) {
    start_with(dir, allow, None).await
}

async fn start_with(
    dir: &Path,
    allow: bool,
    app_socket: Option<PathBuf>,
) -> (ComputeDriverClient<Channel>, Arc<Fake>, PathBuf) {
    let cfg = DriverConfig {
        state_dir: dir.join("state"),
        allow_driver_config: allow,
        robots: [("openarm".to_string(), example())].into_iter().collect(),
        default_robot: "openarm".into(),
        up_timeout_s: 10,
        application_driver: app_socket.map(|socket| AppDriverConfig { socket }),
    };
    let fake = Arc::new(Fake::default());
    let driver = RobotDriver::new(cfg, fake.clone()).unwrap();
    driver.spawn_poller(Duration::from_millis(100));
    let sock = dir.join("robot.sock");
    let listener = UnixListener::bind(&sock).unwrap();
    tokio::spawn(
        tonic::transport::Server::builder()
            .add_service(ComputeDriverServer::new(driver))
            .serve_with_incoming(UnixListenerStream::new(listener)),
    );
    let s2 = sock.clone();
    let ch = Endpoint::from_static("http://[::]:50051")
        .connect_with_connector(tower::service_fn(move |_: Uri| {
            let p = s2.clone();
            async move { Ok::<_, std::io::Error>(TokioIo::new(UnixStream::connect(p).await?)) }
        }))
        .await
        .unwrap();
    (ComputeDriverClient::new(ch), fake, dir.join("state"))
}

fn sandbox(id: &str, image: &str, driver_config: Option<prost_types::Struct>) -> DriverSandbox {
    DriverSandbox {
        id: id.into(),
        name: format!("name-{id}"),
        namespace: "default".into(),
        workspace: "ws1".into(),
        spec: Some(DriverSandboxSpec {
            environment: [
                ("FOO".to_string(), "bar".to_string()),
                ("OPENSHELL_SANDBOX_TOKEN".to_string(), "secret".to_string()),
            ]
            .into_iter()
            .collect(),
            template: Some(DriverSandboxTemplate {
                image: image.into(),
                driver_config,
                ..Default::default()
            }),
            sandbox_token: "secret".into(),
            ..Default::default()
        }),
        status: None,
    }
}

fn robot_cfg(fields: &[(&str, &str)]) -> prost_types::Struct {
    prost_types::Struct {
        fields: fields
            .iter()
            .map(|(k, v)| {
                (
                    k.to_string(),
                    prost_types::Value {
                        kind: Some(prost_types::value::Kind::StringValue(v.to_string())),
                    },
                )
            })
            .collect(),
    }
}

#[tokio::test]
async fn capabilities_satisfy_gateway_contract() {
    let d = tempfile::tempdir().unwrap();
    let (mut c, _, _) = start(d.path(), true).await;
    let caps = c
        .get_capabilities(GetCapabilitiesRequest::default())
        .await
        .unwrap()
        .into_inner();
    assert_eq!(caps.driver_name, "robot");
    assert!(caps.driver_reports_runtime_readiness);
    let ext = caps.extension.unwrap();
    assert_eq!(ext.protocol_version.unwrap().major, 1);
    assert!(ext
        .supported_capabilities
        .contains(&"openshell.compute.contract".to_string()));
    assert!(ext
        .required_capabilities
        .iter()
        .all(|c| c.starts_with("openshell.compute.")));
    assert!(caps
        .resource_admission_policy
        .starts_with("v1:{\"allow_driver_config\":true,"));
}

#[tokio::test]
async fn validate_rejects_unknown_robot_and_fields() {
    let d = tempfile::tempdir().unwrap();
    let (mut c, _, _) = start(d.path(), true).await;
    let ok = c
        .validate_sandbox_create(ValidateSandboxCreateRequest {
            sandbox: Some(sandbox(
                "a",
                "my/agent:1",
                Some(robot_cfg(&[("robot", "openarm")])),
            )),
        })
        .await;
    assert!(ok.is_ok(), "{ok:?}");
    for bad in [
        robot_cfg(&[("robot", "nope")]),
        robot_cfg(&[("devices", "/dev/ttyACM0")]),
    ] {
        let r = c
            .validate_sandbox_create(ValidateSandboxCreateRequest {
                sandbox: Some(sandbox("a", "my/agent:1", Some(bad))),
            })
            .await;
        assert_eq!(r.unwrap_err().code(), tonic::Code::InvalidArgument);
    }
}

#[tokio::test]
async fn caller_config_refused_when_disabled() {
    let d = tempfile::tempdir().unwrap();
    let (mut c, _, _) = start(d.path(), false).await;
    let r = c
        .validate_sandbox_create(ValidateSandboxCreateRequest {
            sandbox: Some(sandbox("a", "", Some(robot_cfg(&[("robot", "openarm")])))),
        })
        .await;
    assert!(r.is_err());
    let caps = c
        .get_capabilities(GetCapabilitiesRequest::default())
        .await
        .unwrap()
        .into_inner();
    assert!(caps
        .resource_admission_policy
        .contains("\"allow_driver_config\":false"));
}

#[tokio::test]
async fn create_watch_ready_then_delete() {
    let d = tempfile::tempdir().unwrap();
    let (mut c, fake, state) = start(d.path(), true).await;
    let mut watch = c
        .watch_sandboxes(WatchSandboxesRequest {})
        .await
        .unwrap()
        .into_inner();
    c.create_sandbox(CreateSandboxRequest {
        sandbox: Some(sandbox("sb-1", "my/agent:1", None)),
    })
    .await
    .unwrap();

    // Ready=True must eventually be streamed.
    let ready = tokio::time::timeout(Duration::from_secs(10), async {
        while let Some(ev) = watch.next().await {
            if let Some(watch_sandboxes_event::Payload::Sandbox(s)) = ev.unwrap().payload {
                let sb = s.sandbox.unwrap();
                let cond = &sb.status.unwrap().conditions[0];
                if cond.r#type == "Ready" && cond.status == "True" {
                    return sb.id;
                }
            }
        }
        String::new()
    })
    .await
    .unwrap();
    assert_eq!(ready, "sb-1");

    // The caller's image is the application; the robotics image is the operator's.
    let compose = std::fs::read_to_string(state.join("sb-1/compose.yaml")).unwrap();
    let y: serde_yaml::Value = serde_yaml::from_str(&compose).unwrap();
    assert_eq!(y["services"]["application"]["image"], "my/agent:1");
    assert_eq!(
        y["services"]["robot-control"]["image"],
        "ghcr.io/hakuturu583/robot-sandbox/openarm-robotics:jazzy"
    );
    assert_eq!(y["services"]["application"]["environment"]["FOO"], "bar");
    assert!(y["services"]["application"]["environment"]
        .get("OPENSHELL_SANDBOX_TOKEN")
        .is_none());
    assert_eq!(
        y["services"]["application"]["labels"]["openshell.ai/sandbox-id"],
        "sb-1"
    );

    let got = c
        .get_sandbox(GetSandboxRequest {
            sandbox_id: "sb-1".into(),
            name: String::new(),
        })
        .await
        .unwrap()
        .into_inner()
        .sandbox
        .unwrap();
    assert_eq!(
        got.status.unwrap().conditions[0].reason,
        "RobotSandboxReady"
    );
    assert_eq!(
        c.list_sandboxes(ListSandboxesRequest {})
            .await
            .unwrap()
            .into_inner()
            .sandboxes
            .len(),
        1
    );

    c.stop_sandbox(StopSandboxRequest {
        sandbox_id: "sb-1".into(),
        name: String::new(),
    })
    .await
    .unwrap();
    let got = c
        .get_sandbox(GetSandboxRequest {
            sandbox_id: "sb-1".into(),
            name: String::new(),
        })
        .await
        .unwrap()
        .into_inner()
        .sandbox
        .unwrap();
    assert_eq!(got.status.unwrap().conditions[0].status, "False");

    let del = c
        .delete_sandbox(DeleteSandboxRequest {
            sandbox_id: "sb-1".into(),
            name: String::new(),
        })
        .await
        .unwrap()
        .into_inner();
    assert!(del.deleted);
    assert!(c
        .list_sandboxes(ListSandboxesRequest {})
        .await
        .unwrap()
        .into_inner()
        .sandboxes
        .is_empty());
    let nf = c
        .get_sandbox(GetSandboxRequest {
            sandbox_id: "sb-1".into(),
            name: String::new(),
        })
        .await;
    assert_eq!(nf.unwrap_err().code(), tonic::Code::NotFound);
    let calls = fake.calls.lock().unwrap().clone();
    assert!(calls.iter().any(|c| c.starts_with("up osr-sb-1")));
    assert!(calls.iter().any(|c| c.starts_with("down osr-sb-1")));

    // Duplicate create is AlreadyExists while the sandbox exists.
    c.create_sandbox(CreateSandboxRequest {
        sandbox: Some(sandbox("sb-2", "", None)),
    })
    .await
    .unwrap();
    let dup = c
        .create_sandbox(CreateSandboxRequest {
            sandbox: Some(sandbox("sb-2", "", None)),
        })
        .await;
    assert_eq!(dup.unwrap_err().code(), tonic::Code::AlreadyExists);
}

#[tokio::test]
async fn unimplemented_optional_rpcs() {
    let d = tempfile::tempdir().unwrap();
    let (mut c, _, _) = start(d.path(), true).await;
    let r = c
        .ensure_workspace(EnsureWorkspaceRequest {
            workspace: "w".into(),
        })
        .await;
    assert_eq!(r.unwrap_err().code(), tonic::Code::Unimplemented);
}

// ------------------------------------------------------------------ application delegation

/// Stand-in for OpenShell's docker compute driver: records what it is asked to do.
#[derive(Default, Clone)]
struct FakeAppDriver {
    created: Arc<Mutex<Vec<DriverSandbox>>>,
    calls: Arc<Mutex<Vec<String>>>,
    backend_calls: Arc<Mutex<Option<Arc<Fake>>>>,
}

type Stream = std::pin::Pin<
    Box<dyn tokio_stream::Stream<Item = Result<WatchSandboxesEvent, tonic::Status>> + Send>,
>;

#[tonic::async_trait]
impl compute_driver_server::ComputeDriver for FakeAppDriver {
    async fn get_capabilities(
        &self,
        _r: tonic::Request<GetCapabilitiesRequest>,
    ) -> Result<tonic::Response<GetCapabilitiesResponse>, tonic::Status> {
        Ok(tonic::Response::new(Default::default()))
    }
    async fn authenticate_sandbox(
        &self,
        _r: tonic::Request<AuthenticateSandboxRequest>,
    ) -> Result<tonic::Response<AuthenticateSandboxResponse>, tonic::Status> {
        Err(tonic::Status::unimplemented("x"))
    }
    async fn validate_sandbox_create(
        &self,
        _r: tonic::Request<ValidateSandboxCreateRequest>,
    ) -> Result<tonic::Response<ValidateSandboxCreateResponse>, tonic::Status> {
        self.calls.lock().unwrap().push("validate".into());
        Ok(tonic::Response::new(ValidateSandboxCreateResponse {}))
    }
    async fn get_sandbox(
        &self,
        r: tonic::Request<GetSandboxRequest>,
    ) -> Result<tonic::Response<GetSandboxResponse>, tonic::Status> {
        let id = r.into_inner().sandbox_id;
        let created = self.created.lock().unwrap().iter().any(|s| s.id == id);
        if !created {
            return Err(tonic::Status::not_found(id));
        }
        Ok(tonic::Response::new(GetSandboxResponse {
            sandbox: Some(DriverSandbox {
                id,
                status: Some(DriverSandboxStatus {
                    instance_id: "docker-app".into(),
                    conditions: vec![DriverCondition {
                        r#type: "Ready".into(),
                        status: "True".into(),
                        reason: "DependenciesReady".into(),
                        message: "app container running".into(),
                        transition_time: None,
                    }],
                    ..Default::default()
                }),
                ..Default::default()
            }),
        }))
    }
    async fn list_sandboxes(
        &self,
        _r: tonic::Request<ListSandboxesRequest>,
    ) -> Result<tonic::Response<ListSandboxesResponse>, tonic::Status> {
        Ok(tonic::Response::new(Default::default()))
    }
    async fn create_sandbox(
        &self,
        r: tonic::Request<CreateSandboxRequest>,
    ) -> Result<tonic::Response<CreateSandboxResponse>, tonic::Status> {
        // Record what the trusted side had done when the application was created.
        let trusted = self
            .backend_calls
            .lock()
            .unwrap()
            .as_ref()
            .map(|f| f.calls.lock().unwrap().clone())
            .unwrap_or_default();
        self.calls
            .lock()
            .unwrap()
            .push(format!("create after {trusted:?}"));
        self.created
            .lock()
            .unwrap()
            .push(r.into_inner().sandbox.unwrap());
        Ok(tonic::Response::new(Default::default()))
    }
    async fn stop_sandbox(
        &self,
        _r: tonic::Request<StopSandboxRequest>,
    ) -> Result<tonic::Response<StopSandboxResponse>, tonic::Status> {
        self.calls.lock().unwrap().push("stop".into());
        Ok(tonic::Response::new(StopSandboxResponse {}))
    }
    async fn start_sandbox(
        &self,
        _r: tonic::Request<StartSandboxRequest>,
    ) -> Result<tonic::Response<StartSandboxResponse>, tonic::Status> {
        self.calls.lock().unwrap().push("start".into());
        Ok(tonic::Response::new(Default::default()))
    }
    async fn suspend_sandbox(
        &self,
        _r: tonic::Request<SuspendSandboxRequest>,
    ) -> Result<tonic::Response<SuspendSandboxResponse>, tonic::Status> {
        Err(tonic::Status::unimplemented("x"))
    }
    async fn delete_sandbox(
        &self,
        r: tonic::Request<DeleteSandboxRequest>,
    ) -> Result<tonic::Response<DeleteSandboxResponse>, tonic::Status> {
        let id = r.into_inner().sandbox_id;
        let trusted = self
            .backend_calls
            .lock()
            .unwrap()
            .as_ref()
            .map(|f| f.calls.lock().unwrap().clone())
            .unwrap_or_default();
        self.calls
            .lock()
            .unwrap()
            .push(format!("delete before {trusted:?}"));
        self.created.lock().unwrap().retain(|s| s.id != id);
        Ok(tonic::Response::new(DeleteSandboxResponse {
            deleted: true,
        }))
    }
    type WatchSandboxesStream = Stream;
    async fn watch_sandboxes(
        &self,
        _r: tonic::Request<WatchSandboxesRequest>,
    ) -> Result<tonic::Response<Stream>, tonic::Status> {
        Err(tonic::Status::unimplemented("x"))
    }
    async fn ensure_workspace(
        &self,
        _r: tonic::Request<EnsureWorkspaceRequest>,
    ) -> Result<tonic::Response<EnsureWorkspaceResponse>, tonic::Status> {
        Err(tonic::Status::unimplemented("x"))
    }
    async fn delete_workspace(
        &self,
        _r: tonic::Request<DeleteWorkspaceRequest>,
    ) -> Result<tonic::Response<DeleteWorkspaceResponse>, tonic::Status> {
        Err(tonic::Status::unimplemented("x"))
    }
}

fn mounts(sb: &DriverSandbox) -> Vec<(String, String, bool)> {
    use prost_types::value::Kind;
    let dc = sb
        .spec
        .as_ref()
        .unwrap()
        .template
        .as_ref()
        .unwrap()
        .driver_config
        .as_ref()
        .unwrap();
    let Some(Kind::ListValue(list)) = &dc.fields["mounts"].kind else {
        panic!("mounts missing")
    };
    list.values
        .iter()
        .map(|v| {
            let Some(Kind::StructValue(m)) = &v.kind else {
                panic!()
            };
            let s = |k: &str| match &m.fields[k].kind {
                Some(Kind::StringValue(x)) => x.clone(),
                _ => panic!(),
            };
            let ro = matches!(m.fields["read_only"].kind, Some(Kind::BoolValue(true)));
            (s("source"), s("target"), !ro)
        })
        .collect()
}

#[tokio::test]
async fn application_is_delegated_to_the_docker_driver() {
    let dir = tempfile::tempdir().unwrap();
    let app_sock = dir.path().join("docker.sock");
    let fake_app = FakeAppDriver::default();
    let listener = UnixListener::bind(&app_sock).unwrap();
    tokio::spawn(
        tonic::transport::Server::builder()
            .add_service(compute_driver_server::ComputeDriverServer::new(
                fake_app.clone(),
            ))
            .serve_with_incoming(UnixListenerStream::new(listener)),
    );
    let (mut c, fake, state) = start_with(dir.path(), true, Some(app_sock)).await;
    *fake_app.backend_calls.lock().unwrap() = Some(fake.clone());

    // The gateway must also wait for the supervisor session and its configuration report.
    let caps = c
        .get_capabilities(GetCapabilitiesRequest::default())
        .await
        .unwrap()
        .into_inner();
    assert!(!caps.driver_reports_runtime_readiness);

    let sb = sandbox("d1", "", Some(robot_cfg(&[("robot", "openarm")])));
    c.validate_sandbox_create(ValidateSandboxCreateRequest {
        sandbox: Some(sb.clone()),
    })
    .await
    .unwrap();
    c.create_sandbox(CreateSandboxRequest {
        sandbox: Some(sb.clone()),
    })
    .await
    .unwrap();
    let mut ready = None;
    for _ in 0..100 {
        tokio::time::sleep(Duration::from_millis(50)).await;
        let got = c
            .get_sandbox(GetSandboxRequest {
                sandbox_id: "d1".into(),
                ..Default::default()
            })
            .await
            .unwrap()
            .into_inner()
            .sandbox
            .unwrap();
        let cond = got.status.as_ref().unwrap().conditions[0].clone();
        if cond.status == "True" {
            ready = Some(got);
            break;
        }
    }
    // Status comes from the application driver once the trusted side is healthy.
    let ready = ready.expect("delegated sandbox never became Ready");
    assert_eq!(ready.status.as_ref().unwrap().instance_id, "docker-app");
    assert_eq!(ready.name, "name-d1");

    let calls = fake_app.calls.lock().unwrap().clone();
    assert_eq!(calls[0], "validate");
    // The application is created only after the trusted side is up.
    assert!(
        calls[1].starts_with("create after [\"up osr-d1\"]"),
        "{calls:?}"
    );

    let created = fake_app.created.lock().unwrap()[0].clone();
    let spec = created.spec.as_ref().unwrap();
    let tmpl = spec.template.as_ref().unwrap();
    // Registered application image and dataflow command; the gateway's launch inputs
    // (token, environment) are passed through for the supervisor.
    assert_eq!(
        tmpl.image,
        "ghcr.io/hakuturu583/robot-sandbox/openarm-application:latest"
    );
    assert!(spec.command.join(" ").contains("dora run"));
    assert_eq!(spec.sandbox_token, "secret");
    assert_eq!(
        tmpl.environment.get("RSB_SCENARIO").map(String::as_str),
        Some("demo")
    );
    let m = mounts(&created);
    let dir_d1 = state.join("osr-d1".trim_start_matches("osr-"));
    assert!(m.contains(&(
        dir_d1.join("link").display().to_string(),
        "/run/rsb-link".into(),
        true
    )));
    assert!(
        m.iter().filter(|x| x.2).count() == 1,
        "only the link directory is writable"
    );
    // Compose for the trusted side has no application service.
    let compose = std::fs::read_to_string(dir_d1.join("compose.yaml")).unwrap();
    assert!(!compose.contains("application:"));

    c.delete_sandbox(DeleteSandboxRequest {
        sandbox_id: "d1".into(),
        ..Default::default()
    })
    .await
    .unwrap();
    let calls = fake_app.calls.lock().unwrap().clone();
    // Application first, then the trusted side (safe stop by the control process).
    assert!(
        calls
            .last()
            .unwrap()
            .starts_with("delete before [\"up osr-d1\"]"),
        "{calls:?}"
    );
    assert!(fake
        .calls
        .lock()
        .unwrap()
        .contains(&"down osr-d1".to_string()));
}
