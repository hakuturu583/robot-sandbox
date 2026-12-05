//! OpenShell Robot Runtime configuration (`runtime.yaml`).
//!
//! This is the runtime's *own* declarative format (it does not mirror OpenShell or Dora
//! configuration). Safety algorithm parameters are intentionally NOT part of it: they
//! live in the standard ros2_control Controller Manager YAML referenced by the robot's
//! launch files. The runtime only checks that a safety controller is required.

use std::collections::BTreeMap;
use std::path::Path;

use serde::{Deserialize, Serialize};

pub const SUPPORTED_VERSION: u32 = 1;

#[derive(Debug, thiserror::Error)]
pub enum ConfigError {
    #[error("cannot read {0}: {1}")]
    Io(String, std::io::Error),
    #[error("invalid YAML: {0}")]
    Yaml(#[from] serde_yaml::Error),
    #[error("invalid configuration:\n  - {}", .0.join("\n  - "))]
    Invalid(Vec<String>),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Profile {
    Development,
    Production,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RuntimeConfig {
    pub version: u32,
    /// Name of the robot runtime instance (used for container/project names).
    #[serde(default = "default_name")]
    pub name: String,
    pub profile: Profile,
    pub application: Application,
    pub robotics: Robotics,
    pub transport: Transport,
    pub safety: Safety,
    #[serde(default)]
    pub profiles: Profiles,
}

fn default_name() -> String {
    "robot".to_string()
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum AppRuntime {
    /// Managed by OpenShell (compute driver). Same container hardening as `docker`.
    #[default]
    Openshell,
    /// Plain hardened container (tests / development without a gateway).
    Docker,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum AppNetwork {
    /// Outbound network (e.g. LLM APIs). Egress policy is OpenShell's job.
    #[default]
    Egress,
    /// No network at all (only the Dora link socket).
    None,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Resources {
    /// CPU quota, e.g. 2.0
    pub cpus: Option<f64>,
    /// Memory limit, e.g. "4g"
    pub memory: Option<String>,
    /// CPU affinity, e.g. "2-3"
    pub cpuset: Option<String>,
    pub pids_limit: Option<i64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Application {
    pub image: String,
    #[serde(default)]
    pub runtime: AppRuntime,
    #[serde(default)]
    pub gpu: bool,
    /// Must be false: the application never gets hardware access.
    #[serde(default)]
    pub hardware_access: bool,
    /// Must be false: the application never joins the ROS 2 network.
    #[serde(default)]
    pub ros2_access: bool,
    #[serde(default)]
    pub network: AppNetwork,
    #[serde(default)]
    pub command: Vec<String>,
    #[serde(default)]
    pub environment: BTreeMap<String, String>,
    /// Names of host environment variables passed through to the application container
    /// (e.g. ANTHROPIC_API_KEY). Values are taken from the environment of `up` and are
    /// never written into generated files.
    #[serde(default)]
    pub secret_env: Vec<String>,
    #[serde(default)]
    pub resources: Resources,
    /// Extra bind mounts "host:container[:ro]" (development only, e.g. results dir).
    #[serde(default)]
    pub volumes: Vec<String>,
    /// Absolute path of the Dora link client executable inside the application image.
    #[serde(default = "default_link_client")]
    pub link_client: String,
    /// Path of the application's Dora node inside the image.
    #[serde(default = "default_app_node")]
    pub node: String,
    #[serde(default = "default_app_shm")]
    pub shm_size: String,
}

fn default_link_client() -> String {
    "/opt/conda/bin/rsb-link-client".to_string()
}

fn default_app_node() -> String {
    "/opt/rsb/app/agent.py".to_string()
}

fn default_app_shm() -> String {
    "256m".to_string()
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LaunchFile {
    pub package: String,
    pub file: String,
    #[serde(default)]
    pub arguments: BTreeMap<String, String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Ros2 {
    #[serde(default)]
    pub domain_id: u32,
    #[serde(default)]
    pub external_dds: bool,
    #[serde(default = "default_rmw")]
    pub rmw: String,
    /// The trusted side runs on simulation time (/clock, e.g. a MuJoCo simulator). The
    /// command adapter then follows /clock for its staleness check.
    #[serde(default)]
    pub use_sim_time: bool,
}

fn default_rmw() -> String {
    "rmw_fastrtps_cpp".to_string()
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Control {
    /// Launch file of the trusted control process (controller_manager + safety + hardware).
    pub launch: LaunchFile,
    /// Controllers that must be active before anything else is started.
    #[serde(default = "default_required_controllers")]
    pub required_controllers: Vec<String>,
    /// Physical devices given ONLY to the trusted control process (e.g. /dev/ttyACM0).
    #[serde(default)]
    pub devices: Vec<String>,
    /// NVIDIA GPU for the trusted control process (all GPUs, incl. graphics / EGL), e.g.
    /// a simulator rendering its cameras headless. Not needed for real hardware.
    #[serde(default)]
    pub gpu: bool,
    #[serde(default)]
    pub resources: Resources,
    /// Grace period for the safe stop on shutdown.
    #[serde(default = "default_stop_grace")]
    pub stop_grace_period_s: u32,
}

fn default_required_controllers() -> Vec<String> {
    vec!["safety_controller".to_string()]
}

fn default_stop_grace() -> u32 {
    10
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Agnocast {
    #[serde(default)]
    pub enabled: bool,
    #[serde(default = "default_private")]
    pub ipc_namespace: String,
    /// Path of libagnocast_heaphook.so inside the image (LD_PRELOAD).
    #[serde(default)]
    pub heaphook: Option<String>,
}

fn default_private() -> String {
    "private".to_string()
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Realtime {
    #[serde(default)]
    pub enabled: bool,
    #[serde(default = "default_rtprio")]
    pub rtprio: u32,
}

fn default_rtprio() -> u32 {
    90
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Robotics {
    pub image: String,
    pub ros2: Ros2,
    pub control: Control,
    /// Additional (untrusted w.r.t. hardware) ROS 2 nodes inside the ROS 2 Sandbox.
    #[serde(default)]
    pub launch: Vec<LaunchFile>,
    #[serde(default)]
    pub agnocast: Agnocast,
    #[serde(default)]
    pub realtime: Realtime,
    #[serde(default)]
    pub resources: Resources,
    /// Paths (inside the robotics image) of the Dora adapter nodes.
    #[serde(default)]
    pub dora_nodes: DoraNodes,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DoraNodes {
    pub observation: String,
    pub command: String,
    /// Absolute path of the link server executable (Dora 1.1 does not resolve bare names
    /// on a read-only root filesystem).
    #[serde(default = "default_link_server")]
    pub link_server: String,
    /// /dev/shm size of the ROS 2 Sandbox (DDS + Dora/zenoh shared memory).
    #[serde(default = "default_shm")]
    pub shm_size: String,
}

fn default_link_server() -> String {
    "/opt/conda/bin/rsb-link-server".to_string()
}

fn default_shm() -> String {
    "512m".to_string()
}

impl Default for DoraNodes {
    fn default() -> Self {
        let base = "/opt/rsb/ws/install/openshell_openarm_example/lib/openshell_openarm_example";
        Self {
            observation: format!("{base}/observation.py"),
            command: format!("{base}/command.py"),
            link_server: default_link_server(),
            shm_size: default_shm(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TransportType {
    Dora,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Topic {
    pub topic: String,
    #[serde(rename = "type")]
    pub msg_type: String,
    #[serde(default)]
    pub max_rate_hz: Option<f64>,
    #[serde(default)]
    pub max_bytes: Option<u64>,
    /// Commands only: joints the target controller expects. The trusted command adapter
    /// rejects messages naming other joints (as the controller would) with an ack.
    #[serde(default)]
    pub joints: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Link {
    #[serde(default = "default_frame")]
    pub max_frame_bytes: u64,
}

fn default_frame() -> u64 {
    4 * 1024 * 1024
}

impl Default for Link {
    fn default() -> Self {
        Self {
            max_frame_bytes: default_frame(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Transport {
    #[serde(rename = "type")]
    pub kind: TransportType,
    #[serde(default)]
    pub link: Link,
    #[serde(default)]
    pub observations: BTreeMap<String, Topic>,
    #[serde(default)]
    pub commands: BTreeMap<String, Topic>,
    #[serde(default)]
    pub feedback: Feedback,
}

/// Feedback to the application in addition to the configured observations.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Feedback {
    /// Per-message admission result of every command (observation id `command_ack`).
    #[serde(default = "default_true")]
    pub command_ack: bool,
}

fn default_true() -> bool {
    true
}

impl Default for Feedback {
    fn default() -> Self {
        Self { command_ack: true }
    }
}

/// Reserved observation id for command acknowledgements.
pub const COMMAND_ACK_ID: &str = "command_ack";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HardwareAccess {
    TrustedOnly,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Safety {
    pub required: bool,
    pub controller: String,
    pub hardware_access: HardwareAccess,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProfileRules {
    #[serde(default)]
    pub dynamic_nodes: bool,
    /// "optional" | "false" in the spec; `optional` == true here.
    #[serde(default, deserialize_with = "de_optional_bool")]
    pub external_ros2: bool,
}

fn de_optional_bool<'de, D: serde::Deserializer<'de>>(d: D) -> Result<bool, D::Error> {
    #[derive(Deserialize)]
    #[serde(untagged)]
    enum V {
        B(bool),
        S(String),
    }
    match V::deserialize(d)? {
        V::B(b) => Ok(b),
        V::S(s) if s == "optional" => Ok(true),
        V::S(s) => Err(serde::de::Error::custom(format!(
            "expected bool or 'optional', got '{s}'"
        ))),
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Profiles {
    pub development: ProfileRules,
    pub production: ProfileRules,
}

impl Default for Profiles {
    fn default() -> Self {
        Self {
            development: ProfileRules {
                dynamic_nodes: true,
                external_ros2: true,
            },
            production: ProfileRules {
                dynamic_nodes: false,
                external_ros2: false,
            },
        }
    }
}

/// Topics the application must never be able to command through the transport.
const FORBIDDEN_TOPIC_PREFIXES: &[&str] = &["/controller_manager", "/rosout", "/parameter_events"];

fn valid_ros_name(s: &str) -> bool {
    s.starts_with('/')
        && s.len() > 1
        && !s.contains("//")
        && !s.ends_with('/')
        && s.chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '/')
}

fn valid_ros_type(s: &str) -> bool {
    let p: Vec<&str> = s.split('/').collect();
    p.len() == 3
        && p[1] == "msg"
        && p.iter()
            .all(|x| !x.is_empty() && x.chars().all(|c| c.is_ascii_alphanumeric() || c == '_'))
}

fn valid_id(s: &str) -> bool {
    !s.is_empty() && s.len() <= 64 && s.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
}

impl RuntimeConfig {
    pub fn from_yaml(s: &str) -> Result<Self, ConfigError> {
        let cfg: RuntimeConfig = serde_yaml::from_str(s)?;
        cfg.validate()?;
        Ok(cfg)
    }

    pub fn load(path: &Path) -> Result<Self, ConfigError> {
        let s = std::fs::read_to_string(path)
            .map_err(|e| ConfigError::Io(path.display().to_string(), e))?;
        Self::from_yaml(&s)
    }

    pub fn rules(&self) -> &ProfileRules {
        match self.profile {
            Profile::Development => &self.profiles.development,
            Profile::Production => &self.profiles.production,
        }
    }

    /// Effective: external DDS is only possible if requested AND allowed by the profile.
    pub fn external_dds(&self) -> bool {
        self.robotics.ros2.external_dds && self.rules().external_ros2
    }

    pub fn validate(&self) -> Result<(), ConfigError> {
        let mut e = Vec::new();
        if self.version != SUPPORTED_VERSION {
            e.push(format!("version must be {SUPPORTED_VERSION}"));
        }
        if !valid_id(&self.name.replace('-', "_")) {
            e.push("name must be [A-Za-z0-9_-]{1,64}".into());
        }
        // --- isolation invariants (independent of the profile)
        if self.application.hardware_access {
            e.push("application.hardware_access must be false (hardware is trusted_only)".into());
        }
        if self.application.ros2_access {
            e.push("application.ros2_access must be false (use the Dora transport)".into());
        }
        for v in &self.application.volumes {
            if v.contains("docker.sock") || v.starts_with("/dev") || v.starts_with("/:") {
                e.push(format!("application.volumes: '{v}' is not allowed"));
            }
        }
        for v in &self.application.secret_env {
            let ok = !v.is_empty()
                && v.chars()
                    .all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == '_')
                && !v.starts_with(|c: char| c.is_ascii_digit());
            if !ok {
                e.push(format!(
                    "application.secret_env: '{v}' is not a valid variable name"
                ));
            }
            if self.application.environment.contains_key(v) {
                e.push(format!(
                    "application.secret_env: '{v}' is also set in environment"
                ));
            }
        }
        if self.application.image.trim().is_empty() || self.robotics.image.trim().is_empty() {
            e.push("application.image and robotics.image are required".into());
        }
        // --- safety
        if !self.safety.required {
            e.push("safety.required must be true".into());
        }
        if self.safety.controller.is_empty() {
            e.push("safety.controller is required".into());
        } else if !self
            .robotics
            .control
            .required_controllers
            .contains(&self.safety.controller)
        {
            e.push(format!(
                "robotics.control.required_controllers must contain the safety controller '{}'",
                self.safety.controller
            ));
        }
        for d in &self.robotics.control.devices {
            if !d.starts_with("/dev/") {
                e.push(format!(
                    "robotics.control.devices: '{d}' must be a /dev path"
                ));
            }
        }
        // --- agnocast
        if self.robotics.agnocast.ipc_namespace != "private" {
            e.push("robotics.agnocast.ipc_namespace must be 'private' (never shared with the application)".into());
        }
        // --- profile rules
        let rules = self.rules();
        if self.profile == Profile::Production {
            if self.robotics.ros2.external_dds {
                e.push("production: robotics.ros2.external_dds must be false".into());
            }
            if self.profiles.production.external_ros2 {
                e.push("production: profiles.production.external_ros2 must be false".into());
            }
            if self.profiles.production.dynamic_nodes {
                e.push("production: profiles.production.dynamic_nodes must be false".into());
            }
            if !self.application.volumes.is_empty() {
                e.push("production: application.volumes is not allowed".into());
            }
        }
        if self.robotics.ros2.external_dds && !rules.external_ros2 {
            e.push("robotics.ros2.external_dds is not allowed by the active profile".into());
        }
        if self.robotics.ros2.domain_id > 232 {
            e.push("robotics.ros2.domain_id must be <= 232".into());
        }
        // --- transport
        if self.transport.commands.is_empty() && self.transport.observations.is_empty() {
            e.push("transport: at least one observation or command is required".into());
        }
        let mut ids = std::collections::BTreeSet::new();
        for (kind, map) in [
            ("observations", &self.transport.observations),
            ("commands", &self.transport.commands),
        ] {
            for (id, t) in map {
                if !valid_id(id) {
                    e.push(format!(
                        "transport.{kind}.{id}: id must be [A-Za-z0-9_]{{1,64}}"
                    ));
                }
                if id == COMMAND_ACK_ID {
                    e.push(format!(
                        "transport.{kind}.{id}: '{COMMAND_ACK_ID}' is reserved"
                    ));
                }
                if !ids.insert(id.clone()) {
                    e.push(format!("transport: id '{id}' is used twice"));
                }
                if !valid_ros_name(&t.topic) {
                    e.push(format!(
                        "transport.{kind}.{id}: invalid topic '{}'",
                        t.topic
                    ));
                }
                if !valid_ros_type(&t.msg_type) {
                    e.push(format!(
                        "transport.{kind}.{id}: type must be pkg/msg/Type, got '{}'",
                        t.msg_type
                    ));
                }
                if let Some(r) = t.max_rate_hz {
                    if !(r > 0.0 && r <= 1000.0) {
                        e.push(format!(
                            "transport.{kind}.{id}: max_rate_hz must be in (0, 1000]"
                        ));
                    }
                }
            }
        }
        for (id, t) in &self.transport.commands {
            if FORBIDDEN_TOPIC_PREFIXES
                .iter()
                .any(|p| t.topic.starts_with(p))
            {
                e.push(format!(
                    "transport.commands.{id}: topic '{}' must not be exposed",
                    t.topic
                ));
            }
            if t.topic.contains(&format!("/{}/", self.safety.controller))
                || t.topic.starts_with(&format!("/{}", self.safety.controller))
            {
                e.push(format!(
                    "transport.commands.{id}: the safety controller's interfaces must not be exposed"
                ));
            }
        }
        if e.is_empty() {
            Ok(())
        } else {
            Err(ConfigError::Invalid(e))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    pub const EXAMPLE: &str =
        include_str!("../../../../examples/openarm/openshell_openarm_example/config/runtime.yaml");

    #[test]
    fn example_is_valid() {
        let c = RuntimeConfig::from_yaml(EXAMPLE).unwrap();
        assert_eq!(c.profile, Profile::Development);
        assert!(c.transport.commands.contains_key("right_arm_trajectory"));
        assert!(!c.external_dds());
    }

    fn modified(f: impl Fn(&mut RuntimeConfig)) -> Result<(), ConfigError> {
        let mut c: RuntimeConfig = serde_yaml::from_str(EXAMPLE).unwrap();
        f(&mut c);
        c.validate()
    }

    #[test]
    fn hardware_access_for_application_is_rejected() {
        assert!(modified(|c| c.application.hardware_access = true).is_err());
        assert!(modified(|c| c.application.ros2_access = true).is_err());
        assert!(modified(|c| c
            .application
            .volumes
            .push("/var/run/docker.sock:/var/run/docker.sock".into()))
        .is_err());
    }

    #[test]
    fn safety_cannot_be_disabled() {
        assert!(modified(|c| c.safety.required = false).is_err());
        assert!(modified(|c| c.robotics.control.required_controllers.clear()).is_err());
    }

    #[test]
    fn production_forbids_external_dds() {
        assert!(modified(|c| {
            c.profile = Profile::Production;
            c.robotics.ros2.external_dds = true;
        })
        .is_err());
        assert!(modified(|c| {
            c.profile = Profile::Production;
            c.application.volumes.clear();
        })
        .is_ok());
    }

    #[test]
    fn controller_manager_cannot_be_exposed() {
        let err = modified(|c| {
            c.transport.commands.insert(
                "evil".into(),
                Topic {
                    topic: "/controller_manager/switch_controller".into(),
                    msg_type: "std_msgs/msg/String".into(),
                    max_rate_hz: None,
                    max_bytes: None,
                    joints: vec![],
                },
            );
        });
        assert!(err.is_err());
        assert!(modified(|c| {
            c.transport
                .commands
                .get_mut("right_arm_trajectory")
                .unwrap()
                .topic = "/safety_controller/reference".into()
        })
        .is_err());
    }

    #[test]
    fn invalid_names_rejected() {
        assert!(modified(|c| c
            .transport
            .commands
            .get_mut("right_arm_trajectory")
            .unwrap()
            .msg_type = "JointTrajectory".into())
        .is_err());
        assert!(modified(|c| c
            .transport
            .observations
            .get_mut("joint_states")
            .unwrap()
            .topic = "joint states".into())
        .is_err());
        assert!(modified(|c| c.robotics.agnocast.ipc_namespace = "host".into()).is_err());
    }

    #[test]
    fn unknown_fields_rejected() {
        let s = EXAMPLE.replace("profile: development", "profile: development\nsurprise: 1");
        assert!(RuntimeConfig::from_yaml(&s).is_err());
    }
}
