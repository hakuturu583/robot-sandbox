//! `openshell-robot-driver`: OpenShell external compute driver serving the
//! `openshell.compute.v1.ComputeDriver` gRPC service on a Unix socket.
//!
//! Gateway configuration (operator):
//! ```toml
//! [openshell.gateway]
//! compute_driver = "robot"
//! [openshell.drivers.robot]
//! socket_path = "/run/openshell/robot.sock"
//! allow_driver_config = true   # must match `allow_driver_config` in driver.yaml
//! ```

use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use anyhow::{Context, Result};
use clap::Parser;
use robot_compute_driver::driver::{pb, ComposeBackend, DriverConfig, RobotDriver};
use tokio::net::UnixListener;
use tokio_stream::wrappers::UnixListenerStream;

#[derive(Parser)]
#[command(
    name = "openshell-robot-driver",
    version,
    about = "OpenShell compute driver for robot sandboxes"
)]
struct Args {
    /// Driver configuration (state_dir, registered robots).
    #[arg(long)]
    config: PathBuf,
    /// Unix socket to listen on (the gateway connects to it).
    #[arg(long, default_value = "/run/openshell/robot.sock")]
    socket: PathBuf,
    /// Status poll interval for WatchSandboxes.
    #[arg(long, default_value_t = 2.0)]
    poll_interval_s: f64,
}

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::from_default_env().add_directive("info".parse()?),
        )
        .init();
    let args = Args::parse();
    let cfg = DriverConfig::load(&args.config).context("loading driver config")?;
    let driver = RobotDriver::new(cfg, Arc::new(ComposeBackend))?;
    driver.spawn_poller(Duration::from_secs_f64(args.poll_interval_s));

    if let Some(dir) = args.socket.parent() {
        std::fs::create_dir_all(dir)?;
    }
    let _ = std::fs::remove_file(&args.socket);
    let listener = UnixListener::bind(&args.socket)?;
    {
        // Only the owner (the gateway runs as the same user, or is granted via group).
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&args.socket, std::fs::Permissions::from_mode(0o660))?;
    }
    tracing::info!(socket = %args.socket.display(), "robot compute driver listening");
    tonic::transport::Server::builder()
        .add_service(pb::compute::compute_driver_server::ComputeDriverServer::new(driver))
        .serve_with_incoming_shutdown(UnixListenerStream::new(listener), async {
            let _ = tokio::signal::ctrl_c().await;
        })
        .await?;
    let _ = std::fs::remove_file(&args.socket);
    Ok(())
}
