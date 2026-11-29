//! `openshell-robot` CLI: validate / render / dora-gen / up / down / status.
//! Uses `docker compose` underneath; it is not a compose replacement.

use std::path::PathBuf;

use anyhow::Result;
use clap::{Parser, Subcommand};
use robot_config::RuntimeConfig;
use robot_runtime::{render, RenderOptions};

#[derive(Parser)]
#[command(name = "openshell-robot", version, about = "OpenShell Robot Runtime")]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Validate a runtime.yaml.
    Validate { config: PathBuf },
    /// Render compose + Dora files into a state directory.
    Render {
        config: PathBuf,
        #[arg(long, default_value = ".runtime")]
        state_dir: PathBuf,
    },
    /// Generate the robot-side Dora dataflow to stdout (for checked-in examples).
    DoraGen {
        config: PathBuf,
        #[arg(long, default_value = "robot")]
        side: String,
    },
    /// Render and start the robot sandbox (waits for health).
    Up {
        config: PathBuf,
        #[arg(long, default_value = ".runtime")]
        state_dir: PathBuf,
        #[arg(long, default_value_t = 300)]
        timeout: u32,
    },
    /// Stop and remove the robot sandbox (application first, control process last).
    Down {
        config: PathBuf,
        #[arg(long, default_value = ".runtime")]
        state_dir: PathBuf,
        #[arg(long, default_value_t = 20)]
        timeout: u32,
    },
    /// Show service states.
    Status {
        config: PathBuf,
        #[arg(long, default_value = ".runtime")]
        state_dir: PathBuf,
    },
}

fn plan(
    config: &std::path::Path,
    state_dir: &std::path::Path,
) -> Result<(RuntimeConfig, robot_runtime::Plan)> {
    let cfg = RuntimeConfig::load(config)?;
    let dir = state_dir.join(&cfg.name);
    std::fs::create_dir_all(&dir)?;
    let plan = render(
        &cfg,
        &RenderOptions {
            state_dir: dir,
            ..Default::default()
        },
    )?;
    Ok((cfg, plan))
}

fn main() -> Result<()> {
    match Cli::parse().cmd {
        Cmd::Validate { config } => {
            let cfg = RuntimeConfig::load(&config)?;
            println!("ok: {} ({:?} profile)", cfg.name, cfg.profile);
        }
        Cmd::Render { config, state_dir } => {
            let (_, p) = plan(&config, &state_dir)?;
            robot_runtime::write(&p)?;
            println!("{}", p.state_dir.display());
        }
        Cmd::DoraGen { config, side } => {
            let cfg = RuntimeConfig::load(&config)?;
            match side.as_str() {
                "robot" => print!("{}", dora_integration::robot_dataflow(&cfg)),
                "app" => print!("{}", dora_integration::app_dataflow(&cfg)),
                "policy" => println!(
                    "{}",
                    serde_json::to_string_pretty(&dora_integration::link_policy(&cfg))?
                ),
                other => anyhow::bail!("unknown side '{other}' (robot | app | policy)"),
            }
        }
        Cmd::Up {
            config,
            state_dir,
            timeout,
        } => {
            let (cfg, p) = plan(&config, &state_dir)?;
            robot_runtime::preflight(&cfg)?;
            robot_runtime::write(&p)?;
            robot_runtime::up(&p, timeout)?;
            println!("up: project {}", p.project);
        }
        Cmd::Down {
            config,
            state_dir,
            timeout,
        } => {
            let (_, p) = plan(&config, &state_dir)?;
            robot_runtime::down(&p.project, &p.compose_file(), timeout)?;
            println!("down: project {}", p.project);
        }
        Cmd::Status { config, state_dir } => {
            let (_, p) = plan(&config, &state_dir)?;
            for s in robot_runtime::status(&p.project, &p.compose_file())? {
                println!("{:16} {:10} {}", s.service, s.state, s.health);
            }
        }
    }
    Ok(())
}
