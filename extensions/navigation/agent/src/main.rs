//! Navigation plugin binary.
//!
//! The plugin host execs this binary directly under systemd and hands
//! it the per-plugin socket on the command line plus the capability
//! token + agent id through the unit environment. It builds the
//! [`NavigationPlugin`] lifecycle and drives it until SIGTERM/SIGINT.

use std::collections::BTreeMap;

use ados_sdk::{run_plugin, RunnerError};
use navigation::pipeline::NavigationPlugin;

/// Resolve when the host asks the process to stop.
#[cfg(unix)]
async fn shutdown_signal() {
    use tokio::signal::unix::{signal, SignalKind};
    let mut term = signal(SignalKind::terminate()).expect("install SIGTERM handler");
    let mut int = signal(SignalKind::interrupt()).expect("install SIGINT handler");
    tokio::select! {
        _ = term.recv() => {}
        _ = int.recv() => {}
    }
}

/// Resolve on Ctrl-C (non-unix development hosts).
#[cfg(not(unix))]
async fn shutdown_signal() {
    tokio::signal::ctrl_c()
        .await
        .expect("install Ctrl-C handler");
}

#[tokio::main]
async fn main() {
    // No static config ships with the binary. The per-drone config is
    // read live from the host's config store at start (see
    // `live_config`); a change restarts the process.
    let static_config: BTreeMap<String, rmpv::Value> = BTreeMap::new();

    match run_plugin::<NavigationPlugin, _>(
        env!("CARGO_PKG_VERSION"),
        static_config,
        shutdown_signal(),
    )
    .await
    {
        Ok(()) => {}
        // Running by hand (no host socket/token) lands here: report and
        // exit non-zero rather than panicking, so the binary is safe to
        // invoke while checking a build.
        Err(RunnerError::NoBridge) => {
            eprintln!(
                "navigation: no plugin host socket/token supplied; this binary \
                 is launched by the agent plugin host"
            );
            std::process::exit(1);
        }
        Err(err) => {
            eprintln!("navigation: {err}");
            std::process::exit(1);
        }
    }
}
