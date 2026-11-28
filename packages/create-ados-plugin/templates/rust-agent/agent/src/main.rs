//! The plugin binary. The plugin host execs it under systemd and hands it the
//! per-plugin socket and capability token; `run_plugin` drives the lifecycle
//! until SIGTERM/SIGINT.

use std::collections::BTreeMap;

use ados_sdk::{run_plugin, RunnerError};
use hello_agent::HelloPlugin;

async fn shutdown_signal() {
    use tokio::signal::unix::{signal, SignalKind};
    let mut term = signal(SignalKind::terminate()).expect("install SIGTERM handler");
    let mut int = signal(SignalKind::interrupt()).expect("install SIGINT handler");
    tokio::select! {
        _ = term.recv() => {}
        _ = int.recv() => {}
    }
}

#[tokio::main]
async fn main() {
    let static_config: BTreeMap<String, rmpv::Value> = BTreeMap::new();
    match run_plugin::<HelloPlugin, _>(env!("CARGO_PKG_VERSION"), static_config, shutdown_signal())
        .await
    {
        Ok(()) => {}
        Err(RunnerError::NoBridge) => {
            eprintln!("hello-agent: no plugin host socket/token; the agent plugin host launches this binary");
            std::process::exit(1);
        }
        Err(err) => {
            eprintln!("hello-agent: {err}");
            std::process::exit(1);
        }
    }
}
