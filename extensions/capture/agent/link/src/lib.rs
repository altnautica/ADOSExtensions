//! Capture link: the Capture extension's main process on every profile.
//!
//! The host runs it as `capture-link com.altnautica.capture` and the
//! mode follows the node profile the host exports (`ADOS_NODE_PROFILE`):
//!
//! - **drone / visor**: the keyframe forwarder ([`forward`]), the shared
//!   capture state and the `status` telemetry ([`monitor`]), the session
//!   uploader ([`upload`]), the device HTTP API ([`api`]) and the MCP tools
//!   ([`tools`]).
//! - **ground-station**: the radio aux-lane relay ([`relay`]) and the ground
//!   HTTP API.
//! - any other profile: nothing to run; the link binds and publishes nothing
//!   and only waits for shutdown.

pub mod api;
pub mod calib_api;
pub mod capture_api;
pub mod control;
pub mod device_api;
pub mod forward;
pub mod jobs_api;
pub mod monitor;
pub mod placement;
pub mod power;
pub mod relay;
pub mod sessions;
pub mod sessions_api;
pub mod tools;
pub mod upload;

use std::sync::Arc;
use std::time::Duration;

use ados_mapping_protocol::paths;
#[cfg(unix)]
use ados_mapping_transport::serve_unix;
use ados_mapping_transport::BulkConfig;
use ados_sdk::{ClientError, Plugin, PluginContext};
use capture_service::{BUS_SOCKET, CONTROL_SOCKET, PLUGIN_ID};
use parking_lot::Mutex;
use tokio::sync::watch;
use tokio::task::JoinHandle;

use crate::api::DroneApi;
use crate::control::ControlClient;
use crate::forward::{ForwardStatus, Forwarder};
use crate::monitor::CaptureState;
use crate::power::PowerWatch;
use crate::relay::Relay;
use crate::upload::UploadManager;
use ados_mapping_transport::credentials::CredentialStore;
use ados_mapping_transport::host::Host;

/// The plugin config key that pins the compute node this extension pairs
/// with.
pub const PIN_KEY: &str = "capture.compute_node_addr";

/// How long `on_stop` waits for each task to wind down.
const STOP_GRACE: Duration = Duration::from_secs(5);

/// What the link does on this node.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Mode {
    Drone,
    GroundStation,
    /// A profile whose HTTP and state another process owns.
    Passive(String),
}

impl Mode {
    /// The mode for a node profile string.
    pub fn from_profile(profile: &str) -> Self {
        match profile {
            // A Visor runs the same capture service and forwards like a drone.
            "drone" | "visor" => Self::Drone,
            "ground-station" | "ground_station" => Self::GroundStation,
            other => Self::Passive(other.to_string()),
        }
    }
}

/// Sleep for `delay` unless shutdown is signalled first (or its sender is
/// gone). Returns `true` when the caller should stop.
pub(crate) async fn sleep_or_shutdown(
    shutdown: &mut watch::Receiver<bool>,
    delay: Duration,
) -> bool {
    tokio::select! {
        r = shutdown.changed() => r.is_err() || *shutdown.borrow(),
        _ = tokio::time::sleep(delay) => false,
    }
}

/// Resolve once shutdown is signalled (or its sender is gone).
#[cfg(unix)]
async fn stopped(mut shutdown: watch::Receiver<bool>) {
    let _ = shutdown.wait_for(|stop| *stop).await;
}

/// Resolve on SIGTERM or SIGINT.
#[cfg(unix)]
pub async fn shutdown_signal() {
    use tokio::signal::unix::{signal, SignalKind};
    let (Ok(mut term), Ok(mut int)) = (
        signal(SignalKind::terminate()),
        signal(SignalKind::interrupt()),
    ) else {
        let _ = tokio::signal::ctrl_c().await;
        return;
    };
    tokio::select! {
        _ = term.recv() => {}
        _ = int.recv() => {}
    }
}

/// Resolve on Ctrl-C (non-unix development hosts).
#[cfg(not(unix))]
pub async fn shutdown_signal() {
    let _ = tokio::signal::ctrl_c().await;
}

/// Bind the plugin's HTTP socket and serve `router` on it until shutdown.
#[cfg(unix)]
fn serve_http(
    router: axum::Router,
    shutdown: watch::Receiver<bool>,
) -> std::io::Result<JoinHandle<()>> {
    let path = paths::http_socket(PLUGIN_ID);
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    let listener = ados_sdk::http::bind(&path)?;
    tracing::info!(socket = %path.display(), "serving the Capture API");
    Ok(tokio::spawn(serve_unix(
        listener,
        router,
        stopped(shutdown),
    )))
}

/// The plugin's HTTP socket is a Unix socket: unavailable on this host.
#[cfg(not(unix))]
fn serve_http(
    _router: axum::Router,
    _shutdown: watch::Receiver<bool>,
) -> std::io::Result<JoinHandle<()>> {
    Err(std::io::Error::new(
        std::io::ErrorKind::Unsupported,
        "unix sockets are unavailable on this platform",
    ))
}

/// The plugin: starts the mode's tasks on `on_start`, stops them on `on_stop`.
pub struct LinkPlugin {
    stop: Option<watch::Sender<bool>>,
    tasks: Vec<JoinHandle<()>>,
}

impl LinkPlugin {
    fn start_drone(
        &mut self,
        ctx: &PluginContext,
        shutdown: watch::Receiver<bool>,
    ) -> std::io::Result<()> {
        let host: Arc<dyn Host> = Arc::new(ctx.clone());
        let credentials = CredentialStore::new(ctx.data_dir.as_deref(), PIN_KEY);
        let bus_socket = paths::ipc_dir(PLUGIN_ID).join(BUS_SOCKET);
        let forward = Arc::new(Mutex::new(ForwardStatus::default()));
        let capture = Arc::new(CaptureState::default());

        let control = ControlClient::new(paths::ipc_dir(PLUGIN_ID).join(CONTROL_SOCKET));
        let uploads = UploadManager::new(
            host.clone(),
            credentials.clone(),
            Arc::new(capture_service::storage::session_root),
            BulkConfig::default(),
        );
        let calib_root = ctx
            .data_dir
            .as_deref()
            .map(|d| d.join(capture_service::calib::CALIB_DIR))
            .or_else(capture_service::calib::default_root);
        let api = DroneApi {
            host: host.clone(),
            control: control.clone(),
            forward: forward.clone(),
            profile: ados_sdk::node_profile(),
            credentials: credentials.clone(),
            uploads: uploads.clone(),
            calib_root,
        };
        ctx.tools.serve(tools::handler(api.clone()));
        let router = api::drone_router(api);
        let power = PowerWatch::default();
        {
            let (host, power) = (host.clone(), power.clone());
            self.tasks.push(tokio::spawn(
                async move { power.subscribe(host.as_ref()).await },
            ));
        }
        self.tasks.push(tokio::spawn(placement::subscribe(
            host.clone(),
            uploads.placement(),
            shutdown.clone(),
        )));
        self.tasks
            .push(tokio::spawn(uploads.clone().run(shutdown.clone())));
        self.tasks.push(tokio::spawn(uploads.clone().run_auto(
            control,
            power,
            shutdown.clone(),
        )));
        self.tasks.push(serve_http(router, shutdown.clone())?);
        self.tasks.push(tokio::spawn(
            Forwarder {
                host: host.clone(),
                device_id: ctx.agent_id.clone(),
                credentials: credentials.clone(),
                bus_socket: bus_socket.clone(),
                status: forward.clone(),
            }
            .run(shutdown.clone()),
        ));
        self.tasks.push(tokio::spawn(monitor::run_bus_monitor(
            bus_socket,
            capture.clone(),
            shutdown.clone(),
        )));
        self.tasks.push(tokio::spawn(monitor::run_state_writer(
            host,
            capture,
            forward,
            Some(uploads),
            shutdown,
        )));
        Ok(())
    }

    fn start_ground(
        &mut self,
        ctx: &PluginContext,
        shutdown: watch::Receiver<bool>,
    ) -> std::io::Result<()> {
        let host: Arc<dyn Host> = Arc::new(ctx.clone());
        let credentials = CredentialStore::new(ctx.data_dir.as_deref(), PIN_KEY);
        let snapshot = relay::SharedSnapshot::default();
        let router = api::ground_router(snapshot.clone(), credentials.clone());
        self.tasks.push(serve_http(router, shutdown.clone())?);
        self.tasks.push(tokio::spawn(
            Relay {
                host,
                credentials,
                snapshot,
            }
            .run(shutdown),
        ));
        Ok(())
    }
}

#[async_trait::async_trait]
impl Plugin for LinkPlugin {
    fn new() -> Self {
        Self {
            stop: None,
            tasks: Vec::new(),
        }
    }

    async fn on_start(&mut self, ctx: &PluginContext) -> Result<(), ClientError> {
        let (stop, shutdown) = watch::channel(false);
        self.stop = Some(stop);
        match Mode::from_profile(&ados_sdk::node_profile()) {
            Mode::Drone => {
                tracing::info!("capture link: drone mode");
                self.start_drone(ctx, shutdown)?;
            }
            Mode::GroundStation => {
                tracing::info!("capture link: ground-station mode");
                self.start_ground(ctx, shutdown)?;
            }
            Mode::Passive(profile) => {
                tracing::info!(profile = %profile, "capture link: the node service serves this profile; waiting for shutdown");
            }
        }
        Ok(())
    }

    async fn on_stop(&mut self, _ctx: &PluginContext) -> Result<(), ClientError> {
        if let Some(stop) = self.stop.take() {
            let _ = stop.send(true);
        }
        for task in self.tasks.drain(..) {
            let abort = task.abort_handle();
            if tokio::time::timeout(STOP_GRACE, task).await.is_err() {
                abort.abort();
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_mode_follows_the_node_profile() {
        assert_eq!(Mode::from_profile("drone"), Mode::Drone);
        assert_eq!(Mode::from_profile("ground-station"), Mode::GroundStation);
        assert_eq!(
            Mode::from_profile("workstation"),
            Mode::Passive("workstation".into())
        );
        assert_eq!(
            Mode::from_profile("compute"),
            Mode::Passive("compute".into())
        );
    }
}
