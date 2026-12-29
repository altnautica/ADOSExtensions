//! Running `kiss_icp_live` as a supervised child.
//!
//! Before each run the interpreter is resolved: a fixed python, or the
//! environment [`super::setup`] provisions with uv (a no-op while it is
//! current). One run: bind the socket, spawn the child, accept its
//! connection, then write the queued scan frames into it while a task turns
//! the JSON lines it writes back into [`PoseTrack`] estimates. Scans queued
//! before the child connects are discarded. When the child exits (or its
//! socket closes), or provisioning fails, the track is reset and marked lost,
//! and the next attempt starts after a backoff that doubles from
//! [`MIN_BACKOFF`] to [`MAX_BACKOFF`] and returns to the minimum after a run
//! of at least [`HEALTHY_RUN`].
//!
//! Every run works in a new world frame, as does a run told to start over
//! ([`super::world`]): each scan is sent with the number of the world it
//! belongs to.

use std::path::{Path, PathBuf};
use std::process::ExitStatus;
#[cfg(unix)]
use std::process::Stdio;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use ados_mapping_protocol::capture::VioHealth;
#[cfg(unix)]
use tokio::io::{AsyncBufReadExt, AsyncRead, AsyncWriteExt, BufReader};
#[cfg(unix)]
use tokio::net::unix::OwnedWriteHalf;
#[cfg(unix)]
use tokio::net::UnixListener;
#[cfg(unix)]
use tokio::process::Command;
use tokio::sync::mpsc;

use super::setup::{ensure_env, SetupError};
#[cfg(unix)]
use super::wire::set_world;
#[cfg(unix)]
use super::world::WorldPoses;
use super::{Launcher, LidarCounters};
use ados_mapping_pose::fc_ekf::FcEkfPose;
use ados_mapping_pose::{PoseQuality, PoseTrack};

pub const MIN_BACKOFF: Duration = Duration::from_secs(1);
pub const MAX_BACKOFF: Duration = Duration::from_secs(30);
pub const HEALTHY_RUN: Duration = Duration::from_secs(60);

/// How long the result reader may keep draining after the child exits.
#[cfg(unix)]
const DRAIN: Duration = Duration::from_secs(1);

/// The child's launch and the extrinsics its output is mapped with.
#[derive(Debug, Clone)]
pub struct ChildSpec {
    pub launcher: Launcher,
    /// Where a uv launcher provisions the environment.
    pub env_dir: PathBuf,
    /// The project directory; the child's cwd.
    pub cwd: PathBuf,
    pub socket: PathBuf,
    pub config: PathBuf,
    /// Row-major `T_body_lidar`.
    pub t_body_lidar: [f64; 16],
}

impl ChildSpec {
    /// The interpreter that runs `-m kiss_icp_live`.
    pub async fn interpreter(&self) -> Result<PathBuf, SetupError> {
        match &self.launcher {
            Launcher::Python(py) => Ok(py.clone()),
            Launcher::Uv(uv) => ensure_env(uv, &self.cwd, &self.env_dir).await,
        }
    }
}

/// The poses of a run that ended say nothing any more; the world they were in
/// stays named until the next one has a pose.
fn mark_down(track: &PoseTrack) {
    track.reset();
    track.set_quality(PoseQuality {
        map_restarts: track.quality().map_restarts,
        ..PoseQuality::default()
    });
    track.set_health(VioHealth::Lost);
}

/// Restart the child forever; ends only when the owning task is aborted.
pub async fn supervise(
    spec: ChildSpec,
    mut rx: mpsc::Receiver<Vec<u8>>,
    track: Arc<PoseTrack>,
    counters: Arc<LidarCounters>,
    fc: FcEkfPose,
) {
    let mut backoff = MIN_BACKOFF;
    // The world scans are sent in.
    let world = Arc::new(AtomicU32::new(0));
    mark_down(&track);
    loop {
        let python = match spec.interpreter().await {
            Ok(p) => p,
            Err(e) => {
                tracing::warn!(error = %e, "kiss_icp_live environment setup failed");
                counters.setup_failures.fetch_add(1, Ordering::Relaxed);
                idle(&mut rx, backoff).await;
                backoff = (backoff * 2).min(MAX_BACKOFF);
                continue;
            }
        };
        let started = Instant::now();
        match run_once(&spec, &python, &mut rx, &track, &world, &fc).await {
            Ok(status) => tracing::warn!(%status, "kiss_icp_live exited"),
            Err(e) => tracing::warn!(error = %e, "kiss_icp_live failed"),
        }
        mark_down(&track);
        world.fetch_add(1, Ordering::AcqRel);
        counters.restarts.fetch_add(1, Ordering::Relaxed);
        if started.elapsed() >= HEALTHY_RUN {
            backoff = MIN_BACKOFF;
        }
        idle(&mut rx, backoff).await;
        backoff = (backoff * 2).min(MAX_BACKOFF);
    }
}

/// Wait out `backoff`, discarding the scans that arrive meanwhile (they would
/// be stale by the time a child reads them).
async fn idle(rx: &mut mpsc::Receiver<Vec<u8>>, backoff: Duration) {
    let wait = tokio::time::sleep(backoff);
    tokio::pin!(wait);
    loop {
        tokio::select! {
            _ = &mut wait => break,
            Some(_) = rx.recv() => {}
        }
    }
}

#[cfg(unix)]
async fn read_results(rd: impl AsyncRead + Unpin, track: Arc<PoseTrack>, mut poses: WorldPoses) {
    let mut lines = BufReader::new(rd).lines();
    while let Ok(Some(line)) = lines.next_line().await {
        poses.on_line(&track, &line);
    }
}

#[cfg(unix)]
async fn log_lines(out: impl AsyncRead + Unpin) {
    let mut lines = BufReader::new(out).lines();
    while let Ok(Some(line)) = lines.next_line().await {
        tracing::info!(target: "kiss_icp_live", "{line}");
    }
}

#[cfg(unix)]
async fn send(conn: &mut Option<OwnedWriteHalf>, msg: &[u8]) -> bool {
    let Some(w) = conn.as_mut() else { return true };
    if let Err(e) = w.write_all(msg).await {
        tracing::warn!(error = %e, "kiss_icp_live socket closed");
        *conn = None;
        return false;
    }
    true
}

#[cfg(unix)]
async fn run_once(
    spec: &ChildSpec,
    python: &Path,
    rx: &mut mpsc::Receiver<Vec<u8>>,
    track: &Arc<PoseTrack>,
    world: &Arc<AtomicU32>,
    fc: &FcEkfPose,
) -> std::io::Result<ExitStatus> {
    let _ = std::fs::remove_file(&spec.socket);
    let listener = UnixListener::bind(&spec.socket)?;
    // `-s -E -B`: no user site, no `PYTHON*` variables, no bytecode writes
    // (the runtime is read-only and ships its bytecode). One BLAS thread: the
    // odometry's 3x3 algebra gains nothing from a pool, and every thread
    // counts against the unit's task cap.
    let mut child = Command::new(python)
        .args(["-s", "-E", "-B", "-m", "kiss_icp_live"])
        .env("OPENBLAS_NUM_THREADS", "1")
        .env("OMP_NUM_THREADS", "1")
        .arg("--socket")
        .arg(&spec.socket)
        .arg("--config")
        .arg(&spec.config)
        .current_dir(&spec.cwd)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .kill_on_drop(true)
        .spawn()?;
    let out_log = tokio::spawn(log_lines(child.stdout.take().expect("stdout is piped")));
    let err_log = tokio::spawn(log_lines(child.stderr.take().expect("stderr is piped")));
    while rx.try_recv().is_ok() {}

    let mut conn: Option<OwnedWriteHalf> = None;
    let mut reader: Option<tokio::task::JoinHandle<()>> = None;
    let mut reader_done = false;
    let status = loop {
        tokio::select! {
            biased;
            st = child.wait() => break st,
            acc = listener.accept(), if reader.is_none() => {
                let (rd, wr) = acc?.0.into_split();
                let poses = WorldPoses::new(spec.t_body_lidar, fc.clone(), world.clone());
                reader = Some(tokio::spawn(read_results(rd, track.clone(), poses)));
                conn = Some(wr);
            }
            _ = async { reader.as_mut().expect("guarded").await }, if reader.is_some() && !reader_done => {
                // The child closed its end: it is exiting or wedged.
                reader_done = true;
                tracing::warn!("kiss_icp_live closed its socket");
                let _ = child.start_kill();
            }
            Some(mut m) = rx.recv() => {
                set_world(&mut m, world.load(Ordering::Acquire));
                if !send(&mut conn, &m).await {
                    let _ = child.start_kill();
                }
            }
        }
    };
    drop(conn);
    let _ = std::fs::remove_file(&spec.socket);
    if let (Some(mut r), false) = (reader, reader_done) {
        if tokio::time::timeout(DRAIN, &mut r).await.is_err() {
            r.abort();
        }
    }
    out_log.abort();
    err_log.abort();
    status
}

/// The child talks over a Unix socket, so it cannot run on this host.
#[cfg(not(unix))]
async fn run_once(
    _spec: &ChildSpec,
    _python: &Path,
    _rx: &mut mpsc::Receiver<Vec<u8>>,
    _track: &Arc<PoseTrack>,
    _world: &Arc<AtomicU32>,
    _fc: &FcEkfPose,
) -> std::io::Result<ExitStatus> {
    Err(std::io::Error::new(
        std::io::ErrorKind::Unsupported,
        "unix sockets are unavailable on this platform",
    ))
}
