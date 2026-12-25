//! Running `basalt-ados` as a supervised child.
//!
//! One run: bind the input socket, spawn the child, accept its connection and
//! send HELLO, then pump the queued IMU and stereo messages into the socket
//! while a separate task turns the child's stdout into [`PoseTrack`]
//! estimates. Input that arrives before the child connects is discarded.
//! When the child exits the track is reset and marked lost, and the next run
//! starts after a backoff that doubles from [`MIN_BACKOFF`] to [`MAX_BACKOFF`]
//! and returns to the minimum after a run of at least [`HEALTHY_RUN`].
//!
//! Every run is a new world frame, so each run after the first carries its
//! number in [`PoseQuality::map_restarts`] and stays lost until it has given
//! [`SEAT_STATES`] tracking states: the map is seated from the flight
//! controller on them (`NavMap::restart_in_flight`) before any pose of the new
//! frame is used.

use std::path::PathBuf;
use std::process::ExitStatus;
#[cfg(unix)]
use std::process::Stdio;
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::time::{Duration, Instant};

use ados_mapping_protocol::capture::{PoseSource, VioHealth};
#[cfg(unix)]
use tokio::io::{AsyncBufReadExt, AsyncRead, AsyncWriteExt, BufReader};
#[cfg(unix)]
use tokio::net::{UnixListener, UnixStream};
#[cfg(unix)]
use tokio::process::Command;
use tokio::sync::mpsc;

#[cfg(unix)]
use super::wire::encode_hello;
use super::wire::{parse_line, ChildLine, ChildState, ChildStatus};
use super::VioCounters;
use ados_mapping_pose::{diagonal_cov, se3, PoseEstimate, PoseQuality, PoseTrack};

pub const MIN_BACKOFF: Duration = Duration::from_secs(1);
pub const MAX_BACKOFF: Duration = Duration::from_secs(30);
pub const HEALTHY_RUN: Duration = Duration::from_secs(60);
/// Tracking states of a restarted run that are still reported `Lost`.
pub const SEAT_STATES: u32 = 3;

/// How long the stdout reader may keep draining after the child exits.
#[cfg(unix)]
const STDOUT_DRAIN: Duration = Duration::from_secs(1);

/// Everything needed to start the child.
#[derive(Debug, Clone)]
pub struct ChildSpec {
    pub binary: PathBuf,
    pub socket: PathBuf,
    pub calib: PathBuf,
    pub config: PathBuf,
    /// Row-major `T_imu_body = inv(T_body_imu)`.
    pub t_imu_body: [f64; 16],
}

/// Nominal covariance by health: Basalt reports no marginal covariance.
pub fn nominal_cov(health: VioHealth) -> [f64; 36] {
    match health {
        VioHealth::Good => diagonal_cov(0.05, 0.02),
        VioHealth::Degraded => diagonal_cov(0.5, 0.1),
        VioHealth::Lost => diagonal_cov(5.0, 0.5),
    }
}

/// `T_world_body = T_w_i * T_imu_body` as an estimate.
pub fn to_estimate(st: &ChildState, t_imu_body: &[f64; 16], health: VioHealth) -> PoseEstimate {
    let (r_wi, t_wi) = se3::from_mat4(&st.t_w_i);
    let (r_ib, t_ib) = se3::from_mat4(t_imu_body);
    let rt = se3::mat_vec(&r_wi, t_ib);
    PoseEstimate {
        t_ns: st.t_ns,
        r: se3::mat_mul(&r_wi, &r_ib),
        t: [rt[0] + t_wi[0], rt[1] + t_wi[1], rt[2] + t_wi[2]],
        cov: st.cov.unwrap_or_else(|| nominal_cov(health)),
        source: PoseSource::Vio,
        health,
        sigma_xy_m: None,
        heading_ok: true,
        health_reason: None,
    }
}

fn health_of(status: ChildStatus) -> VioHealth {
    match status {
        ChildStatus::Initializing => VioHealth::Degraded,
        ChildStatus::Tracking => VioHealth::Good,
        ChildStatus::Lost => VioHealth::Lost,
    }
}

/// The health of one run of the child.
#[derive(Debug)]
pub struct RunHealth {
    /// What the child last reported.
    reported: VioHealth,
    /// Tracking states still to come before the run is anything but lost.
    unseated: u32,
}

impl RunHealth {
    /// A run that `restarts` runs came before.
    pub fn new(restarts: u32) -> Self {
        Self {
            reported: VioHealth::Lost,
            unseated: if restarts > 0 { SEAT_STATES } else { 0 },
        }
    }

    pub fn now(&self) -> VioHealth {
        if self.unseated > 0 {
            VioHealth::Lost
        } else {
            self.reported
        }
    }

    /// One state was handed on.
    fn count_state(&mut self) {
        if self.reported == VioHealth::Good {
            self.unseated = self.unseated.saturating_sub(1);
        }
    }
}

/// Apply one stdout line to the track and the run's health.
pub fn apply_line(track: &PoseTrack, t_imu_body: &[f64; 16], health: &mut RunHealth, line: &str) {
    match parse_line(line) {
        Some(ChildLine::Status(s)) => {
            health.reported = health_of(s);
            track.set_health(health.now());
        }
        Some(ChildLine::State(st)) => {
            track.push(to_estimate(&st, t_imu_body, health.now()));
            health.count_state();
            if st.features.is_some() {
                track.set_quality(PoseQuality {
                    tracked_features: st.features,
                    ..track.quality()
                });
            }
        }
        None => tracing::debug!(line, "basalt-ados: unparsed stdout line"),
    }
}

fn mark_down(track: &PoseTrack, restarts: u32) {
    track.reset();
    track.set_quality(PoseQuality {
        map_restarts: restarts,
        ..PoseQuality::default()
    });
    track.set_health(VioHealth::Lost);
}

#[cfg(unix)]
fn discard(rx: &mut mpsc::Receiver<Vec<u8>>) {
    while rx.try_recv().is_ok() {}
}

/// Restart the child forever; ends only when the owning task is aborted.
pub async fn supervise(
    spec: ChildSpec,
    mut imu_rx: mpsc::Receiver<Vec<u8>>,
    mut frame_rx: mpsc::Receiver<Vec<u8>>,
    track: Arc<PoseTrack>,
    counters: Arc<VioCounters>,
) {
    let mut backoff = MIN_BACKOFF;
    let mut restarts = 0u32;
    loop {
        mark_down(&track, restarts);
        let started = Instant::now();
        match run_once(&spec, &mut imu_rx, &mut frame_rx, &track, restarts).await {
            Ok(status) => tracing::warn!(%status, "basalt-ados exited"),
            Err(e) => tracing::warn!(error = %e, "basalt-ados failed"),
        }
        // The new count goes out with the next run, after the backoff: a pose
        // of this run still being drained is not taken for the new frame's.
        mark_down(&track, restarts);
        restarts = restarts.saturating_add(1);
        counters.restarts.fetch_add(1, Ordering::Relaxed);
        if started.elapsed() >= HEALTHY_RUN {
            backoff = MIN_BACKOFF;
        }
        // Input queued while the child is down would be stale: discard it.
        let wait = tokio::time::sleep(backoff);
        tokio::pin!(wait);
        loop {
            tokio::select! {
                _ = &mut wait => break,
                Some(_) = imu_rx.recv() => {}
                Some(_) = frame_rx.recv() => {}
            }
        }
        backoff = (backoff * 2).min(MAX_BACKOFF);
    }
}

#[cfg(unix)]
async fn read_stdout(
    out: impl AsyncRead + Unpin,
    track: Arc<PoseTrack>,
    t_imu_body: [f64; 16],
    restarts: u32,
) {
    let mut lines = BufReader::new(out).lines();
    let mut health = RunHealth::new(restarts);
    while let Ok(Some(line)) = lines.next_line().await {
        apply_line(&track, &t_imu_body, &mut health, &line);
    }
}

#[cfg(unix)]
async fn log_stderr(err: impl AsyncRead + Unpin) {
    let mut lines = BufReader::new(err).lines();
    while let Ok(Some(line)) = lines.next_line().await {
        tracing::info!(target: "basalt_ados", "{line}");
    }
}

#[cfg(unix)]
async fn send(conn: &mut Option<UnixStream>, msg: &[u8]) {
    let Some(stream) = conn.as_mut() else { return };
    if let Err(e) = stream.write_all(msg).await {
        tracing::warn!(error = %e, "basalt-ados input socket closed");
        *conn = None;
    }
}

#[cfg(unix)]
async fn run_once(
    spec: &ChildSpec,
    imu_rx: &mut mpsc::Receiver<Vec<u8>>,
    frame_rx: &mut mpsc::Receiver<Vec<u8>>,
    track: &Arc<PoseTrack>,
    restarts: u32,
) -> std::io::Result<ExitStatus> {
    let _ = std::fs::remove_file(&spec.socket);
    let listener = UnixListener::bind(&spec.socket)?;
    let mut child = Command::new(&spec.binary)
        .arg(&spec.socket)
        .arg(&spec.calib)
        .arg(&spec.config)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .kill_on_drop(true)
        .spawn()?;
    let stdout = child.stdout.take().expect("stdout is piped");
    let stderr = child.stderr.take().expect("stderr is piped");
    let mut out_task = tokio::spawn(read_stdout(
        stdout,
        track.clone(),
        spec.t_imu_body,
        restarts,
    ));
    let err_task = tokio::spawn(log_stderr(stderr));
    discard(imu_rx);
    discard(frame_rx);

    let mut conn: Option<UnixStream> = None;
    let mut connected = false;
    let status = loop {
        tokio::select! {
            biased;
            st = child.wait() => break st,
            acc = listener.accept(), if !connected => {
                let (mut stream, _) = acc?;
                let mut hello = Vec::new();
                encode_hello(&mut hello);
                stream.write_all(&hello).await?;
                conn = Some(stream);
                connected = true;
            }
            Some(m) = imu_rx.recv() => send(&mut conn, &m).await,
            Some(m) = frame_rx.recv() => send(&mut conn, &m).await,
        }
    };
    drop(conn);
    let _ = std::fs::remove_file(&spec.socket);
    if tokio::time::timeout(STDOUT_DRAIN, &mut out_task)
        .await
        .is_err()
    {
        out_task.abort();
    }
    err_task.abort();
    status
}

/// The child talks over a Unix socket, so it cannot run on this host.
#[cfg(not(unix))]
async fn run_once(
    _spec: &ChildSpec,
    _imu_rx: &mut mpsc::Receiver<Vec<u8>>,
    _frame_rx: &mut mpsc::Receiver<Vec<u8>>,
    _track: &Arc<PoseTrack>,
    _restarts: u32,
) -> std::io::Result<ExitStatus> {
    Err(std::io::Error::new(
        std::io::ErrorKind::Unsupported,
        "unix sockets are unavailable on this platform",
    ))
}
