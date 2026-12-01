//! The IMU stream of a companion with no IMU of its own (a drone whose
//! planar LiDAR sits on the companion and whose IMU is on the FC), taken
//! from the flight controller. Set `navigation.lidar.imu = "fc"` and declare a rig
//! IMU sensor `fc` mounted at the body origin.
//!
//! The FC's `RAW_IMU` (its calibrated gyro, body FRD) is the stream's rate,
//! turned into FLU ([`from_raw`]). The planar matcher integrates the gyro
//! for its rotation prior, so the prior turns with the airframe and nothing
//! else: the EKF's yaw corrections never reach it. That matters with
//! external navigation, where the EKF fuses the matcher's own pose; a prior
//! that followed the fused yaw would feed every heading error back into the
//! matcher.
//!
//! The stream's specific force is gravity in the attitude the FC last
//! reported, not `RAW_IMU`'s accelerometer. A multirotor's accelerometer
//! reads its thrust, which leans off the vertical by whatever the airframe
//! is accelerating at: braking into and out of a turn at the end of an
//! aisle it leant 15 to 20 degrees, the matcher's attitude filter levelled
//! with it, and the heading of the levelled frame came out of the turn 2 to
//! 4 degrees off. The FC's EKF attitude has the manoeuvre taken out (it
//! fuses velocity), and gravity carries none of its yaw.
//!
//! Until `RAW_IMU` arrives (an FC that has not been asked to stream it, or
//! not yet), the stream is synthesised from consecutive FC EKF attitudes
//! ([`sample`]: `R` world-from-body, ENU world, FLU body; the specific force
//! of a vehicle not accelerating is gravity in the body, `Rᵀ·(0, 0, g)`).
//! Its body rate is the turn of the attitude with its yaw taken out: roll
//! and pitch only, never the EKF's yaw. Under external navigation the EKF's
//! yaw is the matcher's own heading fused back; a stand-in carrying it closes
//! a loop in which every degree the EKF turns towards the matcher turns the
//! matcher a degree further, and the heading spins with the drone standing
//! still. Without a measured yaw rate the matcher's heading holds still
//! between scans, so the capture reports its pose degraded until `RAW_IMU`
//! streams ([`FeedState::degraded`]).
//!
//! Delivery: [`sink`] hands each `RAW_IMU` sample, flow velocity and EKF
//! height to the pose provider on the MAVLink delivery thread as its frame
//! arrives ([`ados_mapping_pose::fc_ekf::FcEkfPose::set_nav_sink`]), not on the
//! capture loop's pose tick. The planar matcher holds a scan until the IMU
//! covers its last point, so the scan is matched one `RAW_IMU` period after
//! it ends rather than up to a tick later. [`FeedState`] keeps the count and
//! the newest sample time for the capture loop's `nav_imu_feed` log.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

use ados_capture_contract::v1::{ImuBatch, ImuSample};
use ados_scan2d::{HeightSample, VelocitySample};

use ados_mapping_pose::fc_ekf::{NavSample, NavSink};
use ados_mapping_pose::geodesy::{R_ENU_NED, R_FRD_FLU};
use ados_mapping_pose::mavlink_msg::RawImu;
use ados_mapping_pose::{se3, PoseProvider};
use ados_mapping_protocol::capture::{ImuFeedReason, ImuFeedState, VioHealth};
use ados_protocol::simclock::Clock;

/// The `navigation.lidar.imu` id that selects this stream.
pub const FC_IMU_ID: &str = "fc";
const G: f64 = 9.81;
/// Attitudes further apart than this start the stream over.
const MAX_GAP_NS: u64 = 500_000_000;

/// The rotation vector (axis × angle) of a row-major rotation.
fn rotation_vector(r: &[f64; 9]) -> [f64; 3] {
    let cos = ((r[0] + r[4] + r[8] - 1.0) / 2.0).clamp(-1.0, 1.0);
    let angle = cos.acos();
    let v = [r[7] - r[5], r[2] - r[6], r[3] - r[1]];
    let s = angle.sin();
    if s.abs() < 1e-9 {
        // Small angle: half the skew part is the vector.
        return v.map(|x| 0.5 * x);
    }
    let k = angle / (2.0 * s);
    v.map(|x| k * x)
}

/// A `RAW_IMU` sample at host `t_ns` in the FLU body: `(x, -y, -z)` of the
/// FRD rate. Its specific force is gravity in `attitude` (host time and
/// `R` world-from-body, ENU world, FLU body), the FC's latest, when that is
/// no more than [`MAX_GAP_NS`] from the sample; without one, the
/// accelerometer's own reading.
pub fn from_raw(t_ns: u64, s: &RawImu, attitude: Option<(u64, [f64; 9])>) -> ImuSample {
    let flu = |v: [f64; 3]| vec![v[0], -v[1], -v[2]];
    let accel = match attitude {
        Some((t, r)) if t.abs_diff(t_ns) <= MAX_GAP_NS => {
            se3::mat_vec(&se3::transpose(&r), [0.0, 0.0, G]).to_vec()
        }
        _ => flu(s.accel),
    };
    ImuSample {
        t_ns,
        gyro: flu(s.gyro),
        accel,
        ..Default::default()
    }
}

/// The sample at `cur` given the previous attitude, `None` for the first one
/// or after a gap. Its rate is the turn between the two attitudes with
/// their yaw taken out ([`without_yaw`]): the stand-in never carries the
/// EKF's yaw.
pub fn sample(prev: Option<(u64, [f64; 9])>, cur: (u64, [f64; 9])) -> Option<ImuSample> {
    let (t0, r0) = prev?;
    let (t1, r1) = cur;
    if t1 <= t0 || t1 - t0 > MAX_GAP_NS {
        return None;
    }
    let dt = (t1 - t0) as f64 * 1e-9;
    let delta = se3::mat_mul(&se3::transpose(&without_yaw(&r0)), &without_yaw(&r1));
    let gyro = rotation_vector(&delta).map(|w| w / dt);
    let accel = se3::mat_vec(&se3::transpose(&r1), [0.0, 0.0, G]);
    Some(ImuSample {
        t_ns: t1,
        gyro: gyro.to_vec(),
        accel: accel.to_vec(),
        ..Default::default()
    })
}

/// `R` (world-from-body, z up) turned about the world's vertical by minus its
/// yaw: the tilt alone, `Ry(pitch)·Rx(roll)` of `R = Rz(yaw)·Ry(pitch)·Rx(roll)`.
fn without_yaw(r: &[f64; 9]) -> [f64; 9] {
    let (s, c) = (-r[3].atan2(r[0])).sin_cos();
    se3::mat_mul(&[c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0], r)
}

/// `R` world-from-body with an ENU world and an FLU body (the bridge's
/// frames) from the FC's `R_ned_frd`.
pub fn enu_flu(r_ned_frd: &[f64; 9]) -> [f64; 9] {
    se3::mat_mul(&R_ENU_NED, &se3::mat_mul(r_ned_frd, &R_FRD_FLU))
}

/// No `RAW_IMU` frame received for longer than this at the capture loop's
/// pose tick: the stream stalled. Received, not stamped: a simulator below
/// real time stamps its samples ever further behind the host clock while
/// every one arrives on time. On ADOS time ([`FeedState::on`]): a node
/// following the simulator judges arrivals on sim time, so a lockstep hold
/// (seconds of wall time with sim time standing still) is no stall.
const RAW_IMU_STALE_NS: u64 = 250_000_000;
/// Fewer `RAW_IMU` frames than this received over the last second: the
/// stream is starved (the FC is asked for 50 or 100 Hz).
const RAW_IMU_MIN_PER_S: usize = 40;
const RATE_WINDOW_NS: u64 = 1_000_000_000;
/// A wait between two `RAW_IMU` frames longer than this is counted in the
/// `nav_imu_feed` log ([`FeedState::take_raw_gaps`]).
const RAW_GAP_LOG_NS: u64 = 100_000_000;
/// On sim time, a clock feed stale (no tick) for this long, ms: the simulator
/// is gone, and sim time standing still no longer means a hold. Longer than a
/// rendered step's hook (up to 3 s of wall time between ticks while the
/// renderer draws), during which sim time only stands still.
const SIM_CLOCK_LOST_MS: u32 = 10_000;

/// What the FC feed has handed the pose provider, shared between the
/// MAVLink delivery thread ([`sink`]) and the capture loop (the attitude
/// stand-in, the `nav_imu_feed` log and the pose health).
#[derive(Default)]
pub struct FeedState {
    imu_samples: AtomicU64,
    /// Host ns of the newest IMU sample handed on; 0 before the first.
    newest_imu_ns: AtomicU64,
    raw_imu: AtomicBool,
    /// Host ns of the first `RAW_IMU` sample; 0 before it.
    raw_since_ns: AtomicU64,
    flow: AtomicBool,
    /// Arrival times ([`Self::now_ns`]'s clock) of the `RAW_IMU` frames of
    /// the last [`RATE_WINDOW_NS`] up to the newest, oldest first.
    raw_times: Mutex<VecDeque<u64>>,
    /// Waits between `RAW_IMU` frames over [`RAW_GAP_LOG_NS`] since the last
    /// [`Self::take_raw_gaps`]: how many, and the longest, ns.
    raw_gaps: AtomicU64,
    raw_gap_max_ns: AtomicU64,
    /// The clock arrivals and health are judged on: `None` or wall time, the
    /// host's monotonic clock (frames' own arrival times); sim time on a node
    /// following the simulator.
    clock: Option<Clock>,
}

impl std::fmt::Debug for FeedState {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("FeedState")
            .field("raw_imu", &self.raw_imu())
            .field("sim_time", &matches!(self.clock, Some(Clock::Sim(_))))
            .finish_non_exhaustive()
    }
}

impl FeedState {
    /// A feed judged on `clock`, the plugin's ADOS time ([`ados_sdk::clock`]).
    pub fn on(clock: Clock) -> Self {
        Self {
            clock: Some(clock),
            ..Self::default()
        }
    }

    /// Now on the feed's clock: sim time (0 before the first tick) on a node
    /// following the simulator, else the host's monotonic clock.
    pub fn now_ns(&self) -> u64 {
        match &self.clock {
            Some(c @ Clock::Sim(_)) => c.sim_ns().unwrap_or(0),
            _ => ados_mapping_pose::clock::mono_ns(),
        }
    }

    /// A frame's arrival on the feed's clock: on sim time the sim time it
    /// arrived at, else its host arrival time.
    fn arrival_ns(&self, host_arrival_ns: u64) -> u64 {
        match &self.clock {
            Some(Clock::Sim(_)) => self.now_ns(),
            _ => host_arrival_ns,
        }
    }

    /// One IMU sample at host `t_ns` handed on.
    pub fn note_imu(&self, t_ns: u64) {
        self.imu_samples.fetch_add(1, Ordering::Relaxed);
        self.newest_imu_ns.fetch_max(t_ns, Ordering::Release);
    }

    /// One `RAW_IMU` sample at host `t_ns` handed on, its frame received at
    /// host `arrival_ns` (recorded on the feed's clock, [`Self::arrival_ns`]).
    fn note_raw_imu(&self, t_ns: u64, arrival_ns: u64) {
        self.note_imu(t_ns);
        let arrival_ns = self.arrival_ns(arrival_ns);
        let mut times = self.raw_times();
        if let Some(&prev) = times.back() {
            let wait = arrival_ns.saturating_sub(prev);
            if wait > RAW_GAP_LOG_NS {
                self.raw_gaps.fetch_add(1, Ordering::Relaxed);
                self.raw_gap_max_ns.fetch_max(wait, Ordering::Relaxed);
            }
        }
        times.push_back(arrival_ns);
        while times
            .front()
            .is_some_and(|&t| t + RATE_WINDOW_NS < arrival_ns)
        {
            times.pop_front();
        }
        drop(times);
        if !self.raw_imu.load(Ordering::Acquire) {
            self.raw_since_ns.store(t_ns, Ordering::Release);
        }
        if !self.raw_imu.swap(true, Ordering::AcqRel) {
            tracing::info!("nav_imu_source_raw_imu");
        }
    }

    /// Waits between `RAW_IMU` frames over 100 ms since the last call: how
    /// many, and the longest in ms.
    pub fn take_raw_gaps(&self) -> (u64, f64) {
        let n = self.raw_gaps.swap(0, Ordering::Relaxed);
        let max = self.raw_gap_max_ns.swap(0, Ordering::Relaxed);
        (n, max as f64 * 1e-6)
    }

    /// Host ns of the first `RAW_IMU` sample; `None` before it.
    pub fn raw_since_ns(&self) -> Option<u64> {
        Some(self.raw_since_ns.load(Ordering::Acquire)).filter(|&t| t > 0)
    }

    fn raw_times(&self) -> std::sync::MutexGuard<'_, VecDeque<u64>> {
        self.raw_times
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    /// Host ns of the newest IMU sample handed on.
    pub fn newest_imu_ns(&self) -> Option<u64> {
        Some(self.newest_imu_ns.load(Ordering::Acquire)).filter(|&t| t > 0)
    }

    /// IMU samples handed on since the last call.
    pub fn take_imu_samples(&self) -> u64 {
        self.imu_samples.swap(0, Ordering::Relaxed)
    }

    /// The FC streams `RAW_IMU`: the attitude stand-in is over.
    pub fn raw_imu(&self) -> bool {
        self.raw_imu.load(Ordering::Acquire)
    }

    /// Whether, at `now_ns` ([`Self::now_ns`]), the feed fails to measure the turn the
    /// matcher's heading rides between scans: the attitude stand-in, or a
    /// `RAW_IMU` stream that stalled or arrives under 40 Hz. A pose the
    /// matcher reports good is then degraded. On sim time a clock feed stale
    /// for [`SIM_CLOCK_LOST_MS`] is a stall: sim time froze at its last tick,
    /// so no gap would ever show.
    pub fn degraded(&self, now_ns: u64) -> Option<ImuFeedReason> {
        if !self.raw_imu() {
            return Some(ImuFeedReason::AttitudeStandIn);
        }
        if let Some(c @ Clock::Sim(_)) = &self.clock {
            if c.is_stale() && c.lag_ms().is_some_and(|l| l >= SIM_CLOCK_LOST_MS) {
                return Some(ImuFeedReason::Stalled);
            }
        }
        let times = self.raw_times();
        let newest = *times.back()?;
        if newest + RAW_IMU_STALE_NS < now_ns {
            Some(ImuFeedReason::Stalled)
        } else if times.len() < RAW_IMU_MIN_PER_S {
            Some(ImuFeedReason::Starved)
        } else {
            None
        }
    }

    /// `RAW_IMU` frames received over the second up to `now_ns` ([`Self::now_ns`]);
    /// `None` before `RAW_IMU`.
    pub fn raw_rate_hz(&self, now_ns: u64) -> Option<f32> {
        if !self.raw_imu() {
            return None;
        }
        let times = self.raw_times();
        let n = times
            .iter()
            .rev()
            .take_while(|&&t| t + RATE_WINDOW_NS >= now_ns)
            .count();
        Some(n as f32 * 1e9 / RATE_WINDOW_NS as f32)
    }
}

/// Holds the poses of a matcher that takes the FC as its IMU to the feed's
/// `reason` ([`FeedState::degraded`]).
/// - On the attitude stand-in or a stalled `RAW_IMU`, no yaw rate reaches
///   the matcher, whose rotation prior then pins the heading so it cannot
///   follow a yaw at all: every pose is lost. the navigation extension sends no
///   `ODOMETRY` for it, and the flight controller falls back to its other
///   sources.
/// - On a live but starved `RAW_IMU`, the heading is measured, coarsely: a
///   pose the matcher reports good is degraded.
/// - A pose from before the first `RAW_IMU` sample (`raw_since_ns`) is
///   lost whenever it is drained: its heading rode the stand-in, and the
///   matcher starts a new map at that sample
///   ([`PoseProvider::heading_unmeasured`]).
pub fn hold_poses_to_feed(
    poses: &mut [ados_mapping_pose::pose::PoseEstimate],
    reason: Option<ImuFeedReason>,
    raw_since_ns: Option<u64>,
) {
    match reason.map(ImuFeedReason::state) {
        Some(ImuFeedState::Lost) => poses.iter_mut().for_each(|e| e.health = VioHealth::Lost),
        Some(_) => poses
            .iter_mut()
            .filter(|e| e.health == VioHealth::Good)
            .for_each(|e| e.health = VioHealth::Degraded),
        None => {}
    }
    poses
        .iter_mut()
        .filter(|e| raw_since_ns.is_none_or(|s| e.t_ns < s))
        .for_each(|e| e.health = VioHealth::Lost);
}

/// The FC feed's sink for one run's `pose`: each EKF height and horizontal
/// position, and with the FC as the matcher's IMU (`fc_is_imu`) each
/// `RAW_IMU` sample ([`from_raw`]) and each flow velocity, all as
/// [`FC_IMU_ID`]'s, the moment they arrive.
/// Before the first `RAW_IMU` sample the matcher is told its heading went
/// unmeasured: the attitude stand-in carried the FC's fused yaw, not a
/// measured turn.
pub fn sink(pose: Arc<dyn PoseProvider>, fc_is_imu: bool, state: Arc<FeedState>) -> NavSink {
    Arc::new(move |s| match s {
        NavSample::Imu {
            t_ns,
            arrival_ns,
            imu,
            attitude,
            armed,
        } if fc_is_imu => {
            if !state.raw_imu() {
                pose.heading_unmeasured();
            }
            let attitude = attitude.map(|(t, r)| (t, enu_flu(&r)));
            if let Some((t, r)) = attitude {
                // Only its change across a gap reaches the matcher.
                pose.feed_fc_heading(t, r[3].atan2(r[0]));
            }
            let samples = vec![from_raw(t_ns, &imu, attitude)];
            pose.feed_imu(FC_IMU_ID, &ImuBatch { samples });
            // The sample carries the FC's attitude as gravity; its own
            // reading, the true specific force, checks the flow.
            if attitude.is_some_and(|(t, _)| t.abs_diff(t_ns) <= MAX_GAP_NS) {
                let a = imu.accel;
                pose.feed_specific_force(t_ns, [a[0], -a[1], -a[2]]);
                if armed == Some(false) && at_rest(&imu) {
                    pose.feed_at_rest(t_ns);
                }
            }
            state.note_raw_imu(t_ns, arrival_ns);
        }
        NavSample::Velocity { t_ns, v } if fc_is_imu => {
            pose.feed_velocity(FC_IMU_ID, &[VelocitySample { t_ns, v }]);
            if !state.flow.swap(true, Ordering::Relaxed) {
                tracing::info!("nav_velocity_source_optical_flow");
            }
        }
        NavSample::Position {
            t_ns,
            ne_m,
            up_m,
            up_rate_mps,
        } => {
            pose.feed_height(&[HeightSample {
                t_ns,
                up_m,
                up_rate_mps,
            }]);
            // Only its change across a gap reaches the matcher.
            pose.feed_fc_position(t_ns, ne_m);
        }
        NavSample::Imu { .. } | NavSample::Velocity { .. } => {}
    })
}

/// Turning under this, rad/s, ...
const REST_GYRO_RAD_S: f64 = 0.05;
/// ... and reading gravity to within this, m/s², a disarmed FC is standing
/// on the ground (not carried by hand to the take-off).
const REST_ACCEL_MPS2: f64 = 0.2;

/// Whether a disarmed FC's `RAW_IMU` sample reads it standing still.
fn at_rest(s: &RawImu) -> bool {
    let norm = |v: [f64; 3]| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    norm(s.gyro) < REST_GYRO_RAD_S && (norm(s.accel) - G).abs() < REST_ACCEL_MPS2
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rpy(roll: f64, pitch: f64, yaw: f64) -> [f64; 9] {
        let (sr, cr) = roll.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let (sy, cy) = yaw.sin_cos();
        [
            cy * cp,
            cy * sp * sr - sy * cr,
            cy * sp * cr + sy * sr,
            sy * cp,
            sy * sp * sr + cy * cr,
            sy * sp * cr - cy * sr,
            -sp,
            cp * sr,
            cp * cr,
        ]
    }

    #[test]
    fn a_still_tilted_vehicle_reads_gravity_in_its_body_and_no_rate() {
        let r = rpy(0.1745, 0.0, 0.3);
        assert!(sample(None, (0, r)).is_none());
        let s = sample(Some((0, r)), (20_000_000, r)).unwrap();
        assert!(s.gyro.iter().all(|w| w.abs() < 1e-9));
        // Rolled 10° right-wing-down in FLU: gravity leans onto +y.
        let roll = s.accel[1].atan2(s.accel[2]);
        assert!((roll - 0.1745).abs() < 1e-6, "{roll}");
    }

    /// The stand-in carries the attitude's roll and pitch rates and never
    /// its yaw: under external navigation the EKF's yaw is the matcher's own
    /// heading fed back.
    #[test]
    fn a_yawing_vehicle_reads_no_yaw_rate_and_a_rolling_one_its_roll_rate() {
        let a = rpy(0.0, 0.0, 0.0);
        let b = rpy(0.0, 0.0, 0.02);
        let s = sample(Some((0, a)), (20_000_000, b)).unwrap();
        assert!(s.gyro.iter().all(|w| w.abs() < 1e-9), "{:?}", s.gyro);
        // A tilted vehicle turning: still no rate.
        let s = sample(
            Some((0, rpy(0.2, -0.1, 1.0))),
            (20_000_000, rpy(0.2, -0.1, 3.0)),
        )
        .unwrap();
        assert!(s.gyro.iter().all(|w| w.abs() < 1e-9), "{:?}", s.gyro);
        // Rolling 0.02 rad in 20 ms while yawing: 1 rad/s about x.
        let s = sample(
            Some((0, rpy(0.0, 0.0, 0.5))),
            (20_000_000, rpy(0.02, 0.0, 0.9)),
        )
        .unwrap();
        assert!(
            (s.gyro[0] - 1.0).abs() < 1e-6 && s.gyro[2].abs() < 1e-9,
            "{:?}",
            s.gyro
        );
        assert!(
            sample(Some((0, a)), (2_000_000_000, b)).is_none(),
            "a gap restarts"
        );
    }

    /// The feed is degraded on the attitude stand-in, and with `RAW_IMU`
    /// once it stalls for over 250 ms or arrives under 40 Hz.
    #[test]
    fn the_feed_is_degraded_until_raw_imu_streams_steadily() {
        let fed = Arc::new(Fed::default());
        let state = Arc::new(FeedState::default());
        let sink = sink(fed, true, state.clone());
        let raw = |t_ns: u64| NavSample::Imu {
            t_ns,
            arrival_ns: t_ns,
            imu: RawImu {
                time_usec: t_ns / 1_000,
                gyro: [0.0; 3],
                accel: [0.0, 0.0, -9.8],
            },
            attitude: None,
            armed: None,
        };
        state.note_imu(5_000_000_000);
        assert_eq!(
            state.degraded(5_000_000_000),
            Some(ImuFeedReason::AttitudeStandIn)
        );
        assert_eq!(state.raw_rate_hz(5_000_000_000), None);
        // 20 Hz for a second: starved.
        for k in 0..20 {
            sink(raw(6_000_000_000 + k * 50_000_000));
        }
        assert_eq!(state.degraded(6_960_000_000), Some(ImuFeedReason::Starved));
        assert_eq!(state.raw_rate_hz(6_960_000_000), Some(20.0));
        // 100 Hz for a second: steady.
        for k in 0..100 {
            sink(raw(7_000_000_000 + k * 10_000_000));
        }
        assert_eq!(state.degraded(7_995_000_000), None);
        assert_eq!(state.raw_rate_hz(7_995_000_000), Some(100.0));
        assert_eq!(state.degraded(8_300_000_000), Some(ImuFeedReason::Stalled));
        assert_eq!(state.raw_rate_hz(8_300_000_000), Some(70.0));
    }

    /// The feed is judged by when its frames arrive, not by their stamps: a
    /// simulator at 0.8 of real time whose samples are stamped ever further
    /// behind the host clock (as a clock bound once left them) but arrive
    /// at 80 a second is steady; once they stop arriving it is stalled
    /// within 250 ms of the last, and each wait over 100 ms is counted.
    #[test]
    fn the_feed_is_judged_by_arrival_not_by_stamp() {
        let fed = Arc::new(Fed::default());
        let state = Arc::new(FeedState::default());
        let sink = sink(fed, true, state.clone());
        let raw = |arrival_ns: u64, lag_ns: u64| NavSample::Imu {
            t_ns: arrival_ns - lag_ns,
            arrival_ns,
            imu: RawImu {
                time_usec: 0,
                gyro: [0.0; 3],
                accel: [0.0, 0.0, -9.8],
            },
            attitude: None,
            armed: None,
        };
        // 5 s at 80 a second, the stamps falling behind by 15 % of the time.
        for k in 0..400u64 {
            let arrival = 6_000_000_000 + k * 12_500_000;
            sink(raw(arrival, k * 12_500_000 * 15 / 100));
        }
        let last = 6_000_000_000 + 399 * 12_500_000;
        assert_eq!(state.degraded(last + 5_000_000), None, "arriving steadily");
        assert_eq!(state.raw_rate_hz(last + 5_000_000), Some(80.0));
        assert_eq!(state.degraded(last + 240_000_000), None);
        assert_eq!(
            state.degraded(last + 260_000_000),
            Some(ImuFeedReason::Stalled)
        );
        assert_eq!(state.take_raw_gaps(), (0, 0.0));
        sink(raw(last + 400_000_000, 0));
        sink(raw(last + 412_500_000, 0));
        assert_eq!(state.take_raw_gaps(), (1, 400.0));
        assert_eq!(state.take_raw_gaps(), (0, 0.0), "taken");
    }

    /// On a node following the simulator the feed is judged on sim time. A
    /// rendered lockstep take runs at about a third of real time and holds
    /// its clock for seconds: a 100 Hz stream then arrives at about 35 a
    /// wall second, and during a hold none arrives at all, yet the feed is
    /// steady. A stream that stops while sim time runs on still stalls.
    #[cfg(unix)]
    #[test]
    fn on_sim_time_a_held_clock_is_no_stall_and_a_slow_run_no_starvation() {
        use ados_protocol::simclock::wire::{Tick, FLAG_LOCKSTEP};
        use ados_protocol::simclock::SimFeed;
        let feed = SimFeed::new();
        let state = Arc::new(FeedState::on(Clock::Sim(feed.clone())));
        let host = Arc::new(FeedState::default());
        let sink_sim = sink(Arc::new(Fed::default()), true, state.clone());
        let sink_host = sink(Arc::new(Fed::default()), true, host.clone());
        let mut seq = 0u32;
        let mut tick = |sim_ns: u64| {
            seq += 1;
            let t = Tick {
                flags: FLAG_LOCKSTEP,
                seq,
                sim_ns,
                grant_ns: sim_ns + 20_000_000,
                speed: 0.0,
            };
            assert!(feed.ingest(&t, std::time::Instant::now()));
        };
        let raw = |t_ns: u64, arrival_ns: u64| NavSample::Imu {
            t_ns,
            arrival_ns,
            imu: RawImu {
                time_usec: t_ns / 1_000,
                gyro: [0.0; 3],
                accel: [0.0, 0.0, -9.8],
            },
            attitude: None,
            armed: None,
        };
        // Two seconds of sim time at 100 Hz, at a third of real time (host
        // arrivals over the last six seconds).
        let start = ados_mapping_pose::clock::mono_ns() - 6_000_000_000;
        let mut last_host = start;
        for k in 0..200u64 {
            let t = 1_000_000_000 + k * 10_000_000;
            tick(t);
            last_host = start + 3 * k * 10_000_000;
            sink_sim(raw(t, last_host));
            sink_host(raw(t, last_host));
        }
        tick(2_995_000_000);
        assert_eq!(state.degraded(state.now_ns()), None);
        assert_eq!(state.raw_rate_hz(state.now_ns()), Some(100.0));
        assert_eq!(
            host.degraded(last_host),
            Some(ImuFeedReason::Starved),
            "on wall time the same stream reads starved"
        );
        // A lockstep hold: wall time passes, sim time and the stream stand still.
        std::thread::sleep(std::time::Duration::from_millis(1_500));
        assert_eq!(state.degraded(state.now_ns()), None, "a hold is no stall");
        assert_eq!(
            host.degraded(ados_mapping_pose::clock::mono_ns()),
            Some(ImuFeedReason::Stalled),
            "on wall time a hold reads stalled"
        );
        // Sim time runs on 300 ms with no frame: stalled.
        tick(3_300_000_000);
        assert_eq!(state.degraded(state.now_ns()), Some(ImuFeedReason::Stalled));
    }

    /// A simulator that stops ticking altogether (it crashed) freezes sim
    /// time at its last tick, so no frame gap ever shows: a clock feed stale
    /// for [`SIM_CLOCK_LOST_MS`] reads stalled. A stale gap shorter than that
    /// (the renderer drawing a step) is a hold.
    #[test]
    fn on_sim_time_a_lost_clock_feed_reads_stalled() {
        use ados_protocol::simclock::wire::{Tick, FLAG_LOCKSTEP};
        use ados_protocol::simclock::SimFeed;
        use std::time::{Duration, Instant};
        let run = |last_tick_ago: Duration| {
            let feed = SimFeed::new();
            let state = Arc::new(FeedState::on(Clock::Sim(feed.clone())));
            let sink = sink(Arc::new(Fed::default()), true, state.clone());
            let at = Instant::now() - last_tick_ago;
            for k in 0..100u64 {
                let t = 1_000_000_000 + k * 10_000_000;
                let tick = Tick {
                    flags: FLAG_LOCKSTEP,
                    seq: k as u32 + 1,
                    sim_ns: t,
                    grant_ns: t + 20_000_000,
                    speed: 0.0,
                };
                assert!(feed.ingest(&tick, at));
                sink(NavSample::Imu {
                    t_ns: t,
                    arrival_ns: t,
                    imu: RawImu {
                        time_usec: t / 1_000,
                        gyro: [0.0; 3],
                        accel: [0.0, 0.0, -9.8],
                    },
                    attitude: None,
                    armed: None,
                });
            }
            assert!(feed.check_stale(Instant::now()), "no tick for over 500 ms");
            state.degraded(state.now_ns())
        };
        let lost = Duration::from_millis(u64::from(SIM_CLOCK_LOST_MS) + 1_000);
        assert_eq!(run(lost), Some(ImuFeedReason::Stalled));
        assert_eq!(run(Duration::from_secs(3)), None, "a renderer's step");
    }

    /// No yaw rate reaching the matcher (the stand-in, a stalled feed) loses
    /// every pose, whatever the matcher said; a starved but live feed only
    /// degrades a good one; a steady feed leaves them be.
    #[test]
    fn a_feed_without_a_yaw_rate_loses_the_pose_and_a_starved_one_degrades_it() {
        use ados_mapping_pose::pose::PoseEstimate;
        use ados_mapping_protocol::capture::{PoseSource, POSE_COV_LEN};
        let poses = || {
            [VioHealth::Good, VioHealth::Degraded, VioHealth::Lost].map(|health| PoseEstimate {
                t_ns: 0,
                r: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                t: [0.0; 3],
                cov: [0.0; POSE_COV_LEN],
                source: PoseSource::Lidar,
                health,
                sigma_xy_m: None,
                heading_ok: true,
                health_reason: None,
            })
        };
        // The poses are at host 0; RAW_IMU began at `since`.
        let held_since = |reason, since| {
            let mut p = poses();
            hold_poses_to_feed(&mut p, reason, since);
            p.map(|e| e.health)
        };
        let held = |reason| held_since(reason, Some(0));
        use VioHealth::*;
        assert_eq!(
            held(Some(ImuFeedReason::AttitudeStandIn)),
            [Lost, Lost, Lost]
        );
        assert_eq!(held(Some(ImuFeedReason::Stalled)), [Lost, Lost, Lost]);
        assert_eq!(
            held(Some(ImuFeedReason::Starved)),
            [Degraded, Degraded, Lost]
        );
        assert_eq!(held(None), [Good, Degraded, Lost]);
        // A pose from before the first RAW_IMU sample rode the stand-in.
        assert_eq!(held_since(None, Some(1)), [Lost, Lost, Lost]);
        assert_eq!(held_since(None, None), [Lost, Lost, Lost]);
    }

    #[test]
    fn raw_imu_turns_into_the_flu_body() {
        let raw = RawImu {
            time_usec: 1,
            gyro: [0.1, 0.2, 0.3],
            accel: [0.5, 0.0, -9.8],
        };
        let s = from_raw(7, &raw, None);
        assert_eq!(s.t_ns, 7);
        assert_eq!(
            s.gyro,
            vec![0.1, -0.2, -0.3],
            "a right yaw (FRD +z) is FLU -z"
        );
        assert_eq!(
            s.accel,
            vec![0.5, -0.0, 9.8],
            "level and still reads +g on FLU z"
        );
    }

    /// Braking hard, the accelerometer leans back with the thrust; the
    /// specific force fed is gravity in the FC's attitude (rolled 10 degrees
    /// here) while that attitude is recent, the reading only without one.
    #[test]
    fn raw_imu_takes_gravity_from_the_fc_attitude() {
        let raw = RawImu {
            time_usec: 1,
            gyro: [0.0, 0.0, 0.3],
            accel: [3.0, 0.0, -9.8],
        };
        let r = rpy(0.1745, 0.0, 1.0);
        let s = from_raw(100_000_000, &raw, Some((60_000_000, r)));
        assert_eq!(s.gyro, vec![0.0, -0.0, -0.3]);
        let roll = s.accel[1].atan2(s.accel[2]);
        assert!((roll - 0.1745).abs() < 1e-6, "{roll}");
        assert!(s.accel[0].abs() < 1e-9, "no lean along x: {:?}", s.accel);
        let stale = from_raw(2_000_000_000, &raw, Some((60_000_000, r)));
        assert_eq!(
            stale.accel,
            vec![3.0, -0.0, 9.8],
            "a stale attitude is not used"
        );
    }

    /// What a provider was fed, in order.
    #[derive(Debug, Clone, PartialEq)]
    enum Got {
        Imu(String, ImuSample),
        Velocity(String, VelocitySample),
        Height(HeightSample),
        FcHeading(u64, f64),
        FcPosition(u64, [f64; 2]),
        Force(u64, [f64; 3]),
    }

    #[derive(Default)]
    struct Fed {
        track: ados_mapping_pose::pose::PoseTrack,
        got: parking_lot::Mutex<Vec<Got>>,
    }

    impl PoseProvider for Fed {
        fn source(&self) -> ados_mapping_protocol::capture::PoseSource {
            ados_mapping_protocol::capture::PoseSource::Lidar
        }
        fn track(&self) -> &ados_mapping_pose::pose::PoseTrack {
            &self.track
        }
        fn feed_imu(&self, src: &str, batch: &ImuBatch) {
            let mut g = self.got.lock();
            g.extend(
                batch
                    .samples
                    .iter()
                    .map(|s| Got::Imu(src.into(), s.clone())),
            );
        }
        fn feed_velocity(&self, src: &str, samples: &[VelocitySample]) {
            let mut g = self.got.lock();
            g.extend(samples.iter().map(|s| Got::Velocity(src.into(), *s)));
        }
        fn feed_height(&self, samples: &[HeightSample]) {
            self.got
                .lock()
                .extend(samples.iter().map(|s| Got::Height(*s)));
        }
        fn feed_fc_heading(&self, t_ns: u64, heading: f64) {
            self.got.lock().push(Got::FcHeading(t_ns, heading));
        }
        fn feed_fc_position(&self, t_ns: u64, ne_m: [f64; 2]) {
            self.got.lock().push(Got::FcPosition(t_ns, ne_m));
        }
        fn feed_specific_force(&self, t_ns: u64, force: [f64; 3]) {
            self.got.lock().push(Got::Force(t_ns, force));
        }
    }

    fn samples() -> [NavSample; 3] {
        // Rolled 10 degrees, nose north: gravity leans onto the body's y.
        let r_ned_frd = rpy(0.1745, 0.0, 0.0);
        [
            NavSample::Imu {
                t_ns: 100_000_000,
                arrival_ns: 100_000_000,
                imu: RawImu {
                    time_usec: 1,
                    gyro: [0.0, 0.0, 0.3],
                    accel: [3.0, 0.0, -9.8],
                },
                attitude: Some((90_000_000, r_ned_frd)),
                armed: Some(true),
            },
            NavSample::Velocity {
                t_ns: 105_000_000,
                v: [1.5, -0.25],
            },
            NavSample::Position {
                t_ns: 110_000_000,
                ne_m: [4.0, -1.0],
                up_m: 2.5,
                up_rate_mps: 0.75,
            },
        ]
    }

    /// With the FC as the matcher's IMU every sample reaches the provider in
    /// arrival order: `RAW_IMU` in the FLU body with gravity from the FC's
    /// attitude, then its own specific force, the flow velocity, the height
    /// and the horizontal position.
    #[test]
    fn the_sink_feeds_every_sample_as_it_comes() {
        let fed = Arc::new(Fed::default());
        let state = Arc::new(FeedState::default());
        let sink = sink(fed.clone(), true, state.clone());
        assert!(!state.raw_imu() && state.newest_imu_ns().is_none());
        for s in samples() {
            sink(s);
        }
        let got = fed.got.lock().clone();
        let [Got::FcHeading(ht, heading), Got::Imu(src, imu), Got::Force(ft, force), Got::Velocity(vsrc, v), Got::Height(h), Got::FcPosition(pt, ne)] =
            got.as_slice()
        else {
            panic!("{got:?}");
        };
        // The FC's attitude rides the sample: nose north is ENU yaw +90°.
        assert_eq!(*ht, 90_000_000);
        assert!(
            (heading - std::f64::consts::FRAC_PI_2).abs() < 1e-9,
            "{heading}"
        );
        assert_eq!((src.as_str(), vsrc.as_str()), (FC_IMU_ID, FC_IMU_ID));
        assert_eq!(
            (*ft, *force),
            (100_000_000, [3.0, -0.0, 9.8]),
            "the accelerometer's own reading, FLU"
        );
        assert_eq!(imu.t_ns, 100_000_000);
        assert_eq!(
            imu.gyro,
            vec![0.0, -0.0, -0.3],
            "a right yaw (FRD +z) is FLU -z"
        );
        let g = imu.accel.iter().map(|a| a * a).sum::<f64>().sqrt();
        let roll = imu.accel[1].atan2(imu.accel[2]).abs();
        assert!(
            (g - G).abs() < 1e-9 && (roll - 0.1745).abs() < 1e-6,
            "{:?}",
            imu.accel
        );
        assert_eq!(
            *v,
            VelocitySample {
                t_ns: 105_000_000,
                v: [1.5, -0.25]
            }
        );
        assert_eq!(
            *h,
            HeightSample {
                t_ns: 110_000_000,
                up_m: 2.5,
                up_rate_mps: 0.75
            }
        );
        assert_eq!((*pt, *ne), (110_000_000, [4.0, -1.0]));
        assert!(state.raw_imu());
        assert_eq!(state.newest_imu_ns(), Some(100_000_000));
        assert_eq!(state.take_imu_samples(), 1);
        assert_eq!(state.take_imu_samples(), 0, "counted since the last call");
    }

    /// With another IMU the FC's IMU and flow are not the matcher's; its
    /// height and position still are.
    #[test]
    fn without_the_fc_imu_only_the_position_is_fed() {
        let fed = Arc::new(Fed::default());
        let state = Arc::new(FeedState::default());
        let sink = sink(fed.clone(), false, state.clone());
        for s in samples() {
            sink(s);
        }
        assert!(matches!(
            fed.got.lock().as_slice(),
            [Got::Height(_), Got::FcPosition(..)]
        ));
        assert!(!state.raw_imu() && state.newest_imu_ns().is_none());
    }
}
