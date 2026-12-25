//! From the child's answers to poses: the levelled world frame, the health of
//! each pose, and when a world is given up for a new one.
//!
//! The odometry's world is the LiDAR frame at the first scan it was given
//! after starting over. Each world has a number, carried by every scan and
//! answered with every pose: the child starts over on the first scan with a
//! new one, whether that is a new process or the same one. The pose of world
//! `n` carries `n` in [`PoseQuality::map_restarts`], and the first
//! [`INIT_POSES`] of every world after the first are lost: the map is seated
//! from the flight controller on them (`NavMap::restart_in_flight`) before
//! any pose of the new frame is used.
//!
//! A world whose odometry can no longer be trusted is given up, its pose lost
//! at once:
//! - [`POSE_GAP_NS`] without a pose: the odometry predicts each scan with its
//!   last motion, whatever the drone did in the gap;
//! - a yaw that leaves the flight controller's turn ([`YAW_TOLERANCE_RAD`]):
//!   a scan registered at the wrong heading;
//! - [`UNMATCHED_GIVE_UP`] scans in a row of which too few points
//!   ([`MIN_INLIERS`]) lie on the map (each of them is lost already).

use std::collections::VecDeque;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::Arc;

use ados_mapping_pose::fc_ekf::FcEkfPose;
use ados_mapping_pose::{diagonal_cov, se3, PoseEstimate, PoseQuality, PoseTrack};
use ados_mapping_protocol::capture::{PoseHealthReason, PoseSource, VioHealth};

use super::wire::{parse_line, ChildPose};
use crate::nav::frames::flu_to_frd_rot;

/// Poses at the start of a world, while the local map fills, that are
/// reported `Degraded`, or `Lost` when the world follows another.
pub const INIT_POSES: u32 = 3;
/// `eig_min / eig_max` below this is a degenerate (corridor-like) scan.
pub const DEGENERATE_RATIO: f64 = 0.05;
/// Poses further apart than this are in different worlds.
pub const POSE_GAP_NS: u64 = 500_000_000;
/// A pose with a smaller share of its scan on the map is lost.
pub const MIN_INLIERS: f64 = 0.3;
/// Such poses in a row after which the world is given up (1 s at 10 Hz).
pub const UNMATCHED_GIVE_UP: u32 = 10;
/// Over [`YAW_WINDOW_NS`] the odometry's yaw may leave the flight
/// controller's turn by at most this, radians (5 degrees), ...
pub const YAW_TOLERANCE_RAD: f64 = 5.0 * std::f64::consts::PI / 180.0;
/// ... plus the fastest turn in the window times this, seconds: the clocks of
/// the LiDAR and the flight controller agree to a few tens of milliseconds.
const YAW_RATE_SLACK_S: f64 = 0.05;
const YAW_WINDOW_NS: u64 = 1_000_000_000;

/// Nominal covariance by health: KISS-ICP reports none.
pub fn nominal_cov(health: VioHealth) -> [f64; 36] {
    match health {
        VioHealth::Good => diagonal_cov(0.05, 0.01),
        VioHealth::Degraded => diagonal_cov(0.5, 0.05),
        VioHealth::Lost => diagonal_cov(5.0, 0.5),
    }
}

fn mat4_mul(a: &[f64; 16], b: &[f64; 16]) -> [f64; 16] {
    let (ra, ta) = se3::from_mat4(a);
    let (rb, tb) = se3::from_mat4(b);
    let t = se3::mat_vec(&ra, tb);
    se3::to_mat4(
        &se3::mat_mul(&ra, &rb),
        [t[0] + ta[0], t[1] + ta[1], t[2] + ta[2]],
    )
}

fn mat4_inv(m: &[f64; 16]) -> [f64; 16] {
    let (r, t) = se3::from_mat4(m);
    let rt = se3::transpose(&r);
    let ti = se3::mat_vec(&rt, t);
    se3::to_mat4(&rt, [-ti[0], -ti[1], -ti[2]])
}

/// `T_first_body` from the odometry's `T_w_l`: the body in its own frame at
/// the world's first scan, `T_body_lidar * T_w_l * inv(T_body_lidar)`, so it
/// starts at the origin with identity attitude.
pub fn world_from_body(t_w_l: &[f64; 16], t_body_lidar: &[f64; 16]) -> [f64; 16] {
    mat4_mul(&mat4_mul(t_body_lidar, t_w_l), &mat4_inv(t_body_lidar))
}

/// The smallest rotation that levels the frame `r` (world from body, FLU) is
/// given in, from the attitude `r_ned_frd` the flight controller had then:
/// it turns the body's up, seen in that frame, onto z. A drone that was
/// pitched or rolled at the world's first scan would otherwise pass that
/// tilt on to every pose and scan placed in it. `None` for an attitude that
/// is upside down in the frame.
pub fn levelling(r: &[f64; 9], r_ned_frd: &[f64; 9]) -> Option<[f64; 9]> {
    // World up in the body FLU frame: minus the NED down row, FRD to FLU.
    let up_body = [-r_ned_frd[6], r_ned_frd[7], r_ned_frd[8]];
    let [x, y, z] = se3::mat_vec(r, up_body);
    let k = 1.0 / (1.0 + z);
    (z > -0.9).then_some([
        1.0 - k * x * x,
        -k * x * y,
        -x,
        -k * x * y,
        1.0 - k * y * y,
        -y,
        x,
        y,
        z,
    ])
}

/// Why a pose is lost although its odometry answered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Fault {
    /// More than [`POSE_GAP_NS`] since the pose before.
    Gap,
    /// The yaw left the flight controller's turn.
    Yaw,
    /// Too little of the scan lies on the map.
    Unmatched,
}

impl Fault {
    fn reason(self) -> PoseHealthReason {
        match self {
            Fault::Gap => PoseHealthReason::MapWarmup,
            Fault::Yaw => PoseHealthReason::HeadingUnconfirmed,
            Fault::Unmatched => PoseHealthReason::ScanUnmatched,
        }
    }
}

/// One pose's yaw: its host ns, the yaw (radians, clockwise) and the flight
/// controller's turn rate since the pose before, rad/s.
type Yaw = (u64, f64, f64);

/// The poses of one run of the child, over the worlds it works in.
pub struct WorldPoses {
    t_body_lidar: [f64; 16],
    fc: FcEkfPose,
    /// The world the next scan is sent in; raised to give one up.
    wanted: Arc<AtomicU32>,
    /// The world of the last pose, and the poses of it so far.
    world: u32,
    seen: u32,
    /// The rotation levelling this world, from the first of its poses the
    /// flight controller's attitude is known at; none without one (a node
    /// with no flight controller).
    level: Option<[f64; 9]>,
    last_ns: Option<u64>,
    yaws: VecDeque<Yaw>,
    /// Unmatched poses in a row.
    unmatched: u32,
}

impl WorldPoses {
    /// The poses of a run whose scans are sent in world `wanted`, levelled
    /// and checked with the flight controller's attitude from `fc`.
    pub fn new(t_body_lidar: [f64; 16], fc: FcEkfPose, wanted: Arc<AtomicU32>) -> Self {
        Self {
            t_body_lidar,
            fc,
            world: wanted.load(Ordering::Acquire),
            wanted,
            seen: 0,
            level: None,
            last_ns: None,
            yaws: VecDeque::new(),
            unmatched: 0,
        }
    }

    /// Apply one answer of the child to the track; returns whether it was a
    /// pose.
    pub fn on_line(&mut self, track: &PoseTrack, line: &str) -> bool {
        let Some(p) = parse_line(line) else {
            tracing::debug!(line, "kiss_icp_live: unparsed line");
            return false;
        };
        if p.world != self.world {
            self.world = p.world;
            self.seen = 0;
            self.level = None;
            self.last_ns = None;
            self.yaws.clear();
            self.unmatched = 0;
        }
        self.seen = self.seen.saturating_add(1);
        let (r, t) = se3::from_mat4(&world_from_body(&p.t_w_l, &self.t_body_lidar));
        if self.level.is_none() {
            self.level = self
                .fc
                .attitude_at(p.t_ns)
                .and_then(|att| levelling(&r, &att));
        }
        let (r, t) = match &self.level {
            Some(l) => (se3::mat_mul(l, &r), se3::mat_vec(l, t)),
            None => (r, t),
        };
        let given_up = self.world != self.wanted.load(Ordering::Acquire);
        let fault = if given_up { None } else { self.check(&p, &r) };
        let (health, health_reason) = match fault {
            Some(f) => (VioHealth::Lost, Some(f.reason())),
            None if given_up || (self.seen <= INIT_POSES && self.world > 0) => {
                (VioHealth::Lost, Some(PoseHealthReason::MapWarmup))
            }
            None if self.seen <= INIT_POSES => (VioHealth::Degraded, None),
            None if p.degeneracy_ratio().is_some_and(|r| r >= DEGENERATE_RATIO) => {
                (VioHealth::Good, None)
            }
            None => (VioHealth::Degraded, None),
        };
        self.last_ns = Some(p.t_ns);
        track.push(PoseEstimate {
            t_ns: p.t_ns,
            r,
            t,
            cov: nominal_cov(health),
            source: PoseSource::Lidar,
            health,
            sigma_xy_m: None,
            heading_ok: true,
            health_reason,
        });
        // After its pose: a count without one would seat the map on the last
        // pose of the old world.
        track.set_quality(PoseQuality {
            degeneracy_ratio: p.degeneracy_ratio(),
            map_restarts: self.world,
            ..PoseQuality::default()
        });
        true
    }

    /// What is wrong with pose `p`, its levelled world-from-body `r`; gives
    /// its world up where the ones after it would be no better.
    fn check(&mut self, p: &ChildPose, r: &[f64; 9]) -> Option<Fault> {
        let gap = self
            .last_ns
            .is_some_and(|l| p.t_ns.saturating_sub(l) > POSE_GAP_NS);
        if gap {
            self.give_up(Fault::Gap);
            return Some(Fault::Gap);
        }
        // The map of a world's first poses is still sparse, and its first
        // scan has none.
        if self.seen <= INIT_POSES {
            return None;
        }
        if self.yaw_left_the_fc(p.t_ns, se3::frd_yaw(&flu_to_frd_rot(r))) {
            self.give_up(Fault::Yaw);
            return Some(Fault::Yaw);
        }
        if p.inliers >= MIN_INLIERS {
            self.unmatched = 0;
            return None;
        }
        self.unmatched += 1;
        if self.unmatched >= UNMATCHED_GIVE_UP {
            self.give_up(Fault::Unmatched);
        }
        Some(Fault::Unmatched)
    }

    fn give_up(&mut self, why: Fault) {
        tracing::warn!(world = self.world, ?why, "nav_lidar_odometry_started_over");
        self.wanted
            .store(self.world.saturating_add(1), Ordering::Release);
    }

    /// Whether the yaw of the pose at `t_ns` left the flight controller's
    /// turn over the window. Without its turn between two poses (no flight
    /// controller, or a gap in its attitudes) the window starts over.
    fn yaw_left_the_fc(&mut self, t_ns: u64, yaw: f64) -> bool {
        let Some(&(last, _, _)) = self.yaws.back() else {
            self.yaws.push_back((t_ns, yaw, 0.0));
            return false;
        };
        let turned = |from: u64| {
            self.fc
                .turn_between(from, t_ns)
                .filter(|&(_, bridged)| !bridged)
                .map(|(turn, _)| turn)
        };
        let Some(step) = turned(last) else {
            self.yaws.clear();
            self.yaws.push_back((t_ns, yaw, 0.0));
            return false;
        };
        let dt = t_ns.saturating_sub(last) as f64 * 1e-9;
        let rate = if dt > 0.0 { step.abs() / dt } else { 0.0 };
        let fastest = self.yaws.iter().skip(1).fold(rate, |m, y| m.max(y.2));
        let bound = YAW_TOLERANCE_RAD + YAW_RATE_SLACK_S * fastest;
        let left = self.yaws.iter().any(|&(from, was, _)| {
            turned(from).is_some_and(|turn| se3::wrap_pi(yaw - was - turn).abs() > bound)
        });
        self.yaws.push_back((t_ns, yaw, rate));
        while self
            .yaws
            .front()
            .is_some_and(|&(t, _, _)| t.saturating_add(YAW_WINDOW_NS) < t_ns)
        {
            self.yaws.pop_front();
        }
        left
    }
}
