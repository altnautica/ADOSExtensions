//! The child's answers turned into poses: the level of the world, the health
//! of each pose, and the odometry told to start over.

use std::f64::consts::FRAC_PI_2;

use ados_mapping_pose::fc_ekf::test_frames::att_turning;
use ados_mapping_protocol::capture::{PoseHealthReason, VioHealth};

use super::tests::{answer, line, translate, T_BODY_LIDAR};
use super::wire::ChildPose;
use super::world::{levelling, world_from_body, WorldPoses, INIT_POSES, UNMATCHED_GIVE_UP};
use super::*;
use ados_mapping_pose::se3;
use std::sync::atomic::AtomicU32;

const MS: u64 = 1_000_000;

/// `Rz(yaw) * Ry(pitch) * Rx(roll)`.
fn rpy(roll: f64, pitch: f64, yaw: f64) -> [f64; 9] {
    let turn = |a: f64, i: usize, j: usize| {
        let mut m = se3::IDENTITY;
        let (s, c) = a.sin_cos();
        (m[i * 3 + i], m[j * 3 + j]) = (c, c);
        (m[i * 3 + j], m[j * 3 + i]) = (-s, s);
        m
    };
    se3::mat_mul(
        &turn(yaw, 0, 1),
        &se3::mat_mul(&turn(pitch, 2, 0), &turn(roll, 1, 2)),
    )
}

/// The flight controller's attitude at 50 Hz over `[0, ms]`, turning at
/// `rate` rad/s from north, `R_ned_frd` = yaw then the fixed tilt.
fn fc(ms: u32, roll: f64, pitch: f64, rate: f64) -> FcEkfPose {
    let feed = FcEkfPose::new();
    for t in (0..=ms).step_by(20) {
        let r = rpy(roll, pitch, rate * f64::from(t) * 1e-3);
        let q = se3::quat_from_matrix(&r).map(|v| v as f32);
        feed.on_frame(&att_turning(t, q, rate as f32), u64::from(t) * MS);
    }
    feed
}

struct Rig {
    poses: WorldPoses,
    track: PoseTrack,
    wanted: Arc<AtomicU32>,
}

impl Rig {
    fn new(fc: FcEkfPose) -> Self {
        let wanted = Arc::new(AtomicU32::new(0));
        Self {
            poses: WorldPoses::new(T_BODY_LIDAR, fc, wanted.clone()),
            track: PoseTrack::new(),
            wanted,
        }
    }

    /// The health and its reason of the child's answer `p`.
    fn on(&mut self, p: ChildPose) -> (VioHealth, Option<PoseHealthReason>) {
        assert!(self.poses.on_line(&self.track, &line(&p)));
        let e = self.track.latest().expect("a pose");
        assert_eq!(e.t_ns, p.t_ns);
        assert_eq!(self.track.quality().map_restarts, p.world);
        (e.health, e.health_reason)
    }

    fn wanted(&self) -> u32 {
        self.wanted.load(Ordering::Acquire)
    }
}

fn still(ms: u64, world: u32) -> ChildPose {
    answer(ms * MS, translate(0.0, 0.0, 0.0), world)
}

const GOOD: (VioHealth, Option<PoseHealthReason>) = (VioHealth::Good, None);
const WARMUP: (VioHealth, Option<PoseHealthReason>) =
    (VioHealth::Lost, Some(PoseHealthReason::MapWarmup));

#[test]
fn the_world_is_the_body_frame_at_the_first_scan() {
    let w = world_from_body(&se3::to_mat4(&se3::IDENTITY, [0.0; 3]), &T_BODY_LIDAR);
    let (r, t) = se3::from_mat4(&w);
    assert!(se3::rotation_angle_between(&r, &se3::IDENTITY) < 1e-12);
    assert!(t.iter().all(|v| v.abs() < 1e-12), "{t:?}");
    // 1 m along the LiDAR's x axis is 1 m along body y.
    let (r, t) = se3::from_mat4(&world_from_body(&translate(1.0, 0.0, 0.0), &T_BODY_LIDAR));
    assert!(se3::rotation_angle_between(&r, &se3::IDENTITY) < 1e-12);
    assert!((t[0]).abs() < 1e-12 && (t[1] - 1.0).abs() < 1e-12 && t[2].abs() < 1e-12);
}

#[test]
fn levelling_turns_the_bodys_up_onto_z_and_nothing_else() {
    let att = rpy(0.2, -0.3, 1.1);
    let l = levelling(&se3::IDENTITY, &att).expect("upright");
    let up_body = [-att[6], att[7], att[8]];
    let up = se3::mat_vec(&l, up_body);
    assert!(up[0].abs() < 1e-12 && up[1].abs() < 1e-12 && (up[2] - 1.0).abs() < 1e-12);
    let tilt = up_body[2].acos();
    assert!((se3::rotation_angle_between(&l, &se3::IDENTITY) - tilt).abs() < 1e-9);
    assert!(levelling(&se3::IDENTITY, &rpy(3.1, 0.0, 0.0)).is_none());
}

/// Started over at 20 degrees nose-down and 10 degrees of roll, the odometry
/// answers the identity: the pose carries the tilt, and a move along the
/// tilted body's nose goes down.
#[test]
fn a_world_begun_on_a_tilted_drone_is_level() {
    let (roll, pitch) = (10f64.to_radians(), -20f64.to_radians());
    let mut rig = Rig::new(fc(1_000, roll, pitch, 0.0));
    rig.wanted.store(1, Ordering::Release);
    rig.on(still(500, 1));
    let e = rig.track.latest().unwrap();
    let r = crate::nav::frames::flu_to_frd_rot(&e.r);
    assert!((r[7].atan2(r[8]) - roll).abs() < 1e-6, "roll");
    assert!(((-r[6]).asin() - pitch).abs() < 1e-6, "pitch");
    // 2 m along the body's nose, which is minus the LiDAR's y.
    rig.on(answer(600 * MS, translate(0.0, -2.0, 0.0), 1));
    let t = rig.track.latest().unwrap().t;
    assert!((t[2] - 2.0 * pitch.sin()).abs() < 1e-6, "{t:?}");
}

#[test]
fn without_a_flight_controller_the_world_stays_the_first_body_frame() {
    let mut rig = Rig::new(FcEkfPose::new());
    assert_eq!(rig.on(still(0, 0)).0, VioHealth::Degraded);
    let e = rig.track.latest().unwrap();
    assert!(se3::rotation_angle_between(&e.r, &se3::IDENTITY) < 1e-12);
}

#[test]
fn health_follows_the_warm_up_and_the_degeneracy() {
    let mut rig = Rig::new(FcEkfPose::new());
    for k in 0..u64::from(INIT_POSES) {
        assert_eq!(rig.on(still(100 * k, 0)), (VioHealth::Degraded, None));
    }
    assert_eq!(rig.on(still(300, 0)), GOOD);
    let corridor = ChildPose {
        eig: [0.01, 3.0, 4.0],
        ..still(400, 0)
    };
    assert_eq!(rig.on(corridor), (VioHealth::Degraded, None));
    assert_eq!(rig.track.quality().degeneracy_ratio, Some(0.0025));
    let empty = ChildPose {
        n: 0,
        ..still(500, 0)
    };
    assert_eq!(rig.on(empty), (VioHealth::Degraded, None));
    // A world after the first: lost until the map is seated in it.
    rig.wanted.store(1, Ordering::Release);
    for k in 0..u64::from(INIT_POSES) {
        assert_eq!(rig.on(still(600 + 100 * k, 1)), WARMUP);
    }
    assert_eq!(rig.on(still(900, 1)), GOOD);
    assert!(!rig.poses.on_line(&rig.track, "not json"));
}

/// Half a second without a pose is flown on; longer, and the odometry starts
/// over: the poses still coming from the old world are lost.
#[test]
fn a_gap_over_half_a_second_loses_the_pose_and_starts_over() {
    let mut rig = Rig::new(FcEkfPose::new());
    for k in 0..5 {
        rig.on(still(100 * k, 0));
    }
    assert_eq!(rig.on(still(900, 0)), GOOD);
    assert_eq!(rig.wanted(), 0);
    assert_eq!(rig.on(still(1_401, 0)), WARMUP);
    assert_eq!(rig.wanted(), 1, "the next scan starts a new world");
    assert_eq!(rig.on(still(1_500, 0)), WARMUP, "a scan sent before it");
    assert_eq!(rig.wanted(), 1);
    assert_eq!(rig.on(still(1_600, 1)), WARMUP);
}

/// A scan that lies elsewhere than the map is lost, the next one that lies on
/// it is not; a second of them starts the odometry over.
#[test]
fn a_scan_off_the_map_is_lost_and_a_second_of_them_starts_over() {
    let mut rig = Rig::new(FcEkfPose::new());
    let off = |ms: u64| ChildPose {
        inliers: 0.2,
        ..still(ms, 0)
    };
    let unmatched = (VioHealth::Lost, Some(PoseHealthReason::ScanUnmatched));
    for k in 0..5 {
        rig.on(still(100 * k, 0));
    }
    assert_eq!(rig.on(off(500)), unmatched);
    assert_eq!(rig.on(still(600, 0)), GOOD);
    for k in 1..=u64::from(UNMATCHED_GIVE_UP) {
        assert_eq!(rig.wanted(), 0);
        assert_eq!(rig.on(off(600 + 100 * k)), unmatched);
    }
    assert_eq!(rig.wanted(), 1);
}

/// Through a 90 degree/s turn the odometry's yaw follows the flight
/// controller's; one that stands still is lost and starts over.
#[test]
fn a_yaw_that_leaves_the_flight_controllers_turn_is_lost_and_starts_over() {
    let turning = |ms: u64, rate: f64| {
        // Clockwise for the flight controller is minus z in the FLU world.
        let r = rpy(0.0, 0.0, -rate * ms as f64 * 1e-3);
        answer(ms * MS, se3::to_mat4(&r, [0.0; 3]), 0)
    };
    let mut rig = Rig::new(fc(2_000, 0.0, 0.0, FRAC_PI_2));
    for k in 0..20 {
        // Its clock 20 ms off the flight controller's.
        let p = ChildPose {
            t_ns: (100 * k + 20) * MS,
            ..turning(100 * k, FRAC_PI_2)
        };
        let h = rig.on(p).0;
        assert_eq!(h == VioHealth::Good, k >= u64::from(INIT_POSES), "scan {k}");
    }
    let mut rig = Rig::new(fc(2_000, 0.0, 0.0, FRAC_PI_2));
    let lost = (0..20)
        .map(|k| rig.on(turning(100 * k, 0.0)))
        .position(|h| h.0 == VioHealth::Lost)
        .expect("lost");
    assert!(lost < 8, "after {lost} scans");
    assert_eq!(rig.wanted(), 1);
    assert_eq!(
        rig.track
            .pose_at(100 * lost as u64 * MS)
            .unwrap()
            .health_reason,
        Some(PoseHealthReason::HeadingUnconfirmed)
    );
}
