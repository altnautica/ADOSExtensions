use std::f64::consts::PI;

use ados_mapping_protocol::capture::nav::OCCUPANCY_OCCUPIED;
use ados_mapping_protocol::capture::{
    ComputePlacement, NavPoseSource, PoseHealthReason, PoseSource, VioHealth,
};

use super::*;
use ados_mapping_pose::se3;

fn settings(placement: ComputePlacement) -> NavSettings {
    NavSettings {
        placement,
        budget: Budget::from_mb(64),
        pose_interval_ms: 33,
        takeoff_heading_rad: None,
    }
}

fn estimate(x: f64, y: f64, yaw: f64) -> PoseEstimate {
    let (s, c) = yaw.sin_cos();
    PoseEstimate {
        t_ns: 0,
        r: [c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0],
        t: [x, y, 0.25],
        cov: [0.0; 36],
        source: PoseSource::Lidar,
        health: VioHealth::Good,
        sigma_xy_m: None,
        heading_ok: true,
        health_reason: None,
    }
}

/// A ring of returns 3.02 m around the sensor (FLU), 500 points.
fn ring() -> LidarScan {
    let points: Vec<[f32; 3]> = (0..500)
        .map(|k| {
            let a = 2.0 * std::f32::consts::PI * k as f32 / 500.0;
            [3.02 * a.cos(), 3.02 * a.sin(), 0.0]
        })
        .collect();
    LidarScan {
        sensor_id: "lidar0".into(),
        t_ns: 1,
        t_offset_ns: vec![0; points.len()],
        intensity: vec![50; points.len()],
        points,
    }
}

fn mount() -> [f64; 16] {
    se3::to_mat4(&se3::IDENTITY, [0.0, 0.0, 0.0])
}

#[test]
fn the_pose_is_published_in_map_ned_at_the_configured_interval() {
    // The FC heading equals the SLAM heading here, so map_ned = map_frd.
    let mut nav = NavMap::new(settings(ComputePlacement::Hybrid));
    let pd = nav
        .on_pose(
            &at(estimate(1.0, 2.0, PI / 2.0), 1_000),
            Some(10.0),
            Some(-PI / 2.0),
            1_000,
            0,
        )
        .expect("always publishes with no session");
    assert_eq!(pd.pose.t[0], 1.0);
    assert_eq!(pd.pose.t[1], -2.0, "FLU left is FRD negative y");
    assert_eq!(pd.pose.t[2], 0.0, "z is the FC height above the first pose");
    // A left turn (FLU yaw +90°) reads -90° in FRD.
    assert!((pd.pose.r[3].atan2(pd.pose.r[0]) + PI / 2.0).abs() < 1e-12);
    assert_eq!(pd.source, NavPoseSource::LidarPlanar);
    assert_eq!(pd.frame, NavFrame::MapNed);

    assert!(nav
        .on_pose(
            &at(estimate(1.0, 2.0, 0.0), 1_010),
            Some(10.0),
            None,
            1_020,
            0
        )
        .is_none());
    let up = nav
        .on_pose(
            &at(estimate(1.0, 2.0, 0.0), 1_034),
            Some(12.5),
            None,
            1_034,
            0,
        )
        .unwrap();
    assert_eq!(up.pose.t[2], -2.5, "climbing 2.5 m is FRD z -2.5");
}

/// The estimator's horizontal uncertainty rides on the published pose, and
/// an estimator that reports none publishes none.
#[test]
fn the_pose_carries_the_estimators_horizontal_sigma() {
    let mut nav = NavMap::new(settings(ComputePlacement::Hybrid));
    let mut e = at(estimate(0.0, 0.0, 0.0), 0);
    e.sigma_xy_m = Some(0.65);
    let pd = nav.on_pose(&e, Some(0.0), Some(0.0), 0, 0).unwrap();
    assert_eq!(pd.sigma_xy_m, Some(0.65));
    let pd = nav
        .on_pose(
            &at(estimate(0.0, 0.0, 0.0), 1_000),
            Some(0.0),
            Some(0.0),
            1_000,
            0,
        )
        .unwrap();
    assert_eq!(pd.sigma_xy_m, None);
}

/// The matcher's map starting over (at the first `RAW_IMU`) latches the
/// north afresh from the FC heading, once per restart.
#[test]
fn a_restarted_map_latches_its_north_afresh_once() {
    let mut nav = NavMap::new(settings(ComputePlacement::Hybrid));
    let pose = |nav: &mut NavMap, x: f64, heading: f64, t_ms: i64| {
        nav.on_pose(
            &at(estimate(x, 0.0, 0.0), t_ms),
            Some(0.0),
            Some(heading),
            t_ms,
            0,
        );
    };
    pose(&mut nav, 0.0, 0.0, 0);
    pose(&mut nav, 5.0, 0.0, 100);
    pose(&mut nav, 5.0, 1.0, 200);
    assert_eq!(
        nav.map_yaw(),
        Some(0.0),
        "fixed once the vehicle left the spot"
    );
    nav.restart_heading_at(7);
    assert_eq!(nav.map_yaw(), None, "no north until the next pose");
    pose(&mut nav, 5.0, 1.0, 300);
    assert_eq!(nav.map_yaw(), Some(1.0));
    pose(&mut nav, 10.0, 1.0, 400);
    nav.restart_heading_at(7);
    pose(&mut nav, 10.0, 2.0, 500);
    assert_eq!(nav.map_yaw(), Some(1.0), "the same restart is taken once");
}

/// The FC during an outage of the pose, as [`FcEkfPose`] receives it at
/// 50 Hz until 1.7 s: heading 30° until 1 s, then turning right at 90°/s
/// (that turn's yaw at `ms`, radians, is returned too), and its EKF's yaw
/// reset by [`FC_YAW_RESET_DEG`] at 1.1 s, which its rate does not see;
/// with `moving` its EKF goes 3 m north and 4 m east from 0.1 s to 1.5 s,
/// else it reports no position.
fn fc_through_an_outage(moving: bool) -> (FcEkfPose, impl Fn(u32) -> f64) {
    use ados_mapping_pose::fc_ekf::test_frames::{att_turning, pos};
    let yaw = |ms: u32| (30.0 + 90.0 * ms.saturating_sub(1_000) as f64 / 1e3).to_radians();
    let fc = FcEkfPose::new();
    for ms in (0..=1_700u32).step_by(20) {
        let reset = if ms >= 1_100 {
            FC_YAW_RESET_DEG.to_radians()
        } else {
            0.0
        };
        let h = (yaw(ms) + reset) / 2.0;
        // The rate steps at 1 s: its mean there keeps the integral exact.
        let rate = match ms {
            0..1_000 => 0.0,
            1_000 => 45.0,
            _ => 90.0,
        };
        let q = [h.cos() as f32, 0.0, 0.0, h.sin() as f32];
        fc.on_frame(
            &att_turning(ms, q, (rate as f32).to_radians()),
            ms as u64 * 1_000_000,
        );
        if moving {
            let k = (ms.clamp(100, 1_500) - 100) as f32 / 1_400.0;
            fc.on_frame(
                &pos(ms, [20.0 + 3.0 * k, -7.0 + 4.0 * k, -2.0]),
                ms as u64 * 1_000_000,
            );
        }
    }
    (fc, yaw)
}

/// The FC EKF's yaw reset during [`fc_through_an_outage`].
const FC_YAW_RESET_DEG: f64 = 7.0;

/// `[north, east]` turned clockwise by `deg`.
fn turned(v: [f64; 2], deg: f64) -> [f64; 2] {
    let (s, c) = deg.to_radians().sin_cos();
    [c * v[0] - s * v[1], s * v[0] + c * v[1]]
}

/// The matcher's map starting over in flight (a heading a gap left
/// unmeasured was not re-confirmed in time) is placed from the FC's change
/// over the outage. Its heading is the last pose not lost's, turned by the
/// FC's turn (its rate integrated) to the restart pose's own time: mid-turn
/// at 90°/s, with the newest attitude 0.5 s (45°) later, the FC's own
/// heading 60° off the declared north and a 7° EKF yaw reset in between.
/// The pose is the last one not lost, moved by the FC's position change
/// since, turned into the map's north (53° from the FC's then), not where
/// the matcher carried it blind; and so is each pose while the new map
/// warms up lost, wherever the matcher tracks it. The new north stays
/// fixed after, and a pose that is not lost ends the placing. A degraded
/// pose before the gap was noticed (a scan the IMU did not reach, matched
/// on a stale prior, 80° and 15 m off) is never placed from.
#[test]
fn a_map_restarted_in_flight_is_placed_from_the_fc_over_the_outage() {
    let mut nav = NavMap::new(NavSettings {
        takeoff_heading_rad: Some(PI / 2.0),
        ..settings(ComputePlacement::Onboard)
    });
    let pose = |nav: &mut NavMap, e: &PoseEstimate| {
        let t_ms = (e.t_ns / 1_000_000) as i64;
        nav.on_pose(e, Some(0.0), Some(0.0), t_ms, 0).expect("due")
    };
    pose(&mut nav, &at(estimate(0.0, 0.0, 0.0), 0));
    let before = pose(&mut nav, &at(estimate(10.0, 0.0, 0.0), 100)).pose.t;
    assert!(
        (before[0]).abs() < 1e-9 && (before[1] - 10.0).abs() < 1e-9,
        "{before:?}"
    );
    let mut stalled = at(estimate(25.0, 5.0, 1.4), 150);
    stalled.health = VioHealth::Degraded;
    stalled.heading_ok = false;
    pose(&mut nav, &stalled);
    let (fc, fc_yaw) = fc_through_an_outage(true);
    // The restart pose describes its scan at 1.2 s; the matcher carried it
    // blind and left it where it was at 0.1 s.
    let mut lost = at(estimate(10.0, 0.0, 0.0), 1_200);
    lost.health = VioHealth::Lost;
    nav.on_matcher_pose(&lost, true, Some(0.0), Some(&fc));
    let yaw0 = nav.map_yaw().expect("a north");
    // The map's own north carried over: the last trusted pose's heading (the
    // declared 90°, not the FC's 30°) turned by the FC's turn to the
    // restart pose's own time, not by its yaw reset.
    let want_yaw = PI / 2.0 + fc_yaw(1_200) - fc_yaw(100);
    let off = wrap_pi(yaw0 - want_yaw).to_degrees();
    assert!(
        off.abs() < 0.1,
        "north {off:+.2}° off the map's own carried over"
    );
    assert_eq!(nav.north(), Some(MapNorth::Declared));
    let near = |got: [f64; 3], want: [f64; 2]| {
        assert!(
            (got[0] - want[0]).abs() < 1e-2 && (got[1] - want[1]).abs() < 1e-2,
            "at {got:?}, not {want:?}"
        );
    };
    let fc_off = 90.0 - (30.0 + FC_YAW_RESET_DEG);
    let at_f = |f: f64| {
        let d = turned([3.0 * f, 4.0 * f], fc_off);
        [before[0] + d[0], before[1] + d[1]]
    };
    near(pose(&mut nav, &lost).pose.t, at_f(1_100.0 / 1_400.0));
    // Warming up, the new map tracks the drone 0.5 m short: placed from the
    // FC again.
    let mut warm = at(estimate(10.5, 0.0, 0.0), 1_500);
    warm.health = VioHealth::Lost;
    nav.on_matcher_pose(&warm, false, Some(0.0), Some(&fc));
    let want = at_f(1.0);
    near(pose(&mut nav, &warm).pose.t, want);
    let good = at(estimate(11.5, 0.0, 0.0), 1_600);
    nav.on_matcher_pose(&good, false, Some(0.0), Some(&fc));
    near(
        pose(&mut nav, &good).pose.t,
        [want[0] + yaw0.cos(), want[1] + yaw0.sin()],
    );
    // Lost again later: the map is not placed again.
    let mut later = at(estimate(12.5, 0.0, 0.0), 1_700);
    later.health = VioHealth::Lost;
    nav.on_matcher_pose(&later, false, Some(0.0), Some(&fc));
    near(
        pose(&mut nav, &later).pose.t,
        [want[0] + 2.0 * yaw0.cos(), want[1] + 2.0 * yaw0.sin()],
    );
    assert_eq!(
        nav.map_yaw(),
        Some(yaw0),
        "fixed: the north does not follow the FC"
    );
}

/// The FC in a featureless corridor, as [`FcEkfPose`] receives it at 50 Hz
/// until 40 s: heading 30° until 39 s, then a turn right at 90°/s for
/// 0.5 s that the matcher's map misses.
fn fc_down_a_corridor() -> FcEkfPose {
    use ados_mapping_pose::fc_ekf::test_frames::att_turning;
    let fc = FcEkfPose::new();
    for ms in (0..=40_000u32).step_by(20) {
        let turn = 90.0 * (ms.clamp(39_000, 39_500) - 39_000) as f64 / 1e3;
        let rate = if (39_000..39_500).contains(&ms) {
            90.0f32
        } else {
            0.0
        };
        let h = (30.0 + turn).to_radians() / 2.0;
        let q = [h.cos() as f32, 0.0, 0.0, h.sin() as f32];
        fc.on_frame(
            &att_turning(ms, q, rate.to_radians()),
            ms as u64 * 1_000_000,
        );
    }
    fc
}

/// Down a featureless corridor no pose is good past 6 s: the matcher's
/// poses are degraded but their heading measured. A restart 34 s later,
/// past the FC's attitude history from the last good pose, still carries
/// the map's north from the last degraded pose with a measured heading,
/// turned by the FC's 45° turn the matcher missed, never the matcher's
/// guess through it.
#[test]
fn a_map_restarted_long_after_its_last_good_pose_keeps_the_north() {
    let mut nav = NavMap::new(NavSettings {
        takeoff_heading_rad: Some(PI / 2.0),
        ..settings(ComputePlacement::Onboard)
    });
    let pose = |nav: &mut NavMap, e: &PoseEstimate| {
        let t_ms = (e.t_ns / 1_000_000) as i64;
        nav.on_pose(e, Some(0.0), Some(0.0), t_ms, 0).expect("due")
    };
    for s in 0..=38u32 {
        let mut e = at(estimate(s as f64, 0.0, 0.0), s as i64 * 1_000);
        if s > 6 {
            e.health = VioHealth::Degraded;
        }
        pose(&mut nav, &e);
    }
    let fc = fc_down_a_corridor();
    // The matcher's guess through the turn: no turn at all.
    let mut lost = at(estimate(40.0, 0.0, 0.0), 40_000);
    lost.health = VioHealth::Lost;
    nav.on_matcher_pose(&lost, true, Some(0.0), Some(&fc));
    let want = PI / 2.0 + 45f64.to_radians();
    let off = wrap_pi(nav.map_yaw().expect("a north") - want).to_degrees();
    assert!(
        off.abs() < 0.1,
        "north {off:+.2}° off the map's own carried over"
    );
    let mut next = at(estimate(40.5, 0.0, 0.0), 40_100);
    next.health = VioHealth::Degraded;
    let pd = pose(&mut nav, &next);
    assert_eq!(pd.health, VioHealth::Degraded);
    let heading = frd_yaw(&pd.pose.r);
    assert!(
        wrap_pi(heading - want).abs() < 0.1f64.to_radians(),
        "heading {:.2}°",
        heading.to_degrees()
    );
}

/// A pose the matcher flagged as unmeasured along the corridor (the motion
/// prior coasting there), or as slid against the optical flow, is never the
/// one a restart is placed from, however its heading reads: past 30 s the
/// poses carry a reason and a heading 20° off, and the restart still
/// carries the north from the last degraded pose without one.
#[test]
fn a_restart_is_never_placed_from_a_pose_with_a_health_reason() {
    for reason in [
        PoseHealthReason::CorridorUnmeasured,
        PoseHealthReason::FlowDisagrees,
    ] {
        let mut nav = NavMap::new(NavSettings {
            takeoff_heading_rad: Some(PI / 2.0),
            ..settings(ComputePlacement::Onboard)
        });
        let pose = |nav: &mut NavMap, e: &PoseEstimate| {
            let t_ms = (e.t_ns / 1_000_000) as i64;
            nav.on_pose(e, Some(0.0), Some(0.0), t_ms, 0).expect("due")
        };
        for s in 0..=38u32 {
            let flagged = s > 30;
            let yaw = if flagged { 20f64.to_radians() } else { 0.0 };
            let mut e = at(estimate(s as f64, 0.0, yaw), s as i64 * 1_000);
            if s > 6 {
                e.health = VioHealth::Degraded;
            }
            e.health_reason = flagged.then_some(reason);
            let pd = pose(&mut nav, &e);
            assert_eq!(pd.health_reason, e.health_reason, "published as is");
        }
        let fc = fc_down_a_corridor();
        let mut lost = at(estimate(40.0, 0.0, 0.0), 40_000);
        lost.health = VioHealth::Lost;
        nav.on_matcher_pose(&lost, true, Some(0.0), Some(&fc));
        let want = PI / 2.0 + 45f64.to_radians();
        let off = wrap_pi(nav.map_yaw().expect("a north") - want).to_degrees();
        assert!(
            off.abs() < 0.1,
            "{reason:?}: north {off:+.2}° off the last pose without a reason"
        );
    }
}

/// While the FC's attitude history reaches back to the last good pose, a
/// restart is placed from it, not from a later degraded pose whose heading
/// was measured but matched 3° off on a degenerate scan.
#[test]
fn a_map_restarted_within_the_fc_history_is_placed_from_the_last_good_pose() {
    let mut nav = NavMap::new(NavSettings {
        takeoff_heading_rad: Some(PI / 2.0),
        ..settings(ComputePlacement::Onboard)
    });
    let pose = |nav: &mut NavMap, e: &PoseEstimate| {
        let t_ms = (e.t_ns / 1_000_000) as i64;
        nav.on_pose(e, Some(0.0), Some(0.0), t_ms, 0).expect("due")
    };
    pose(&mut nav, &at(estimate(0.0, 0.0, 0.0), 0));
    pose(&mut nav, &at(estimate(10.0, 0.0, 0.0), 100));
    let mut slid = at(estimate(10.5, 0.0, 3f64.to_radians()), 150);
    slid.health = VioHealth::Degraded;
    pose(&mut nav, &slid);
    let (fc, fc_yaw) = fc_through_an_outage(false);
    let mut lost = at(estimate(10.5, 0.0, 0.0), 1_500);
    lost.health = VioHealth::Lost;
    nav.on_matcher_pose(&lost, true, Some(0.0), Some(&fc));
    let want = PI / 2.0 + fc_yaw(1_500) - fc_yaw(100);
    let off = wrap_pi(nav.map_yaw().expect("a north") - want).to_degrees();
    assert!(
        off.abs() < 0.1,
        "north {off:+.2}° off the last good pose's carried over"
    );
}

/// Without the FC's turn since the trusted pose the restarted map's north
/// is unknown: its poses are lost, never fused, and it is never painted.
#[test]
fn a_map_restarted_without_the_fc_turn_stays_lost() {
    let mut nav = NavMap::new(NavSettings {
        takeoff_heading_rad: Some(PI / 2.0),
        ..settings(ComputePlacement::Onboard)
    });
    let pose = |nav: &mut NavMap, e: &PoseEstimate| {
        let t_ms = (e.t_ns / 1_000_000) as i64;
        nav.on_pose(e, Some(0.0), Some(0.0), t_ms, 0).expect("due")
    };
    pose(&mut nav, &at(estimate(0.0, 0.0, 0.0), 0));
    let mut lost = at(estimate(1.0, 0.0, 0.0), 1_000);
    lost.health = VioHealth::Lost;
    nav.on_matcher_pose(&lost, true, Some(0.0), None);
    assert!(nav.north_unknown(), "blind after a restart without the FC");
    for (t_ms, health) in [(1_100, VioHealth::Degraded), (1_200, VioHealth::Good)] {
        let mut e = at(estimate(1.5, 0.0, 0.0), t_ms);
        e.health = health;
        assert_eq!(
            pose(&mut nav, &e).health,
            VioHealth::Lost,
            "{health:?} at {t_ms} ms"
        );
    }
    // The GNSS fit takes none of its poses.
    for k in 0..50 {
        nav.on_gnss_ref(
            &at(estimate(2.0 + k as f64, 0.0, 0.0), 1_300 + k * 100),
            [k as f64, 0.0],
        );
    }
    assert!(
        nav.align.fit().is_none(),
        "a blind map's poses fed the GNSS fit"
    );
    assert!(nav.north_unknown());
}

/// An FC feed that has heard the autopilot's heartbeat (`armed` or not)
/// after one attitude long before the poses (the feed's autopilot known)
/// and nothing since: its IMU feed stalled, no attitude reaches back to any
/// pose.
fn fc_stalled(armed: bool) -> FcEkfPose {
    use ados_mapping_pose::fc_ekf::test_frames::{att, heartbeat};
    let fc = FcEkfPose::new();
    fc.on_frame(&att(0, [1.0, 0.0, 0.0, 0.0]), 0);
    fc.on_frame(&heartbeat(armed), 0);
    fc
}

/// Ten good poses on the take-off spot, the FC heading `fc_heading`, then
/// the matcher's restart a few millimetres away with `fc` as its feed.
fn restarted_on_the_spot(nav: &mut NavMap, fc_heading: f64, fc: &FcEkfPose) {
    for k in 0..10 {
        let e = at(estimate(0.0, 0.0, 0.0), k * 100);
        let pd = nav.on_pose(&e, Some(0.0), Some(fc_heading), k * 100, 0);
        assert_eq!(pd.expect("due").health, VioHealth::Good);
    }
    let mut restart = at(estimate(-0.02, 0.004, 0.0), 1_500);
    restart.health = VioHealth::Lost;
    nav.on_matcher_pose(&restart, true, Some(0.0), Some(fc));
}

/// The logged take: on the ground at rest, disarmed, the map tracked good,
/// then the FC's IMU feed stalled, the heading went unconfirmed and the
/// matcher started its map over a few millimetres from where it stood, with
/// no FC attitude reaching back to the good pose. Still on the take-off
/// spot the north is the FC heading, as at the first pose: the map starts
/// over and latches it afresh. (Blind there, every pose stayed lost,
/// `ODOMETRY` stopped and ArduPilot's VisOdom pre-arm check never passed
/// again.)
#[test]
fn a_map_restarted_on_the_spot_after_a_trusted_pose_latches_its_north_afresh() {
    let heading = 17.2f64.to_radians();
    let mut nav = NavMap::new(settings(ComputePlacement::Onboard));
    restarted_on_the_spot(&mut nav, heading, &fc_stalled(false));
    assert!(!nav.north_unknown(), "blind on the take-off spot");
    let e = at(estimate(-0.02, 0.004, 0.0), 2_000);
    let pd = nav
        .on_pose(&e, Some(0.0), Some(heading), 2_000, 0)
        .expect("due");
    assert_eq!(pd.health, VioHealth::Good);
    assert_eq!(pd.north, Some(MapNorth::FcHeading));
    assert!(wrap_pi(frd_yaw(&pd.pose.r) - heading).abs() < 1e-9);
}

/// Armed (a hover just off the ground, still within the spot), the same
/// restart takes the in-flight path: without the FC's turn it is blind.
#[test]
fn an_armed_restart_on_the_spot_does_not_start_the_map_over() {
    let mut nav = NavMap::new(settings(ComputePlacement::Onboard));
    restarted_on_the_spot(&mut nav, 0.3, &fc_stalled(true));
    assert!(nav.north_unknown());
}

/// A declared take-off heading holds for the way the vehicle faced at its
/// first latch. Turned 90° on the spot (the FC heading from 0 to 90°) and
/// restarted, the new map's matcher frame starts at the new facing: the
/// north latched afresh is the declared heading turned by the FC's 90°,
/// so the vehicle faces declared + 90°, not the declared heading again.
#[test]
fn a_declared_map_restarted_on_the_spot_after_a_turn_carries_the_turn() {
    let declared = PI / 2.0;
    let mut nav = NavMap::new(NavSettings {
        takeoff_heading_rad: Some(declared),
        ..settings(ComputePlacement::Onboard)
    });
    restarted_on_the_spot(&mut nav, 0.0, &fc_stalled(false));
    assert!(!nav.north_unknown());
    let e = at(estimate(-0.02, 0.004, 0.0), 2_000);
    let pd = nav
        .on_pose(&e, Some(0.0), Some(PI / 2.0), 2_000, 0)
        .expect("due");
    assert_eq!(pd.north, Some(MapNorth::Declared));
    assert!(wrap_pi(frd_yaw(&pd.pose.r) - (declared + PI / 2.0)).abs() < 1e-9);
}

/// With a declared heading and no FC heading at its latch there is no turn
/// to carry: the restart on the spot takes the in-flight path (blind
/// without the FC's turn) rather than give the declared heading to the
/// vehicle's present facing.
#[test]
fn a_declared_map_without_the_fc_heading_at_its_latch_is_not_restarted_on_the_spot() {
    let mut nav = NavMap::new(NavSettings {
        takeoff_heading_rad: Some(PI / 2.0),
        ..settings(ComputePlacement::Onboard)
    });
    for k in 0..10 {
        let e = at(estimate(0.0, 0.0, 0.0), k * 100);
        nav.on_pose(&e, Some(0.0), None, k * 100, 0);
    }
    let mut restart = at(estimate(-0.02, 0.004, 0.0), 1_500);
    restart.health = VioHealth::Lost;
    nav.on_matcher_pose(&restart, true, Some(0.0), Some(&fc_stalled(false)));
    assert!(nav.north_unknown());
}

/// Without the FC's position over the outage, the restarted map keeps the
/// pose where the old map had it: `map_ned` does not jump.
#[test]
fn a_map_restarted_without_the_fc_position_keeps_the_pose() {
    let mut nav = NavMap::new(NavSettings {
        takeoff_heading_rad: Some(PI / 2.0),
        ..settings(ComputePlacement::Onboard)
    });
    let pose = |nav: &mut NavMap, e: &PoseEstimate| {
        let t_ms = (e.t_ns / 1_000_000) as i64;
        nav.on_pose(e, Some(0.0), Some(0.0), t_ms, 0).expect("due")
    };
    pose(&mut nav, &at(estimate(0.0, 0.0, 0.0), 0));
    let before = pose(&mut nav, &at(estimate(10.0, 0.0, 0.0), 100)).pose.t;
    let (fc, fc_yaw) = fc_through_an_outage(false);
    let mut lost = at(estimate(10.0, 0.0, 0.0), 1_500);
    lost.health = VioHealth::Lost;
    nav.restart_in_flight(&lost, Some(0.0), Some(&fc));
    let want_yaw = PI / 2.0 + fc_yaw(1_500) - fc_yaw(100);
    assert!(wrap_pi(nav.map_yaw().expect("a north") - want_yaw).abs() < 1.0f64.to_radians());
    let still = pose(&mut nav, &lost).pose.t;
    for k in 0..2 {
        assert!((still[k] - before[k]).abs() < 1e-9, "jumped to {still:?}");
    }
}

/// The FC at rest, as [`FcEkfPose`] receives it at 50 Hz until 6 s: heading
/// `heading` (radians), its EKF at the origin.
fn fc_at_rest(heading: f64) -> FcEkfPose {
    use ados_mapping_pose::fc_ekf::test_frames::{att, pos};
    let fc = FcEkfPose::new();
    let h = heading / 2.0;
    let q = [h.cos() as f32, 0.0, 0.0, h.sin() as f32];
    for ms in (0..=6_000u32).step_by(20) {
        fc.on_frame(&att(ms, q), ms as u64 * 1_000_000);
        fc.on_frame(&pos(ms, [0.0, 0.0, 0.0]), ms as u64 * 1_000_000);
    }
    fc
}

/// On the ground at rest, the capture's tick as the matcher drives it: the
/// first `RAW_IMU` starts the map over at 0.4 s, it warms up lost (no
/// trusted pose yet), a gap in the feed leaves its heading unmeasured, and
/// at 4.9 s, the heading not re-confirmed, the matcher starts its map over,
/// the vehicle a few millimetres from where it stood. The poses after it
/// go through `seen` the same way. Returns the descriptor of the pose at
/// 6 s, which the matcher reports good.
fn restart_at_rest(nav: &mut NavMap, fc: &FcEkfPose, heading: f64) -> PoseDescriptor {
    let mut seen = 0;
    let mut tick = |nav: &mut NavMap, e: &PoseEstimate, restarts: u32| {
        nav.restart_heading_at(400_000_000);
        nav.on_matcher_poses(
            std::slice::from_ref(e),
            restarts,
            &mut seen,
            Some(0.0),
            Some(fc),
        );
        let t_ms = (e.t_ns / 1_000_000) as i64;
        nav.on_pose(e, Some(0.0), Some(heading), t_ms, 0)
    };
    for k in 0..45 {
        let mut e = at(
            estimate(-0.0005 * k as f64, 0.0001 * k as f64, 0.0),
            410 + k * 100,
        );
        e.health = VioHealth::Lost;
        tick(nav, &e, 0);
    }
    let mut restart = at(estimate(-0.02, 0.004, 0.0), 4_910);
    restart.health = VioHealth::Lost;
    tick(nav, &restart, 1);
    for k in 1..10 {
        let mut e = at(estimate(-0.02, 0.004, 0.0), 4_910 + k * 100);
        e.health = VioHealth::Lost;
        tick(nav, &e, 1);
    }
    tick(nav, &at(estimate(-0.02, 0.004, 0.0), 6_000), 1).expect("due")
}

/// On the ground, a map the matcher started over before any trusted pose
/// has no north of its own to carry over: the north is the FC heading,
/// latched afresh as at the first pose. The map is not blind, its poses
/// are the matcher's, and the GNSS fit takes them.
#[test]
fn a_map_restarted_on_the_ground_before_a_trusted_pose_latches_its_north_afresh() {
    let heading = 17.2f64.to_radians();
    let fc = fc_at_rest(heading);
    let mut nav = NavMap::new(settings(ComputePlacement::Onboard));
    let pd = restart_at_rest(&mut nav, &fc, heading);
    assert!(!nav.north_unknown(), "blind on the ground");
    assert_eq!(pd.health, VioHealth::Good);
    assert_eq!(pd.north, Some(MapNorth::FcHeading));
    assert!(wrap_pi(frd_yaw(&pd.pose.r) - heading).abs() < 1e-9);
    for k in 0..50 {
        nav.on_gnss_ref(
            &at(estimate(k as f64, 0.0, 0.0), 6_100 + k * 100),
            [k as f64, 0.0],
        );
    }
    assert!(
        nav.align.fit().is_some(),
        "the GNSS fit took none of its poses"
    );
}

/// The same with a declared take-off heading: latched afresh, as at the
/// first pose.
#[test]
fn a_declared_map_restarted_on_the_ground_before_a_trusted_pose_latches_it_afresh() {
    let fc = fc_at_rest(0.3);
    let mut nav = NavMap::new(NavSettings {
        takeoff_heading_rad: Some(PI / 2.0),
        ..settings(ComputePlacement::Onboard)
    });
    let pd = restart_at_rest(&mut nav, &fc, 0.3);
    assert!(!nav.north_unknown(), "blind on the ground");
    assert_eq!(pd.health, VioHealth::Good);
    assert_eq!(pd.north, Some(MapNorth::Declared));
    assert!(wrap_pi(frd_yaw(&pd.pose.r) - PI / 2.0).abs() < 1e-9);
}

/// Off the take-off spot too (here climbed off it, the north fixed at the
/// FC's 0.3 rad), a restart before any pose was trusted has no north of
/// the map's own to keep: the next pose latches the FC heading then.
#[test]
fn a_map_restarted_off_the_spot_before_a_trusted_pose_latches_the_fc_heading_then() {
    let fc = fc_at_rest(0.3);
    let mut nav = NavMap::new(settings(ComputePlacement::Onboard));
    let mut lost = at(estimate(0.0, 0.0, 0.0), 100);
    lost.health = VioHealth::Lost;
    nav.on_pose(&lost, Some(0.0), Some(0.3), 100, 0);
    lost.t_ns = 200_000_000;
    nav.on_pose(&lost, Some(ON_SPOT_M + 0.1), Some(0.3), 200, 0);
    lost.t_ns = 1_000_000_000;
    nav.on_matcher_pose(&lost, true, Some(ON_SPOT_M + 0.1), Some(&fc));
    assert!(!nav.north_unknown());
    let pd = nav
        .on_pose(
            &at(estimate(0.0, 0.0, 0.0), 1_100),
            Some(3.0),
            Some(0.8),
            1_100,
            0,
        )
        .expect("published");
    assert_eq!(
        (pd.health, pd.north),
        (VioHealth::Good, Some(MapNorth::FcHeading))
    );
    assert!(wrap_pi(frd_yaw(&pd.pose.r) - 0.8).abs() < 1e-9);
}

/// A declared take-off heading holds only on the take-off spot: a map
/// restarted after the vehicle climbed off it, before any pose was trusted,
/// latches the FC heading then (0.8 rad), never the declared 90° at the
/// vehicle's heading now, which would be off by every turn since take-off.
/// A later restart keeps that: the take-off spot stays left.
#[test]
fn a_declared_map_restarted_off_the_take_off_spot_latches_the_fc_heading_then() {
    let fc = fc_at_rest(0.3);
    let mut nav = NavMap::new(NavSettings {
        takeoff_heading_rad: Some(PI / 2.0),
        ..settings(ComputePlacement::Onboard)
    });
    let mut lost = at(estimate(0.0, 0.0, 0.0), 100);
    lost.health = VioHealth::Lost;
    nav.on_pose(&lost, Some(0.0), Some(0.3), 100, 0);
    assert_eq!(nav.north(), Some(MapNorth::Declared));
    lost.t_ns = 200_000_000;
    nav.on_pose(&lost, Some(ON_SPOT_M + 0.1), Some(0.3), 200, 0);
    for t_ms in [1_000u64, 2_000] {
        lost.t_ns = t_ms * 1_000_000;
        nav.on_matcher_pose(&lost, true, Some(ON_SPOT_M + 0.1), Some(&fc));
        assert!(!nav.north_unknown());
        // Lost again: the next restart finds no trusted pose either.
        let mut warm = at(estimate(0.0, 0.0, 0.0), t_ms as i64 + 100);
        warm.health = VioHealth::Lost;
        let pd = nav
            .on_pose(&warm, Some(3.0), Some(0.8), t_ms as i64 + 100, 0)
            .expect("published");
        assert_eq!(pd.north, Some(MapNorth::FcHeading), "restart at {t_ms} ms");
        assert!(
            wrap_pi(frd_yaw(&pd.pose.r) - 0.8).abs() < 1e-9,
            "restart at {t_ms} ms"
        );
    }
}

/// A map started over before it has any north (no FC heading yet) has none
/// to lose: the first heading after it latches one, as at the first pose.
#[test]
fn a_map_restarted_before_its_first_north_latches_one() {
    let mut nav = NavMap::new(settings(ComputePlacement::Onboard));
    let mut lost = at(estimate(0.0, 0.0, 0.0), 100);
    lost.health = VioHealth::Lost;
    assert!(nav.on_pose(&lost, Some(0.0), None, 100, 0).is_none());
    nav.on_matcher_pose(&at(estimate(0.0, 0.0, 0.0), 900), true, Some(0.0), None);
    assert!(!nav.north_unknown());
    let pd = nav
        .on_pose(
            &at(estimate(0.0, 0.0, 0.0), 1_000),
            Some(0.0),
            Some(0.3),
            1_000,
            0,
        )
        .expect("published once the FC heading is known");
    assert_eq!(
        (pd.health, pd.north),
        (VioHealth::Good, Some(MapNorth::FcHeading))
    );
}

/// The descriptor carries the time the pose describes, not the time it is
/// published: a LiDAR pose published 150 ms after its scan's first return
/// is stamped 150 ms back.
#[test]
fn the_pose_is_stamped_with_its_measurement_time() {
    let mut nav = NavMap::new(settings(ComputePlacement::Hybrid));
    let mut e = estimate(0.0, 0.0, 0.0);
    e.t_ns = 4_000_000_000;
    let pd = nav
        .on_pose(&e, Some(0.0), Some(0.0), 1_000_000, 4_150_000_000)
        .unwrap();
    assert_eq!(pd.ts_ms, 999_850);
}

/// The estimate at `t_ms` of measurement time (monotonic).
fn at(mut e: PoseEstimate, t_ms: i64) -> PoseEstimate {
    e.t_ns = t_ms as u64 * 1_000_000;
    e
}

/// A 10 Hz LiDAR matcher against a 100 ms interval: the scans land a few ms
/// either side of 100 ms apart and the poll that hands them over runs on its
/// own uneven clock. A gate on the poll's clock dropped every pose that came
/// 99 ms after the last; the gate on the measurement time drops none.
#[test]
fn a_10_hz_provider_publishes_every_pose_at_a_100_ms_interval() {
    let mut nav = NavMap::new(NavSettings {
        pose_interval_ms: 100,
        ..settings(ComputePlacement::Hybrid)
    });
    let jitter_ms = [0, 3, -3, 2, -2, 1, -1, 3, -3, 0];
    let poll_step_ms = [95, 105, 99, 101, 97, 103, 100, 96, 104, 98];
    let mut now_ms = 1_000_000;
    let mut published = 0;
    for k in 0..50 {
        let e = at(
            estimate(0.0, 0.0, 0.0),
            1_000 + k * 100 + jitter_ms[k as usize % 10],
        );
        now_ms += poll_step_ms[k as usize % 10];
        let now_mono_ns = e.t_ns + 120_000_000;
        if nav
            .on_pose(&e, Some(0.0), Some(0.0), now_ms, now_mono_ns)
            .is_some()
        {
            published += 1;
        }
    }
    assert_eq!(published, 50, "every 10 Hz pose is published");
}

/// A 30 Hz provider against a 100 ms interval publishes every third pose on
/// average, never two within half an interval of measurement time.
#[test]
fn a_30_hz_provider_is_thinned_to_the_interval() {
    let mut nav = NavMap::new(NavSettings {
        pose_interval_ms: 100,
        ..settings(ComputePlacement::Hybrid)
    });
    let mut published = Vec::new();
    for k in 0..90 {
        let mut e = estimate(0.0, 0.0, 0.0);
        e.t_ns = 1_000_000_000 + k * 1_000_000_000 / 30;
        if nav
            .on_pose(&e, Some(0.0), Some(0.0), 1_000 + k as i64 * 33, e.t_ns)
            .is_some()
        {
            published.push(e.t_ns);
        }
    }
    assert!(
        (29..=31).contains(&published.len()),
        "{} of 90",
        published.len()
    );
    assert!(
        published.windows(2).all(|w| w[1] - w[0] >= 50_000_000),
        "{published:?}"
    );
}

/// A provider reset starts its clock again: the first pose after it is
/// published at once.
#[test]
fn a_measurement_time_that_goes_backwards_publishes() {
    let mut nav = NavMap::new(NavSettings {
        pose_interval_ms: 100,
        ..settings(ComputePlacement::Hybrid)
    });
    let mut pose = |t_ms| {
        nav.on_pose(
            &at(estimate(0.0, 0.0, 0.0), t_ms),
            Some(0.0),
            Some(0.0),
            0,
            0,
        )
    };
    assert!(pose(5_000).is_some());
    assert!(pose(5_010).is_none());
    assert!(pose(20).is_some(), "the reset publishes");
    assert!(pose(30).is_none());
    assert!(pose(120).is_some());
}

#[test]
fn scans_build_the_live_map_and_the_status_reports_it() {
    let mut nav = NavMap::new(settings(ComputePlacement::Onboard));
    let e = estimate(0.0, 0.0, 0.0);
    nav.on_pose(&e, Some(0.0), Some(0.0), 0, 0);
    for _ in 0..4 {
        let out = nav.on_scan(&ring(), &mount(), Some(&e), Some(0.0));
        let scan = out.scan.expect("the binned scan");
        assert!(scan.ranges_m.iter().all(|r| (r - 3.02).abs() < 0.01));
        assert_eq!(out.polar.expect("a polar record").range_mm[0], 3020);
    }
    assert_eq!(nav.map.grid.value_at(3.02, 0.01), OCCUPANCY_OCCUPIED);
    let tick = nav.tick(&TickInputs::default());
    let occ = tick.occupancy.expect("changed tiles");
    assert!(!occ.tiles.is_empty());
    let cloud = tick.pointcloud.expect("a sweep delta");
    assert!(cloud.count > 100);
    assert_eq!(cloud.voxel_m, 0.05, "onboard keeps the 5 cm cloud");
    let st = tick.status;
    assert_eq!(st.placement, ComputePlacement::Onboard);
    assert!(st.area_m2 > 20.0, "about a 3 m disc: {}", st.area_m2);
    assert_eq!(st.memory_used_mb, None, "no resident memory read: null");
    assert_eq!(st.memory_budget_mb, 64.0);
    assert_eq!(st.sweep_points, cloud.count as u64);

    let again = nav.tick(&TickInputs::default());
    assert!(
        again.occupancy.is_none() && again.pointcloud.is_none(),
        "nothing new"
    );
}

/// `memory_used_mb` is the navigation process's resident memory, read from
/// `/proc/self/status`; a status without `VmRSS` reads null, never 0.
#[cfg(target_os = "linux")]
#[test]
fn the_status_reports_the_resident_memory_or_null() {
    let status = "Name:\tnavigation-lida
VmPeak:\t  90000 kB\nVmRSS:\t   46080 kB\nThreads:\t9\n";
    assert_eq!(vm_rss_mb(status), Some(45.0));
    assert_eq!(vm_rss_mb("Name:\tx\nThreads:\t1\n"), None);
    assert_eq!(vm_rss_mb("VmRSS:\tnot-a-number kB\n"), None);
    let own = read_vm_rss_mb().expect("this test process has a VmRSS");
    assert!(own > 0.0, "{own}");

    let mut nav = NavMap::new(settings(ComputePlacement::Onboard));
    let inputs = TickInputs {
        rss_mb: Some(45.0),
        ..TickInputs::default()
    };
    assert_eq!(nav.tick(&inputs).status.memory_used_mb, Some(45.0));
}

#[test]
fn a_lost_pose_never_paints_the_map() {
    let mut nav = NavMap::new(settings(ComputePlacement::Hybrid));
    let mut e = estimate(0.0, 0.0, 0.0);
    e.health = VioHealth::Lost;
    nav.on_pose(&estimate(0.0, 0.0, 0.0), None, Some(0.0), 0, 0);
    let out = nav.on_scan(&ring(), &mount(), Some(&e), None);
    assert_eq!(out.polar.unwrap().health, VioHealth::Lost);
    assert_eq!(nav.map.grid.tile_count(), 0);
    assert!(nav.map.sweep.is_empty());
}

#[test]
fn streaming_keeps_the_coarse_cloud() {
    let mut nav = NavMap::new(settings(ComputePlacement::Stream));
    assert!(nav.streams());
    nav.on_pose(&estimate(0.0, 0.0, 0.0), None, Some(0.0), 0, 0);
    nav.on_scan(&ring(), &mount(), Some(&estimate(0.0, 0.0, 0.0)), None);
    let st = nav.tick(&TickInputs::default()).status;
    assert_eq!(st.placement, ComputePlacement::Stream);
    assert_eq!(st.voxel_m, 0.20, "the drone keeps the coarse cloud");
}

#[test]
fn the_status_names_the_running_provider_or_none() {
    let mut nav = NavMap::new(settings(ComputePlacement::Onboard));
    assert_eq!(nav.tick(&TickInputs::default()).status.pose_provider, None);
    let inputs = TickInputs {
        pose_provider: Some(PoseSource::Vio),
        ..TickInputs::default()
    };
    assert_eq!(
        nav.tick(&inputs).status.pose_provider,
        Some(NavPoseSource::Vio)
    );
}

#[test]
fn the_whole_sweep_cloud_is_served_as_packed_triples() {
    let mut nav = NavMap::new(settings(ComputePlacement::Onboard));
    let e = estimate(0.0, 0.0, 0.0);
    nav.on_pose(&e, None, Some(0.0), 0, 0);
    nav.on_scan(&ring(), &mount(), Some(&e), None);
    let (bytes, voxel_m) = nav.sweep_points();
    assert_eq!(voxel_m, 0.05);
    assert_eq!(bytes.len(), nav.map.sweep.len() * 12);
    assert!(!bytes.is_empty());
}

#[test]
fn nothing_is_placed_before_the_fc_heading_is_known() {
    let mut nav = NavMap::new(settings(ComputePlacement::Onboard));
    let e = estimate(1.0, 0.0, 0.0);
    assert!(nav.on_pose(&e, None, None, 0, 0).is_none());
    assert!(!nav.heading_known());
    let out = nav.on_scan(&ring(), &mount(), Some(&e), None);
    assert!(out.scan.is_some(), "the body-frame scan needs no north");
    assert!(out.polar.is_none(), "no map record without north");
    assert_eq!(nav.map.grid.tile_count(), 0);
    assert!(nav.tick(&TickInputs::default()).occupancy.is_none());
}

#[test]
fn the_map_is_rotated_to_north_by_the_fc_heading_at_the_first_pose() {
    let mut nav = NavMap::new(settings(ComputePlacement::Onboard));
    // The SLAM world's x is the body's forward at the first scan; the FC's
    // compass says the body faced east (heading +90°).
    let pd = nav
        .on_pose(&estimate(0.0, 0.0, 0.0), None, Some(PI / 2.0), 0, 0)
        .unwrap();
    assert!(nav.heading_known());
    assert!(
        (pd.pose.r[3].atan2(pd.pose.r[0]) - PI / 2.0).abs() < 1e-12,
        "yaw reads east"
    );
    // One metre forward in SLAM is one metre east in map_ned.
    let pd = nav
        .on_pose(
            &at(estimate(1.0, 0.0, 0.0), 1_000),
            None,
            Some(0.3),
            1_000,
            0,
        )
        .unwrap();
    assert!(
        pd.pose.t[0].abs() < 1e-12 && (pd.pose.t[1] - 1.0).abs() < 1e-12,
        "{:?}",
        pd.pose.t
    );
    // A later heading reading does not move the latched north.
    let out = nav.on_scan(&ring(), &mount(), Some(&estimate(1.0, 0.0, 0.0)), None);
    let polar = out.polar.unwrap();
    assert!(
        polar.t[0].abs() < 1e-5 && (polar.t[1] - 1.0).abs() < 1e-5,
        "{:?}",
        polar.t
    );
    // The ring's forward return (3.02 m ahead) lands 3.02 m further east.
    let ahead = polar.world_points().next().unwrap();
    assert!(
        ahead[0].abs() < 1e-3 && (ahead[1] - 4.02).abs() < 1e-3,
        "{ahead:?}"
    );
}

/// ArduPilot's heading is magnetic until the EKF has an origin, then turns
/// onto true north (the bench's location has 12.8° of declination). A map
/// north latched at the first pose kept the magnetic heading, 12.8° off the
/// EKF's yaw once it settled, and the EKF fell over on the inconsistent
/// external navigation (variance failsafe, then Land).
#[test]
fn the_north_follows_the_fc_heading_on_the_spot_and_is_fixed_at_take_off() {
    let mut nav = NavMap::new(settings(ComputePlacement::Onboard));
    let truth = 180f64.to_radians();
    let decl = 12.8f64.to_radians();
    // On the ground, the SLAM body still at its first pose (small jitter), the
    // FC heading turning from magnetic to true north.
    for k in 0..=20 {
        let heading = truth - decl * (1.0 - k as f64 / 20.0);
        let jitter = 0.02 * (k % 3) as f64;
        nav.on_pose(
            &at(estimate(jitter, -jitter, 0.0), k * 100),
            Some(0.0),
            Some(heading),
            k * 100,
            0,
        )
        .unwrap();
    }
    assert!(
        (nav.map_yaw().unwrap() - truth).abs() < 1e-9,
        "the settled heading"
    );
    // Take-off: a climb past ON_SPOT_M fixes the north, and a later compass
    // swing in flight no longer moves it.
    nav.on_pose(
        &at(estimate(0.0, 0.0, 0.0), 2_100),
        Some(ON_SPOT_M + 0.1),
        Some(truth),
        2_100,
        0,
    )
    .unwrap();
    let pd = nav
        .on_pose(
            &at(estimate(10.0, 0.0, 0.0), 2_200),
            Some(3.0),
            Some(truth + 0.1),
            2_200,
            0,
        )
        .unwrap();
    assert!((nav.map_yaw().unwrap() - truth).abs() < 1e-9);
    // Ten metres forward in SLAM is ten metres south (heading 180°).
    assert!(
        (pd.pose.t[0] + 10.0).abs() < 1e-9 && pd.pose.t[1].abs() < 1e-9,
        "{:?}",
        pd.pose.t
    );
    // Back over the take-off spot, the north stays fixed.
    nav.on_pose(
        &at(estimate(0.0, 0.0, 0.0), 2_300),
        Some(0.0),
        Some(truth - 0.2),
        2_300,
        0,
    )
    .unwrap();
    assert!((nav.map_yaw().unwrap() - truth).abs() < 1e-9);
}

#[test]
fn moving_off_the_spot_on_the_ground_fixes_the_north_too() {
    let mut nav = NavMap::new(settings(ComputePlacement::Onboard));
    nav.on_pose(&estimate(0.0, 0.0, 0.0), None, Some(0.5), 0, 0)
        .unwrap();
    nav.on_pose(&at(estimate(0.3, 0.0, 0.0), 100), None, Some(0.6), 100, 0)
        .unwrap();
    assert!(
        (nav.map_yaw().unwrap() - 0.6).abs() < 1e-12,
        "0.3 m is still on the spot"
    );
    nav.on_pose(&at(estimate(0.3, 0.45, 0.0), 200), None, Some(0.7), 200, 0)
        .unwrap();
    assert!(
        (nav.map_yaw().unwrap() - 0.6).abs() < 1e-12,
        "0.54 m away: fixed"
    );
}

/// With the flight controller's yaw taken from the map (ArduPilot
/// `EK3_SRC1_YAW` 6) its heading on the ground is the map's own yaw plus the
/// gyro drift integrated since the last pose. A north that follows that
/// heading feeds the drift back as the next measurement, so it walks without
/// bound (19° by take-off on the bench). A declared north is latched once
/// and the FC heading never moves it.
#[test]
fn a_declared_north_is_latched_once_and_never_follows_the_fc_heading() {
    let truth = 180f64.to_radians();
    let drift_per_pose = 0.001; // rad: gyro drift between two poses
                                // The loop the FC-heading north closes: the FC yaw is the last published
                                // map yaw plus drift.
    let walk = |s: NavSettings| {
        let mut nav = NavMap::new(s);
        let mut fc_yaw = truth;
        let mut pd = None;
        for k in 0..2_000 {
            let jitter = 0.02 * (k % 3) as f64;
            pd = nav.on_pose(
                &at(estimate(jitter, -jitter, 0.0), k * 100),
                Some(0.0),
                Some(fc_yaw),
                k * 100,
                0,
            );
            let r = pd.as_ref().unwrap().pose.r;
            fc_yaw = frd_yaw(&r) + drift_per_pose;
        }
        (nav, pd.unwrap())
    };
    let (followed, pd) = walk(settings(ComputePlacement::Onboard));
    assert!(
        wrap_pi(followed.map_yaw().unwrap() - truth).abs() > 1.0,
        "the loop walks"
    );
    assert_eq!(pd.north, Some(MapNorth::FcHeading));

    let declared = NavSettings {
        takeoff_heading_rad: Some(truth),
        ..settings(ComputePlacement::Onboard)
    };
    let (latched, pd) = walk(declared);
    assert!(
        wrap_pi(latched.map_yaw().unwrap() - truth).abs() < 1e-9,
        "the north holds"
    );
    assert_eq!(pd.north, Some(MapNorth::Declared));
    assert!((wrap_pi(frd_yaw(&pd.pose.r) - truth)).abs() < 1e-9);
}

#[test]
fn a_declared_north_needs_no_fc_heading_and_places_the_first_pose() {
    let mut nav = NavMap::new(NavSettings {
        takeoff_heading_rad: Some(PI / 2.0),
        ..settings(ComputePlacement::Onboard)
    });
    // The SLAM body is turned 0.2 rad at the first pose: the declared heading
    // is the body's, so the SLAM x axis points 0.2 rad left of it.
    let pd = nav
        .on_pose(&estimate(0.0, 0.0, -0.2), None, None, 0, 0)
        .expect("published without any FC heading");
    assert!(wrap_pi(frd_yaw(&pd.pose.r) - PI / 2.0).abs() < 1e-9);
    assert!(wrap_pi(nav.map_yaw().unwrap() - (PI / 2.0 - 0.2)).abs() < 1e-9);
    // Ten metres along the SLAM x axis.
    let pd = nav
        .on_pose(
            &at(estimate(10.0, 0.0, 0.0), 1_000),
            None,
            Some(0.0),
            1_000,
            0,
        )
        .unwrap();
    let yaw = PI / 2.0 - 0.2;
    assert!((pd.pose.t[0] - 10.0 * yaw.cos()).abs() < 1e-9);
    assert!((pd.pose.t[1] - 10.0 * yaw.sin()).abs() < 1e-9);
}

/// A forest-trail-like flight on GNSS, then GNSS loss and 137 m more on the
/// map. Truth is the EKF's NED frame, whose origin lies 7 m from the first
/// scan; the SLAM world is the body at the first pose (heading 220.8°); the
/// compass reads 3° east of the truth at the first pose; the EKF's GNSS
/// position carries white noise and a slow wander. After the loss ArduPilot
/// resets its position to the external one and follows it, so the drone's
/// position error is the published map's error against truth.
#[test]
fn a_3_degree_compass_error_stays_under_a_metre_137_m_past_gnss_loss() {
    let h0 = 220.8f64.to_radians();
    let compass_err = 3f64.to_radians();
    let origin = [6.0, -4.0];
    // (heading °, length m): 170 m on GNSS, then 160 m on the map.
    let legs = [
        (220.8, 40.0),
        (235.0, 30.0),
        (260.0, 40.0),
        (275.0, 60.0),
        (285.0, 80.0),
        (300.0, 80.0),
    ];
    let step = 0.3;
    // The truth relative to the first scan, and its heading.
    let mut path = vec![[0.0f64, 0.0f64]];
    let mut yaws = vec![h0];
    for (hdg, len) in legs {
        let (s, c) = f64::to_radians(hdg).sin_cos();
        for _ in 0..(len / step) as usize {
            let p = *path.last().unwrap();
            path.push([p[0] + c * step, p[1] + s * step]);
            yaws.push(f64::to_radians(hdg));
        }
    }
    let truth = |k: usize| [path[k][0] + origin[0], path[k][1] + origin[1]];
    let k_loss = (170.0 / step) as usize;
    let mut seed = 0x2545_f491_4f6c_dd1du64;
    let mut noise = || {
        // xorshift, uniform in [-0.5, 0.5) m: σ ≈ 0.29 m.
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5
    };
    // FLU SLAM estimate of sample k: map_frd = Rz(-h0) · (ned − first scan).
    let slam = |k: usize| {
        let frd = ados_mapping_pose::align::rot2(-h0, path[k]);
        estimate(frd[0], -frd[1], -(yaws[k] - h0))
    };
    let mut nav = NavMap::new(settings(ComputePlacement::Onboard));
    let mut published = Vec::with_capacity(path.len());
    for k in 0..path.len() {
        let e = at(slam(k), k as i64 * 100);
        if k < k_loss {
            let wander = 0.3 * (k as f64 / 400.0).sin();
            let t = truth(k);
            nav.on_gnss_ref(&e, [t[0] + noise() + wander, t[1] + noise() - wander]);
        } else {
            nav.on_gnss_lost();
        }
        let pd = nav
            .on_pose(&e, None, Some(h0 + compass_err), k as i64 * 100, 0)
            .expect("published every 100 ms");
        published.push([pd.pose.t[0], pd.pose.t[1]]);
    }
    let fit = nav.align.fit().expect("fitted on GNSS");
    let err = |k: usize, p: [f64; 2]| {
        let t = truth(k);
        (p[0] - t[0]).hypot(p[1] - t[1])
    };
    let k137 = (k_loss..path.len())
        .find(|&k| {
            let d = [path[k][0] - path[k_loss][0], path[k][1] - path[k_loss][1]];
            d[0].hypot(d[1]) >= 137.0
        })
        .expect("the route runs 137 m past the loss");
    // The GNSS wander at the loss (0.42 m here) is the EKF's own error too.
    let at_switch = err(k_loss, published[k_loss]);
    assert!(at_switch < 0.6, "{at_switch:.2} m jump at the switch");
    let worst = (k_loss..=k137)
        .map(|k| err(k, published[k]))
        .fold(0.0, f64::max);
    assert!(
        worst < 1.0,
        "{worst:.2} m within 137 m of the loss (fit {:.3}°, baseline {:.1} m)",
        wrap_pi(fit.yaw - h0).to_degrees(),
        fit.baseline_m
    );
    // The compass-latched map at the first scan alone, for scale: the fault
    // this guards.
    let compass = err(
        k137,
        ados_mapping_pose::align::rot2(h0 + compass_err, {
            let e = slam(k137);
            [e.t[0], -e.t[1]]
        }),
    );
    assert!(
        compass > 6.0,
        "the compass latch alone is {compass:.2} m off"
    );
    let fit_err = wrap_pi(fit.yaw - h0).to_degrees();
    assert!(fit_err.abs() < 0.4, "fit off by {fit_err:.3}°");
}
