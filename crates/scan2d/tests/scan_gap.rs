//! The scans stop for a while (an unplugged or reconnecting LiDAR) and the
//! drone brakes meanwhile: the map starts over at the first scan back
//! instead of locking into the old one where the last velocity would have
//! carried the pose.

mod common;

use ados_scan2d::{LocalSlam, PoseOut, Scan2dConfig, ScanInput};
use common::{rect, relative, walk, Path, Seg, C1};

/// Scans from here on do not arrive ...
const STOP_NS: u64 = 2_500_000_000;

fn room() -> Vec<Seg> {
    let mut w = rect(0.0, 0.0, 14.0, 7.0);
    w.extend(rect(3.0, 0.5, 5.5, 1.4));
    w.extend(rect(9.0, 5.0, 10.0, 6.4));
    w
}

/// Fly at 2 m/s, brake to a stop within the outage, stand, then fly on
/// slowly; the scans `drop` picks never arrive. Every pose with its truth
/// index.
fn run(drop: impl Fn(&ScanInput) -> bool) -> (Vec<(usize, PoseOut)>, Vec<ados_scan2d::Pose2>) {
    let path = Path::new(1.5, 3.5, 0.0)
        .wait(1.0)
        .speed_to(2.0, 1.0)
        .line(1.4)
        .speed_to(0.0, 0.8)
        .wait(3.0)
        .speed_to(0.5, 0.25)
        .line(1.0);
    let (scans, imu, truth) = walk(&room(), &path, C1, 11);
    let mut slam = LocalSlam::new(Scan2dConfig::for_sensor(0.05, 12.0, &[]));
    let mut samples = imu.iter().peekable();
    let mut out = Vec::new();
    for (i, scan) in scans.iter().enumerate() {
        let end = scan.t_ns + u64::from(scan.t_offset_ns.iter().copied().max().unwrap_or(0));
        while let Some(s) = samples.next_if(|s| s.t_ns <= end) {
            slam.feed_imu(s);
        }
        if !drop(scan) {
            out.push((i, slam.feed_scan(scan)));
        }
    }
    (out, truth)
}

#[test]
fn a_scan_gap_over_half_a_second_starts_the_map_over_where_the_pose_was() {
    let back = STOP_NS + 3_000_000_000;
    let (out, truth) = run(|s| (STOP_NS..back).contains(&s.t_ns));
    let k = out
        .iter()
        .position(|(_, p)| p.map_restarted)
        .expect("the map starts over");
    let (at, first) = &out[k];
    assert!(first.t_ns >= back, "at the first scan back");
    let last = &out[k - 1].1;
    let moved = (first.x - last.x).hypot(first.y - last.y);
    assert!(moved < 0.05, "carried {moved:.2} m through the gap");
    assert_eq!(
        out.iter().filter(|(_, p)| p.map_restarted).count(),
        1,
        "started over once"
    );
    // The new map tracks the drone from there.
    let start = ados_scan2d::Pose2::new(first.x, first.y, first.yaw);
    for (i, p) in &out[k + 10..] {
        let got = relative(&start, &ados_scan2d::Pose2::new(p.x, p.y, p.yaw));
        let want = relative(&truth[*at], &truth[*i]);
        let err = (got.x - want.x).hypot(got.y - want.y);
        assert!(err < 0.15, "{err:.2} m off at scan {i}");
    }
}

#[test]
fn a_few_missing_scans_keep_the_map() {
    let back = STOP_NS + 400_000_000;
    let (out, _) = run(|s| (STOP_NS..back).contains(&s.t_ns));
    assert!(out.iter().all(|(_, p)| !p.map_restarted));
}
