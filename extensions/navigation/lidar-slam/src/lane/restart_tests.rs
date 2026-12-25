//! A pose provider's child that restarts in flight, through the lane: the new
//! run's world is turned against the old one, so no pose of it may be used
//! before the map is seated in it from the flight controller.

use std::f64::consts::FRAC_PI_2;
use std::os::unix::fs::PermissionsExt;
use std::path::Path;
use std::time::Instant;

use ados_capture_contract::CameraModelModel;
use ados_mapping_pose::fc_ekf::test_frames::{att_turning, heartbeat, pos};
use ados_mapping_pose::se3::{frd_yaw, wrap_pi};
use ados_mapping_protocol::capture::VioHealth;

use super::tests::deps;
use super::*;
use crate::pose::lidar::tests::{config, scan, FAKE_MAIN};
use crate::pose::lidar::LidarPose;
use crate::pose::vio::pairing::VioScale;
use crate::pose::vio::{VioConfig, VioPose};

const FC_STEP_MS: u32 = 20;
/// How long the turn takes and how far north the vehicle moves during it.
const TURN_MS: u32 = 2_000;
const MOVED_N_M: f64 = 5.0;

/// An armed flight controller at 50 Hz: at rest facing north, then
/// ([`Self::turn`]) 90 degrees clockwise and [`MOVED_N_M`] north, then at
/// rest; pitched and rolled by `tilt`, radians.
struct Fc {
    feed: FcEkfPose,
    ms: u32,
    heading: f64,
    north: f64,
    /// Roll and pitch.
    tilt: (f64, f64),
}

impl Fc {
    fn new() -> Self {
        let mut fc = Self {
            feed: FcEkfPose::new(),
            ms: 0,
            heading: 0.0,
            north: 0.0,
            tilt: (0.0, 0.0),
        };
        fc.feed.on_frame(&heartbeat(true), 0);
        fc.rest_until(500);
        fc
    }

    fn send(&mut self, rate: f64) {
        self.ms += FC_STEP_MS;
        let at = u64::from(self.ms) * 1_000_000;
        let ((sr, cr), (sp, cp), (sy, cy)) = (
            (self.tilt.0 / 2.0).sin_cos(),
            (self.tilt.1 / 2.0).sin_cos(),
            (self.heading / 2.0).sin_cos(),
        );
        let q = [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ];
        // The body's yaw rate that turns the heading at `rate`.
        let r = rate * self.tilt.1.cos() / self.tilt.0.cos();
        self.feed
            .on_frame(&att_turning(self.ms, q.map(|v| v as f32), r as f32), at);
        self.feed
            .on_frame(&pos(self.ms, [self.north as f32, 0.0, 0.0]), at);
    }

    fn rest_until(&mut self, ms: u32) {
        while self.ms < ms {
            self.send(0.0);
        }
    }

    fn turn(&mut self) {
        let steps = f64::from(TURN_MS / FC_STEP_MS);
        for _ in 0..TURN_MS / FC_STEP_MS {
            self.heading += FRAC_PI_2 / steps;
            self.north += MOVED_N_M / steps;
            self.send(FRAC_PI_2 / (f64::from(TURN_MS) / 1_000.0));
        }
    }
}

fn lane_over(pose: Arc<dyn PoseProvider>, fc: &Fc) -> Lane {
    let (mut d, _rx) = deps(Some(pose), false);
    d.fc = fc.feed.clone();
    Lane::new(&mut d)
}

/// Poll the lane every 20 ms, `step` before each poll, until it hands out a
/// pose that is not lost and `after` holds.
async fn until_tracked(
    lane: &mut Lane,
    mut step: impl FnMut(),
    after: impl Fn(&PoseDescriptor) -> bool,
) -> PoseDescriptor {
    let deadline = Instant::now() + Duration::from_secs(20);
    loop {
        assert!(Instant::now() < deadline, "no tracked pose");
        step();
        if let Some(pd) = lane.drain_poses() {
            if pd.health != VioHealth::Lost && after(&pd) {
                return pd;
            }
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
}

/// The pose the restarted run is first tracked at: the old one turned and
/// moved as the flight controller was, and every estimate of the new run
/// before the map was seated lost.
fn assert_seated(lane: &Lane, old: &PoseDescriptor, new: &PoseDescriptor, turned_ns: u64) {
    let turn = wrap_pi(frd_yaw(&new.pose.r) - frd_yaw(&old.pose.r));
    assert!(
        wrap_pi(turn - FRAC_PI_2).abs() < 1.0f64.to_radians(),
        "turned {:.1} deg",
        turn.to_degrees()
    );
    let moved = [new.pose.t[0] - old.pose.t[0], new.pose.t[1] - old.pose.t[1]];
    assert!(
        (moved[0] - MOVED_N_M).hypot(moved[1]) < 0.05,
        "moved {moved:?}"
    );
    let first: Vec<VioHealth> = lane
        .track
        .iter()
        .filter(|e| e.t_ns >= turned_ns)
        .map(|e| e.health)
        .take(3)
        .collect();
    assert_eq!(first, [VioHealth::Lost; 3]);
    let p = lane.pose.as_ref().expect("a provider");
    assert_eq!(p.quality().map_restarts, 1);
    assert_eq!(lane.nav_map_restarts, 1);
}

/// The fake LiDAR child exits in flight and restarts with the flight
/// controller turned, moved and tilted by `tilt`: the lane, the last pose
/// before, the first tracked after and when the turn ended. `None` without a
/// python to run it.
async fn restart_lidar(tilt: (f64, f64)) -> Option<(Lane, PoseDescriptor, PoseDescriptor, u64)> {
    if std::process::Command::new("python3")
        .arg("-V")
        .output()
        .is_err()
    {
        eprintln!("python3 not found; skipped");
        return None;
    }
    let dir = tempfile::tempdir().unwrap();
    let pkg = dir.path().join("kiss_icp_live");
    std::fs::create_dir_all(&pkg).unwrap();
    std::fs::write(pkg.join("__init__.py"), "").unwrap();
    // At rest in its own world, the identity on every scan of either run; only
    // the first run exits.
    let main = FAKE_MAIN.replace("0.1 * k", "0.0").replace(
        "if k == 5:",
        "if k == 30 and len(open(\"runs.txt\").readlines()) == 1:",
    );
    std::fs::write(pkg.join("__main__.py"), main).unwrap();
    let mut fc = Fc::new();
    let pose = LidarPose::spawn(config(dir.path(), "mid360"), fc.feed.clone()).unwrap();
    let pose = Arc::new(pose);
    let mut lane = lane_over(pose.clone(), &fc);
    let feed = |fc: &mut Fc| {
        fc.rest_until(fc.ms + 40);
        pose.feed_lidar(&scan(u64::from(fc.ms - FC_STEP_MS) * 1_000_000, 4));
    };

    let old = until_tracked(&mut lane, || feed(&mut fc), |_| true).await;
    let deadline = Instant::now() + Duration::from_secs(20);
    while pose.stats().restarts == 0 {
        assert!(Instant::now() < deadline, "the child never exited");
        feed(&mut fc);
        lane.drain_poses();
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    fc.tilt = tilt;
    fc.turn();
    let turned_ns = u64::from(fc.ms) * 1_000_000;
    let new = until_tracked(&mut lane, || feed(&mut fc), |pd| pd.t_ns >= turned_ns).await;
    Some((lane, old, new, turned_ns))
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_lidar_child_restarted_after_a_turn_is_lost_until_the_map_is_seated() {
    if let Some((lane, old, new, turned_ns)) = restart_lidar((0.0, 0.0)).await {
        assert_seated(&lane, &old, &new, turned_ns);
    }
}

/// The new run's world begins with the drone nose-down and rolled: seated
/// with that attitude, a wall it sees stays upright in the map.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_lidar_child_restarted_on_a_tilted_drone_gives_a_level_map() {
    let tilt = (10f64.to_radians(), -20f64.to_radians());
    let Some((mut lane, old, new, turned_ns)) = restart_lidar(tilt).await else {
        return;
    };
    assert_seated(&lane, &old, &new, turned_ns);
    let r = new.pose.r;
    assert!((r[7].atan2(r[8]) - tilt.0).abs() < 0.01, "roll in {r:?}");
    assert!(((-r[6]).asin() - tilt.1).abs() < 0.01, "pitch in {r:?}");
    let world = lane.pose.as_ref().unwrap().latest().expect("a pose");
    let mount = se3::to_mat4(&se3::IDENTITY, [0.0; 3]);
    let polar = lane
        .nav
        .place_scan(&scan(world.t_ns, 4), &mount, Some(&world), None)
        .expect("placed");
    let placed = se3::matrix_from_quat(polar.q.map(f64::from));
    assert!(
        se3::rotation_angle_between(&placed, &r) < 0.01,
        "{placed:?}"
    );
}

/// A stand-in `basalt-ados`: at rest at its world's origin on every state of
/// either run, the second run's states stamped after the turn.
fn fake_basalt(dir: &Path) -> std::path::PathBuf {
    let states = |ms: std::ops::Range<u64>| {
        ms.step_by(100)
            .map(|t| {
                format!(
                    "echo '{{\"t_ns\":{t}000000,\"T_w_i\":[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1],\
                     \"cov\":null,\"features\":40}}'\n"
                )
            })
            .collect::<String>()
    };
    let script = dir.join("fake-basalt.sh");
    let runs = dir.join("runs");
    std::fs::write(
        &script,
        format!(
            "#!/bin/sh\necho '{{\"status\":\"initializing\"}}'\n\
             echo '{{\"status\":\"tracking\"}}'\n\
             if [ ! -f '{runs}' ]; then\ntouch '{runs}'\n{}sleep 0.5\nexit 3\nfi\n{}sleep 30\n",
            states(1_000..1_300),
            states(4_000..4_600),
            runs = runs.display(),
        ),
    )
    .unwrap();
    std::fs::set_permissions(&script, std::fs::Permissions::from_mode(0o755)).unwrap();
    script
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_vio_child_restarted_after_a_turn_is_lost_until_the_map_is_seated() {
    let dir = tempfile::tempdir().unwrap();
    let mut fc = Fc::new();
    fc.rest_until(1_500);
    let pose = VioPose::spawn(VioConfig {
        binary: fake_basalt(dir.path()),
        rig: crate::pose::vio::tests::rig(CameraModelModel::Kb4, vec![0.0; 4], None),
        scale: VioScale::Full,
        left_id: "cam_l".into(),
        right_id: "cam_r".into(),
        imu_id: "imu0".into(),
        work_dir: dir.path().join("work"),
    })
    .unwrap();
    let mut lane = lane_over(Arc::new(pose), &fc);

    let old = until_tracked(&mut lane, || {}, |_| true).await;
    fc.turn();
    fc.rest_until(5_000);
    let turned_ns = 4_000_000_000;
    let new = until_tracked(&mut lane, || {}, |pd| pd.t_ns >= turned_ns).await;
    assert_seated(&lane, &old, &new, turned_ns);
}
