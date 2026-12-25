use ados_mapping_pose::lidar_scan::LidarScan;
use ados_mapping_pose::se3;
use ados_voxmap::{Pose, VoxMapConfig, VoxelState};

use super::convert::mount_pose;
use super::feeder::{Feeder, Input};
use super::motion::BodyMotion;

const SEC: u64 = 1_000_000_000;
/// The sensor and the body, 2 m up at the map origin.
const AT: [f32; 3] = [0.0, 0.0, -2.0];

/// A trunk 8 m ahead returned eleven times over a 0.1 s revolution, while
/// the drone flies at it at 5 m/s and yaws at 90 degrees/s: placed with one
/// pose the returns smear over 1.2 m, with the pose at each one's capture
/// they mark the trunk's voxel alone.
#[test]
fn returns_are_placed_with_the_pose_at_their_capture() {
    let trunk = [8.1f32, 0.1, -1.9];
    let (speed, rate) = (5.0f32, std::f32::consts::FRAC_PI_2);
    let yaw = |s: f64| {
        let (sn, c) = (f64::from(rate) * s).sin_cos();
        [c, -sn, 0.0, sn, c, 0.0, 0.0, 0.0, 1.0]
    };
    let mut seen = LidarScan {
        sensor_id: "lidar0".into(),
        t_ns: SEC,
        points: Vec::new(),
        t_offset_ns: Vec::new(),
        intensity: Vec::new(),
    };
    for k in 0..=10u32 {
        let s = k as f32 * 0.01;
        let (dn, de) = (trunk[0] - speed * s, trunk[1]);
        let (sn, c) = (rate * s).sin_cos();
        // The trunk forward, left and up of the sensor then.
        seen.points
            .push([c * dn + sn * de, sn * dn - c * de, AT[2] - trunk[2]]);
        seen.t_offset_ns.push(k * 10_000_000);
        seen.intensity.push(0);
    }
    let occupied = |motion: BodyMotion| {
        let mut f = Feeder::new(VoxMapConfig::default(), 10.0).unwrap();
        f.ingest(
            SEC,
            Input::Lidar {
                scan: seen.clone(),
                sensor: Pose::at(AT),
                motion,
                mount: mount_pose(&se3::to_mat4(&se3::IDENTITY, [0.0; 3])),
                blocked: Vec::new(),
                planar: false,
            },
        );
        let mut n = 0;
        for i in -10..=10 {
            for j in -10..=10 {
                let p = [
                    trunk[0] + 0.2 * i as f32,
                    trunk[1] + 0.2 * j as f32,
                    trunk[2],
                ];
                n += usize::from(f.map().state_at(p) == VoxelState::Occupied);
            }
        }
        (n, f.map().state_at(trunk))
    };
    let motion = BodyMotion {
        velocity: [speed, 0.0, 0.0],
        attitudes: (0..8u64)
            .map(|k| (SEC - SEC / 50 + k * SEC / 50, yaw(k as f64 * 0.02 - 0.02)))
            .collect(),
    };
    assert_eq!(occupied(motion), (1, VoxelState::Occupied));
    assert!(occupied(BodyMotion::default()).0 > 3, "one pose smears");
}
