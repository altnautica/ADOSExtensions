//! The body's motion through one scan, for the voxel map to de-skew it with.

use ados_mapping_pose::lidar_scan::LidarScan;
use ados_mapping_protocol::capture::VioHealth;

use super::Lane;
use crate::voxfeed::motion::BodyMotion;

/// The pose's velocity at a scan is its move over this long before it.
const VELOCITY_SPAN_NS: u64 = 100_000_000;

impl Lane {
    /// The flight controller's attitudes around `scan`, and the velocity
    /// between the pose at its start and the one [`VELOCITY_SPAN_NS`] before.
    pub(super) fn motion_through(&self, scan: &LidarScan) -> BodyMotion {
        let span = u64::from(scan.t_offset_ns.iter().copied().max().unwrap_or(0));
        let at = |t: u64| {
            let e = self.pose.as_ref()?.pose_at(t)?;
            (e.health != VioHealth::Lost).then_some(e.t)
        };
        let moved = at(scan.t_ns)
            .zip(at(scan.t_ns.saturating_sub(VELOCITY_SPAN_NS)))
            .map_or([0.0; 3], |(b, a)| [b[0] - a[0], b[1] - a[1], b[2] - a[2]]);
        let per_s = 1e9 / VELOCITY_SPAN_NS as f64;
        BodyMotion {
            velocity: self
                .nav
                .turn_to_ned(moved.map(|d| d * per_s))
                .map(|v| v as f32),
            attitudes: self.fc.attitudes_around(scan.t_ns, scan.t_ns + span),
        }
    }
}
