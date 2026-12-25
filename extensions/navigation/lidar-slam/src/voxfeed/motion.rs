//! Where the sensor was through a scan. A revolution takes about 0.1 s: at
//! 60 degrees/s of yaw its last returns are 6 degrees off its first pose, and
//! placed with that one pose a trunk 8 m away smears over 0.8 m while the
//! rays to it clear the space it stands in. Each [`SLICE_NS`] of the scan is
//! placed with the pose the sensor had then: turned as the flight
//! controller's attitude turned since the scan began, and moved at the
//! velocity the pose had.

use ados_mapping_pose::se3;
use ados_voxmap::Pose;

use super::convert::{body_from_sensor, quat_mul};

/// The scan is placed in slices of this long.
pub const SLICE_NS: u64 = 10_000_000;
/// Attitudes further apart than this say nothing of the turn between them.
const MAX_BRACKET_NS: u64 = 100_000_000;

/// The body's motion through one scan.
#[derive(Debug, Clone, Default)]
pub struct BodyMotion {
    /// Velocity in the map frame (north, east, down), m/s.
    pub velocity: [f32; 3],
    /// The flight controller's attitudes `(host ns, R_ned_frd)` around the
    /// scan, oldest first.
    pub attitudes: Vec<(u64, [f64; 9])>,
}

impl BodyMotion {
    /// The attitude at `t_ns` between the two around it.
    fn attitude(&self, t_ns: u64) -> Option<[f64; 4]> {
        let i = self.attitudes.partition_point(|&(t, _)| t <= t_ns);
        let (ta, a) = self.attitudes.get(i.checked_sub(1)?)?;
        let qa = se3::quat_from_matrix(a);
        if *ta == t_ns {
            return Some(qa);
        }
        let (tb, b) = self.attitudes.get(i)?;
        let span = tb - ta;
        (span <= MAX_BRACKET_NS).then(|| {
            let s = (t_ns - ta) as f64 / span as f64;
            se3::slerp(qa, se3::quat_from_matrix(b), s)
        })
    }
}

/// The sensor's pose at the middle of each slice of a scan that began at
/// `t_ns` with the sensor at `sensor` and lasted `span_ns`; `mount` is the
/// sensor's pose on the body. A slice the attitudes do not reach keeps the
/// turn of the one before.
pub fn sensor_track(
    sensor: &Pose,
    mount: &Pose,
    t_ns: u64,
    span_ns: u64,
    motion: &BodyMotion,
) -> Vec<Pose> {
    if span_ns == 0 {
        return vec![*sensor];
    }
    let body = body_from_sensor(sensor, mount);
    let start = motion.attitude(t_ns).map(|[w, x, y, z]| [w, -x, -y, -z]);
    let mut turn = [1.0f32, 0.0, 0.0, 0.0];
    (0..=span_ns / SLICE_NS)
        .map(|k| {
            let dt_ns = (k * SLICE_NS + SLICE_NS / 2).min(span_ns);
            if let (Some(inv), Some(now)) = (start, motion.attitude(t_ns + dt_ns)) {
                turn = quat_mul(inv.map(|v| v as f32), now.map(|v| v as f32));
            }
            let dt = dt_ns as f32 * 1e-9;
            let at = Pose {
                t: [0, 1, 2].map(|a| body.t[a] + motion.velocity[a] * dt),
                q: quat_mul(body.q, turn),
            };
            let off = at.rotate(mount.t);
            Pose {
                t: [0, 1, 2].map(|a| at.t[a] + off[a]),
                q: quat_mul(at.q, mount.q),
            }
        })
        .collect()
}
