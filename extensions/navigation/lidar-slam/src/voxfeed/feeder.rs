//! The map side of the feed, free of threads and clocks: each input is
//! inserted as it arrives, and [`Feeder::frame`] decays the map, updates the
//! distance field and publishes it with the tier that fed it last.

use ados_livemap::BAND_TOP_M;
use ados_mapping_pose::lidar_scan::LidarScan;
use ados_protocol::voxmap::VoxmapError;
#[cfg(unix)]
use ados_protocol::voxmap::VoxmapWriter;
use ados_voxmap::{ConfigError, Pose, VoxMap, VoxMapConfig, VoxTier};

use super::convert::{blocked, body_from_sensor, flu_to_frd};
use super::motion::{sensor_track, BodyMotion, SLICE_NS};

/// A 3D LiDAR cloud is thinned to about this many returns per insertion:
/// the map's frame budget is measured at 20 000 returns of a 10 Hz scan.
pub const CLOUD_POINTS_PER_SCAN: usize = 20_000;
/// A 3D LiDAR return farther than this is not inserted, metres.
pub const LIDAR3D_MAX_RANGE_M: f32 = 40.0;
/// A planar LiDAR return farther than this is not inserted, metres.
pub const PLANAR_MAX_RANGE_M: f32 = 30.0;
/// LiDAR returns nearer the sensor than this are the airframe (props, legs,
/// the mount), never obstacles, metres.
pub const SELF_RANGE_M: f32 = 0.4;
/// The tier is what fed the map within this long, ADOS ns.
pub const TIER_WINDOW_NS: u64 = 1_000_000_000;

/// One input of the map.
pub enum Input {
    /// A posed LiDAR scan. `sensor` is the sensor's pose in the map frame
    /// (north, east, down) with its forward-right-down axes when the scan
    /// began, `motion` the body's through it; `scan` holds the sensor's own
    /// forward-left-up points.
    Lidar {
        scan: LidarScan,
        sensor: Pose,
        motion: BodyMotion,
        /// The sensor's mount on the body, forward-right-down axes.
        mount: Pose,
        /// The rig's blocked sectors, sensor azimuth degrees.
        blocked: Vec<[f64; 2]>,
        planar: bool,
    },
    /// A depth frame turned into body-frame points.
    Depth {
        body: Pose,
        /// The camera's position on the body (forward, right, down).
        origin_body: [f32; 3],
        points: Vec<[f32; 3]>,
    },
}

/// Which tiers fed the map, by the ADOS time each last did.
#[derive(Debug, Clone, Copy, Default)]
struct Seen {
    lidar3d: Option<u64>,
    depth: Option<u64>,
    planar: Option<u64>,
}

pub struct Feeder {
    map: VoxMap,
    depth_max_range_m: f32,
    /// The newest body pose, for the published header.
    body: Option<Pose>,
    seen: Seen,
    cloud: Vec<[f32; 3]>,
    /// The sensor's pose in each slice of the scan being inserted.
    track: Vec<Pose>,
}

impl Feeder {
    pub fn new(cfg: VoxMapConfig, depth_max_range_m: f32) -> Result<Self, ConfigError> {
        Ok(Self {
            map: VoxMap::new(cfg)?,
            depth_max_range_m,
            body: None,
            seen: Seen::default(),
            cloud: Vec::with_capacity(CLOUD_POINTS_PER_SCAN),
            track: Vec::new(),
        })
    }

    pub fn map(&self) -> &VoxMap {
        &self.map
    }

    /// Insert one input at ADOS time `now_ns`. Returns a depth input's point
    /// buffer for reuse.
    pub fn ingest(&mut self, now_ns: u64, input: Input) -> Option<Vec<[f32; 3]>> {
        match input {
            Input::Lidar {
                scan,
                sensor,
                motion,
                mount,
                blocked,
                planar,
            } => {
                let body = body_from_sensor(&sensor, &mount);
                self.map.recentre(body.t);
                let span = u64::from(scan.t_offset_ns.iter().copied().max().unwrap_or(0));
                self.track = sensor_track(&sensor, &mount, scan.t_ns, span, &motion);
                let ok = if planar {
                    self.insert_planar(now_ns, &scan, &blocked)
                } else {
                    self.insert_3d(now_ns, &scan, &blocked)
                };
                if ok {
                    self.body = Some(body);
                    let at = Some(now_ns);
                    if planar {
                        self.seen.planar = at;
                    } else {
                        self.seen.lidar3d = at;
                    }
                }
                None
            }
            Input::Depth {
                body,
                origin_body,
                mut points,
            } => {
                for p in points.iter_mut() {
                    let w = body.rotate(*p);
                    *p = [w[0] + body.t[0], w[1] + body.t[1], w[2] + body.t[2]];
                }
                let o = body.rotate(origin_body);
                let origin = [o[0] + body.t[0], o[1] + body.t[1], o[2] + body.t[2]];
                self.map.recentre(body.t);
                if self
                    .map
                    .insert_cloud(now_ns, origin, &points, self.depth_max_range_m)
                {
                    self.body = Some(body);
                    self.seen.depth = Some(now_ns);
                }
                Some(points)
            }
        }
    }

    /// Return `i` of `scan`, at `p` in the sensor's forward-left-up frame, in
    /// the map: placed with the pose of the slice it was captured in.
    fn place(&self, scan: &LidarScan, i: usize, p: [f32; 3]) -> [f32; 3] {
        let at = scan.t_offset_ns.get(i).copied().unwrap_or(0);
        let slice = (u64::from(at) / SLICE_NS) as usize;
        let sensor = &self.track[slice.min(self.track.len() - 1)];
        let v = sensor.rotate(flu_to_frd(p));
        [v[0] + sensor.t[0], v[1] + sensor.t[1], v[2] + sensor.t[2]]
    }

    /// Where the sensor was half way through the scan: the rays are cast from
    /// there.
    fn origin(&self) -> [f32; 3] {
        self.track[self.track.len() / 2].t
    }

    fn insert_3d(&mut self, now_ns: u64, scan: &LidarScan, sectors: &[[f64; 2]]) -> bool {
        let stride = scan.points.len().div_ceil(CLOUD_POINTS_PER_SCAN).max(1);
        self.cloud.clear();
        for (i, p) in scan.points.iter().enumerate().step_by(stride) {
            let r2 = p[0] * p[0] + p[1] * p[1] + p[2] * p[2];
            if !r2.is_finite() || r2 < SELF_RANGE_M * SELF_RANGE_M || blocked(p, sectors) {
                continue;
            }
            self.cloud.push(self.place(scan, i, *p));
        }
        self.map
            .insert_cloud(now_ns, self.origin(), &self.cloud, LIDAR3D_MAX_RANGE_M)
    }

    /// The planar scan placed at its true 3D position from the sensor's
    /// attitude. Only returns within the flight band are trusted: one more
    /// than [`BAND_TOP_M`] over the sensor met something over the drone (a
    /// crown's underside a leaning scan reached), which a single slice
    /// cannot place, so it neither marks its voxel nor clears its beam.
    fn insert_planar(&mut self, now_ns: u64, scan: &LidarScan, sectors: &[[f64; 2]]) -> bool {
        let origin = self.origin();
        self.cloud.clear();
        for (i, p) in scan.points.iter().enumerate() {
            let range = p[0].hypot(p[1]);
            if !(SELF_RANGE_M..=PLANAR_MAX_RANGE_M).contains(&range) || blocked(p, sectors) {
                continue;
            }
            let at = self.place(scan, i, [p[0], p[1], 0.0]);
            if origin[2] - at[2] <= BAND_TOP_M {
                self.cloud.push(at);
            }
        }
        self.map
            .insert_cloud(now_ns, origin, &self.cloud, PLANAR_MAX_RANGE_M)
    }

    /// The sensing tier behind the map at `now_ns`: the best one that fed it
    /// within [`TIER_WINDOW_NS`].
    pub fn tier(&self, now_ns: u64) -> VoxTier {
        let recent = |t: Option<u64>| t.is_some_and(|t| now_ns.saturating_sub(t) <= TIER_WINDOW_NS);
        if recent(self.seen.lidar3d) {
            VoxTier::Lidar3d
        } else if recent(self.seen.depth) {
            VoxTier::Depth
        } else if recent(self.seen.planar) {
            VoxTier::Planar
        } else {
            VoxTier::Unknown
        }
    }

    /// One frame at ADOS time `now_ns`: decay, the distance field, and the
    /// publication through `writer` once a pose has placed the map. Returns
    /// whether it published.
    #[cfg(unix)]
    pub fn frame(
        &mut self,
        now_ns: u64,
        writer: Option<&mut VoxmapWriter>,
    ) -> Result<bool, VoxmapError> {
        self.map.decay(now_ns);
        self.map.tick_esdf();
        match (writer, self.body) {
            (Some(w), Some(body)) => {
                self.map.to_seam(w, &body, self.tier(now_ns))?;
                Ok(true)
            }
            _ => Ok(false),
        }
    }

    /// One frame at ADOS time `now_ns`: decay and the distance field. No
    /// writer exists on this host, so nothing is published.
    #[cfg(not(unix))]
    pub fn frame(
        &mut self,
        now_ns: u64,
        writer: Option<&mut VoxmapWriter>,
    ) -> Result<bool, VoxmapError> {
        self.map.decay(now_ns);
        self.map.tick_esdf();
        match writer {
            Some(w) => match *w {},
            None => Ok(false),
        }
    }
}

/// The seam writer's stand-in on hosts without the agent's voxel-map seam
/// (a Unix-only shared file): it cannot be created, so no value exists.
#[cfg(not(unix))]
pub enum VoxmapWriter {}

#[cfg(not(unix))]
impl VoxmapWriter {
    /// Always refused: the seam is unavailable on this platform.
    pub fn create(
        _path: &std::path::Path,
        _dims: [u16; 3],
        _group: Option<&str>,
    ) -> Result<Self, VoxmapError> {
        Err(VoxmapError::Io(std::io::Error::new(
            std::io::ErrorKind::Unsupported,
            "the voxel-map seam is unavailable on this platform",
        )))
    }
}
