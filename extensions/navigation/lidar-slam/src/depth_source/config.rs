//! `navigation.depth.*`: which depth camera feeds the 3D map, where it sits
//! on the body, and the per-driver settings. [`resolve`] reads and validates
//! the keys; a value that would not run is refused with the offending field
//! named.
//!
//! The extrinsic is the camera's mount on the body: `x_m`, `y_m` and `z_m`
//! are its position in body FRD (forward, right, down) from the body origin,
//! and `roll_deg`, `pitch_deg` and `yaw_deg` (Z-Y-X) its rotation: all zero
//! looks along body +x, pitch −90 straight down. No angle at all means the
//! camera looks straight ahead, or the way its own frames say.

use std::collections::BTreeMap;

use ados_mapping_pose::config::{typed_group, ConfigError};
use serde::Deserialize;
use serde_json::Value;

use super::Extrinsic;

/// The configured depth source (`navigation.depth.source`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Default, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum DepthSourceKind {
    /// No depth camera.
    #[default]
    Off,
    /// An Intel RealSense D435i / D455 through librealsense2.
    Realsense,
    /// The World Engine depth stream (`ADOSDEPTH1` frames over UDP).
    We,
    /// The vision engine's camera depth (`vision.depth.v2` on the plugin
    /// bus); needs `vision.depth.read`.
    Vision,
}

/// The camera mount as configured (`navigation.depth.extrinsic`): its place
/// on the body and the way it looks.
#[derive(Debug, Clone, PartialEq, Deserialize, Default)]
#[serde(default, deny_unknown_fields)]
pub struct ExtrinsicConfig {
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
    pub roll_deg: Option<f64>,
    pub pitch_deg: Option<f64>,
    pub yaw_deg: Option<f64>,
}

impl ExtrinsicConfig {
    /// Whether an angle is given. Without one the camera looks straight
    /// ahead, or the way its own frames say.
    pub fn is_turned(&self) -> bool {
        self.roll_deg.is_some() || self.pitch_deg.is_some() || self.yaw_deg.is_some()
    }
}

/// RealSense stream settings (`navigation.depth.realsense`).
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct RealsenseSettings {
    /// The librealsense2 shared library (relative to the install directory).
    pub library: String,
    /// Depth stream size: 848×480 or 640×480.
    pub width: u32,
    pub height: u32,
    /// Frames per second: 15 or 30.
    pub fps: u32,
    /// Only the camera with this serial number; empty takes the first found.
    pub serial: String,
}

impl Default for RealsenseSettings {
    fn default() -> Self {
        Self {
            library: format!("lib/{}-linux/librealsense2.so", std::env::consts::ARCH),
            width: 848,
            height: 480,
            fps: 30,
            serial: String::new(),
        }
    }
}

/// The resolved `navigation.depth` key.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct DepthSettings {
    pub source: DepthSourceKind,
    pub extrinsic: ExtrinsicConfig,
    /// Address of the World Engine host serving the depth stream.
    pub we_host: String,
    /// Its depth port: 7810 + the vehicle's SITL lease.
    pub we_port: u16,
    pub realsense: RealsenseSettings,
    /// `vision`: the camera whose depth is leased and mapped (required).
    pub vision_camera: String,
    /// `vision`: a frame whose scale fit is older than this (ms) is counted,
    /// not mapped.
    pub vision_max_fit_age_ms: u32,
}

impl Default for DepthSettings {
    fn default() -> Self {
        Self {
            source: DepthSourceKind::Off,
            extrinsic: ExtrinsicConfig::default(),
            we_host: "127.0.0.1".into(),
            we_port: 7810,
            realsense: RealsenseSettings::default(),
            vision_camera: String::new(),
            vision_max_fit_age_ms: VISION_MAX_FIT_AGE_MS,
        }
    }
}

/// The default oldest scale fit a `vision` frame is mapped with, ms.
pub const VISION_MAX_FIT_AGE_MS: u32 = 2000;
/// The largest `vision_max_fit_age_ms` accepted.
pub const VISION_MAX_FIT_AGE_CAP_MS: u32 = 60_000;

/// The RealSense stream sizes the driver asks for.
pub const REALSENSE_SIZES: [(u32, u32); 2] = [(848, 480), (640, 480)];
/// The RealSense frame rates the driver asks for.
pub const REALSENSE_FPS: [u32; 2] = [15, 30];

impl DepthSettings {
    /// Every field that would not run, as `field: reason`.
    pub fn validate(&self) -> Result<(), String> {
        self.extrinsic_checked()?;
        match self.source {
            DepthSourceKind::Off => {}
            DepthSourceKind::We => {
                if self.we_host.trim().is_empty() {
                    return Err("we_host: empty".into());
                }
                if self.we_port == 0 {
                    return Err("we_port: 0 is not a port".into());
                }
            }
            DepthSourceKind::Vision => {
                if matches!(self.vision_camera.trim(), "" | "auto") {
                    return Err("vision_camera: pick the camera".into());
                }
                if self.vision_max_fit_age_ms > VISION_MAX_FIT_AGE_CAP_MS {
                    return Err(format!(
                        "vision_max_fit_age_ms: {} is over {VISION_MAX_FIT_AGE_CAP_MS}",
                        self.vision_max_fit_age_ms
                    ));
                }
            }
            DepthSourceKind::Realsense => {
                let r = &self.realsense;
                if r.library.trim().is_empty() {
                    return Err("realsense.library: empty".into());
                }
                if !REALSENSE_SIZES.contains(&(r.width, r.height)) {
                    return Err(format!(
                        "realsense.width/height: {}x{} is not 848x480 or 640x480",
                        r.width, r.height
                    ));
                }
                if !REALSENSE_FPS.contains(&r.fps) {
                    return Err(format!("realsense.fps: {} is not 15 or 30", r.fps));
                }
            }
        }
        Ok(())
    }

    /// The mount as a rigid transform; see [`Self::validate`] for the refusals.
    pub fn extrinsic(&self) -> Extrinsic {
        self.extrinsic_checked()
            .unwrap_or_else(|_| Extrinsic::identity())
    }

    fn extrinsic_checked(&self) -> Result<Extrinsic, String> {
        let e = &self.extrinsic;
        let at = [e.x_m, e.y_m, e.z_m];
        if at.iter().any(|x| !x.is_finite() || x.abs() > 10.0) {
            return Err("extrinsic: more than 10 m from the body origin".into());
        }
        let angles = [e.roll_deg, e.pitch_deg, e.yaw_deg].map(|a| a.unwrap_or(0.0));
        if angles.iter().any(|a| !a.is_finite()) {
            return Err("extrinsic: an angle is not a number".into());
        }
        Ok(Extrinsic::from_rpy_deg(at.map(|x| x as f32), angles))
    }
}

/// The keys under `root` as [`DepthSettings`], validated; defaults (source
/// off) when absent.
pub fn resolve(
    values: &BTreeMap<String, Value>,
    root: &'static str,
) -> Result<DepthSettings, ConfigError> {
    let s: DepthSettings = typed_group(values, root)?;
    s.validate()
        .map_err(|reason| ConfigError { key: root, reason })?;
    Ok(s)
}
