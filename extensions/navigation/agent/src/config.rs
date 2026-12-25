//! Per-drone configuration model + validation.
//!
//! Mirrors `config-schema.json` at the extension root, defaults
//! included (a test parses the schema defaults and compares them with
//! [`NavigationConfig::default`]). The plugin merges the static
//! `on_configure` map with the live per-drone keys (see
//! [`crate::live_config`]) and hands the result to
//! [`NavigationConfig::from_map`]. Validation rejects an optical-flow
//! mode with a forward- or side-facing camera, and `external_nav`
//! without an EKF origin.

use std::collections::BTreeMap;

use rmpv::Value;

use crate::nav_config::{parse_external_nav, parse_obstacle, ExternalNavConfig, ObstacleConfig};

/// Operating mode. The estimator registry maps each mode to its
/// estimator; a mode flip selects a different estimator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Off,
    OpticalFlow,
    OpticalFlowDegraded,
    /// Pose from a shared pose topic, sent as `ODOMETRY`; no camera.
    ExternalNav,
}

impl Mode {
    /// The wire string for this mode (config + heartbeat use the same
    /// spelling as the schema enum).
    pub fn as_str(self) -> &'static str {
        match self {
            Mode::Off => "off",
            Mode::OpticalFlow => "optical_flow",
            Mode::OpticalFlowDegraded => "optical_flow_degraded",
            Mode::ExternalNav => "external_nav",
        }
    }

    /// Parse a mode string, or `None` for an unknown value.
    pub fn parse(s: &str) -> Option<Mode> {
        Some(match s {
            "off" => Mode::Off,
            "optical_flow" => Mode::OpticalFlow,
            "optical_flow_degraded" => Mode::OpticalFlowDegraded,
            "external_nav" => Mode::ExternalNav,
            _ => return None,
        })
    }
}

/// Which way the camera lens points.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Orientation {
    Forward,
    Downward,
    Side,
    Auto,
}

impl Orientation {
    fn parse(s: &str) -> Option<Orientation> {
        Some(match s {
            "forward" => Orientation::Forward,
            "downward" => Orientation::Downward,
            "side" => Orientation::Side,
            "auto" => Orientation::Auto,
            _ => return None,
        })
    }
}

/// Flight firmware. It picks the flow message: ArduPilot and iNav get
/// `OPTICAL_FLOW` (#100), PX4 gets `OPTICAL_FLOW_RAD` (#106).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Firmware {
    Ardupilot,
    Px4,
    Inav,
}

impl Firmware {
    fn parse(s: &str) -> Option<Firmware> {
        Some(match s {
            "ardupilot" => Firmware::Ardupilot,
            "px4" => Firmware::Px4,
            "inav" => Firmware::Inav,
            _ => return None,
        })
    }
}

/// Rangefinder wiring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Topology {
    Companion,
    Fc,
    None,
}

impl Topology {
    fn parse(s: &str) -> Option<Topology> {
        Some(match s {
            "companion" => Topology::Companion,
            "fc" => Topology::Fc,
            "none" => Topology::None,
            _ => return None,
        })
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Topology::Companion => "companion",
            Topology::Fc => "fc",
            Topology::None => "none",
        }
    }
}

/// The camera optical flow is computed from.
#[derive(Debug, Clone, PartialEq)]
pub struct CameraConfig {
    /// Vision-bus camera id. Empty or `auto` takes every camera, which mixes
    /// frames when the agent captures more than one.
    pub camera_id: String,
    pub orientation: Orientation,
}

impl CameraConfig {
    /// The camera filter for the frame subscription, reported to the GCS as
    /// `recommendedCameraId`: `None` when no camera is picked.
    pub fn flow_camera(&self) -> Option<&str> {
        (!matches!(self.camera_id.as_str(), "" | "auto")).then_some(self.camera_id.as_str())
    }
}

impl Default for CameraConfig {
    fn default() -> Self {
        Self {
            camera_id: "auto".to_string(),
            orientation: Orientation::Auto,
        }
    }
}

/// Distance source used to scale optical flow into metric velocity.
#[derive(Debug, Clone, PartialEq)]
pub struct RangefinderConfig {
    pub topology: Topology,
    /// Serial port of the companion's TF-Luna.
    pub device: String,
    pub baud: u32,
}

impl Default for RangefinderConfig {
    fn default() -> Self {
        Self {
            topology: Topology::Fc,
            device: "/dev/ttyUSB0".to_string(),
            baud: 115_200,
        }
    }
}

/// Flight firmware identification.
#[derive(Debug, Clone, PartialEq)]
pub struct FirmwareConfig {
    pub firmware: Firmware,
}

impl Default for FirmwareConfig {
    fn default() -> Self {
        Self {
            firmware: Firmware::Ardupilot,
        }
    }
}

/// The node profile with no flight controller.
pub const NO_FC_PROFILE: &str = "visor";

/// Top-level plugin configuration.
#[derive(Debug, Clone, PartialEq)]
pub struct NavigationConfig {
    pub mode: Mode,
    /// Whether the estimator is engaged. When false the effective mode is
    /// `Off`: the pipeline runs the null estimator and emits no flow. The
    /// engage Skill writes this per-drone key so the operator engages and
    /// disengages navigation without changing the configured `mode`; while
    /// armed the flight controller is switched to its fallback source set
    /// before it takes effect ([`crate::hand_back`]).
    pub active: bool,
    pub camera: CameraConfig,
    pub rangefinder: RangefinderConfig,
    pub firmware: FirmwareConfig,
    /// Quality gate (0-255) the pipeline applies before emitting flow.
    pub flow_quality_min: i32,
    /// Outdoor mode: the scale ladder may use the GPS altitude rung,
    /// measured from the first 3D fix.
    pub outdoor: bool,
    /// The `external_nav` mode's pose source and EKF source sets.
    pub external_nav: ExternalNavConfig,
    /// Planar-scan obstacle feed (`OBSTACLE_DISTANCE`).
    pub obstacle: ObstacleConfig,
}

impl NavigationConfig {
    /// The mode the pipeline actually runs. The configured `mode` when the
    /// estimator is engaged; `Off` when disengaged so the null estimator runs
    /// and nothing reaches the flight controller.
    pub fn effective_mode(&self) -> Mode {
        if self.active {
            self.mode
        } else {
            Mode::Off
        }
    }

    /// The configuration for the node profile the host runs this on. A
    /// Visor has no flight controller: optical flow, external navigation
    /// and the obstacle feed stay off there whatever the config says, and
    /// the lidar-slam service is all the extension runs.
    pub fn for_profile(mut self, profile: Option<&str>) -> Self {
        if profile == Some(NO_FC_PROFILE) {
            self.mode = Mode::Off;
            self.obstacle.enabled = false;
        }
        self
    }

    /// The fail-closed configuration: no mode, not engaged. A config
    /// that fails validation lands here rather than on a mode the
    /// operator did not select.
    pub fn disengaged() -> Self {
        Self {
            mode: Mode::Off,
            active: false,
            ..Self::default()
        }
    }
}

impl Default for NavigationConfig {
    /// The schema defaults. Mode `off` fails safe: a drone with no stored
    /// config emits nothing.
    fn default() -> Self {
        Self {
            mode: Mode::Off,
            active: true,
            camera: CameraConfig::default(),
            rangefinder: RangefinderConfig::default(),
            firmware: FirmwareConfig::default(),
            flow_quality_min: 50,
            outdoor: false,
            external_nav: ExternalNavConfig::default(),
            obstacle: ObstacleConfig::default(),
        }
    }
}

/// A config validation failure, with an operator-readable message.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConfigError(pub String);

impl std::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.0)
    }
}
impl std::error::Error for ConfigError {}

impl NavigationConfig {
    /// Parse + validate a config map of flat keys. An empty map yields the
    /// defaults. Unknown keys are ignored, so a stored config carrying keys
    /// an older build offered still loads.
    pub fn from_map(map: &BTreeMap<String, Value>) -> Result<Self, ConfigError> {
        let mut cfg = NavigationConfig::default();

        if let Some(v) = map.get("mode").and_then(Value::as_str) {
            cfg.mode = Mode::parse(v).ok_or_else(|| ConfigError(format!("unknown mode {v:?}")))?;
        }
        if let Some(b) = map.get("active").and_then(Value::as_bool) {
            cfg.active = b;
        }
        cfg.camera = parse_camera(map)?;
        cfg.rangefinder = parse_rangefinder(map)?;
        cfg.firmware = parse_firmware(map)?;
        if let Some(q) = map.get("flow_quality_min").and_then(Value::as_i64) {
            cfg.flow_quality_min = q.clamp(0, 255) as i32;
        }
        if let Some(b) = map.get("outdoor").and_then(Value::as_bool) {
            cfg.outdoor = b;
        }
        cfg.external_nav = parse_external_nav(map)?;
        cfg.obstacle = parse_obstacle(map);

        cfg.validate()?;
        Ok(cfg)
    }

    fn validate(&self) -> Result<(), ConfigError> {
        // Optical-flow modes need a downward (or auto) camera.
        if matches!(self.mode, Mode::OpticalFlow | Mode::OpticalFlowDegraded)
            && matches!(
                self.camera.orientation,
                Orientation::Forward | Orientation::Side
            )
        {
            return Err(ConfigError(format!(
                "Mode {:?} needs a downward-facing camera.",
                self.mode.as_str()
            )));
        }
        // The pose is local to the map; the flight controller needs a
        // global origin to fly on it with no GPS. With GPS primary the GPS
        // sets the origin and the plugin never sends one.
        if self.mode == Mode::ExternalNav
            && !self.external_nav.gps_primary
            && self.external_nav.origin_lla.is_none()
        {
            return Err(ConfigError(
                "Mode \"external_nav\" without external_nav.gps_primary needs the take-off \
                 site: external_nav.origin_lat_deg, origin_lon_deg and origin_alt_m."
                    .to_string(),
            ));
        }
        Ok(())
    }
}

fn parse_camera(map: &BTreeMap<String, Value>) -> Result<CameraConfig, ConfigError> {
    let mut cam = CameraConfig::default();
    if let Some(s) = map.get("camera.camera_id").and_then(Value::as_str) {
        cam.camera_id = s.trim().to_string();
    }
    if let Some(s) = map.get("camera.orientation").and_then(Value::as_str) {
        cam.orientation = Orientation::parse(s)
            .ok_or_else(|| ConfigError(format!("unknown camera orientation {s:?}")))?;
    }
    Ok(cam)
}

fn parse_rangefinder(map: &BTreeMap<String, Value>) -> Result<RangefinderConfig, ConfigError> {
    let mut rf = RangefinderConfig::default();
    if let Some(s) = map.get("rangefinder.topology").and_then(Value::as_str) {
        rf.topology = Topology::parse(s)
            .ok_or_else(|| ConfigError(format!("unknown rangefinder topology {s:?}")))?;
    }
    if let Some(s) = map.get("rangefinder.device").and_then(Value::as_str) {
        rf.device = s.trim().to_string();
    }
    if let Some(n) = map.get("rangefinder.baud").and_then(Value::as_i64) {
        rf.baud = n.clamp(1200, 1_000_000) as u32;
    }
    Ok(rf)
}

fn parse_firmware(map: &BTreeMap<String, Value>) -> Result<FirmwareConfig, ConfigError> {
    let mut fw = FirmwareConfig::default();
    if let Some(s) = map.get("firmware.type").and_then(Value::as_str) {
        fw.firmware =
            Firmware::parse(s).ok_or_else(|| ConfigError(format!("unknown firmware {s:?}")))?;
    }
    Ok(fw)
}

#[cfg(test)]
#[path = "config_tests.rs"]
mod tests;
