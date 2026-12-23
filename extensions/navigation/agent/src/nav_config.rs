//! The `external_nav.*` and `obstacle.*` config keys.
//!
//! `external_nav` feeds the flight controller a pose from another
//! plugin's shared pose topic (`ODOMETRY` plus EKF source-set switching);
//! `obstacle` turns a shared planar scan into `OBSTACLE_DISTANCE`. Both
//! mirror the matching `config-schema.json` keys, defaults included.

use std::collections::BTreeMap;

use rmpv::Value;

use crate::config::ConfigError;

/// The shared pose topic the default config subscribes to.
pub const DEFAULT_POSE_TOPIC: &str = "plugin.navigation.pose";
/// The shared planar-scan topic the default config subscribes to.
pub const DEFAULT_SCAN_TOPIC: &str = "plugin.navigation.scan";
/// `OBSTACLE_DISTANCE` carries exactly this many distance slots.
pub const MAX_SECTORS: u8 = 72;

/// The `external_nav` block.
#[derive(Debug, Clone, PartialEq)]
pub struct ExternalNavConfig {
    /// Shared topic carrying the pose descriptor.
    pub pose_topic: String,
    /// EKF origin `[lat_deg, lon_deg, alt_m_amsl]` (`origin_lat_deg`,
    /// `origin_lon_deg` and `origin_alt_m`), sent as
    /// `SET_GPS_GLOBAL_ORIGIN` when the flight controller has none, is
    /// disarmed, GPS is not primary, and `EK3_SRC{extnav_set}_POSXY` is 6
    /// (ExternalNav) ([`crate::origin`]). Required in
    /// `external_nav` mode unless `gps_primary`.
    pub origin_lla: Option<[f64; 3]>,
    /// `ODOMETRY` rate cap in Hz.
    pub rate_hz: f32,
    /// EKF source set (1-3) whose position source is ExternalNav.
    pub extnav_set: u8,
    /// EKF source set (1-3) used when the external pose is lost (the
    /// flight controller's flow set) or, with `gps_primary`, the GPS set.
    pub fallback_set: u8,
    /// GPS is the primary source; the external pose takes over only
    /// while the GPS fix is lost.
    pub gps_primary: bool,
}

impl Default for ExternalNavConfig {
    fn default() -> Self {
        Self {
            pose_topic: DEFAULT_POSE_TOPIC.to_string(),
            origin_lla: None,
            rate_hz: 30.0,
            extnav_set: 1,
            fallback_set: 2,
            gps_primary: false,
        }
    }
}

/// The `obstacle` block. On by default: the feed sends only when a planar
/// scan arrives, so the flight controller's proximity backstop has data
/// whenever a LiDAR runs, whether or not navigation is engaged.
#[derive(Debug, Clone, PartialEq)]
pub struct ObstacleConfig {
    pub enabled: bool,
    /// Shared topic carrying the planar scan.
    pub scan_topic: String,
    /// Sector count, 1-72; each sector spans `360 / sectors` degrees.
    pub sectors: u8,
    /// `OBSTACLE_DISTANCE` rate cap in Hz.
    pub rate_hz: f32,
}

impl Default for ObstacleConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            scan_topic: DEFAULT_SCAN_TOPIC.to_string(),
            sectors: MAX_SECTORS,
            rate_hz: 10.0,
        }
    }
}

/// Read a number of any rmpv numeric kind as `f64`.
pub fn as_f64(v: &Value) -> Option<f64> {
    match v {
        Value::F64(x) => Some(*x),
        Value::F32(x) => Some(f64::from(*x)),
        Value::Integer(i) => i.as_f64(),
        _ => None,
    }
}

fn source_set(v: &Value, key: &str) -> Result<u8, ConfigError> {
    match v.as_i64() {
        Some(n @ 1..=3) => Ok(n as u8),
        _ => Err(ConfigError(format!("external_nav.{key} must be 1, 2 or 3"))),
    }
}

/// The take-off site from its three keys; `None` when none is set.
fn parse_origin(map: &BTreeMap<String, Value>) -> Result<Option<[f64; 3]>, ConfigError> {
    let [lat, lon, alt] = [
        "external_nav.origin_lat_deg",
        "external_nav.origin_lon_deg",
        "external_nav.origin_alt_m",
    ]
    .map(|key| map.get(key).and_then(as_f64));
    match (lat, lon, alt) {
        (None, None, None) => Ok(None),
        (Some(lat), Some(lon), Some(alt)) => {
            if !(-90.0..=90.0).contains(&lat) || !(-180.0..=180.0).contains(&lon) {
                return Err(ConfigError(
                    "the take-off site's latitude or longitude is out of range".into(),
                ));
            }
            Ok(Some([lat, lon, alt]))
        }
        _ => Err(ConfigError(
            "the take-off site needs its latitude, longitude and altitude".into(),
        )),
    }
}

pub(crate) fn parse_external_nav(
    map: &BTreeMap<String, Value>,
) -> Result<ExternalNavConfig, ConfigError> {
    let mut cfg = ExternalNavConfig {
        origin_lla: parse_origin(map)?,
        ..ExternalNavConfig::default()
    };
    if let Some(s) = map.get("external_nav.pose_topic").and_then(Value::as_str) {
        cfg.pose_topic = s.to_string();
    }
    if let Some(r) = map.get("external_nav.rate_hz").and_then(as_f64) {
        cfg.rate_hz = r.clamp(1.0, 50.0) as f32;
    }
    if let Some(v) = map.get("external_nav.extnav_set") {
        cfg.extnav_set = source_set(v, "extnav_set")?;
    }
    if let Some(v) = map.get("external_nav.fallback_set") {
        cfg.fallback_set = source_set(v, "fallback_set")?;
    }
    if let Some(b) = map.get("external_nav.gps_primary").and_then(Value::as_bool) {
        cfg.gps_primary = b;
    }
    if cfg.extnav_set == cfg.fallback_set {
        return Err(ConfigError(
            "external_nav.extnav_set and fallback_set must differ".into(),
        ));
    }
    Ok(cfg)
}

pub(crate) fn parse_obstacle(map: &BTreeMap<String, Value>) -> ObstacleConfig {
    let mut cfg = ObstacleConfig::default();
    if let Some(b) = map.get("obstacle.enabled").and_then(Value::as_bool) {
        cfg.enabled = b;
    }
    if let Some(s) = map.get("obstacle.scan_topic").and_then(Value::as_str) {
        cfg.scan_topic = s.to_string();
    }
    if let Some(n) = map.get("obstacle.sectors").and_then(Value::as_i64) {
        cfg.sectors = n.clamp(1, i64::from(MAX_SECTORS)) as u8;
    }
    if let Some(r) = map.get("obstacle.rate_hz").and_then(as_f64) {
        cfg.rate_hz = r.clamp(1.0, 20.0) as f32;
    }
    cfg
}

#[cfg(test)]
mod tests {
    use super::*;

    fn map(pairs: &[(&str, Value)]) -> BTreeMap<String, Value> {
        pairs
            .iter()
            .map(|(k, v)| (k.to_string(), v.clone()))
            .collect()
    }

    #[test]
    fn external_nav_parses_origin_and_sets() {
        let v = map(&[
            ("external_nav.origin_lat_deg", Value::F64(52.07)),
            ("external_nav.origin_lon_deg", Value::F64(-0.62)),
            ("external_nav.origin_alt_m", Value::from(110i64)),
            ("external_nav.extnav_set", Value::from(1i64)),
            ("external_nav.fallback_set", Value::from(3i64)),
            ("external_nav.gps_primary", Value::from(true)),
            ("external_nav.rate_hz", Value::F64(200.0)),
        ]);
        let cfg = parse_external_nav(&v).unwrap();
        assert_eq!(cfg.origin_lla, Some([52.07, -0.62, 110.0]));
        assert_eq!(cfg.fallback_set, 3);
        assert!(cfg.gps_primary);
        assert_eq!(cfg.rate_hz, 50.0);
        assert_eq!(cfg.pose_topic, DEFAULT_POSE_TOPIC);
    }

    #[test]
    fn external_nav_rejects_bad_sets_and_origin() {
        for bad in [
            map(&[
                ("external_nav.extnav_set", Value::from(2i64)),
                ("external_nav.fallback_set", Value::from(2i64)),
            ]),
            map(&[("external_nav.extnav_set", Value::from(4i64))]),
            // A latitude alone is not a place.
            map(&[("external_nav.origin_lat_deg", Value::F64(1.0))]),
            map(&[
                ("external_nav.origin_lat_deg", Value::F64(95.0)),
                ("external_nav.origin_lon_deg", Value::F64(0.0)),
                ("external_nav.origin_alt_m", Value::F64(0.0)),
            ]),
        ] {
            assert!(parse_external_nav(&bad).is_err(), "{bad:?}");
        }
    }

    #[test]
    fn obstacle_sectors_clamp_to_the_message_size() {
        let cfg = parse_obstacle(&map(&[
            ("obstacle.enabled", Value::from(true)),
            ("obstacle.sectors", Value::from(500i64)),
        ]));
        assert!(cfg.enabled);
        assert_eq!(cfg.sectors, MAX_SECTORS);
        assert_eq!(cfg.scan_topic, DEFAULT_SCAN_TOPIC);
    }
}
