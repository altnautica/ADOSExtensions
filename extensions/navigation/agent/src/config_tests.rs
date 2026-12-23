//! Tests for the config model in `config.rs`.

use super::*;

fn map(pairs: &[(&str, Value)]) -> BTreeMap<String, Value> {
    pairs
        .iter()
        .map(|(k, v)| (k.to_string(), v.clone()))
        .collect()
}

#[test]
fn empty_config_is_defaults() {
    let cfg = NavigationConfig::from_map(&map(&[])).unwrap();
    assert_eq!(cfg.mode, Mode::Off);
    assert_eq!(cfg.effective_mode(), Mode::Off);
    assert_eq!(cfg.flow_quality_min, 50);
    assert_eq!(cfg.firmware.firmware, Firmware::Ardupilot);
    assert_eq!(cfg.rangefinder.topology, Topology::Fc);
    assert!(!cfg.outdoor);
}

#[test]
fn schema_keys_and_defaults_match_the_reader() {
    let schema: serde_json::Value =
        serde_json::from_str(include_str!("../../config-schema.json")).unwrap();
    let properties = schema["properties"].as_object().unwrap();
    let ours: Vec<&String> = properties
        .keys()
        .filter(|k| !k.starts_with("navigation."))
        .collect();
    let mut read = crate::live_config::CONFIG_KEYS.to_vec();
    read.sort_unstable();
    assert_eq!(ours, read, "the schema lists the keys the plugin reads");

    let defaults: BTreeMap<String, Value> = ours
        .into_iter()
        .filter_map(|k| {
            let default = properties[k].get("default")?;
            let value = match default {
                serde_json::Value::Bool(b) => Value::from(*b),
                serde_json::Value::Number(n) => match n.as_i64() {
                    Some(i) => Value::from(i),
                    None => Value::F64(n.as_f64().unwrap()),
                },
                serde_json::Value::String(s) => Value::from(s.as_str()),
                other => panic!("{k}: a default of {other}"),
            };
            Some((k.clone(), value))
        })
        .collect();
    let parsed = NavigationConfig::from_map(&defaults).unwrap();
    assert_eq!(parsed, NavigationConfig::default());
}

#[test]
fn flow_quality_min_is_clamped() {
    let high = map(&[("flow_quality_min", Value::from(900i64))]);
    assert_eq!(
        NavigationConfig::from_map(&high).unwrap().flow_quality_min,
        255
    );
    let low = map(&[("flow_quality_min", Value::from(-4i64))]);
    assert_eq!(
        NavigationConfig::from_map(&low).unwrap().flow_quality_min,
        0
    );
}

#[test]
fn outdoor_parses() {
    let v = map(&[("outdoor", Value::from(true))]);
    assert!(NavigationConfig::from_map(&v).unwrap().outdoor);
}

#[test]
fn mode_this_build_does_not_offer_is_rejected() {
    let v = map(&[("mode", Value::from("estimator_from_an_older_build"))]);
    let err = NavigationConfig::from_map(&v).unwrap_err();
    assert!(err.0.contains("unknown mode"), "{}", err.0);
}

#[test]
fn optical_flow_rejects_forward_camera() {
    let v = map(&[
        ("mode", Value::from("optical_flow")),
        ("camera.orientation", Value::from("forward")),
    ]);
    assert!(NavigationConfig::from_map(&v).is_err());
}

#[test]
fn disengaged_config_emits_nothing() {
    let cfg = NavigationConfig::disengaged();
    assert_eq!(cfg.effective_mode(), Mode::Off);
}

#[test]
fn unknown_keys_ignored() {
    // A stored config from an older build may carry keys this build dropped.
    let v = map(&[
        ("mode", Value::from("optical_flow")),
        ("pre_arm", Value::from(true)),
        ("firmware.type", Value::from("px4")),
        ("firmware.ekf_source_set_index", Value::from(2i64)),
    ]);
    let cfg = NavigationConfig::from_map(&v).unwrap();
    assert_eq!(cfg.mode, Mode::OpticalFlow);
    assert_eq!(cfg.firmware.firmware, Firmware::Px4);
}

#[test]
fn disengaged_effective_mode_is_off() {
    let v = map(&[
        ("mode", Value::from("optical_flow")),
        ("active", Value::from(false)),
    ]);
    let cfg = NavigationConfig::from_map(&v).unwrap();
    assert!(!cfg.active);
    assert_eq!(cfg.mode, Mode::OpticalFlow);
    assert_eq!(cfg.effective_mode(), Mode::Off);
}

#[test]
fn a_visor_runs_no_flow_and_no_fc_bridge_whatever_the_config_says() {
    let v = map(&[
        ("mode", Value::from("optical_flow")),
        ("active", Value::from(true)),
    ]);
    let cfg = NavigationConfig::from_map(&v).unwrap();
    assert_eq!(
        cfg.clone().for_profile(Some("drone")).effective_mode(),
        Mode::OpticalFlow
    );
    assert_eq!(
        cfg.clone().for_profile(None).effective_mode(),
        Mode::OpticalFlow
    );
    assert_eq!(cfg.for_profile(Some("visor")).effective_mode(), Mode::Off);
}

#[test]
fn external_nav_without_origin_is_refused() {
    let v = map(&[("mode", Value::from("external_nav"))]);
    let err = NavigationConfig::from_map(&v).unwrap_err();
    assert!(err.0.contains("take-off"), "{}", err.0);
}

#[test]
fn external_nav_with_gps_primary_needs_no_origin() {
    let v = map(&[
        ("mode", Value::from("external_nav")),
        ("external_nav.gps_primary", Value::from(true)),
    ]);
    let cfg = NavigationConfig::from_map(&v).unwrap();
    assert!(cfg.external_nav.gps_primary);
    assert_eq!(cfg.external_nav.origin_lla, None);
}

#[test]
fn external_nav_with_origin_parses_and_ignores_the_camera() {
    let v = map(&[
        ("mode", Value::from("external_nav")),
        ("camera.orientation", Value::from("forward")),
        ("external_nav.origin_lat_deg", Value::F64(1.0)),
        ("external_nav.origin_lon_deg", Value::F64(2.0)),
        ("external_nav.origin_alt_m", Value::F64(3.0)),
        ("obstacle.enabled", Value::from(false)),
    ]);
    let cfg = NavigationConfig::from_map(&v).unwrap();
    assert_eq!(cfg.effective_mode(), Mode::ExternalNav);
    assert_eq!(cfg.external_nav.origin_lla, Some([1.0, 2.0, 3.0]));
    assert_eq!(cfg.external_nav.extnav_set, 1);
    assert_eq!(cfg.external_nav.fallback_set, 2);
    assert!(!cfg.obstacle.enabled, "the feed can still be turned off");
    // On by default: the flight controller's proximity backstop has data
    // whenever a scan arrives.
    assert!(NavigationConfig::default().obstacle.enabled);
    assert!(NavigationConfig::disengaged().obstacle.enabled);
    // A Visor has no flight controller to feed.
    let visor = NavigationConfig::default().for_profile(Some(NO_FC_PROFILE));
    assert!(!visor.obstacle.enabled);
    assert_eq!(Mode::parse("external_nav"), Some(Mode::ExternalNav));
}

#[test]
fn camera_id_parses_trimmed_and_auto_takes_every_camera() {
    let v = map(&[("camera.camera_id", Value::from(" belly "))]);
    let cfg = NavigationConfig::from_map(&v).unwrap();
    assert_eq!(cfg.camera.flow_camera(), Some("belly"));
    for every in ["auto", ""] {
        let v = map(&[("camera.camera_id", Value::from(every))]);
        let cfg = NavigationConfig::from_map(&v).unwrap();
        assert_eq!(cfg.camera.flow_camera(), None);
    }
}
