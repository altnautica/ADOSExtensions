use super::*;
use crate::depth_source::Extrinsic;
use crate::pose::vio::pairing::VioScale;
use ados_mapping_pose::config::flat;
use serde_json::json;

fn values(pairs: &[(&str, Value)]) -> BTreeMap<String, Value> {
    pairs
        .iter()
        .map(|(k, v)| (k.to_string(), v.clone()))
        .collect()
}

#[test]
fn the_config_schema_lists_the_keys_the_service_reads() {
    let schema: Value = serde_json::from_str(include_str!("../../config-schema.json")).unwrap();
    let listed: Vec<&str> = schema["properties"]
        .as_object()
        .unwrap()
        .keys()
        .map(String::as_str)
        .filter(|k| k.starts_with("navigation."))
        .collect();
    let mut read = CONFIG_KEYS.to_vec();
    read.sort_unstable();
    assert_eq!(listed, read);
    let defaults: BTreeMap<String, Value> = listed
        .into_iter()
        .filter_map(|k| {
            Some((
                k.to_string(),
                schema["properties"][k].get("default")?.clone(),
            ))
        })
        .collect();
    assert_eq!(
        NavConfig::from_values(&defaults).unwrap(),
        NavConfig::default()
    );
}

#[test]
fn an_older_nested_config_keeps_its_meaning_under_the_flat_keys() {
    let list = |v: &[f64]| rmpv::Value::Array(v.iter().map(|x| rmpv::Value::F64(*x)).collect());
    let mut v = ados_flat_config::Values::from([
        (
            "navigation.lidar.livox.lidar_ips".to_string(),
            rmpv::Value::Array(vec!["10.0.0.2".into(), "10.0.0.3".into()]),
        ),
        ("navigation.voxmap.enabled".to_string(), true.into()),
        (
            "navigation.depth.extrinsic.translation_m".to_string(),
            list(&[0.1, 0.0, -0.2]),
        ),
        ("navigation.depth.realsense.height".to_string(), 480.into()),
    ]);
    rename_carried(&mut v);
    let text = |k: &str| v[k].as_str().map(str::to_string);
    assert_eq!(
        text("navigation.lidar.livox.lidar_ips").as_deref(),
        Some("10.0.0.2, 10.0.0.3")
    );
    assert_eq!(text("navigation.voxmap.enabled").as_deref(), Some("on"));
    assert_eq!(v["navigation.depth.extrinsic.z_m"].as_f64(), Some(-0.2));
    assert!(!v.contains_key("navigation.depth.realsense.height"));

    // A mount given as a quaternion turns the camera the same way as angles,
    // straight down (where roll and yaw are one turn) included.
    let h = std::f64::consts::FRAC_1_SQRT_2;
    for q in [
        [1.0, 0.0, 0.0, 0.0],
        [h, 0.0, -h, 0.0],
        [h, 0.0, h, 0.0],
        [0.5, 0.5, -0.5, 0.5],
        [0.9, 0.1, -0.3, 0.2],
    ] {
        let mut v = ados_flat_config::Values::from([(
            "navigation.depth.extrinsic.quat_wxyz".to_string(),
            list(&q),
        )]);
        rename_carried(&mut v);
        let angle = |k: &str| {
            v[&format!("navigation.depth.extrinsic.{k}")]
                .as_f64()
                .unwrap()
        };
        let rpy = [angle("roll_deg"), angle("pitch_deg"), angle("yaw_deg")];
        let ours = Extrinsic::from_rpy_deg([0.0; 3], rpy).optical_to_body();
        let theirs = Extrinsic::from_quat_wxyz([0.0; 3], q).optical_to_body();
        for (a, b) in ours.iter().flatten().zip(theirs.iter().flatten()) {
            assert!((a - b).abs() < 1e-5, "{q:?} became {rpy:?}");
        }
    }
}

#[test]
fn vio_scale_is_one_or_a_half() {
    let load = |v: Value| NavConfig::from_values(&flat(KEY_VIO, &v));
    assert_eq!(load(json!({})).unwrap().vio.scale, VioScale::Full);
    assert_eq!(load(json!({"scale": 1})).unwrap().vio.scale, VioScale::Full);
    assert_eq!(
        load(json!({"scale": 0.5})).unwrap().vio.scale,
        VioScale::Half
    );
    assert!(load(json!({"scale": 0.25})).is_err());
}

#[test]
fn takeoff_heading_is_an_optional_angle() {
    let load = |v: Value| NavConfig::from_values(&values(&[(KEY_TAKEOFF_HEADING_DEG, v)]));
    assert_eq!(load(json!(180)).unwrap().takeoff_heading_deg, Some(180.0));
    assert_eq!(load(json!(-12.5)).unwrap().takeoff_heading_deg, Some(-12.5));
    assert_eq!(load(Value::Null).unwrap().takeoff_heading_deg, None);
    assert_eq!(
        NavConfig::from_values(&BTreeMap::new())
            .unwrap()
            .takeoff_heading_deg,
        None
    );
    assert!(load(json!(400)).is_err());
    assert!(load(json!("north")).is_err());
    assert!(CONFIG_KEYS.contains(&KEY_TAKEOFF_HEADING_DEG));
}

#[test]
fn auto_picks_lidar_anywhere_then_vio_on_a_visor_and_none_elsewhere() {
    let r = |c, p, s, l| resolve_pose_provider(c, p, s, l);
    let auto = PoseProviderConfig::Auto;
    assert_eq!(r(auto, "visor", true, false), Some(PoseSource::Vio));
    assert_eq!(r(auto, "visor", false, true), Some(PoseSource::Lidar));
    // A LiDAR and IMU outrank the stereo pair.
    assert_eq!(r(auto, "visor", true, true), Some(PoseSource::Lidar));
    assert_eq!(r(auto, "visor", false, false), None);
    // A drone with a planar LiDAR and IMU navigates on the LiDAR pose.
    assert_eq!(r(auto, "drone", true, true), Some(PoseSource::Lidar));
    assert_eq!(
        r(auto, "drone", true, false),
        None,
        "VIO on a drone only when asked"
    );
    assert_eq!(
        r(PoseProviderConfig::Lidar, "drone", false, false),
        Some(PoseSource::Lidar)
    );
    assert_eq!(r(PoseProviderConfig::Off, "visor", true, true), None);
    assert_eq!(
        r(PoseProviderConfig::Vio, "visor", false, true),
        Some(PoseSource::Vio)
    );
    let e = NavConfig::from_values(&values(&[(KEY_POSE_PROVIDER, json!("fc_ekf"))])).unwrap_err();
    assert_eq!(
        e.key, KEY_POSE_PROVIDER,
        "the FC EKF is Capture's pose, not Navigation's"
    );
}

#[test]
fn placement_defaults_to_hybrid_and_names_a_bad_value() {
    let d = NavConfig::from_values(&BTreeMap::new()).unwrap();
    assert_eq!(d.map_placement, ComputePlacement::Hybrid);
    assert_eq!(
        (d.memory_budget_mb, d.pose_publish_interval_ms),
        (None, 100)
    );
    let set = values(&[
        (KEY_MAP_PLACEMENT, json!("post_flight")),
        (KEY_MEMORY_BUDGET_MB, json!(600)),
    ]);
    let c = NavConfig::from_values(&set).unwrap();
    assert_eq!(c.map_placement, ComputePlacement::PostFlight);
    assert_eq!(c.memory_budget_mb, Some(600));
    let bad = values(&[(KEY_MAP_PLACEMENT, json!("cloud"))]);
    assert_eq!(
        NavConfig::from_values(&bad).unwrap_err().key,
        KEY_MAP_PLACEMENT
    );
}

#[test]
fn lidar_settings_take_per_driver_blocks() {
    let load = |v: Value| NavConfig::from_values(&flat(KEY_LIDAR, &v));
    let d = load(json!({})).unwrap().lidar;
    assert_eq!((d.lidar_id.as_str(), d.imu.as_str()), ("lidar0", "imu0"));
    assert_eq!(
        (d.rplidar.device.as_str(), d.rplidar.baud),
        ("auto", 460_800)
    );
    assert_eq!(d.livox.host_ip, None);
    assert_eq!(
        d.livox.sdk_library,
        format!(
            "lib/{}-linux/liblivox_lidar_sdk_shared.so",
            std::env::consts::ARCH
        )
    );
    let c = load(json!({
        "lidar_id": "lidar1",
        "rplidar": {"device": "tcp:192.168.1.50:7700"},
        "livox": {"host_ip": "192.168.1.50", "lidar_ips": "192.168.1.12, 192.168.1.13"},
    }))
    .unwrap()
    .lidar;
    assert_eq!(c.lidar_id, "lidar1");
    assert_eq!(c.rplidar.device, "tcp:192.168.1.50:7700");
    assert_eq!(c.rplidar.baud, 460_800);
    assert_eq!(c.livox.host_ip.as_deref(), Some("192.168.1.50"));
    assert_eq!(c.livox.lidar_ips, ["192.168.1.12", "192.168.1.13"]);
    // An unknown driver key is refused, naming where.
    assert_eq!(
        load(json!({"rplidar": {"port": "x"}})).unwrap_err().key,
        KEY_LIDAR
    );
}

/// The default Livox SDK and KISS-ICP runtime paths, resolved for each release
/// arch, name manifest payloads for that arch that a drone fetches, so a 3D
/// LiDAR on either arch finds its driver library and its odometry runtime.
#[test]
fn default_native_paths_are_drone_payloads_on_every_release_arch() {
    let manifest = include_str!("../../manifest.yaml");
    let d = LidarSettings::default();
    for arch in ["aarch64", "x86_64"] {
        for here in [&d.livox.sdk_library, &d.runtime] {
            let path = here.replacen(std::env::consts::ARCH, arch, 1);
            let entry: Vec<&str> = manifest
                .split("\n    - path: ")
                .find(|e| e.lines().next() == Some(path.as_str()))
                .unwrap_or_else(|| panic!("no manifest payload {path}"))
                .lines()
                .skip(1)
                .take_while(|l| l.starts_with("      "))
                .map(str::trim)
                .collect();
            assert!(
                entry.contains(&format!("arch_os: {arch}-linux").as_str()),
                "{path}"
            );
            let profiles = entry.iter().find(|l| l.starts_with("profiles:"));
            assert!(profiles.is_none_or(|p| p.contains("drone")), "{path}");
            // The runtime is a tree the host unpacks; the library one file.
            assert_eq!(entry.contains(&"unpack: zip"), here == &d.runtime, "{path}");
        }
    }
}
