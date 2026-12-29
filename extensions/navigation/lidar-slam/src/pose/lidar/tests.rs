use std::path::Path;
#[cfg(unix)]
use std::time::{Duration, Instant};

use ados_capture_contract::Rig;
#[cfg(unix)]
use ados_mapping_protocol::capture::VioHealth;
use serde_json::json;

use super::wire::{encode_scan, parse_line, set_world, ChildPose};
use super::*;
use ados_mapping_pose::se3;
#[cfg(unix)]
use ados_mapping_pose::PoseProvider;

/// `T_body_lidar`: LiDAR yawed +90 deg about body z, 0.1 m forward, 0.2 m up.
pub(super) const T_BODY_LIDAR: [f64; 16] = [
    0.0, -1.0, 0.0, 0.1, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.2, 0.0, 0.0, 0.0, 1.0,
];

pub(super) fn rig() -> Rig {
    serde_json::from_value(json!({
        "contract": "ados.capture/1",
        "rig_id": "test",
        "calib_version": "1",
        "sensors": [
            { "id": "mid360", "kind": "lidar", "role": "up", "T_body_sensor": T_BODY_LIDAR, "time_offset_ns": 0,
              "lidar": { "model": "livox-mid360", "pattern": "solid", "h_fov_deg": 360.0,
                         "v_min_deg": -7.0, "v_max_deg": 52.0, "rate_hz": 10.0,
                         "points_per_s": 200000.0, "min_range_m": 0.1, "max_range_m": 40.0,
                         "range_sigma_m": 0.02 } },
            { "id": "cam", "kind": "camera", "role": "primary",
              "T_body_sensor": [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1], "time_offset_ns": 0 }
        ]
    }))
    .expect("rig")
}

pub(super) fn translate(x: f64, y: f64, z: f64) -> [f64; 16] {
    se3::to_mat4(&se3::IDENTITY, [x, y, z])
}

/// The child's answer in `world`, all of the scan on the map.
pub(super) fn answer(t_ns: u64, t_w_l: [f64; 16], world: u32) -> ChildPose {
    ChildPose {
        t_ns,
        t_w_l,
        eig: [1.0, 2.0, 4.0],
        n: 500,
        inliers: 1.0,
        world,
    }
}

pub(super) fn line(p: &ChildPose) -> String {
    json!({ "t_ns": p.t_ns, "T_w_l": p.t_w_l, "eig": p.eig, "n": p.n,
            "inliers": p.inliers, "world": p.world })
    .to_string()
}

pub(crate) fn scan(t_ns: u64, n: usize) -> LidarScan {
    LidarScan {
        sensor_id: "mid360".into(),
        t_ns,
        points: (0..n).map(|i| [i as f32, 0.5, -1.0]).collect(),
        t_offset_ns: (0..n as u32).map(|i| i * 1_000).collect(),
        intensity: vec![9; n],
    }
}

#[test]
fn scan_frame_layout() {
    let mut out = Vec::new();
    assert!(encode_scan(&scan(77, 2), &mut out));
    set_world(&mut out, 5);
    assert_eq!(out.len(), 4 + 16 + 16 * 2);
    assert_eq!(&out[0..4], &48u32.to_le_bytes());
    assert_eq!(&out[4..12], &77u64.to_le_bytes());
    assert_eq!(&out[12..16], &2u32.to_le_bytes());
    assert_eq!(&out[16..20], &5u32.to_le_bytes());
    assert_eq!(&out[20..24], &0.0f32.to_le_bytes());
    assert_eq!(&out[32..36], &1.0f32.to_le_bytes()); // point 1 x
    assert_eq!(&out[48..52], &1_000u32.to_le_bytes()); // offset 1
    let mut bad = scan(1, 3);
    bad.t_offset_ns.pop();
    let mut none = Vec::new();
    assert!(!encode_scan(&bad, &mut none));
    assert!(none.is_empty());
}

#[test]
fn result_lines_parse() {
    let want = ChildPose {
        eig: [0.5, 2.0, 4.0],
        ..answer(5, translate(1.0, 0.0, 0.0), 2)
    };
    let p = parse_line(&line(&want)).unwrap();
    assert_eq!(p, want);
    assert_eq!(p.degeneracy_ratio(), Some(0.125));
    let none = ChildPose { n: 0, ..p };
    assert_eq!(none.degeneracy_ratio(), None);
    assert!(parse_line("{\"t_ns\":1}").is_none());
    assert!(parse_line("kiss_icp_live: hello").is_none());
}

pub(crate) fn config(dir: &Path, lidar_id: &str) -> LidarPoseConfig {
    let rig = rig();
    let model = rig.sensors[0].lidar.clone().expect("lidar model");
    LidarPoseConfig {
        launcher: Launcher::Python("python3".into()),
        project_dir: dir.to_path_buf(),
        rig,
        lidar_id: lidar_id.into(),
        work_dir: dir.join("work"),
        kiss: kiss_config(&model),
    }
}

#[test]
fn kiss_ranges_come_from_the_lidar_model() {
    let mut model = rig().sensors[0].lidar.clone().unwrap();
    let k = kiss_config(&model);
    assert_eq!(k["data"]["max_range"], 40.0);
    // The rig itself is inside 0.5 m whatever the sensor's own minimum.
    assert_eq!(k["data"]["min_range"], 0.5);
    model.min_range_m = 0.8;
    model.max_range_m = 70.0;
    let k = kiss_config(&model);
    assert_eq!(
        (
            k["data"]["min_range"].as_f64(),
            k["data"]["max_range"].as_f64()
        ),
        (Some(0.8), Some(70.0))
    );
}

#[tokio::test]
async fn spawn_rejects_unknown_or_non_lidar_sensors() {
    let dir = tempfile::tempdir().unwrap();
    for id in ["nope", "cam"] {
        match LidarPose::spawn(config(dir.path(), id), FcEkfPose::new()) {
            Err(LidarPoseError::NoLidar(got)) => assert_eq!(got, id),
            other => panic!("{id}: {:?}", other.err()),
        }
    }
}

/// A stand-in `kiss_icp_live`: answers each scan with `T_w_l` = 0.1 m per
/// scan along LiDAR x and fixed eigenvalues in the scan's world, then exits
/// after five scans.
#[cfg(unix)]
pub(crate) const FAKE_MAIN: &str = r#"
import json, socket, struct, sys
a = sys.argv[1:]
sock_path, cfg = a[a.index("--socket") + 1], a[a.index("--config") + 1]
json.load(open(cfg))
with open("runs.txt", "a") as f:
    f.write("run\n")
s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
s.connect(sock_path)
r, w = s.makefile("rb"), s.makefile("wb")
def exact(n):
    b = r.read(n)
    if len(b) < n:
        sys.exit(0)
    return b
k = 0
while True:
    (ln,) = struct.unpack("<I", exact(4))
    body = exact(ln)
    t, n, world = struct.unpack_from("<QII", body)
    offs = struct.unpack_from("<%dI" % n, body, 16 + 12 * n)
    k += 1
    T = [1, 0, 0, 0.1 * k, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
    w.write((json.dumps({"t_ns": t + max(offs), "T_w_l": T, "eig": [1.0, 2.0, 4.0], "n": n, "inliers": 1.0, "world": world}) + "\n").encode())
    w.flush()
    if k == 5:
        sys.exit(3)
"#;

#[cfg(unix)]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn supervises_and_restarts_a_fake_child() {
    if std::process::Command::new("python3")
        .arg("-V")
        .output()
        .is_err()
    {
        eprintln!("python3 not found; skipped");
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let pkg = dir.path().join("kiss_icp_live");
    std::fs::create_dir_all(&pkg).unwrap();
    std::fs::write(pkg.join("__init__.py"), "").unwrap();
    std::fs::write(pkg.join("__main__.py"), FAKE_MAIN).unwrap();
    let pose = LidarPose::spawn(config(dir.path(), "mid360"), FcEkfPose::new()).unwrap();
    assert!(dir.path().join("work").join(CONFIG_FILE).is_file());
    assert_eq!(pose.health(), VioHealth::Lost);

    let runs = || {
        std::fs::read_to_string(dir.path().join("runs.txt"))
            .map(|s| s.lines().count())
            .unwrap_or(0)
    };
    let deadline = Instant::now() + Duration::from_secs(20);
    let mut t = 1_000_000_000u64;
    let mut saw_good = false;
    let mut saw_degraded = false;
    while Instant::now() < deadline && !(saw_good && runs() >= 2) {
        pose.feed_lidar(&scan(t, 4));
        // Another sensor's scans are ignored.
        pose.feed_lidar(&LidarScan {
            sensor_id: "other".into(),
            ..scan(t, 4)
        });
        t += 10_000_000;
        tokio::time::sleep(Duration::from_millis(30)).await;
        // Every pose since the last look, however late that is.
        let mut poses = Vec::new();
        pose.drain_new(&mut poses);
        for est in poses {
            match est.health {
                VioHealth::Degraded => saw_degraded = true,
                VioHealth::Good => {
                    saw_good = true;
                    // Pose k: 0.1 k m along LiDAR x = body y; t_ns at the
                    // scan's last point (offset 3 us).
                    let k = (est.t[1] / 0.1).round();
                    assert!(k >= 4.0, "{est:?}");
                    assert!(est.t[0].abs() < 1e-9 && est.t[2].abs() < 1e-9, "{est:?}");
                    assert_eq!(est.t_ns % 10_000_000, 3_000);
                    assert_eq!(pose.quality().degeneracy_ratio, Some(0.25));
                }
                VioHealth::Lost => {}
            }
        }
    }
    assert!(saw_degraded, "first poses of a run are degraded");
    assert!(saw_good, "later poses are good");
    assert!(runs() >= 2, "child restarted after it exited");
    assert!(pose.stats().restarts >= 1);
}
