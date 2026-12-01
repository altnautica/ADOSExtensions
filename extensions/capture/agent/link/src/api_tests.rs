//! Readiness, config and compute-status routes, plus the helpers every route
//! group's tests share.

use super::*;
#[cfg(unix)]
use crate::control::tests::{capturing_status, fake_status_socket};
use crate::forward::ForwardStatus;
use crate::upload::RootFn;
use ados_mapping_transport::testing::FakeHost;
use ados_mapping_transport::BulkConfig;
use axum::body::Body;
use axum::http::Request;
use parking_lot::Mutex;
use std::path::Path;
use tower::ServiceExt;

/// A drone API over `host`, the control socket at `control`, sessions under
/// `root` and the calib store at `<root>/calib`.
pub fn test_api(host: Arc<FakeHost>, control: &Path, root: &Path) -> DroneApi {
    let credentials = CredentialStore {
        path: Some(root.join("creds.json")),
        pin_key: crate::PIN_KEY,
    };
    let sessions = root.join("sessions");
    let root_fn: RootFn = Arc::new(move || Some(sessions.clone()));
    DroneApi {
        host: host.clone(),
        control: ControlClient::new(control.to_path_buf()),
        forward: Arc::new(Mutex::new(ForwardStatus::default())),
        profile: "drone".into(),
        credentials: credentials.clone(),
        uploads: UploadManager::new(host, credentials, root_fn, BulkConfig::default()),
        calib_root: Some(root.join("calib")),
    }
}

/// One request through the router: status and JSON body (`null` when none).
pub async fn call(
    router: Router,
    method: &str,
    uri: &str,
    body: Option<Value>,
) -> (StatusCode, Value) {
    let mut req = Request::builder().method(method).uri(uri);
    let body = match body {
        Some(b) => {
            req = req.header("content-type", "application/json");
            Body::from(b.to_string())
        }
        None => Body::empty(),
    };
    let resp = router.oneshot(req.body(body).unwrap()).await.unwrap();
    let status = resp.status();
    let bytes = axum::body::to_bytes(resp.into_body(), usize::MAX)
        .await
        .unwrap();
    (
        status,
        serde_json::from_slice(&bytes).unwrap_or(Value::Null),
    )
}

#[tokio::test]
async fn readiness_reports_idle_when_the_service_is_down() {
    let dir = tempfile::tempdir().unwrap();
    let host = FakeHost::new();
    host.set_config("capture.enabled", json!(true));
    host.set_config(
        "capture.cameras",
        json!([{"id": "front", "enabled": true}, {"id": "down", "enabled": false}]),
    );
    let api = test_api(host, &dir.path().join("none.sock"), dir.path());
    let (st, body) = call(drone_router(api), "GET", "/capture/readiness", None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(body["enabled"], json!(true));
    assert_eq!(body["profile"], json!("drone"));
    assert_eq!(body["cameras_configured"], json!(1));
    assert_eq!(body["capture_profile"], json!("freeform"));
    assert_eq!(body["reconstruct_steps"], json!(30000));
    assert_eq!(body["pose_source"], json!("auto"));
    assert_eq!(body["service_running"], json!(false));
    assert_eq!(body["capturing"], json!(false));
    assert_eq!(body["state"], json!("idle"));
    assert!(body["session_id"].is_null());
    assert!(body["compute_node_id"].is_null());
    // No service means no live counters, not zero of them.
    assert!(body["keyframes"].is_null());
    assert!(body["camera_count"].is_null());
}

#[cfg(unix)]
#[tokio::test]
async fn readiness_reads_the_live_session_the_provider_and_the_forwarders_node() {
    let dir = tempfile::tempdir().unwrap();
    let sock = dir.path().join("capture-control.sock");
    let recorded = fake_status_socket(&sock, capturing_status());
    let host = FakeHost::new();
    host.set_config("capture.pose_source", json!("navigation"));
    let api = test_api(host.clone(), &sock, dir.path());
    api.forward.lock().note_node(Some("workstation-01".into()));
    let (_, body) = call(drone_router(api.clone()), "GET", "/capture/readiness", None).await;
    assert_eq!(body["service_running"], json!(true));
    assert_eq!(body["capturing"], json!(true));
    assert_eq!(body["state"], json!("capturing"));
    assert_eq!(body["session_id"], json!("sess-1"));
    assert_eq!(body["keyframes"], json!(4));
    assert_eq!(body["pose_source"], json!("navigation"));
    assert_eq!(body["compute_node_id"], json!("workstation-01"));
    assert_eq!(recorded.lock()[0], r#"{"cmd":"status"}"#);

    // An out-of-set source (a retired provider name) reads as auto.
    host.set_config("capture.pose_source", json!("vio"));
    let (_, body) = call(drone_router(api), "GET", "/capture/readiness", None).await;
    assert_eq!(body["pose_source"], json!("auto"));
}

#[tokio::test]
async fn a_config_patch_writes_only_the_provided_keys() {
    let dir = tempfile::tempdir().unwrap();
    let host = FakeHost::new();
    host.set_config("capture.capture_profile", json!("orbit"));
    host.set_config("capture.reconstruct_steps", json!(7000));
    let app = drone_router(test_api(
        host.clone(),
        &dir.path().join("none.sock"),
        dir.path(),
    ));
    let (st, body) = call(
        app.clone(),
        "PUT",
        "/capture/config",
        Some(json!({"capture.enabled": true, "capture.cameras": [
            {"id": "front", "role": "primary", "enabled": true, "reconstruct": true}
        ]})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(body["status"], json!("ok"));
    assert_eq!(body["enabled"], json!(true));
    assert_eq!(body["persisted"], json!(true));
    assert_eq!(body["restart"]["status"], json!("ok"));
    assert_eq!(host.config_value("capture.enabled"), json!(true));
    assert_eq!(
        host.config_value("capture.cameras")[0]["role"],
        json!("primary")
    );
    // Untouched keys survive.
    assert_eq!(host.config_value("capture.capture_profile"), json!("orbit"));
    assert_eq!(host.config_value("capture.reconstruct_steps"), json!(7000));

    // A patch without `capture.enabled` reports the stored value.
    let (_, body) = call(
        app,
        "PUT",
        "/capture/config",
        Some(json!({"capture.reconstruct_steps": 9000})),
    )
    .await;
    assert_eq!(body["enabled"], json!(true));
    assert_eq!(host.config_value("capture.reconstruct_steps"), json!(9000));
}

#[tokio::test]
async fn invalid_or_foreign_config_patches_are_refused_before_any_write() {
    let dir = tempfile::tempdir().unwrap();
    let host = FakeHost::new();
    let app = drone_router(test_api(
        host.clone(),
        &dir.path().join("none.sock"),
        dir.path(),
    ));
    for (bad, says) in [
        (json!({"capture.reconstruct_steps": 500}), "1000..=200000"),
        (
            json!({"capture.enabled": true, "capture.capture_profile": "balanced"}),
            "orbit",
        ),
        (
            json!({"capture.cameras": [{"id": "front", "role": "navigation"}]}),
            "camera role",
        ),
        (json!({"capture.pose_source": "vio"}), "navigation"),
        (
            json!({"capture.enabled": true, "navigation.pose_provider": "lidar"}),
            "belongs to Navigation",
        ),
        (
            json!({"reconstruct.offload.enabled": "on"}),
            "belongs to Reconstruct",
        ),
        (json!({"enabled": true}), "not a Capture setting"),
    ] {
        let (st, body) = call(app.clone(), "PUT", "/capture/config", Some(bad)).await;
        assert_eq!(st, StatusCode::BAD_REQUEST);
        let detail = body["detail"].as_str().unwrap();
        assert!(detail.contains(says), "{detail}");
    }
    assert!(host.config.lock().is_empty());
    // A camera with no role is left to the service's own check.
    let patch = [(
        "capture.cameras".to_string(),
        json!([{"id": "a", "enabled": true}]),
    )]
    .into_iter()
    .collect();
    assert!(config_writes(&patch).is_ok());
}
