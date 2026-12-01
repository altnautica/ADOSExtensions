use super::*;
use crate::api::drone_router;
use crate::api::tests::{call, test_api};
use crate::upload::tests::finished_session;
use ados_mapping_transport::testing::FakeHost;
use capture_service::storage::{RECORDING_MARKER, UPLOADED_MARKER};

#[tokio::test]
async fn sessions_list_with_their_upload_state() {
    let dir = tempfile::tempdir().unwrap();
    let app = drone_router(test_api(
        FakeHost::new(),
        &dir.path().join("none.sock"),
        dir.path(),
    ));
    // No sessions directory yet: an empty list, not an error.
    let (st, body) = call(app.clone(), "GET", "/capture/sessions", None).await;
    assert_eq!((st, body), (StatusCode::OK, json!({"sessions": []})));

    let root = dir.path().join("sessions");
    let old = finished_session(&root, "visor-1-20261018T090000Z-0001");
    std::fs::write(old.join(UPLOADED_MARKER), b"{}").unwrap();
    finished_session(&root, "visor-1-20261019T101500Z-3fa2");
    let (st, body) = call(app, "GET", "/capture/sessions", None).await;
    assert_eq!(st, StatusCode::OK);
    let rows = body["sessions"].as_array().unwrap();
    assert_eq!(rows.len(), 2);
    assert_eq!(rows[0]["session_id"], "visor-1-20261019T101500Z-3fa2");
    assert_eq!(rows[0]["started_at_utc"], "2026-10-19T10:15:00Z");
    assert_eq!(rows[0]["uploaded"], false);
    assert_eq!(rows[0]["upload"]["state"], "idle");
    assert!(rows[0]["frames"].is_null());
    assert!(rows[0]["size_bytes"].as_u64().unwrap() > 5000);
    assert_eq!(rows[0]["upload"]["bytes_total"], rows[0]["size_bytes"]);
    for key in ["duration_s", "rooms", "floors", "timebase", "anchor_source"] {
        assert!(rows[0].get(key).is_some(), "{key}");
    }
    assert_eq!(rows[1]["uploaded"], true);
    assert_eq!(rows[1]["upload"]["state"], "committed");
}

#[tokio::test]
async fn the_list_shows_why_auto_upload_is_blocked() {
    let dir = tempfile::tempdir().unwrap();
    let host = FakeHost::new();
    host.set_config(crate::upload::AUTO_UPLOAD_KEY, json!(true));
    let node = crate::upload::tests::serve_node(std::sync::Arc::default()).await;
    host.set_config(crate::PIN_KEY, json!(node));
    let api = test_api(host, &dir.path().join("none.sock"), dir.path());
    let root = dir.path().join("sessions");
    finished_session(&root, "visor-1-20261019T101500Z-3fa2");
    let power = crate::power::PowerWatch::default();
    assert!(!api.uploads.auto_gate(&api.control, &power).await);
    let (st, body) = call(drone_router(api), "GET", "/capture/sessions", None).await;
    assert_eq!(st, StatusCode::OK);
    let upload = &body["sessions"][0]["upload"];
    assert_eq!(upload["state"], "blocked");
    assert_eq!(upload["error"], "no_credential");
}

#[tokio::test]
async fn delete_needs_a_commit_or_force_and_never_touches_a_recording() {
    let dir = tempfile::tempdir().unwrap();
    let api = test_api(FakeHost::new(), &dir.path().join("none.sock"), dir.path());
    let app = drone_router(api.clone());
    let root = dir.path().join("sessions");
    let a = finished_session(&root, "a-20261019T101500Z-0001");
    let (st, body) = call(
        app.clone(),
        "DELETE",
        "/capture/sessions/a-20261019T101500Z-0001",
        None,
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(body["error"], "E_NOT_UPLOADED");
    assert!(a.exists());
    let (st, body) = call(
        app.clone(),
        "DELETE",
        "/capture/sessions/a-20261019T101500Z-0001?force=true",
        None,
    )
    .await;
    assert_eq!((st, body), (StatusCode::OK, json!({"ok": true})));
    assert!(!a.exists());

    let b = finished_session(&root, "b-20261019T101500Z-0002");
    std::fs::write(b.join(UPLOADED_MARKER), b"{}").unwrap();
    let (st, _) = call(
        app.clone(),
        "DELETE",
        "/capture/sessions/b-20261019T101500Z-0002",
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let c = finished_session(&root, "c-20261019T101500Z-0003");
    std::fs::write(c.join(RECORDING_MARKER), b"").unwrap();
    let (st, body) = call(
        app.clone(),
        "DELETE",
        "/capture/sessions/c-20261019T101500Z-0003?force=true",
        None,
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(body["error"], "E_RECORDING");
    let (st, body) = call(
        app.clone(),
        "POST",
        "/capture/sessions/c-20261019T101500Z-0003/upload",
        None,
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(body["error"], "E_RECORDING");

    // A queued session is not deleted from under the uploader.
    finished_session(&root, "d-20261019T101500Z-0004");
    let (st, body) = call(
        app.clone(),
        "POST",
        "/capture/sessions/d-20261019T101500Z-0004/upload",
        None,
    )
    .await;
    assert_eq!((st, body), (StatusCode::OK, json!({"ok": true})));
    let (st, body) = call(
        app.clone(),
        "DELETE",
        "/capture/sessions/d-20261019T101500Z-0004?force=true",
        None,
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(body["error"], "E_UPLOADING");

    let (st, body) = call(app, "DELETE", "/capture/sessions/nope", None).await;
    assert_eq!(st, StatusCode::NOT_FOUND);
    assert_eq!(body["error"], "E_UNKNOWN_SESSION");
}

#[cfg(unix)]
#[tokio::test]
async fn a_crashed_session_is_listed_failed_refused_for_upload_and_deletable_with_force() {
    use crate::control::tests::fake_control_socket;
    use crate::sessions::age_marker;
    use ados_mapping_protocol::capture_ctl::{CaptureStateView, CtlReply};

    let dir = tempfile::tempdir().unwrap();
    let sock = dir.path().join("capture-control.sock");
    let open = "live-20261019T120000Z-0002";
    fake_control_socket(&sock, move |_| {
        CtlReply::ok(CaptureStateView {
            state: "recording".into(),
            session_id: Some(open.into()),
            ..CaptureStateView::default()
        })
    });
    let app = drone_router(test_api(FakeHost::new(), &sock, dir.path()));
    let root = dir.path().join("sessions");
    for id in ["dead-20261019T100000Z-0001", open] {
        std::fs::create_dir_all(root.join(id)).unwrap();
        std::fs::write(root.join(id).join(RECORDING_MARKER), b"").unwrap();
        age_marker(&root.join(id), 600);
    }

    let (_, body) = call(app.clone(), "GET", "/capture/sessions", None).await;
    let rows = body["sessions"].as_array().unwrap();
    let dead = rows
        .iter()
        .find(|r| r["session_id"] == "dead-20261019T100000Z-0001")
        .unwrap();
    assert_eq!(dead["uploaded"], false);
    assert_eq!(dead["upload"]["state"], "failed");
    assert_eq!(dead["upload"]["error"], "not_finished");
    // The capture service's open session is not stale, however old its marker.
    let live = rows.iter().find(|r| r["session_id"] == open).unwrap();
    assert_eq!(live["upload"]["state"], "idle");

    let (st, body) = call(
        app.clone(),
        "POST",
        "/capture/sessions/dead-20261019T100000Z-0001/upload",
        None,
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(body["error"], "E_NOT_FINISHED");
    let (st, body) = call(
        app.clone(),
        "DELETE",
        "/capture/sessions/dead-20261019T100000Z-0001",
        None,
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(body["error"], "E_NOT_UPLOADED");
    let (st, _) = call(
        app.clone(),
        "DELETE",
        "/capture/sessions/dead-20261019T100000Z-0001?force=true",
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert!(!root.join("dead-20261019T100000Z-0001").exists());

    let (st, body) = call(
        app,
        "DELETE",
        &format!("/capture/sessions/{open}?force=true"),
        None,
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(body["error"], "E_RECORDING");
}
