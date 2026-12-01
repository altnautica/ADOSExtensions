//! The private bus: the capture service publishes keyframes and capture state
//! on a single Unix-socket broadcast, every message wrapped in an
//! [`NodeEvent`] tagged with its topic so a subscriber demultiplexes one
//! connection. Heavy keyframe images (JPEG) ride the same bus; the frame cap is
//! the plugin-envelope ceiling (4 MiB), generous for a compressed keyframe.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

#[cfg(not(unix))]
use self::no_bus::IpcBroadcast;
use ados_mapping_protocol::capture::{
    CaptureStatus, KeyframeEnvelope, NodeEvent, CAPTURE_KEYFRAME_TOPIC, CAPTURE_STATE_TOPIC,
};
use ados_protocol::frame::{encode_frame, FrameError, PLUGIN_MAX_FRAME};
#[cfg(unix)]
use ados_protocol::ipc::IpcBroadcast;

/// Per-client outbound queue depth. Keyframes are large and arrive at the
/// selection rate (a few per second at most); 16 frames bounds memory while
/// giving a transient stall room before the slow subscriber is pruned.
const BUS_QUEUE_DEPTH: usize = 16;

/// The private bus is a Unix-socket broadcast: on other hosts it cannot be
/// bound, so no value of this stand-in exists.
#[cfg(not(unix))]
mod no_bus {
    pub enum IpcBroadcast {}

    impl IpcBroadcast {
        pub async fn bind(
            _path: &str,
            _queue_depth: usize,
            _keep_last: bool,
            _inbound: Option<usize>,
        ) -> std::io::Result<(Self, Option<()>)> {
            Err(std::io::Error::new(
                std::io::ErrorKind::Unsupported,
                "unix sockets are unavailable on this platform",
            ))
        }

        pub async fn broadcast(&self, _frame: Box<[u8]>) {
            match *self {}
        }

        pub async fn client_count(&self) -> usize {
            match *self {}
        }

        pub fn dropped_clients(&self) -> u64 {
            match *self {}
        }
    }
}

/// Encode an [`NodeEvent`] as a complete broadcast frame: a 4-byte big-endian
/// length prefix followed by the msgpack body.
pub fn encode_event_frame(topic: &str, payload: Vec<u8>) -> anyhow::Result<Vec<u8>> {
    // Unstamped on the local publish bus; the drone-side forwarder stamps the
    // device id on egress (the single choke point every bearer passes through).
    let ev = NodeEvent::new(topic, None, payload);
    let body = ev
        .encode()
        .map_err(|e| anyhow::anyhow!("encode capture event: {e}"))?;
    encode_frame(&body, PLUGIN_MAX_FRAME)
        .map_err(|e: FrameError| anyhow::anyhow!("frame capture event ({} bytes): {e}", body.len()))
}

/// Owns the private bus socket and publishes typed events onto it. A clone
/// publishes onto the same bus (one socket, one set of subscribers), so a
/// run task can publish beside the capture loop; the socket is removed when
/// the last clone drops.
#[derive(Clone)]
pub struct CapturePublisher {
    bus: Arc<IpcBroadcast>,
    /// Keyframes published with no subscriber connected — see
    /// [`CapturePublisher::publish_keyframe`].
    undelivered_keyframes: Arc<AtomicU64>,
}

impl CapturePublisher {
    /// Bind the private bus at `socket_path`. `keep_last = false`: the bus mixes
    /// topics, so replaying only the single most-recent frame to a new
    /// subscriber would be misleading; subscribers receive events from the point
    /// they connect (capture state is re-published on every change).
    pub async fn bind(socket_path: &str) -> anyhow::Result<Self> {
        let (bus, _no_inbound) =
            IpcBroadcast::bind(socket_path, BUS_QUEUE_DEPTH, false, None).await?;
        tracing::info!(path = %socket_path, "capture_bus_listening");
        Ok(Self {
            bus: Arc::new(bus),
            undelivered_keyframes: Arc::new(AtomicU64::new(0)),
        })
    }

    async fn publish(&self, topic: &str, payload: Vec<u8>) {
        match encode_event_frame(topic, payload) {
            Ok(frame) => self.bus.broadcast(frame.into()).await,
            Err(e) => tracing::warn!(topic, error = %e, "capture_publish_encode_failed"),
        }
    }

    /// Publish a selected keyframe (drone-to-compute capture artifact).
    ///
    /// Returns the number of keyframes newly known to have reached NOBODY, for
    /// the caller to fold into the capture status. Selecting a keyframe is not
    /// the same as delivering one: with no subscriber attached the frame is
    /// encoded, published and discarded, so a keyframe count on its own claims
    /// reconstruction input that never existed. A slow subscriber the bus
    /// evicted is logged separately — an eviction loses an unknown number of
    /// already-queued frames, so it cannot honestly be turned into a count.
    pub async fn publish_keyframe(&self, kf: &KeyframeEnvelope) -> u64 {
        let body = match kf.to_msgpack() {
            Ok(body) => body,
            Err(e) => {
                tracing::warn!(error = %e, "capture_keyframe_encode_failed");
                return 0;
            }
        };
        let evicted_before = self.bus.dropped_clients();
        let subscribers = self.bus.client_count().await;
        self.publish(CAPTURE_KEYFRAME_TOPIC, body).await;
        let evicted = self.bus.dropped_clients() - evicted_before;
        if evicted > 0 {
            tracing::warn!(
                session_id = %kf.session_id,
                kf_id = kf.kf_id,
                evicted,
                "capture_keyframe_subscriber_evicted"
            );
        }
        if subscribers == 0 {
            let n = self.undelivered_keyframes.fetch_add(1, Ordering::Relaxed) + 1;
            tracing::debug!(
                session_id = %kf.session_id,
                kf_id = kf.kf_id,
                undelivered = n,
                "capture_keyframe_reached_no_subscriber"
            );
            return 1;
        }
        0
    }
    /// Publish the capture-session state. The link folds the latest one into
    /// the extension's `status` telemetry, so the capture loop publishes it on
    /// every change and re-publishes it on a fixed cadence while running.
    pub async fn publish_capture_state(&self, status: &CaptureStatus) {
        match status.to_msgpack() {
            Ok(body) => self.publish(CAPTURE_STATE_TOPIC, body).await,
            Err(e) => tracing::warn!(error = %e, "capture_state_encode_failed"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ados_mapping_protocol::capture::{CaptureState, PoseSource, VioHealth};

    fn status() -> CaptureStatus {
        CaptureStatus {
            session_id: "s".into(),
            state: CaptureState::Capturing,
            keyframes: 1,
            vio_health: VioHealth::Good,
            camera_count: 1,
            ingest_rate_hz: 9.0,
            capped: false,
            anchored: true,
            pose_tier: PoseSource::FcEkf,
            dropped_keyframes: 0,
            reconstruct_steps: None,
        }
    }

    #[test]
    fn event_frame_round_trips_with_topic_and_payload() {
        let status = status();
        let frame = encode_event_frame(CAPTURE_STATE_TOPIC, status.to_msgpack().unwrap()).unwrap();
        let len = u32::from_be_bytes(frame[..4].try_into().unwrap()) as usize;
        assert_eq!(len, frame.len() - 4);
        let ev = NodeEvent::decode(&frame[4..]).unwrap();
        assert_eq!(ev.topic, CAPTURE_STATE_TOPIC);
        let back = CaptureStatus::from_msgpack(&ev.payload).unwrap();
        assert_eq!(back, status);
    }

    #[cfg(unix)]
    #[tokio::test]
    async fn a_clone_publishes_on_the_same_bus() {
        use tokio::io::AsyncReadExt;

        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("capture.sock");
        let publisher = CapturePublisher::bind(path.to_str().unwrap())
            .await
            .unwrap();
        let shared = publisher.clone();
        let mut sub = tokio::net::UnixStream::connect(&path).await.unwrap();
        let deadline = tokio::time::Instant::now() + std::time::Duration::from_secs(5);
        while publisher.bus.client_count().await == 0 {
            assert!(
                tokio::time::Instant::now() < deadline,
                "subscriber not accepted"
            );
            tokio::time::sleep(std::time::Duration::from_millis(5)).await;
        }
        shared.publish_capture_state(&status()).await;
        let mut len = [0u8; 4];
        sub.read_exact(&mut len).await.unwrap();
        let mut body = vec![0u8; u32::from_be_bytes(len) as usize];
        sub.read_exact(&mut body).await.unwrap();
        let ev = NodeEvent::decode(&body).unwrap();
        assert_eq!(ev.topic, CAPTURE_STATE_TOPIC);
        assert_eq!(CaptureStatus::from_msgpack(&ev.payload).unwrap(), status());
        // The socket lives until the last publisher goes.
        drop(publisher);
        assert!(path.exists());
        drop(shared);
        assert!(!path.exists());
    }
}
