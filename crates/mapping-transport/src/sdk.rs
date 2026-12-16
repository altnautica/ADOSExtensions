//! Adapters from the transport crate's seams onto the plugin host:
//!
//! - [`SdkAuxLane`]: the WFB relay bearer's [`AuxLane`] over
//!   `radio.aux_stream.open` / `.send` on the application-stream channel.
//! - [`SdkDetectionPublisher`]: the offload return path's [`DetectionPublisher`]
//!   over `vision.publish_detection`.

use std::sync::Arc;

use crate::{AuxLane, DetectionPublisher, TransportError};
use ados_protocol::aux_mux::AuxChannel;
use ados_protocol::framebus::DetectionBatch;
use ados_sdk::ClientError;

use crate::host::{reply_error, reply_field, reply_ok, Host};

/// The aux channel the drone-to-ground capture stream rides.
const APP_STREAM: u8 = AuxChannel::AppStream as u8;

/// The WFB relay bearer's radio lane over the host's aux-stream methods.
pub struct SdkAuxLane {
    host: Arc<dyn Host>,
}

impl SdkAuxLane {
    pub fn new(host: Arc<dyn Host>) -> Self {
        Self { host }
    }
}

#[async_trait::async_trait]
impl AuxLane for SdkAuxLane {
    async fn open(&self) -> Result<bool, TransportError> {
        match self.host.aux_open().await {
            // The radio service answers `{ok, active}`; a disabled lane or a
            // down service is a refused open, not an error.
            Ok(reply) => {
                let active = reply_field(&reply, "active").and_then(rmpv::Value::as_bool);
                Ok(reply_ok(&reply) && active != Some(false))
            }
            // The host refused the open (another plugin owns the stream, the
            // grant is missing): the lane is simply not ours to use.
            Err(ClientError::Rpc(_) | ClientError::CapabilityDenied(_)) => Ok(false),
            Err(e) => {
                tracing::debug!(error = %e, "aux stream open failed");
                Err(TransportError::Unavailable)
            }
        }
    }

    async fn send(&self, payload: &[u8]) -> Result<(), TransportError> {
        match self.host.aux_send(APP_STREAM, payload).await {
            Ok(reply) if reply_ok(&reply) => Ok(()),
            Ok(reply) => {
                tracing::debug!(error = ?reply_error(&reply), "aux stream send refused");
                Err(TransportError::Unavailable)
            }
            Err(e) => {
                tracing::debug!(error = %e, "aux stream send failed");
                Err(TransportError::Unavailable)
            }
        }
    }
}

/// Republishes offloaded detections onto the drone's own `vision.detection` bus.
pub struct SdkDetectionPublisher {
    host: Arc<dyn Host>,
}

impl SdkDetectionPublisher {
    pub fn new(host: Arc<dyn Host>) -> Self {
        Self { host }
    }
}

#[async_trait::async_trait]
impl DetectionPublisher for SdkDetectionPublisher {
    async fn publish(&self, batch: &DetectionBatch) -> anyhow::Result<()> {
        let reply = self.host.publish_detection(batch).await?;
        match reply_error(&reply) {
            Some(e) => Err(anyhow::anyhow!("detection publish refused: {e}")),
            None => Ok(()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::FakeHost;
    use rmpv::Value;

    #[tokio::test]
    async fn an_aux_open_the_host_refuses_is_an_inactive_lane() {
        let host = FakeHost::new();
        let lane = SdkAuxLane::new(host.clone());
        *host.aux_open_reply.lock() = Err("radio aux stream is open by another plugin".into());
        assert!(!lane.open().await.unwrap());
        *host.aux_open_reply.lock() = Ok(FakeHost::map(&[
            ("ok", Value::Boolean(true)),
            ("active", Value::Boolean(false)),
        ]));
        assert!(!lane.open().await.unwrap());
        *host.aux_open_reply.lock() = Ok(FakeHost::map(&[
            ("ok", Value::Boolean(true)),
            ("active", Value::Boolean(true)),
        ]));
        assert!(lane.open().await.unwrap());

        lane.send(b"frame").await.unwrap();
        assert_eq!(host.aux_sent.lock()[0], (8, b"frame".to_vec()));
    }
}
