//! Hello Rust agent plugin: publishes a heartbeat on the host event bus at the
//! rate the per-node config key `interval_s` sets.
//!
//! The plugin host execs the binary (`src/main.rs`), which hands
//! [`HelloPlugin`] to `ados_sdk::run_plugin`; the SDK connects to the host and
//! calls the lifecycle hooks with a [`PluginContext`]. Every host surface on
//! the context is gated by a capability the manifest declares.

use std::time::Duration;

use ados_sdk::{ClientError, Plugin, PluginContext};
use async_trait::async_trait;
use rmpv::Value;
use tokio::task::JoinHandle;

pub const HEARTBEAT_TOPIC: &str = "hello.heartbeat";
pub const DEFAULT_INTERVAL_S: f64 = 5.0;

/// The heartbeat payload: `{"beats": <n>}`.
pub fn heartbeat(beats: u64) -> Value {
    Value::Map(vec![(Value::from("beats"), Value::from(beats))])
}

/// The publish interval from a configured `interval_s`, falling back to the
/// default for a missing or non-numeric value and never below 10 ms.
pub fn interval(configured: &Value) -> Duration {
    let secs = configured.as_f64().unwrap_or(DEFAULT_INTERVAL_S);
    Duration::from_secs_f64(secs.max(0.01))
}

pub struct HelloPlugin {
    task: Option<JoinHandle<()>>,
}

#[async_trait]
impl Plugin for HelloPlugin {
    fn new() -> Self {
        Self { task: None }
    }

    async fn on_start(&mut self, ctx: &PluginContext) -> Result<(), ClientError> {
        let ctx = ctx.clone();
        self.task = Some(tokio::spawn(async move {
            let mut beats = 0u64;
            loop {
                let configured = ctx
                    .config
                    .get("interval_s", Value::from(DEFAULT_INTERVAL_S))
                    .await
                    .unwrap_or(Value::Nil);
                beats += 1;
                // A failed publish is retried on the next beat.
                let _ = ctx.events.publish(HEARTBEAT_TOPIC, heartbeat(beats)).await;
                tokio::time::sleep(interval(&configured)).await;
            }
        }));
        Ok(())
    }

    async fn on_stop(&mut self, _ctx: &PluginContext) -> Result<(), ClientError> {
        if let Some(task) = self.task.take() {
            task.abort();
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interval_follows_the_config_and_falls_back() {
        assert_eq!(interval(&Value::from(2.5)), Duration::from_millis(2500));
        assert_eq!(interval(&Value::Nil), Duration::from_secs(5));
        assert_eq!(interval(&Value::from(0.0)), Duration::from_millis(10));
    }

    #[test]
    fn heartbeat_carries_the_beat_count() {
        let Value::Map(fields) = heartbeat(3) else {
            panic!("heartbeat is a map");
        };
        assert_eq!(fields, vec![(Value::from("beats"), Value::from(3u64))]);
    }
}
