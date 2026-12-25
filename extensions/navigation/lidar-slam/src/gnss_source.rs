//! Whether the EKF takes its position from GNSS now, from the external-nav
//! bridge's `plugin.navigation.state`: the map is fitted onto the EKF's
//! position only then. On the external-nav source set the EKF follows this
//! map, and fitting the map to it would only add up its own timing errors.
//!
//! The last word stands: a bridge gone silent, or disengaged, leaves the
//! source set where it was. Before any, the flight controller is on its own
//! boot set, taken for GNSS.

use std::sync::Arc;

use ados_mapping_pose::fc_ekf::FcEkfPose;

fn field<'a>(map: &'a rmpv::Value, key: &str) -> Option<&'a rmpv::Value> {
    map.as_map()?
        .iter()
        .find(|(k, _)| k.as_str() == Some(key))
        .map(|(_, v)| v)
}

/// `gnss_position` of a delivered state; `None` when it says nothing.
fn on_gnss(args: &rmpv::Value) -> Option<bool> {
    field(field(args, "payload")?, "gnss_position")?.as_bool()
}

/// The callback for `event.subscribe`: each state tells `fc`
/// ([`FcEkfPose::set_gnss_source`]).
pub fn callback(fc: &FcEkfPose) -> ados_sdk::EventCallback {
    let fc = fc.clone();
    Arc::new(move |args: rmpv::Value| {
        if let Some(on) = on_gnss(&args) {
            fc.set_gnss_source(on);
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use rmpv::Value;

    fn delivery(gnss: Option<Value>) -> Value {
        let mut payload = vec![("mode".into(), "external_nav".into())];
        payload.extend(gnss.map(|v| ("gnss_position".into(), v)));
        Value::Map(vec![("payload".into(), Value::Map(payload))])
    }

    #[test]
    fn only_a_state_that_names_the_source_changes_it() {
        assert_eq!(on_gnss(&delivery(Some(false.into()))), Some(false));
        assert_eq!(on_gnss(&delivery(Some(true.into()))), Some(true));
        assert_eq!(on_gnss(&delivery(Some(Value::Nil))), None);
        assert_eq!(on_gnss(&delivery(None)), None);
    }
}
