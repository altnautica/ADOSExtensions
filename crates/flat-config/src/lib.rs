//! The host stores plugin config one flat key at a time and checks each value
//! against the schema declared for that key, so a setting is one key
//! (`external_nav.rate_hz`), never a map of them. A node that ran an older
//! version may hold the map (`external_nav: { rate_hz: 30 }`).
//! [`carry_nested`] moves such a map to its flat keys when the extension
//! starts and clears it, so it happens once and a value the operator later
//! resets stays reset.

use std::collections::BTreeMap;

use ados_sdk::{ClientError, PluginContext};
use rmpv::Value;

/// Config values by flat key.
pub type Values = BTreeMap<String, Value>;

/// The values inside the map `value`, keyed by their dotted path under `root`;
/// nil ones are left out. `None` when `value` is not a map.
pub fn flatten(root: &str, value: &Value) -> Option<Values> {
    let Value::Map(entries) = value else {
        return None;
    };
    let mut out = Values::new();
    for (key, value) in entries {
        let Some(key) = key.as_str() else { continue };
        let path = format!("{root}.{key}");
        match flatten(&path, value) {
            Some(inner) => out.extend(inner),
            None if value.is_nil() => {}
            None => {
                out.insert(path, value.clone());
            }
        }
    }
    Some(out)
}

/// The `N` numbers at `key`, taken out of `values`; `None` when it holds anything else.
pub fn take_numbers<const N: usize>(values: &mut Values, key: &str) -> Option<[f64; N]> {
    let Value::Array(items) = values.remove(key)? else {
        return None;
    };
    let numbers: Vec<f64> = items.iter().filter_map(as_f64).collect();
    numbers.try_into().ok()
}

fn as_f64(v: &Value) -> Option<f64> {
    match v {
        Value::F64(x) => Some(*x),
        Value::F32(x) => Some(f64::from(*x)),
        Value::Integer(i) => i.as_f64(),
        _ => None,
    }
}

/// For each of `roots` that holds a nested map: write its values to their flat
/// keys, then clear it. `rename` adjusts the flattened values first (a key
/// that changed name or shape). A flat key that already holds a value keeps
/// it.
pub async fn carry_nested(
    ctx: &PluginContext,
    roots: &[&str],
    rename: impl Fn(&mut Values),
) -> Result<(), ClientError> {
    for root in roots {
        let stored = ctx.config.get(root, Value::Nil).await?;
        let Some(mut values) = flatten(root, &stored) else {
            continue;
        };
        rename(&mut values);
        for (key, value) in values {
            if ctx.config.get(&key, Value::Nil).await?.is_nil() {
                ctx.config.set(&key, value, "drone").await?;
            }
        }
        ctx.config.set(root, Value::Nil, "drone").await?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn map(pairs: &[(&str, Value)]) -> Value {
        Value::Map(
            pairs
                .iter()
                .map(|(k, v)| (Value::from(*k), v.clone()))
                .collect(),
        )
    }

    #[test]
    fn a_nested_map_becomes_one_key_per_value() {
        let stored = map(&[
            ("source", Value::from("realsense")),
            ("serial", Value::Nil),
            ("realsense", map(&[("fps", Value::from(15))])),
        ]);
        let flat = flatten("navigation.depth", &stored).unwrap();
        assert_eq!(
            flat,
            Values::from([
                ("navigation.depth.source".into(), Value::from("realsense")),
                ("navigation.depth.realsense.fps".into(), Value::from(15)),
            ])
        );
        assert_eq!(flatten("mode", &Value::from("off")), None);
    }

    #[test]
    fn numbers_are_taken_only_at_the_right_length() {
        let at = |v: Vec<Value>| Values::from([("o".to_string(), Value::Array(v))]);
        let mut three = at(vec![Value::F64(1.5), Value::from(2), Value::from(3)]);
        assert_eq!(take_numbers(&mut three, "o"), Some([1.5, 2.0, 3.0]));
        assert!(three.is_empty());
        assert_eq!(take_numbers::<3>(&mut at(vec![Value::from(1)]), "o"), None);
    }
}
