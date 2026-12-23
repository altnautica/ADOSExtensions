//! The config schema and the config route list the same settings, so a client
//! that draws the one can write through the other.

#[test]
fn the_schema_lists_every_setting_the_route_writes() {
    let schema: serde_json::Value =
        serde_json::from_str(include_str!("../../../config-schema.json")).unwrap();
    let mut listed: Vec<&str> = schema["properties"]
        .as_object()
        .unwrap()
        .keys()
        .map(String::as_str)
        .collect();
    let mut written = capture_link::api::CAPTURE_KEYS.to_vec();
    listed.sort_unstable();
    written.sort_unstable();
    assert_eq!(listed, written);
}
