# Changelog

All notable changes to the Capture extension.

## [1.1.0] - 2026-12-23

### Changed

- Every setting has a control on the Capture setup, Calibration or Relay page, among them the ones that could only be written over the API: when a picture is kept, the exposure a session starts with, uploads, file sizes and the relay.
- The Capture setup page has a list of the cameras to record. Before, they could only be set over the API.
- `capture.pose_prior`, `capture.exposure` and `capture.segment` are one flat key per value, which the agent checks against its range; the segment size is `capture.segment.max_mb` in megabytes. Values a device already holds are carried over the first time this version starts.
- A camera stored without `enabled` counts as enabled in the readiness check too, as it does while recording.

### Removed

- The cloud bearer and the `cloud.publish` permission. Keyframes ride the
  local network first and fall back to the radio relay through a ground
  station; remote operators reach the node over their own network.

## [1.0.1] - 2026-11-21

### Changed

- Every session segment's MCAP header names the recorder as well as the
  contract writer: `com.altnautica.capture/<version> ados-capture-contract/<version>`,
  both taken from the build. A test keeps the Capture crate version equal to
  the extension's manifest version.

### Fixed

- The flight controller's poses and samples are placed on the host clock by a drift bound that follows the plugin's ADOS time: up to 0.95 of host time on a node following a simulator's clock, 0.001 on wall time (a hardware FC drifts by parts per million), so a growing MAVLink delivery backlog is no longer read as clock drift.

## [1.0.0] - 2026-11-20

Capture: session recording, keyframe selection and session upload, as its
own extension (`com.altnautica.capture`).

### Added

- A session is posed by the Navigation extension's pose
  (`plugin.navigation.pose_track`) or the flight controller's EKF, chosen at
  session start by `capture.pose_source` (`auto`, `fc_ekf`, `navigation`).
- A recording session records the LiDAR scans Navigation measures
  (`plugin.navigation.scan_raw`), reassembled from their parts in any order;
  a scan missing a part after 500 ms is counted in the health record as
  `lidar_scans_incomplete`.
- `plugin.capture.state`: the capture status plus the session's upload
  progress, published on change and every second for every plugin holding
  `telemetry.read`.
- The cockpit Capture panel (state, duration, frames, quality chips and
  whether the session is enough to reconstruct) and the map Coverage layer.
- `PUT /capture/config` refuses a key another extension owns, naming it.

### Changed

- Needs ADOS Drone Agent 0.122.0 or later (`compatibility.ados_version`):
  it relies on that release's topic and route layout.

- Routes are `/capture/*`, the configuration keys `capture.*` (the relay's
  `capture.relay.*`), the node pin `capture.compute_node_addr`, the status
  telemetry `{"capture": …}`, and the private bus `capture.sock` /
  `capture-control.sock` with topics `capture.keyframe` and `capture.state`.
- The drone's capture surface is one Capture surface with Live, Sessions
  and Model views; the setup page is `capture-setup`, the ground-station page
  `relay`.
- The uploader reads where map products are built from Navigation's map
  status instead of a configuration key.

### Removed

- Reconstruction, perception offload, the live map and the reconstruction
  tools moved to the Reconstruct extension; the navigation pose, LiDAR
  drivers and live occupancy to the Navigation extension.
