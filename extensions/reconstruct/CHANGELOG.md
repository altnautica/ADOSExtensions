# Changelog

All notable changes to the Reconstruct extension.

## [1.2.0] - 2026-12-29

### Changed

- Needs agent 0.129.0 or later on the drone and on the node.
- Perception offload signs in to the drone's video. Another machine can read it only while the drone is paired, so an unpaired drone offloads only to a node on its own computer. The password stays in memory on the node: it is not stored with the job or shown by the job API.
- In a recorded session, a gap of more than half a second in a planar LiDAR's scans starts its map over instead of matching across the gap.

### Removed

- The `vision.frame.read` permission. The agent adds where the camera pointed and its field of view to the returned detections, so the extension no longer reads the camera's frames.

## [1.1.0] - 2026-12-23

### Changed

- The Perception offload page shows on workstations and compute nodes too, where the serving settings are; it was offered on drones only.
- Its settings are declared in the manifest, so the agent checks them and they also show on the node's Extensions page. The camera to send has a control.
- The page names the paired workstations with the address to enter to always use one.

### Removed

- The cloud job mirror and the `cloud.records` permission. The node no longer
  copies its jobs off the device; Mission Control reads them from the node.
- The cloud tee of offloaded detections; returned detections reach the
  drone's own vision bus only.

## [1.0.0] - 2026-11-20

Reconstruct: the reconstruction node and perception offload, as their own
extension (`com.altnautica.reconstruct`).

### Added

- `reconstruct-offload`, the drone's process: the perception-offload
  reconciler, the live scan stream (Navigation's placed scans forwarded to
  the node as `reconstruct.live.scan` while the map is built there), the
  `reconstruct`, `job_status` and `tour_bundle` tools, and
  `/reconstruct/{status,config,node-credential}`.
- The Reconstruct surface: Jobs, Products, Editor, device access and
  perception serving.
- The point-cloud editor: box and polygon selection with a height band,
  crop, delete, patch (a copy placed as its own layer), layer delete,
  decimation to a point target with its deviation, measurement (distance,
  area, height, volume, with an exact full-resolution volume) and export to
  LAZ or PLY in the product's frame or WGS-84 ECEF with a manifest. Every
  operation that rewrites points runs on the node as an `edit` job and
  writes the next version (`cloud.v1.laz`, `cloud.v2.laz`, …) beside an
  append-only provenance record (`edits.json`); undo opens the previous
  version. A second tab on the same product opens read-only.
- `POST /api/compute/edit/estimate` (predicted export size) and
  `POST /api/compute/edit/volume` on the node.
- The compute status `gpu` block carries `present`; a node with no hardware
  GPU says once that reconstruction runs on the CPU.

### Changed

- Needs ADOS Drone Agent 0.122.0 or later (`compatibility.ados_version`):
  it relies on that release's topic and route layout.

- The node's capture ingest is `POST /api/capture/event` (probe
  `GET /api/capture/health`), its world stream `GET /ws/live/:device_id` with
  topics `reconstruct.{splat,pointcloud,mesh,occupancy}` and
  `reconstruct.live.{occupancy,pointcloud}`, and the credential lanes
  `capture.ingest` and `reconstruct.live`.
- A session reconstructs live while its drone streams scans to the node,
  instead of reading the drone's map status.
- Configuration keys are `reconstruct.offload.*`, `reconstruct.offload_camera`
  and `reconstruct.serving.*`; the status telemetry is `{"compute": …}`.
- The live reconstruction switches are `ADOS_RECONSTRUCT_LIVE*`.

### Removed

- Capture (sessions, keyframe selection, uploads, the relay) moved to the
  Capture extension; the navigation pose and live map to the Navigation
  extension.
