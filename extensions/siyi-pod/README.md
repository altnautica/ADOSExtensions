# ADOS SIYI Optical Pod

A driver plugin for the SIYI optical-pod line. It speaks the SIYI Gimbal Camera
External SDK directly on the companion computer, so the agent controls the pod's
gimbal, zoom, thermal camera and laser rangefinder — not just the
aim / zoom / photo / record a stock autopilot mount reaches.

## Supported models

One driver covers the whole line through per-model capability negotiation: the
plugin queries the pod's firmware and hardware id on connect, resolves the
model, and exposes only the controls it supports.

| Model | Gimbal | Optical zoom | Thermal | Laser |
|-------|--------|--------------|---------|-------|
| A2 mini | fixed | — | — | — |
| A8 mini | yes | digital | — | — |
| ZR10 | yes | yes | — | — |
| ZR30 | yes | yes | — | — |
| ZT6 | yes | — | yes | — |
| ZT30 | yes | yes | yes | yes |

## How it connects

- **Control + telemetry**: one SIYI SDK session over UDP (default
  `192.168.144.25:37260`), TCP, or a TTL serial port (115200 8N1).
- **Video**: the pod's RTSP streams (`rtsp://192.168.144.25:8554/…`) are ingested
  by the agent's video pipeline and served over WHEP; the plugin configures the
  source and drives the pod, it does not decode video.
- **Flight controller / other ground stations**: the plugin registers as a
  MAVLink gimbal component (154) and camera component (100) and mirrors gimbal
  attitude, so a standard gimbal panel and the autopilot see the pod. The zoom
  factor goes out as the named value `ZOOM`, from which the agent works out how
  wide the camera sees. The laser
  range is not mirrored: a flight controller would read it as a height above the
  ground.

## Features

- Gimbal aim, rate, recenter, and lock / follow / FPV modes.
- Optical and absolute zoom and autofocus on zoom models.
- Thermal palette and gain on thermal models.
- Laser rangefinder with subject geolocation: the measured slant range plus the
  gimbal angles and the aircraft pose resolve a subject latitude/longitude,
  which the geolocate tool reports. A shot with nothing between 5 and 1200 m
  says so, and one without a pose of the same half second has no position.
- Photo and record commands go out once. Whether the pod records, and which
  gimbal mode it is in, are read back from it.

## Install

```
ados plugin install siyi-pod-<version>.signed.adosplug
```

Set the transport and address in the plugin's settings (defaults suit a pod on
the standard `192.168.144.x` network). Then open the **SIYI Pod** tab on the
drone to control it.

## Configuration

The manifest declares every setting: optics (zoom), gimbal mode, thermal
(palette and gain), the laser rangefinder, and the connection (transport,
address, port, serial device, system id). The GCS draws them under the pod's
tab and writes them to the plugin's per-drone config, which the agent half
reads once a second. A changed connection setting reopens the link.

The palettes are the codes of the vendor's SDK protocol list: 0 White hot,
2 Sepia, 3 Ironbow, 4 Rainbow, 5 Night, 6 Aurora, 7 Red hot, 8 Jungle,
9 Medical, 10 Black hot and 11 Glory hot. Code 1 is reserved.

## License

GPL-3.0-or-later.
