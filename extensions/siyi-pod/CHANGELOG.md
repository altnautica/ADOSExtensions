# Changelog

## 0.8.0

This version still has to be confirmed on a real pod before it is released.

- Real pods are recognised. The pod names its model as text, and the text was
  read as a number, so every pod came up as "Unknown SIYI pod" with its
  controls hidden. The ZT6 has its right code (83).
- One press of Photo takes one photo, and one press of Record toggles once.
  The pod never confirms these commands, and each was sent three times.
- The recording state and the gimbal mode shown are read from the pod. Record
  is sent only when the pod is doing the other thing. When the pod has no
  memory card or stops by itself, the setting goes back to off.
- A pod turned to the right reads as turned to the right. The sign was
  reversed, which also put a geolocated target on the wrong side.
- A laser shot with no return says so. It used to read as 0 m, and the
  geolocate tool gave the drone's own position as the target.
- Geolocation refuses when the position, the heading or the gimbal's angle is
  missing or older than half a second, and says which.
- The laser range is no longer sent to the flight controller, which would take
  it for the height above the ground wherever the camera points.
- The rangefinder is offered on the ZT30 only, the one model that has it, and
  the zoom goes to 30x, the most the pod's zoom command can carry.
- The firmware version is shown the way the vendor writes it (v3.2.3).
- The zoom factor is sent beside the attitude, so a drone that places what its
  camera sees uses the view as zoomed. Needs agent 0.129.0 or later.
- The attitude sent to the flight controller says that its yaw is relative to
  the aircraft's nose.

## 0.7.0

- The high and low gain setting works. It was sent as the command that asks
  the pod for its palette (0x1A), so it changed nothing; it now uses the
  pod's set-gain command (0x38).
- Eleven thermal palettes instead of seven, by the vendor's names: Jungle,
  Medical, Black hot and Glory hot are new. The cycle-palette Skill and the
  `set_palette` tool no longer pick code 1, which the vendor reserves.
- The connection has settings of its own: the link (UDP, TCP or serial), the
  pod's address and port, the serial device and the aircraft's system id. A
  change reconnects to the pod at once; it used to need a config file and a
  restart.
- The settings are in sections, with the zoom on a gauge that also marks the
  pod's real zoom, the gimbal modes explained, and each palette shown in its
  colours. Arming the laser asks first.
- The pod state reports the zoom the pod answers with, and the palette and
  gimbal mode it accepted. They stayed empty until a Skill was used.

## 0.6.5

- The agent half reads and writes its live per-node config through
  `ctx.config`, the SDK's one name for the live config on both runtimes (the
  static manifest dict is `ctx.static_config`). Needs agent 0.124.34 or later.
- The `laser_range` and `geolocate_target` tools declare the safety class
  `flight_action`, the manifest's one spelling of the flight class.

## 0.6.4

- On each channel, the last report delivered again after an older one was
  dropped (a failed poll falling back to a slower source) is still ignored,
  so a feed that has stopped reads stale 2000 ms after its last report
  arrived instead of staying live.

## 0.6.3

- The pod state arrives on two channels that the drone stamps separately.
  Each channel is now aged on its own, so an old report delivered on both
  when the console opens, or after a cloud-only gap, reads "No pod data"
  instead of live. A report older than the one shown no longer replaces it.

## 0.6.2

- A live pod feed no longer reads "No pod data" when the drone clock runs
  behind the console or a state poll is slow, and a pending Range
  confirmation is no longer cancelled by it. A state that was already old
  when the console opened still shows "No pod data" straight away, and the
  feed still reads stale 2 s after it stops.

## 0.6.1

- The console and the video HUD no longer flash "No pod data" during the
  normal pauses between state updates. The feed now reads stale only after
  2 s without a fresh sample, so a pending Range confirmation is no longer
  cancelled by a short pause.
- The age of the pod state now comes from when the drone wrote it. A state
  that was already old when the console opened shows "No pod data" straight
  away instead of looking live for a second or two, and a state delivered
  again unchanged does not count as fresh.

## 0.6.0

- The console header follows the pod link: "Connected" while the pod
  answers, "Pod not answering" when the link is up but the pod has gone
  silent, and "No pod data" with the time of the last update when the
  feed stops for a second or more. Readouts dim while the link is lost and
  values from a stopped feed are no longer shown as live.
- The agent publishes when each laser range was measured
  (`laser_range_at`). The console and the video HUD show the range with its
  age ("182 m · 3 s ago") and hide it 10 s after the measurement, so an old
  range no longer sits beside the live reticle.
- The laser fires only while the rangefinder is armed (the "Laser
  rangefinder" setting). Disarmed, the console's Range button is greyed out
  with a note, the Fire rangefinder Skill shows as unavailable, and the
  range and geolocate tools refuse with a reason. The agent publishes the
  armed state as `laser_enabled`.
- Range asks for a second press ("Confirm: fire laser") before it fires;
  an unanswered confirmation lapses after 5 s.
- The console is built once per pod model and updated in place, so a
  live feed no longer closes an open drop-down or resets a control the
  operator is changing.
- The panel styles ship inside the bundle and are added at mount, and the
  console is hidden directly in the video overlay. Buttons, drop-downs and
  the zoom slider are 48 px tall.
- Clearer words: gimbal modes read Lock, Follow and FPV; the thermal
  palette is a named list (White hot to Red hot) limited to the codes the
  agent accepts; the recentre button reads Recenter; a refused or failed
  command is explained in a sentence. Every panel string is translatable.
- The bundle reports the manifest version.

## 0.5.3

- The Cycle palette Skill's default key is `b` (was `o`) and the Nadir
  Skill's is `n` (was `v`). The cockpit now keeps `o` for the data-layer
  level and `v` for cycling the cockpit view, so both Skills were left
  unbound on a fresh install.

## 0.5.2

- The video HUD reads the host's overlay props through the SDK's
  `ctx.videoOverlay.onProps`, typed as `VideoOverlayHostProps`. It positions
  against the rendered rect's `left`/`top` and scales each box from the
  detection batch's own frame size; the earlier local type read `x`/`y` and a
  flat detection list the hosts never sent, so its reticle and boxes landed at
  the frame origin. A payload without a rendered rect is ignored, and stale
  detections (the host sends none) draw no boxes.

## 0.5.1

- The Cycle palette Skill's default key is `o` (was `p`, which the cockpit
  reserves for the picture-in-picture toggle, so the Skill was left unbound).
- The UART transport starts. It needed `pyserial-asyncio`, which was never
  declared or installed, so `transport: uart` failed on every start. It now
  opens the port through `pyserial` (declared as a dependency) without
  blocking, reads it from the event loop, and writes to it directly.
- A pod that is absent at start, or whose link drops, is reconnected on every
  transport. When the link fails to open, or its read side ends (a TCP pod
  that was power-cycled, an unplugged serial adapter), the session closes it,
  waits 2 s, and reopens it, with no attempt cap; before, only UDP recovered,
  and a TCP or UART pod stayed dead until the plugin restarted. Starting the
  plugin no longer fails when the pod is absent. While the link is down every
  request fails fast as a timeout, and a reopened link puts the pod back
  through identification before it is commanded, with the operator's settings
  re-applied.
- The control loop re-reads the declarative settings (zoom, gimbal mode,
  palette, thermal gain, recording) once a second rather than every tick; the
  one-shot photo, record, recenter, laser and Skill keys are still read every
  tick. This cuts the idle config round-trips to the host by about a quarter.
- `supported_boards` now lists HAL board profile names or SoC ids (`cm4`,
  `cm5`, `rock-5c-lite`, `rk3588s2`, `rk3576`, `rpi5`, `generic-x86_64`), so the
  install gate matches probed boards.
- The documentation link points at the extensions catalog entry.

## 0.5.0

- The flight-controller pose used for laser geolocation is now read. The host
  delivers each subscribed MAVLink message as its raw wire frame, and the
  attitude and position handlers read decoded field names from that delivery,
  so the vehicle yaw stayed 0 and the position never arrived while the pose
  was still marked ready: geolocation resolved the subject from an unset
  vehicle position. Each delivery is now decoded, and the pose is ready only
  once a position has decoded.
- The Center and Nadir Skills share one read-back topic (`siyi.pod.gimbal`), and
  the `siyi.pod.laser_target` event, which nothing consumed, is no longer
  published; the geolocate tool still returns the target. The agent keeps a
  fixed number of state topics per plugin and drops the least recently updated,
  so two Skill read-backs were being evicted shortly after the pod came up.
- The description no longer promises a map marker for the geolocated subject
  or on-pod tracking on the detection bus; neither exists.
- Every version site agrees, including the agent package's `__version__`.
- The plugin sends nothing to a pod that has not identified itself. Until the
  hardware-id query is answered every control raises rather than transmitting,
  no stream leg is advertised, and the read-back reports the unidentified
  state. The profile for an unidentified device now supports nothing and
  carries no assumed mechanical range, so a future model or an unrelated
  listener on the pod address is never commanded against limits that belong to
  no real device. The negotiation retry is unbounded and on a fixed interval, so
  a pod that is unpowered at boot or power-cycled in flight comes online with
  no restart.
- Removed the per-leg image-source assignment, the on-pod split composite
  toggle, and on-pod AI tracking, along with the `point_at` tool, the track and
  point-at Skills, and the track-with-pod target action. Their wire formats were
  not published ones; an unrecognised opcode on gimbal firmware is not reliably
  a no-op. The two physical RTSP legs are still advertised, now as the layout
  the pod ships with.
- Link health is derived from whether the pod answered the last telemetry poll,
  instead of being reported as up whenever the transport was open.
- Thermal palette codes are range-checked instead of masked into a byte, so an
  out-of-range value is refused rather than silently selecting a different
  palette. Gimbal rate commands are clamped at the facade as well as the
  encoder. `set_zoom` and `set_palette` answer a non-numeric argument with the
  `{ok, reason}` contract rather than raising out of the tool handler.
- A one-shot nonce left in config by an earlier session no longer re-fires a
  photo or the rangefinder when the pod comes online.
- Dropped the `mission.read`, `mission.write`, `recording.write`,
  `ui.slot.notification-channel` and `ui.slot.map-overlay` capabilities and the
  map-overlay panel contribution: none had an implementation or a call site.
  Corrected the declared palette and zoom parameter bounds.

## 0.4.0

- Added eight cockpit Skills: point at (lock the tracker on the frame centre),
  cycle palette, fire rangefinder (confirmed), center, nadir, zoom in, zoom
  out, and photo. Each is a one-shot the agent fires on the rising edge and
  then clears, and each is gated on the negotiated model, so a Skill for a
  control the pod lacks is a safe no-op.
- Exposed eight tools for an assistant (status, set zoom, set palette, capture
  photo, record, point at, measure range, geolocate subject), each writing the
  same config key or command nonce the console writes, gated the same way.
- Dropped the unused mission-template slot capability (no templates ship).

## 0.3.1

- The console now has a per-leg source selector (main / sub) so the operator
  can reassign a leg to EO-wide or the on-pod split/PiP composite through the
  plugin; previously those sources were unreachable (the reassignment command
  had no UI). The live assignment is published in the pod state so each
  selector shows the current source.
- The pod's on-pod AI-track box is now read each telemetry tick and
  republished onto the shared `vision.detection` bus (stamped with the primary
  leg id), so cockpit click-to-track, the locked-target gate, and track
  geolocation work; a track drop publishes one "lost" batch. The exact
  AI-track output wire format is a placeholder resolved on the bench.

## 0.3.0

- Two-stream model corrected: the pod serves exactly two concurrent RTSP
  streams (`main` + `sub`), each assignable to a sensor, so a multi-sensor
  pod (ZT6/ZT30) now advertises exactly those two legs (dropping the phantom
  `/ir` leg) with distinct sources on start — `main` = EO-zoom, `sub` = IR.
  The console reaches EO-wide or the on-pod split/PiP composite by reassigning
  a leg's source (a new image-source command + `stream_assignment` config key;
  the exact SIYI opcodes are placeholders resolved on the bench).
- The republished AI-track box is stamped with the primary advertised leg id
  (`main`) so the cockpit overlay renders it; the stale camera-id config key
  is removed.
- The plugin no longer fails to start when the pod is unreachable at boot: it
  keeps the conservative fallback profile and re-negotiates until the pod
  answers, then brings the gimbal, telemetry, and video online.
- Capability profile reconciled: `sensors` are `eo_zoom` / `eo_wide` / `ir`,
  with a distinct assignable-`streams` set (+ `split`) and `supports_pip`.

## 0.2.0

- Multi-stream video: on start the plugin advertises one video leg per sensor
  the pod has (zoom/EO on `main`, wide EO on `sub`, thermal on `ir`), so a
  multi-sensor pod like the ZT30 serves all its sensors at once and the cockpit
  stream switcher flips between them. Auto-configured over the agent's video
  facade (requires agent 0.99.177+); older agents fall back to operator config.
- Removed the pod-side sensor-mode mux — each sensor is now its own stream, so
  the panel keeps only the per-sensor controls.

## 0.1.0

- Initial agent half: SIYI SDK frame codec (CRC16/XMODEM, verified against the
  SDK heartbeat), command set, and per-model capability negotiation across the
  optical-pod line (A2 mini, A8 mini, ZR10, ZR30, ZT6, ZT30).
- Transport backends: UDP, TCP, and TTL serial, plus an in-memory mock for
  hardware-free tests.
- Single-owner session with sequence-correlated replies, push fan-out, a
  serialized command queue, and a liveness counter.
- Capability-gated pod facade (gimbal, zoom, focus, photo/record, thermal, laser,
  AI track), the plugin lifecycle with a config-driven control loop, laser
  subject geolocation, the MAVLink interop bridge (gimbal attitude + distance),
  and the tracker republish onto the shared detection bus.
