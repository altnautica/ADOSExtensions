# Changelog

All notable changes to the MAVLink Gimbal v2 Controller extension.

## 1.7.0

- Aim tilts toward the target. A target below the middle of the picture used
  to tilt the gimbal up, away from it. If you had turned on Invert pitch to
  correct that, it is turned off once; turn it on again only for a camera
  mounted upside down.
- Rate mode moves the gimbal. The command carried the current angle with the
  rate, so ArduPilot held the angle and never read the rate. PX4 gets its
  rates in the form it reads.
- A turning gimbal is always stopped: when the target is lost, uncertain or
  centred, when aim or rate mode is turned off, when detections or the
  gimbal's reports stop, and when the extension stops. It also stops at the
  travel limits.
- Commands go to the gimbal manager the vehicle announces, which is the flight
  controller on ArduPilot and PX4. PX4 used to ignore every command. Control is
  taken back when something else took it, and a refused command no longer
  reads as commanding.
- Aim uses the picture size and field of view that come with each detection.
  The settings are used only when a detection has none. Needs agent 0.129.0 or
  later.
- Aim starts from the angle the gimbal reports, so arming it after the gimbal
  was moved no longer makes it jump. It waits while the gimbal reports nothing.
- The yaw shown is relative to the vehicle's nose also for a gimbal that
  reports it relative to north.
- Turning Aim off shows it as off.

## 1.6.0

- Every setting has a control. The travel limits are three dials with stops
  to drag, the still zone is drawn in the camera picture, and the aiming
  camera shows its field of view. Before, only the camera could be picked.
- A changed setting applies within a second, also in flight. It used to wait
  for a restart.
- The travel limits are stored one per key (`pitch_min_deg` to
  `roll_max_deg`) instead of together under `limits`. Limits a drone already
  holds are carried over the first time this version starts.
- The vehicle's system id can be set, for a vehicle that is not number 1.
- Removed from the config schema: `behavior`, `prearm` and the limits map.
  Nothing ever read the first two, so changing them did nothing.

## 1.5.5

- The agent half reads and writes its live per-node config through
  `ctx.config`, the SDK's one name for the live config on both runtimes (the
  static manifest dict is `ctx.static_config`). Needs agent 0.124.34 or later.

## 1.5.4

- In the gimbal panel, the last report delivered again after an older one was
  dropped (a failed poll falling back to a slower source) is still ignored,
  so a feed that has stopped reads stale 2000 ms after its last report
  arrived instead of staying live.

## 1.5.3

- An older gimbal update that arrives after a newer one (the host falling
  back to a slower source after a failed poll) no longer replaces the newer
  angles or keeps the gimbal reading live.

## 1.5.2

- A live gimbal no longer reads "Gimbal not reporting" when the drone clock
  runs behind or an update arrives late. An old update shown when the tab
  opens still reads as not reporting, and a gimbal that goes silent still
  does so after two seconds.

## 1.5.1

- The Gimbal tab no longer flips to "Gimbal not reporting" on a live
  gimbal. It waits two seconds without a new update, and it no longer reads
  the drone's clock against this computer's, so a drone clock that runs
  behind does not mark the gimbal silent. A repeated update does not count
  as new.
- Lock on target refuses a latitude outside -90 to 90 or a longitude
  outside -180 to 180 and says so, instead of sending it.
- Locking a new point while already locked shows "ROI sent" rather than
  claiming "Locked on point" from the previous lock.
- Letting go of a slider where it started puts it back to following the
  gimbal's live angle.
- A gimbal mode the tab does not know shows as "Unknown", not "Neutral".

## 1.5.0

- The Gimbal tab says "Gimbal not reporting" with the time since the last
  update, and hides the angles, once the gimbal has been silent for a second
  or sends an old sample. It used to keep showing the last angles as live.
- Lock on target works inside the host's sandboxed frame: it is a plain
  button, and Enter in a latitude, longitude or altitude field locks too.
- The pitch and yaw sliders follow the gimbal's live angles while you are
  not dragging them, so moving one axis no longer snaps the other to zero.
- Axis limits set in the drone's config now reach the sliders.
- The ROI status says "ROI sent" and changes to "Locked on point" or "ROI
  released" only when the gimbal reports that mode; with no gimbal it says
  "No gimbal connected".
- The ROI altitude field is labelled "Altitude above home (m)", which is
  how the gimbal reads it.
- The tab's styles load in the host frame, the panel scrolls, and every
  button, field and slider has a 48 px touch target.
- All tab text comes from the locale file, and the mode reads Manual, Locked
  on point, Following or Neutral.

## 1.4.2

- The Recenter Skill's default key is `shift+e` (was `shift+c`, now the
  cockpit's Take control chord).

## 1.4.1

- Default Skill keys no longer collide with other cockpit bindings: Recenter
  `shift+c` (was `c`), Nadir `shift+v` (was `v`), Rate mode `shift+g` (was
  `shift+r`, the Return-to-home chord), and the "Aim at this target" action
  `j` (was `g`, the Aim Skill key).
- The documentation link points at the extensions catalog entry.
- The Gimbal tab is rebuilt only when the configured axis limits change. The
  host announces every config write, including the tab's own point and ROI
  commands and the agent's reset of them, and each one used to tear down and
  remount the panel, losing slider and focus state.
- The agent half reads the `aim` and `rate_mode` flags once a second instead
  of on every control tick and every detection batch; each tick reads only the
  one-shot keys (`recenter`, `nadir`, `point`, `roi`, `roi_clear`). An aim
  toggle takes effect within a second.
- Gimbal commands now reach the gimbal. The agent half declared component
  191 on every send, which asks the host to check a reservation the plugin
  never held, so the host refused each pitch, ROI and primary-control command.
  Commands now go out with 191 in the frame header and no declared component,
  the convention Follow-Me uses; 191 stays the companion's shared id and is not
  reserved by this plugin.

## 1.4.0

- The Gimbal tab shows the gimbal's live attitude. The agent half subscribes to
  the gimbal's `GIMBAL_DEVICE_ATTITUDE_STATUS`, decodes the wire frame the host
  delivers, updates the driver state and publishes the `gimbal` telemetry
  channel the tab subscribes to (at most 5 Hz). Nothing published that channel
  before, so the readout never left its empty state; `telemetry.extend` is now
  declared.
- The agent half executes the tab's point and ROI commands from per-drone config
  keys (`point`, `roi`, `roi_clear`), once each, and drops a malformed value
  instead of sending it.
- The tab sends its point and ROI actions as `plugin.config.write` on those
  keys. It used to send raw `mavlink.command_int`, which the host refuses, so
  no slider or ROI action ever reached the gimbal. A slider now sends once, on
  release, instead of on every drag step. The roll slider is gone: the Gimbal
  Manager point command has no roll axis, so it moved nothing.
- Dropped the agent `event.subscribe` permission (no call site) and the README
  rows for capabilities the manifest no longer declares.
- Gimbal rate commands are clamped to the `max_rate_dps` ceiling the driver
  advertises in its capabilities, so an out-of-range aim gain or camera field of
  view in the per-drone config cannot reach the gimbal as an arbitrarily large
  deg/s command.
- A non-finite pitch, yaw or roll value is refused rather than transmitted. A
  NaN parameter has the defined meaning "do not change" in the Gimbal Manager v2
  protocol, so an unguarded NaN was a silent no-op that still read back as
  commanded.
- The aim-loop geometry read from per-drone config is checked against the range
  `config-schema.json` declares for it and falls back to the documented default
  when it is outside, instead of scaling straight into the commanded rate.
- Primary control is announced for the component the plugin actually transmits
  from (191), which is now declared under `agent.mavlink_components`. A gimbal
  manager that enforces the primary-control handshake previously had every
  command arrive from a non-primary sender it was entitled to ignore.
- `point_at` answers a non-numeric or non-finite argument with the `{ok, reason}`
  contract rather than raising out of the tool handler, and its input schema
  declares bounds.
- Dropped the `telemetry.subscribe.mavlink`, `mission.read`, `mission.write`,
  `ui.slot.notification-channel` and `ui.slot.video-overlay` capabilities, the
  gimbal-reticle video-overlay panel and the notification contribution: none had
  a call site or an implementation.

## 1.3.0

- Added four cockpit Skills: Aim (toggle the visual servo), Recenter, Nadir
  (point straight down to the driver's lower pitch limit), and Rate mode
  (toggle between angle and rate control). Recenter and Nadir are one-shot
  commands the agent fires on the rising edge and then clears; Aim and Rate
  mode publish a state read-back so the Skill Bar reflects the true state.
- Added a rate-control mode: when on, the aim servo commands the gimbal by
  angular rate instead of an absolute angle, sharing one error model with the
  position servo.
- Replaced the hand-typed `designate_camera` string with a camera picker: the
  operator pins the camera the aim servo follows or leaves it on auto (the
  first detect camera).
- Exposed three tools (status, point-at, recenter) for an assistant, each
  going through the same clamped driver paths the Skills use.
- Enriched the manifest with a long description, feature list, hardware
  requirements, resource estimate, telemetry field, and a documentation link.

## 1.2.0

- Manifest on the current contribution platform (schema_version 2): the control
  tab moves from the fleet-wide FC-config slot to a per-node detail tab
  (`node.detail.tab`), and the agent half is marked per-drone so each drone
  keeps its own gimbal settings. Resolves the earlier schema_version 1 manifest
  that already declared a schema-2 `target_actions` block. The reticle overlay
  and the aim-at-target action are unchanged.

## 1.1.1

Adds an "Aim at this target" `target.action`: a visual-servo controller
points the gimbal at the operator-designated subject, riding the shared
locked-target safety gate (stop + hold on an uncertain/lost lock). The aim
sign/gain (`invert_pitch`/`invert_yaw`/`gain`) are conservative defaults to be
confirmed against real gimbal hardware before wider use.

## 1.0.2

Re-sign release with the unified first-party private key. No functional changes.

## 1.0.1

Re-sign release with the first-party publisher id (label only — key bytes still mismatched). No functional changes.

## 1.0.0

Initial release.

- `MavlinkGimbalDriver` subclass of the agent SDK `GimbalDriver` ABC. Sends `MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW`, `MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE`, `MAV_CMD_DO_SET_ROI_LOCATION`, and `MAV_CMD_DO_SET_ROI_NONE` through the agent MAVLink router.
- Stub `GimbalDriver` subclasses for SimpleBGC, Storm32 NT, and Gremsy serial paths. Concrete classes that raise `NotImplementedError` from `open()` so vendors can fork the pattern.
- Pure-Python MAVLink command encoder helpers for the four gimbal commands. No external MAVLink dialect import is required.
- Plugin entry point that wires the driver to the agent supervisor.
- GCS panel with pitch, yaw, and roll sliders plus a "point at lat/lon/alt" form and a live state readout.
- ROI release button that emits `MAV_CMD_DO_SET_ROI_NONE`.
- English locale.
- JSON-Schema-driven configuration form under Settings -> Plugins.
- Iframe-sandbox isolation per the GCS plugin host contract.
- Subprocess isolation per the agent plugin host contract.
