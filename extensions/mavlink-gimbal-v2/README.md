# MAVLink Gimbal v2 Controller

Cross-stack ADOS extension that controls a stabilised camera mount over
the open MAVLink Gimbal Manager Protocol v2. The agent half registers
component id 154 (`MAV_COMP_ID_GIMBAL`), sends GCS commands to the
vehicle's gimbal manager, and publishes attitude on the event bus. The
GCS half mounts a control panel under Flight Control with manual
sliders, an ROI form, and a live state readout.

## Driver

| Driver | Status | Path |
|--------|--------|------|
| MAVLink Gimbal v2 (ArduPilot SITL, Storm32 NT, Gremsy, any spec-compliant device) | Working | `agent/src/altnautica_gimbal_v2/mavlink_driver.py` |

The extension drives any gimbal that speaks the open MAVLink Gimbal
Manager Protocol v2. A gimbal on the companion's serial bus is reached
by connecting it to the flight controller's MAVLink network, where the
same driver controls it.

Commands go to the component that announces itself as the gimbal manager
(`GIMBAL_MANAGER_INFORMATION` or `GIMBAL_MANAGER_STATUS`): the flight
controller when it has one, which is also assumed until one is heard, or
the gimbal itself. The extension takes primary control before it points
the gimbal and again when the manager gave it to somebody else.

## Build

```sh
pnpm install
pnpm --filter ./extensions/mavlink-gimbal-v2/gcs build
pnpm --filter ./extensions/mavlink-gimbal-v2/gcs test

cd extensions/mavlink-gimbal-v2/agent
uv run pytest -q
```

`scripts/pack.sh mavlink-gimbal-v2` from the repo root produces a
signed-eligible `.adosplug` archive under `dist/`.

## Permissions

| Permission | Use |
|------------|-----|
| `agent.mavlink.read` | Read the gimbal's attitude and its manager's reports. |
| `agent.mavlink.write` | Emit gimbal manager and device messages. |
| `agent.mavlink.component.gimbal` | Register `MAV_COMP_ID_GIMBAL` (154). |
| `agent.event.publish` | Publish attitude and health events. |
| `agent.telemetry.extend` | Publish gimbal pitch/yaw/roll on the `gimbal` channel. |
| `gcs.ui.slot.fc-tab` | Mount the control panel. |
| `gcs.ui.slot.video-overlay` | Mount the reticle. |
| `gcs.ui.slot.notification` | Surface health alerts. |
| `gcs.ui.slot.settings-section` | Settings UI under Settings -> Plugins. |
| `gcs.telemetry.subscribe.gimbal` | Read gimbal telemetry. |
| `gcs.command.send` | Write the point / ROI commands the agent executes. |

Risk band: medium. `command.send` and `mavlink.write` trigger the host's
"high" badge on `command.send`. No vehicle command, no host file system,
no network.

## MAVLink commands the driver issues

| Command id | Name | Use |
|------------|------|-----|
| 1000 | `MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW` | A pitch and yaw setpoint, or rates with both angles unset (NaN). |
| 1001 | `MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE` | Primary control assignment. |
| 512 | `MAV_CMD_REQUEST_MESSAGE` | Ask the vehicle for its gimbal manager. |
| 195 | `MAV_CMD_DO_SET_ROI_LOCATION` | Lock on a lat/lon/alt target. |
| 197 | `MAV_CMD_DO_SET_ROI_NONE` | Release the ROI lock. |

PX4 reads unset angles in command 1000 as zero, so a rate goes to it as a
`GIMBAL_MANAGER_SET_ATTITUDE` message with an unset quaternion.

Pitch is positive up and relative to the horizon; yaw is positive to the
right and relative to the vehicle's nose. A rate ends with a zero rate on
every way out: target lost, uncertain or centred, aim or rate mode turned
off, another command, no detection for 0.4 s, no attitude report for a
second, or the extension stopping.

Encoding follows the open MAVLink v2 wire format. The driver emits the
seven-argument `COMMAND_LONG` and `COMMAND_INT` byte payloads through
the agent's MAVLink router handle.

## Configuration

The manifest declares every setting and the GCS draws them under the
**Gimbal** tab: the travel limits of each axis, how the gimbal aims at a
picked target, the aiming camera's angles and picture size for a detector
that does not report them, and the
vehicle's system id. `config-schema.json` is the same list for other
clients. The agent half reads the settings once a second and applies a
change to the next command; the system id is read when it starts.
