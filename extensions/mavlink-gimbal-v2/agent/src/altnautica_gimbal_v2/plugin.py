"""Plugin entry point.

The agent's plugin runner instantiates ``GimbalV2Plugin`` with NO
constructor arguments and drives the lifecycle hooks (``on_start`` /
``on_stop``) with a rich :class:`PluginContext`. This module reads its
config, opens a driver session, registers the gimbal component, and
subscribes to the messages of the gimbal and its manager and to the vision
detection stream, which runs an "Aim at this target" visual servo.

The heavy MAVLink framing lives in ``mavlink_driver.py`` (the driver) and
``ctx_router.py`` (the adapter that packs the driver's commands onto
``ctx.mavlink.send``). The aim loop and its safety gate live in
``aim_loop.py``, its math in ``aim.py``, and the operator's one-shot
commands in ``control.py``. This module is the lifecycle glue.

The operator owns designation through the vision engine; this plugin never
picks a target itself, and it never silently follows an unlocked box.
"""

from __future__ import annotations

import asyncio
import logging
import time
from typing import Any

from ados.sdk.cameras import CAMERA_SELECTOR_AUTO
from ados.sdk.tracking import LockedTargetTracker

from altnautica_gimbal_v2 import attitude as gimbal_attitude
from altnautica_gimbal_v2.aim import GimbalAimController
from altnautica_gimbal_v2.aim_loop import ATTITUDE_FRESH_S, AimLoopMixin
from altnautica_gimbal_v2.control import GimbalControlMixin
from altnautica_gimbal_v2.ctx_router import ONBOARD_COMPUTER_COMP_ID, _CtxRouter
from altnautica_gimbal_v2.manager import MANAGER_MESSAGES
from altnautica_gimbal_v2.mavlink_driver import MavlinkGimbalDriver
from altnautica_gimbal_v2.settings import (
    CAMERA_KEY,
    LIMITS,
    SettingsReader,
    aim_config,
)
from altnautica_gimbal_v2.tools import GimbalToolsMixin

log = logging.getLogger(__name__)

# The extension speaks the open MAVLink Gimbal Manager Protocol v2 only; the
# transport label reported on the health event and the status tool.
_TRANSPORT = "mavlink"

# The MAVLink component of a gimbal. The manifest reserves it for this plugin.
_GIMBAL_COMPONENT_ID = 154

# The ``gimbal`` telemetry channel is republished at most this often. The
# gimbal reports its attitude far faster, and every publish is a host write.
_TELEMETRY_MIN_INTERVAL_S = 0.2

# How often the vehicle is asked for its gimbal manager until one answers.
_MANAGER_REQUEST_S = 5.0

# How long stopping waits for the last frames to leave the plugin.
_STOP_FLUSH_S = 1.0


class GimbalV2Plugin(AimLoopMixin, GimbalControlMixin, GimbalToolsMixin):
    """Lifecycle-hook plugin the runner instantiates with no args."""

    def __init__(self) -> None:
        self._ctx: Any = None
        self._loop: asyncio.AbstractEventLoop | None = None
        self._router: _CtxRouter | None = None
        self._driver: Any = None
        self._session: Any = None
        self._controller: GimbalAimController | None = None
        self._transport: str | None = None
        self._last_aim_state: tuple[Any, ...] | None = None
        # Rate-control mode: when on, the aim loop commands the gimbal by
        # angular rate instead of an absolute angle. The Skill toggles it.
        self._rate_mode = False
        # The ``aim`` flag, refreshed with ``rate_mode`` at _STATE_REFRESH_S.
        self._aim_active = False
        # Monotonic time of the last state-key refresh; None forces one.
        self._state_refreshed_at: float | None = None
        # Reads the operator's settings; what it read last, and the camera
        # whose detections drive the aim loop (``None``: every camera).
        self._settings_reader: SettingsReader | None = None
        self._settings: dict[str, Any] = {}
        self._aim_camera: str | None = None
        # The pitch (degrees) the nadir Skill points the gimbal to: the lower
        # pitch limit.
        self._nadir_pitch = -90.0
        self._control_task: asyncio.Task | None = None
        # Last rate-mode value published as a state event, so the rate-mode
        # Skill Bar reflects the true on/off state without spamming the bus.
        self._last_rate_published: bool | None = None
        # The shared locked-target safety gate: adopt only the engine's
        # designated target, coast briefly, stop on uncertain/lost, never
        # silently re-lock. Identical gate to Follow-Me, one implementation.
        self._tracker = LockedTargetTracker()
        # See AimLoopMixin.
        self._attitude: gimbal_attitude.GimbalAttitude | None = None
        self._attitude_at = 0.0
        self._aim_seeded = False
        self._slewing = False
        self._rate_timer: asyncio.TimerHandle | None = None
        # The vehicle's own attitude, subscribed only for a gimbal that reports
        # its yaw relative to north; the newest delivery and when it arrived.
        self._vehicle_subscribed = False
        self._vehicle_delivery: dict[str, Any] | None = None
        self._vehicle_at = 0.0
        # Monotonic time of the last request for the gimbal manager.
        self._manager_asked_at = 0.0
        # Monotonic time of the last ``gimbal`` telemetry publish.
        self._last_telemetry_at: float | None = None

    # -- lifecycle ----------------------------------------------------

    async def on_start(self, ctx: Any) -> None:
        self._ctx = ctx
        self._loop = asyncio.get_running_loop()

        target_system = int(await self._cfg("target_system", 1))
        self._settings_reader = SettingsReader(ctx.config)
        await self._settings_reader.carry_nested_limits()
        await self._settings_reader.carry_pitch_invert()
        settings = await self._settings_reader.read()
        aim_default = bool(await self._cfg("aim", False))
        self._aim_active = aim_default
        self._rate_mode = bool(await self._cfg("rate_mode", False))

        self._router = _CtxRouter(
            ctx_mavlink=ctx.mavlink,
            src_system=target_system,
            src_component=ONBOARD_COMPUTER_COMP_ID,
            loop=self._loop,
        )
        self._transport = _TRANSPORT
        self._driver = MavlinkGimbalDriver(router=self._router)

        candidates = await self._driver.discover()
        if not candidates:
            log.warning("gimbal driver reported no candidates")
            return

        driver_config = {
            "target_system": target_system,
            "limits": {},
            # The component the router transmits as, so the driver announces
            # primary control for the sender the gimbal will actually see.
            "src_component": ONBOARD_COMPUTER_COMP_ID,
        }
        self._session = await self._driver.open(candidates[0], driver_config)
        self._apply_settings(settings)
        await ctx.mavlink.register_component(_GIMBAL_COMPONENT_ID, "gimbal")
        # Which component manages the gimbal, and who controls it.
        for name in MANAGER_MESSAGES:
            await ctx.mavlink.subscribe(name, self._on_manager_message)
        self._manager_asked_at = time.monotonic()
        self._driver.request_manager(self._session)
        # The gimbal's own attitude report drives the aim loop, the driver
        # state and the ``gimbal`` telemetry channel the Gimbal tab renders.
        await ctx.mavlink.subscribe(
            gimbal_attitude.ATTITUDE_STATUS_MSG, self._on_attitude_status
        )
        # Every camera, filtered to the aiming camera in ``_on_batch``, so a
        # changed camera applies without a new subscription.
        await ctx.vision.subscribe_detections(self._on_batch, camera_id=None)

        await ctx.events.publish(
            "sensor.gimbal.health",
            {"transport": _TRANSPORT, "responsive": True},
        )

        # Register the MCP tools (guarded: the host injects ctx.tools only when
        # the mcp.expose capability is granted; tests pass a ctx without it).
        self._register_tools(ctx)

        # The control loop fires the one-shot Skills (recenter / nadir) and
        # refreshes the rate-mode flag; it runs whenever a session is open.
        self._control_task = asyncio.create_task(self._control_loop())

        log.info(
            "gimbal started (aim_default=%s, rate_mode=%s)",
            aim_default,
            self._rate_mode,
        )

    async def on_stop(self, ctx: Any) -> None:
        if self._control_task is not None:
            self._control_task.cancel()
            try:
                await self._control_task
            except asyncio.CancelledError:
                pass
            self._control_task = None
        self._disengage(repeats=0)
        driver = self._driver
        session = self._session
        # From here no detection can start another command.
        self._controller = None
        if driver is not None and session is not None:
            try:
                await driver.close(session)
            except Exception:  # noqa: BLE001
                log.warning("gimbal close failed during on_stop", exc_info=True)
        if self._router is not None:
            await self._router.flush(_STOP_FLUSH_S)
        self._driver = None
        self._session = None
        self._router = None
        self._loop = None
        self._last_aim_state = None
        self._attitude = None
        self._tracker.drop()
        self._ctx = None

    # -- config -------------------------------------------------------

    async def _cfg(self, key: str, default: Any) -> Any:
        """Live per-drone config value, falling back to the manifest
        static config, then to ``default``."""
        static = self._ctx.config.static(key, default)
        return await self._ctx.config.get(key, static)

    async def _refresh_settings(self) -> None:
        """Read the operator's settings again and apply a change."""
        reader = self._settings_reader
        if reader is None:
            return
        settings = await reader.read()
        if settings != self._settings:
            self._apply_settings(settings)

    def _apply_settings(self, settings: dict[str, Any]) -> None:
        """Bound the driver, the aim model and the nadir Skill by one set of
        settings, so they agree on where the gimbal may go."""
        self._settings = settings
        self._driver.set_limits(self._session, {key: settings[key] for key in LIMITS})
        if self._controller is None:
            self._controller = GimbalAimController(aim_config(settings))
        else:
            self._controller.configure(aim_config(settings))
        self._nadir_pitch = settings["pitch_min_deg"]
        self._aim_camera = self._resolve_designate_camera(settings[CAMERA_KEY])

    # -- camera binding ----------------------------------------------

    def _resolve_designate_camera(self, selection: Any) -> str | None:
        """Resolve the camera-selector value to the detection-subscription
        filter. By-requirement (auto / empty) subscribes to every camera
        (``None``) and follows whichever target the vision engine designates; a
        pinned id filters to that camera. The full roster-based resolution runs
        host-side; the subscription filter only needs the pinned-vs-any
        distinction."""
        if selection is None:
            return None
        s = str(selection).strip()
        if s == "" or s == CAMERA_SELECTOR_AUTO:
            return None
        return s

    # -- the gimbal manager --------------------------------------------

    def _on_manager_message(self, delivery: dict[str, Any]) -> None:
        msg = gimbal_attitude.decode_message(delivery)
        if msg is None or self._driver is None or self._session is None:
            return
        self._driver.on_manager_message(self._session, msg)

    def _ask_for_manager(self) -> None:
        """Ask again for the gimbal manager while none has announced itself."""
        if self._driver is None or self._session is None:
            return
        now = time.monotonic()
        if (
            self._session.manager.discovered
            or now - self._manager_asked_at < _MANAGER_REQUEST_S
        ):
            return
        self._manager_asked_at = now
        self._driver.request_manager(self._session)

    # -- attitude read-back --------------------------------------------

    def _on_vehicle_attitude(self, delivery: dict[str, Any]) -> None:
        # Decoded only when a gimbal report needs it.
        self._vehicle_delivery = delivery
        self._vehicle_at = time.monotonic()

    async def _vehicle_yaw(self, ctx: Any) -> float | None:
        """The vehicle's heading in radians, or ``None`` while it is unknown."""
        if not self._vehicle_subscribed:
            self._vehicle_subscribed = True
            await ctx.mavlink.subscribe("ATTITUDE", self._on_vehicle_attitude)
        delivery = self._vehicle_delivery
        if delivery is None or time.monotonic() - self._vehicle_at > ATTITUDE_FRESH_S:
            return None
        msg = gimbal_attitude.decode_message(delivery)
        return None if msg is None else float(msg.yaw)

    async def _on_attitude_status(self, delivery: dict[str, Any]) -> None:
        """Feed the gimbal's attitude report into the aim loop and the driver
        state, and publish the ``gimbal`` telemetry channel, rate-limited."""
        driver, session, ctx = self._driver, self._session, self._ctx
        msg = gimbal_attitude.decode_message(delivery)
        if msg is None or driver is None or session is None or ctx is None:
            return
        vehicle_yaw = None
        if gimbal_attitude.needs_vehicle_heading(msg):
            vehicle_yaw = await self._vehicle_yaw(ctx)
        att = gimbal_attitude.attitude_from_status(msg, vehicle_yaw)
        if att is None:
            return
        now = time.monotonic()
        self._attitude = att
        self._attitude_at = now
        driver.on_attitude_status(
            session,
            att.pitch_deg,
            att.yaw_deg,
            att.roll_deg,
            att.pitch_rate_dps,
            att.yaw_rate_dps,
            att.roll_rate_dps,
        )
        last = self._last_telemetry_at
        if last is not None and now - last < _TELEMETRY_MIN_INTERVAL_S:
            return
        self._last_telemetry_at = now
        payload = gimbal_attitude.telemetry_payload(
            att, driver.get_state(session).mode, int(time.time() * 1000)
        )
        try:
            await ctx.telemetry.extend("gimbal", payload)
        except Exception:  # noqa: BLE001
            log.debug("gimbal telemetry extend failed", exc_info=True)

    async def _point_at(self, pitch_deg: float, yaw_deg: float) -> dict:
        """Command the gimbal to an absolute pitch/yaw. The driver clamps to
        its axis limits. Returns a result dict for the MCP tool."""
        driver = self._driver
        session = self._session
        if driver is None or session is None:
            return {"ok": False, "reason": "no gimbal session"}
        self._disengage(repeats=0)
        try:
            await driver.command_attitude(session, float(pitch_deg), float(yaw_deg))
        except Exception as exc:  # noqa: BLE001
            log.warning("gimbal point_at failed: %s", exc)
            return {"ok": False, "reason": str(exc)}
        return {"ok": True, "pitch_deg": float(pitch_deg), "yaw_deg": float(yaw_deg)}

    # -- accessors (used by tests) ------------------------------------

    @property
    def driver(self) -> Any:
        return self._driver

    @property
    def session(self) -> Any:
        return self._session

    @property
    def controller(self) -> GimbalAimController | None:
        return self._controller
