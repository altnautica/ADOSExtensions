"""MAVLink Gimbal v2 driver.

The first-class driver. Talks to any device that speaks the open
Gimbal Manager Protocol v2: the ArduPilot SITL ``mount_servo`` model,
Storm32 NT, Gremsy, and any other spec-compliant gimbal that emits
``GIMBAL_DEVICE_ATTITUDE_STATUS`` and accepts the manager commands. Every
command goes to the gimbal manager the vehicle announces (``manager.py``).

The driver is constructed with a router handle that exposes a
``send_command`` callable. The agent's MAVLink router supplies this
handle at plugin start. Tests inject a mock router that records the
byte payloads the driver emits.
"""

from __future__ import annotations

import asyncio
import math
import time
from dataclasses import replace
from typing import Any, AsyncIterator, Callable, Protocol

from ados.sdk.drivers.gimbal import (
    GimbalCandidate,
    GimbalCapabilities,
    GimbalDriver,
    GimbalSession,
    GimbalState,
)

from altnautica_gimbal_v2.manager import ManagerLink
from altnautica_gimbal_v2.mavlink_messages import (
    MSG_ID_GIMBAL_MANAGER_INFORMATION,
    POINTING_FLAGS,
    AttitudeRate,
    CommandInt,
    CommandLong,
    encode_gimbal_manager_configure,
    encode_gimbal_manager_pitchyaw,
    encode_request_message,
    encode_set_roi_location,
    encode_set_roi_none,
)


class RouterHandle(Protocol):
    """Minimal surface the driver needs from the agent's MAVLink router.

    The router is the agent process that owns the underlying serial or
    UDP transport. It accepts a command value and returns ``True`` if the
    command was queued. The driver does not block on ACK; the gimbal
    manager state machine handles re-emit on timeout.
    """

    def send_command(
        self, cmd: CommandLong | CommandInt | AttitudeRate
    ) -> bool:  # pragma: no cover - protocol
        ...


class _MavlinkSession(GimbalSession):
    """Per-open state for the MAVLink driver."""

    def __init__(
        self,
        candidate: GimbalCandidate,
        config: dict[str, Any],
        target_system: int,
        src_component: int,
    ) -> None:
        self.candidate = candidate
        self.config = config
        self.target_system = target_system
        self.src_component = src_component
        self.manager = ManagerLink(target_system, src_component)
        # The angles the gimbal last reported, and what it was last told to do.
        self.state = GimbalState(
            timestamp_ns=time.time_ns(),
            pitch_deg=0.0,
            yaw_deg=0.0,
            roll_deg=0.0,
            mode="neutral",
        )
        self.last_response_ns: int = 0
        self.queue: asyncio.Queue[GimbalState] = asyncio.Queue(maxsize=64)
        self.closed = False

    @property
    def target_component(self) -> int:
        return self.manager.component


class MavlinkGimbalDriver(GimbalDriver):
    """``GimbalDriver`` over the open MAVLink Gimbal v2 protocol."""

    driver_id = "mavlink-gimbal-v2"

    def __init__(
        self,
        router: RouterHandle,
        clock: Callable[[], int] = time.time_ns,
    ) -> None:
        self._router = router
        self._clock = clock
        self._sessions: list[_MavlinkSession] = []

    async def discover(self) -> list[GimbalCandidate]:
        """Return the single virtual candidate for the MAVLink path.

        Discovery is logical, not physical: any MAVLink network may
        carry a gimbal device, and the router multiplexes them. We
        emit one candidate that the supervisor can open with the
        target system supplied via config.
        """

        return [
            GimbalCandidate(
                driver_id=self.driver_id,
                device_id="mavlink:primary",
                label="MAVLink Gimbal v2 (primary)",
                bus="mavlink",
                metadata={},
            )
        ]

    async def open(
        self, candidate: GimbalCandidate, config: dict[str, Any]
    ) -> GimbalSession:
        target_system = int(config.get("target_system", 1))
        # The component that will actually transmit every pitch/yaw command,
        # supplied by the plugin from the router it builds. It has to be the
        # component announced as holding primary control: a spec-compliant
        # manager that enforces the primary-control handshake is entitled to
        # ignore commands from any other sender, and would then refuse to move
        # while the plugin still reported itself as commanding.
        src_component = int(config.get("src_component", 191))
        session = _MavlinkSession(candidate, config, target_system, src_component)
        self._claim(session)
        self._sessions.append(session)
        return session

    def request_manager(self, session: GimbalSession) -> None:
        """Ask every component of the vehicle whether it manages a gimbal."""
        sess = self._typed(session)
        self._router.send_command(
            encode_request_message(
                MSG_ID_GIMBAL_MANAGER_INFORMATION, target_system=sess.target_system
            )
        )

    def on_manager_message(self, session: GimbalSession, msg: Any) -> None:
        """Take in one of the ``MANAGER_MESSAGES``, decoded."""
        self._typed(session).manager.observe(msg)

    def _claim(self, sess: _MavlinkSession) -> None:
        """Take primary control. Idempotent on the gimbal side; the manager
        answers with its next ``GIMBAL_MANAGER_STATUS``."""
        self._router.send_command(
            encode_gimbal_manager_configure(
                primary_sysid=sess.target_system,
                primary_compid=sess.src_component,
                target_system=sess.target_system,
                target_component=sess.target_component,
            )
        )
        sess.manager.in_control = True

    def _point(self, sess: _MavlinkSession, cmd: CommandLong | AttitudeRate) -> None:
        """Send a pointing command, taking primary control first when the
        manager gave it to somebody else."""
        if not sess.manager.in_control:
            self._claim(sess)
        self._router.send_command(cmd)

    async def close(self, session: GimbalSession) -> None:
        sess = self._typed(session)
        sess.closed = True
        # Best-effort ROI release so a subsequent operator does not
        # inherit a stuck lock.
        release = encode_set_roi_none(
            target_system=sess.target_system,
            target_component=sess.target_component,
        )
        self._router.send_command(release)
        if sess in self._sessions:
            self._sessions.remove(sess)

    def set_limits(self, session: GimbalSession, limits: dict[str, float]) -> None:
        """Bound every later command to new axis limits."""
        self._typed(session).config["limits"] = limits

    def capabilities(self, session: GimbalSession) -> GimbalCapabilities:
        sess = self._typed(session)
        limits = sess.config.get("limits", {})
        return GimbalCapabilities(
            has_pitch=True,
            has_yaw=True,
            has_roll=True,
            pitch_min_deg=float(limits.get("pitch_min_deg", -90.0)),
            pitch_max_deg=float(limits.get("pitch_max_deg", 30.0)),
            yaw_min_deg=float(limits.get("yaw_min_deg", -180.0)),
            yaw_max_deg=float(limits.get("yaw_max_deg", 180.0)),
            roll_min_deg=float(limits.get("roll_min_deg", -45.0)),
            roll_max_deg=float(limits.get("roll_max_deg", 45.0)),
            max_rate_dps=180.0,
            supports_follow_mode=True,
            supports_lock_mode=True,
        )

    async def command_attitude(
        self,
        session: GimbalSession,
        pitch_deg: float,
        yaw_deg: float,
        roll_deg: float = 0.0,
    ) -> None:
        sess = self._typed(session)
        caps = self.capabilities(sess)
        clamped_pitch = _clamp(
            _finite("pitch_deg", pitch_deg), caps.pitch_min_deg, caps.pitch_max_deg
        )
        clamped_yaw = _clamp(
            _finite("yaw_deg", yaw_deg), caps.yaw_min_deg, caps.yaw_max_deg
        )
        _finite("roll_deg", roll_deg)
        cmd = encode_gimbal_manager_pitchyaw(
            pitch_deg=clamped_pitch,
            yaw_deg=clamped_yaw,
            flags=POINTING_FLAGS,
            target_system=sess.target_system,
            target_component=sess.target_component,
        )
        self._point(sess, cmd)
        sess.state = replace(sess.state, mode="manual")

    async def command_rate(
        self,
        session: GimbalSession,
        pitch_rate_dps: float,
        yaw_rate_dps: float,
        roll_rate_dps: float = 0.0,
    ) -> None:
        sess = self._typed(session)
        caps = self.capabilities(sess)
        # The driver advertises a max_rate_dps ceiling in its capabilities, so
        # it enforces it: whatever the visual-servo gain or camera field of
        # view in the per-drone config, no commanded rate leaves here above the
        # declared maximum.
        pitch_rate = _clamp(
            _finite("pitch_rate_dps", pitch_rate_dps),
            -caps.max_rate_dps,
            caps.max_rate_dps,
        )
        yaw_rate = _clamp(
            _finite("yaw_rate_dps", yaw_rate_dps),
            -caps.max_rate_dps,
            caps.max_rate_dps,
        )
        # The PITCHYAW frame carries no roll rate, so roll is validated but not
        # transmitted: a caller passing a non-finite roll rate gets an error
        # rather than the silent drop.
        _finite("roll_rate_dps", roll_rate_dps)
        # A rate has no target angle for the gimbal to stop at, so an axis
        # reported at its travel limit is not turned further out.
        if sess.last_response_ns:
            pitch_rate = _inside(
                pitch_rate, sess.state.pitch_deg, caps.pitch_min_deg, caps.pitch_max_deg
            )
            yaw_rate = _inside(
                yaw_rate, sess.state.yaw_deg, caps.yaw_min_deg, caps.yaw_max_deg
            )
        self._send_rate(sess, pitch_rate, yaw_rate)

    def stop_rate(self, session: GimbalSession) -> None:
        """End any angular rate: the gimbal holds where it is."""
        self._send_rate(self._typed(session), 0.0, 0.0)

    def _send_rate(
        self, sess: _MavlinkSession, pitch_rate_dps: float, yaw_rate_dps: float
    ) -> None:
        # The angles are NaN, "unset": with finite angles a manager goes to
        # them and never reads the rates.
        cmd: CommandLong | AttitudeRate
        if sess.manager.rate_needs_message:
            cmd = AttitudeRate(
                target_system=sess.target_system,
                target_component=sess.target_component,
                flags=POINTING_FLAGS,
                pitch_rate_dps=pitch_rate_dps,
                yaw_rate_dps=yaw_rate_dps,
            )
        else:
            cmd = encode_gimbal_manager_pitchyaw(
                pitch_deg=math.nan,
                yaw_deg=math.nan,
                pitch_rate_dps=pitch_rate_dps,
                yaw_rate_dps=yaw_rate_dps,
                flags=POINTING_FLAGS,
                target_system=sess.target_system,
                target_component=sess.target_component,
            )
        self._point(sess, cmd)

    async def set_roi_location(
        self,
        session: GimbalSession,
        lat_deg: float,
        lon_deg: float,
        alt_m: float,
    ) -> None:
        """Lock the gimbal on a fixed lat/lon/alt target.

        Not part of the abstract base, but exposed so the plugin's
        REST surface and the GCS panel can route ROI commands through
        the same driver instance.
        """

        sess = self._typed(session)
        cmd = encode_set_roi_location(
            lat_deg=lat_deg,
            lon_deg=lon_deg,
            alt_m=alt_m,
            target_system=sess.target_system,
            target_component=sess.target_component,
        )
        self._router.send_command(cmd)
        # A manager may take primary control back while it tracks a location.
        sess.manager.in_control = False
        sess.state = replace(sess.state, mode="roi-lock")

    async def clear_roi(self, session: GimbalSession) -> None:
        """Release any active ROI lock and return to manual mode."""

        sess = self._typed(session)
        cmd = encode_set_roi_none(
            target_system=sess.target_system,
            target_component=sess.target_component,
        )
        self._router.send_command(cmd)
        sess.state = replace(sess.state, mode="manual")

    def get_state(self, session: GimbalSession) -> GimbalState:
        return self._typed(session).state

    async def state_iterator(
        self, session: GimbalSession
    ) -> AsyncIterator[GimbalState]:
        sess = self._typed(session)

        async def gen() -> AsyncIterator[GimbalState]:
            while not sess.closed:
                yield await sess.queue.get()

        return gen()

    def on_attitude_status(
        self,
        session: GimbalSession,
        pitch_deg: float,
        yaw_deg: float,
        roll_deg: float,
        pitch_rate_dps: float = 0.0,
        yaw_rate_dps: float = 0.0,
        roll_rate_dps: float = 0.0,
    ) -> None:
        """Inject a gimbal device attitude status into the session.

        The plugin's MAVLink subscriber calls this when the router
        delivers a ``GIMBAL_DEVICE_ATTITUDE_STATUS`` message. Tests
        call it directly to drive the round-trip path without a real
        router.
        """

        sess = self._typed(session)
        new_state = GimbalState(
            timestamp_ns=self._clock(),
            pitch_deg=pitch_deg,
            yaw_deg=yaw_deg,
            roll_deg=roll_deg,
            pitch_rate_dps=pitch_rate_dps,
            yaw_rate_dps=yaw_rate_dps,
            roll_rate_dps=roll_rate_dps,
            mode=sess.state.mode,
        )
        sess.state = new_state
        sess.last_response_ns = new_state.timestamp_ns
        try:
            sess.queue.put_nowait(new_state)
        except asyncio.QueueFull:
            # Drop oldest sample under load. The state field is the
            # authoritative live readout; the iterator is a best-effort
            # stream.
            try:
                sess.queue.get_nowait()
                sess.queue.put_nowait(new_state)
            except asyncio.QueueEmpty:  # pragma: no cover - race
                pass

    def _typed(self, session: GimbalSession) -> _MavlinkSession:
        if not isinstance(session, _MavlinkSession):
            raise TypeError(
                "session was not produced by MavlinkGimbalDriver.open()"
            )
        return session


def _inside(rate_dps: float, angle_deg: float, lo: float, hi: float) -> float:
    """``rate_dps``, or 0 when it would leave ``[lo, hi]`` at its end."""
    if (angle_deg <= lo and rate_dps < 0.0) or (angle_deg >= hi and rate_dps > 0.0):
        return 0.0
    return rate_dps


def _clamp(value: float, lo: float, hi: float) -> float:
    """Clamp into ``[lo, hi]``.

    Comparison-based and therefore only meaningful for a finite value; callers
    put every axis value through :func:`_finite` first.
    """
    if value < lo:
        return lo
    if value > hi:
        return hi
    return value


def _finite(name: str, value: float) -> float:
    """Return ``value`` as a float, rejecting NaN and the infinities.

    Every comparison against NaN is false, so a comparison-based clamp returns
    NaN unchanged. In the Gimbal Manager v2 protocol a NaN parameter has the
    defined meaning "do not change", so an unguarded NaN is transmitted as a
    silent no-op while the plugin still reports the axis as commanded. An axis
    value that cannot be represented is an error, not something to clamp.
    """
    as_float = float(value)
    if not math.isfinite(as_float):
        raise ValueError(f"{name} must be a finite number, got {value!r}")
    return as_float
