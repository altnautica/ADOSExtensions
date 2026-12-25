"""Flight-controller and pose state the follow loop projects through.

Each input is aged rather than latched (see :class:`FreshnessGate`): the
loop holds when the pose or the HEARTBEAT stops arriving.
:class:`FcStateMixin` holds the MAVLink handlers that fill this state; it is a
mixin of :class:`follow_me.FollowMePlugin`.
"""

from __future__ import annotations

import asyncio
import bisect
import math
from collections import deque
from typing import Any

from ados.sdk import clock

from follow_me import mavlink_frames
from follow_me.freshness import FreshnessGate

# Freshness windows for the flight-controller telemetry the loop projects
# through. Every one of these inputs can stop arriving while the write path
# still works — a stream-rate change, a lagged broadcast receiver, a router
# reconnect, an FC that simply stops emitting one message — so each is aged
# rather than latched, and each gets a window sized from the cadence that
# message is actually expected at.
#
# Pose. The router requests ATTITUDE at 10 Hz and, on a drone,
# LOCAL_POSITION_NED at 20 Hz, so the slower of the two
# nominally arrives every 0.1 s. 0.5 s is ten follow-loop periods (the loop
# runs at 20 Hz) and five attitude periods: a dropped message plus link
# jitter still reads current, while a real stall is caught quickly. A frozen
# pose corrupts the origin and heading the projection measures from, which
# grows the setpoint error without bound as the aircraft flies on.
_POSE_MAX_AGE_S = 0.5

# Attitude history. A detection batch reaches the loop a few hundred
# milliseconds after its frame was exposed, and a following drone pitches and
# yaws by several degrees in that time. A box is projected through the
# attitude at its frame's exposure, read from these samples: three seconds at
# up to 50 Hz, keyed by the flight controller's own time of each sample
# (``time_boot_ms``), so a delivery stall that hands the plugin a burst of
# samples at once still places each at its instant. A frame newer than the
# newest sample by more than the hold, one older than the history, or one
# inside a gap between two samples has no attitude of its own and takes the
# latest.
_ATTITUDE_HISTORY = 150
_ATTITUDE_HOLD_S = 0.1
_ATTITUDE_MAX_GAP_S = 0.25

# The flight-controller clock on the host clock. The offset (host arrival
# minus FC time) is the least one over the last OFFSET_WINDOW messages: the
# fastest delivery is the closest to the true offset. It is taken at once
# when it falls and rises no faster than MAX_OFFSET_RISE of the host time
# that passes, so a delivery stall longer than the window does not drag the
# offset up with it. An FC time stepping back by more than FC_RESTART_S is a
# flight-controller reboot and starts the estimate over.
OFFSET_WINDOW = 64
MAX_OFFSET_RISE = 0.05
FC_RESTART_S = 1.0

# Flight-controller arm + mode. HEARTBEAT is requested at 1 Hz, so a window
# sized like the pose one would report stale between every message. Three
# seconds is three missed heartbeats — the same "the link is gone" rule of
# thumb ground stations apply to a MAVLink system.
_FC_MAX_AGE_S = 3.0

# HEARTBEAT decode. MAV_MODE_FLAG_SAFETY_ARMED is bit 7 of base_mode.
_BASE_MODE_ARMED = 0x80
# MAV_AUTOPILOT_INVALID: the heartbeat of a component that is not a flight
# controller (a GCS, a gimbal, a companion). Only the autopilot's heartbeat
# says whether the vehicle is armed and in a guided mode.
_AP_INVALID = 8
# MAV_AUTOPILOT ids we can decode a guided/offboard mode for.
_AP_ARDUPILOTMEGA = 3
_AP_PX4 = 12
# ArduPilot custom_mode numbers are per vehicle firmware, so the guided
# check picks the table from the heartbeat's MAV_TYPE. Copter: GUIDED (4)
# and GUIDED_NOGPS (20). Plane (incl. QuadPlane): GUIDED (15); Plane's 4 is
# ACRO and 20 is QLAND. Rover/boat: GUIDED (15).
_ARDUCOPTER_GUIDED_MODES = frozenset({4, 20})
_ARDUPLANE_GUIDED_MODES = frozenset({15})
_ARDUROVER_GUIDED_MODES = frozenset({15})
# MAV_TYPE groups. Multirotor/heli: quadrotor, coaxial, helicopter,
# hexarotor, octorotor, tricopter, dodecarotor, decarotor.
_MAV_TYPES_COPTER = frozenset({2, 3, 4, 13, 14, 15, 29, 35})
# Fixed wing and the VTOL types ArduPlane reports for a QuadPlane.
_MAV_TYPES_PLANE = frozenset({1, 19, 20, 21, 22, 23, 24, 25})
# Ground rover and surface boat.
_MAV_TYPES_ROVER = frozenset({10, 11})
# PX4 packs the main mode into bits 16-23 of custom_mode; OFFBOARD is 6.
_PX4_MAIN_MODE_OFFBOARD = 6


def monotonic() -> float:
    """The one clock every freshness mark and window check in this plugin
    reads: ADOS time (``ados.sdk.clock``), the simulator's when the node
    follows it. Routed through a single function so the whole staleness
    surface can be driven from a test without sleeping through real windows."""
    return clock.now()


class FcClock:
    """The flight controller's boot clock mapped onto the plugin's clock,
    estimated from the ``time_boot_ms`` of the messages it streams."""

    __slots__ = ("_window", "_offset", "_moved_at", "_newest_fc")

    def __init__(self) -> None:
        self._window: deque[float] = deque(maxlen=OFFSET_WINDOW)
        self._offset: float | None = None
        self._moved_at = 0.0
        self._newest_fc = 0.0

    @property
    def offset_s(self) -> float | None:
        """Host time minus FC time, or None before the first message."""
        return self._offset

    def note(self, fc_s: float, arrival_s: float) -> None:
        """One message the FC stamped ``fc_s``, read at host ``arrival_s``."""
        if self._offset is not None and fc_s + FC_RESTART_S < self._newest_fc:
            self._window.clear()
            self._offset = None
        self._window.append(arrival_s - fc_s)
        least = min(self._window)
        if self._offset is None:
            self._newest_fc = fc_s
            self._offset = least
        else:
            if least > self._offset:
                rise = max(0.0, arrival_s - self._moved_at) * MAX_OFFSET_RISE
                self._offset = min(self._offset + rise, least)
            else:
                self._offset = least
            self._newest_fc = max(self._newest_fc, fc_s)
        self._moved_at = arrival_s

    def fc_s(self, host_s: float) -> float | None:
        """The host instant ``host_s`` on the FC clock, or None while the
        offset is unknown."""
        return None if self._offset is None else host_s - self._offset


def fc_time_s(msg: dict[str, Any]) -> float | None:
    """A message's ``time_boot_ms`` in seconds; None when absent or zero (a
    sender that does not stamp its messages)."""
    t = msg.get("time_boot_ms")
    if not isinstance(t, (int, float)) or t <= 0:
        return None
    return float(t) / 1000.0


def is_guided_mode(autopilot: int, custom_mode: int, mav_type: int) -> bool:
    """Whether ``custom_mode`` is a guided/offboard mode for this vehicle.

    Firmware- and vehicle-aware: ArduPilot picks the Copter, Plane or Rover
    mode table from ``mav_type``; PX4 decodes OFFBOARD from its main mode.
    An autopilot or vehicle class we do not decode returns False so the
    follow loop reports ``fc_guided`` honestly rather than claiming to
    command an FC that would ignore the setpoints.
    """
    if autopilot == _AP_PX4:
        return ((custom_mode >> 16) & 0xFF) == _PX4_MAIN_MODE_OFFBOARD
    if autopilot == _AP_ARDUPILOTMEGA:
        if mav_type in _MAV_TYPES_COPTER:
            return custom_mode in _ARDUCOPTER_GUIDED_MODES
        if mav_type in _MAV_TYPES_PLANE:
            return custom_mode in _ARDUPLANE_GUIDED_MODES
        if mav_type in _MAV_TYPES_ROVER:
            return custom_mode in _ARDUROVER_GUIDED_MODES
    return False


class Pose:
    """Latest FC pose cached from the MAVLink telemetry stream.

    Control runs in the flight controller's local NED frame: attitude from
    ATTITUDE, position and velocity from LOCAL_POSITION_NED. The two arrive on
    different messages at different rates and can stop independently, so they
    carry separate freshness gates rather than one shared mark, which
    whichever message was still flowing would keep refreshing, hiding the
    partial stall entirely.
    """

    __slots__ = (
        "roll",
        "pitch",
        "yaw",
        "north_m",
        "east_m",
        "down_m",
        "vn_mps",
        "ve_mps",
        "vd_mps",
        "attitude",
        "position",
        "_history",
    )

    def __init__(self, max_age_s: float = _POSE_MAX_AGE_S) -> None:
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.north_m = 0.0
        self.east_m = 0.0
        self.down_m = 0.0
        self.vn_mps = 0.0
        self.ve_mps = 0.0
        self.vd_mps = 0.0
        self.attitude = FreshnessGate(max_age_s)
        self.position = FreshnessGate(max_age_s)
        # (FC s, roll, pitch, yaw), oldest first.
        self._history: deque[tuple[float, float, float, float]] = deque(
            maxlen=_ATTITUDE_HISTORY
        )

    def set_attitude(
        self,
        roll: float,
        pitch: float,
        yaw: float,
        fc_s: float | None,
        arrival_s: float,
    ) -> None:
        """The latest ATTITUDE: its FC time (None when unstamped) and its
        arrival on the plugin's clock, which the freshness gate marks."""
        self.roll = roll
        self.pitch = pitch
        self.yaw = yaw
        self.attitude.mark(arrival_s)
        if fc_s is None:
            return
        h = self._history
        if h and fc_s <= h[-1][0]:
            if h[-1][0] - fc_s <= FC_RESTART_S:
                # A duplicate or a reordered sample: not a new instant.
                return
            # The FC restarted: its clock went back.
            h.clear()
        h.append((fc_s, roll, pitch, yaw))

    def attitude_at(self, t_s: float) -> tuple[float, float, float]:
        """Roll, pitch and yaw at ``t_s`` on the FC clock (a frame's
        exposure), interpolated between the samples around it; the latest
        attitude when the history does not cover that instant."""
        latest = (self.roll, self.pitch, self.yaw)
        h = self._history
        if not h or t_s < h[0][0] or t_s > h[-1][0] + _ATTITUDE_HOLD_S:
            return latest
        if t_s >= h[-1][0]:
            return h[-1][1:]
        i = bisect.bisect_right(h, t_s, key=lambda s: s[0])
        a, b = h[i - 1], h[i]
        span = b[0] - a[0]
        if span > _ATTITUDE_MAX_GAP_S:
            return latest
        f = (t_s - a[0]) / span
        dyaw = (b[3] - a[3] + math.pi) % (2.0 * math.pi) - math.pi
        return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * dyaw)

    def ready(self, now_monotonic_s: float) -> bool:
        """Whether BOTH halves of the pose are current enough to project
        through. Not "have we ever had a pose" — a pose the aircraft has
        since flown away from is worse than no pose, because it looks
        usable."""
        return self.attitude.is_fresh(now_monotonic_s) and self.position.is_fresh(
            now_monotonic_s
        )


class FcState:
    """Latest flight-controller arm + mode cached from HEARTBEAT.

    ``guided`` is True only when the autopilot is positively identified
    (ArduPilot or PX4) AND reports a mode that accepts companion position
    setpoints. An unknown autopilot or a non-guided mode leaves it False so
    the follow loop never claims to command an FC that would ignore it.

    Both bits are readings, not facts: they describe the FC as of the last
    HEARTBEAT. Once that heartbeat ages out they are no longer evidence of
    anything, so the accessors below report False rather than continuing to
    assert an arm state nothing has confirmed for seconds.
    """

    __slots__ = ("armed", "guided", "heartbeat", "disarm_seen")

    def __init__(self, max_age_s: float = _FC_MAX_AGE_S) -> None:
        self.armed = False
        self.guided = False
        self.heartbeat = FreshnessGate(max_age_s)
        # A disarmed HEARTBEAT has been seen since the plugin started, so the
        # next armed one is an arm, not a plugin restart mid-flight.
        self.disarm_seen = False

    def is_fresh(self, now_monotonic_s: float) -> bool:
        return self.heartbeat.is_fresh(now_monotonic_s)

    def armed_at(self, now_monotonic_s: float) -> bool:
        return self.armed and self.heartbeat.is_fresh(now_monotonic_s)

    def guided_at(self, now_monotonic_s: float) -> bool:
        return self.guided and self.heartbeat.is_fresh(now_monotonic_s)


# A LOCAL_POSITION_NED step this far (3-D) from where the reported velocity
# carried the vehicle since the previous sample is a jump of the frame (an
# EKF position reset, as on a switch between GNSS and external navigation),
# not flight. Samples further apart than the gap limit are not judged: over a
# longer gap a hard turn alone leaves more than the threshold between the
# path and the average of the two velocities.
FRAME_RESET_M = 1.0
_FRAME_RESET_MAX_GAP_S = 0.3


class FrameResetDetector:
    """Finds jumps of the local frame in the LOCAL_POSITION_NED stream, by
    the FC's own boot-time stamp."""

    __slots__ = ("_last",)

    def __init__(self) -> None:
        self._last: tuple[int, float, float, float, float, float, float] | None = None

    def step(
        self, t_ms: int, n: float, e: float, d: float, vn: float, ve: float, vd: float
    ) -> tuple[float, float, float] | None:
        """The jump ``(dn, de, dd)`` this sample shows, or ``None``."""
        last = self._last
        self._last = (t_ms, n, e, d, vn, ve, vd)
        if last is None or t_ms <= last[0]:
            return None
        dt = (t_ms - last[0]) / 1000.0
        if dt > _FRAME_RESET_MAX_GAP_S:
            return None
        jump = (
            n - (last[1] + (last[4] + vn) / 2.0 * dt),
            e - (last[2] + (last[5] + ve) / 2.0 * dt),
            d - (last[3] + (last[6] + vd) / 2.0 * dt),
        )
        if math.sqrt(sum(c * c for c in jump)) <= FRAME_RESET_M:
            return None
        return jump


class FcStateMixin:
    """The MAVLink handlers that keep the cached FC and pose state."""

    _ctx: Any
    _pose: Pose
    _fc: FcState
    _fc_clock: FcClock
    _arm_reset_task: asyncio.Task | None
    _frame_reset: FrameResetDetector
    _nav_feed: Any

    def _note_fc_time(self, msg: dict[str, Any], arrival_s: float) -> float | None:
        """Feed a message's ``time_boot_ms`` to the FC clock; its FC time."""
        fc_s = fc_time_s(msg)
        if fc_s is not None:
            self._fc_clock.note(fc_s, arrival_s)
        return fc_s

    def _on_heartbeat(self, delivery: dict[str, Any]) -> None:
        msg = mavlink_frames.decode_fields(delivery)
        if msg is None or int(msg.get("autopilot", _AP_INVALID)) == _AP_INVALID:
            return
        base_mode = int(msg.get("base_mode", 0) or 0)
        custom_mode = int(msg.get("custom_mode", 0) or 0)
        autopilot = int(msg["autopilot"])
        mav_type = int(msg.get("type", 0) or 0)
        was_armed = self._fc.armed
        self._fc.armed = bool(base_mode & _BASE_MODE_ARMED)
        self._fc.guided = is_guided_mode(autopilot, custom_mode, mav_type)
        self._fc.heartbeat.mark(monotonic())
        if not self._fc.armed:
            self._fc.disarm_seen = True
        elif not was_armed and self._fc.disarm_seen:
            self._on_armed()

    def _on_armed(self) -> None:
        """Every arm turns predictive search back on, so a search switched
        off for one flight never carries into the next unnoticed."""
        setter = getattr(getattr(self._ctx, "config", None), "set", None)
        if setter is None:
            return
        try:
            loop = asyncio.get_running_loop()
        except RuntimeError:
            return
        self._arm_reset_task = loop.create_task(setter("predictive_search", True))

    def _on_attitude(self, delivery: dict[str, Any]) -> None:
        msg = mavlink_frames.decode_fields(delivery)
        if msg is None:
            return
        # Marked separately from position: ATTITUDE and LOCAL_POSITION_NED
        # are different messages at different rates and either can stall on
        # its own. The freshness gate marks the arrival; the history keeps
        # the FC's own time of the sample.
        now = monotonic()
        fc_s = self._note_fc_time(msg, now)
        self._pose.set_attitude(
            float(msg["roll"]), float(msg["pitch"]), float(msg["yaw"]), fc_s, now
        )

    def _on_local_position(self, delivery: dict[str, Any]) -> None:
        # LOCAL_POSITION_NED: metres and m/s in the FC's local NED frame.
        msg = mavlink_frames.decode_fields(delivery)
        if msg is None:
            return
        self._pose.north_m = float(msg["x"])
        self._pose.east_m = float(msg["y"])
        self._pose.down_m = float(msg["z"])
        self._pose.vn_mps = float(msg["vx"])
        self._pose.ve_mps = float(msg["vy"])
        self._pose.vd_mps = float(msg["vz"])
        now = monotonic()
        self._note_fc_time(msg, now)
        self._pose.position.mark(now)
        jump = self._frame_reset.step(
            int(msg.get("time_boot_ms", 0) or 0),
            self._pose.north_m,
            self._pose.east_m,
            self._pose.down_m,
            self._pose.vn_mps,
            self._pose.ve_mps,
            self._pose.vd_mps,
        )
        if jump is not None:
            # Everything held in the local frame (the subject estimate, the
            # search anchor, a latched hover point) moves with it, so it
            # stays put in the world.
            if self._ctx is not None:
                self._ctx.log.warning(
                    "follow_me_frame_reset", dn=jump[0], de=jump[1], dd=jump[2]
                )
            self._on_frame_shift(*jump)

    def _on_gps_raw(self, delivery: dict[str, Any]) -> None:
        # The fix type tells whether the pilot flies at its GNSS-denied cap
        # (see :mod:`follow_me.speed_limit`).
        msg = mavlink_frames.decode_fields(delivery)
        if msg is None:
            return
        self._nav_feed.on_gps_fix(int(msg.get("fix_type", 0) or 0), monotonic())
