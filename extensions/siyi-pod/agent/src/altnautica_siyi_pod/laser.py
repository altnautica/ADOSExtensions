"""The laser rangefinder: firing it, and placing what it hit on the map.

A range alone is always reported. A position is resolved only from a gimbal
angle and an aircraft pose of the same moment as the shot; without them the
shot has a range and no position, and the reason says which one was missing.
"""

from __future__ import annotations

import logging
import time
from typing import Any

from altnautica_siyi_pod.geolocation import geolocate

log = logging.getLogger(__name__)

# How far from the shot the gimbal angle and the aircraft pose may be, seconds.
POSE_MAX_AGE_S = 0.5


class LaserRefused(Exception):
    """The rangefinder gave no range; the text says why."""


class LaserDisarmed(LaserRefused):
    """The rangefinder was asked to fire while the operator has not armed it."""


class LaserNoReturn(LaserRefused):
    """The laser fired and nothing it can measure came back."""


LASER_DISARMED_REASON = "The rangefinder is not armed; arm it in the pod settings"
LASER_NO_RETURN_REASON = "No return: the laser measures between 5 and 1200 metres"


class VehiclePose:
    """The flight controller's latest heading and position, each with when it
    arrived (monotonic seconds, ``None`` before the first)."""

    __slots__ = ("yaw_deg", "yaw_at", "lat_deg", "lon_deg", "rel_alt_m", "position_at")

    def __init__(self) -> None:
        self.yaw_deg = 0.0
        self.yaw_at: float | None = None
        self.lat_deg = 0.0
        self.lon_deg = 0.0
        self.rel_alt_m = 0.0
        self.position_at: float | None = None

    def set_heading(self, yaw_deg: float) -> None:
        self.yaw_deg = yaw_deg
        self.yaw_at = time.monotonic()

    def set_position(self, lat_deg: float, lon_deg: float, rel_alt_m: float) -> None:
        # A flight controller without a position reports zero for both.
        if lat_deg == 0.0 and lon_deg == 0.0:
            return
        self.lat_deg = lat_deg
        self.lon_deg = lon_deg
        self.rel_alt_m = rel_alt_m
        self.position_at = time.monotonic()


def _stale(at: float | None, now: float) -> bool:
    return at is None or now - at > POSE_MAX_AGE_S


class LaserMixin:
    """Fires the rangefinder.

    Mixed into :class:`~altnautica_siyi_pod.plugin.SiyiPodPlugin`, which owns
    ``_pod``, ``_pose`` and ``_state`` and supplies ``_cfg``.
    """

    # The position of the last shot, or why it has none.
    _last_laser_target: dict[str, Any] | None
    _laser_target_refusal: str | None

    async def _measure_laser(self) -> float:
        """Fire the rangefinder and resolve where it hit. Returns the measured
        slant range. Shared by the laser-fire one-shot and the laser/geolocate
        tools.

        Refuses with :class:`LaserDisarmed` unless the operator has armed the
        rangefinder (``laser_enabled``), read fresh rather than from the cache
        so a disarm takes effect at once."""
        pod = self._pod
        assert pod is not None
        armed = await self._cfg("laser_enabled", False) is True
        self._state.laser_enabled = armed
        if not armed:
            raise LaserDisarmed(LASER_DISARMED_REASON)
        self._last_laser_target = None
        range_m = await pod.read_laser_range()
        fired_at = time.monotonic()
        self._state.laser_range_m = range_m
        self._state.laser_range_at = int(time.time() * 1000)
        if range_m is None:
            raise LaserNoReturn(LASER_NO_RETURN_REASON)
        self._laser_target_refusal = await self._locate(range_m, fired_at)
        return range_m

    async def _locate(self, range_m: float, fired_at: float) -> str | None:
        """Set ``_last_laser_target`` to where the shot hit, or return why it
        cannot be placed."""
        try:
            gimbal = await self._pod.read_attitude()
        except Exception:  # noqa: BLE001
            log.debug("siyi attitude read after a shot failed", exc_info=True)
            return "the pod did not report where it was pointing"
        now = time.monotonic()
        if now - fired_at > POSE_MAX_AGE_S:
            return "the pod reported where it was pointing too late"
        pose = self._pose
        if _stale(pose.position_at, now):
            return "no current vehicle position for geolocation"
        if _stale(pose.yaw_at, now):
            return "no current vehicle heading for geolocation"
        target = geolocate(
            vehicle_lat_deg=pose.lat_deg,
            vehicle_lon_deg=pose.lon_deg,
            vehicle_rel_alt_m=pose.rel_alt_m,
            vehicle_yaw_deg=pose.yaw_deg,
            gimbal_yaw_deg=gimbal.yaw_deg,
            gimbal_pitch_deg=gimbal.pitch_deg,
            slant_range_m=range_m,
        )
        self._last_laser_target = {
            "lat_deg": target.lat_deg,
            "lon_deg": target.lon_deg,
            "rel_alt_m": target.rel_alt_m,
            "slant_range_m": target.slant_range_m,
            "bearing_deg": target.bearing_deg,
        }
        return None
