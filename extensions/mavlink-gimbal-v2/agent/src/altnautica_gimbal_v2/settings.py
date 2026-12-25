"""The operator's gimbal settings: which keys there are, the range each accepts,
and the aim model they make.

The control loop re-reads them once a second, so a changed travel limit or aim
gain applies to the next command without a restart.
"""

from __future__ import annotations

import logging
import math
from typing import Any

from altnautica_gimbal_v2.aim import AimConfig, FrameOptics

log = logging.getLogger("altnautica_gimbal_v2.plugin")

# The travel limits: default, lowest and highest value, in degrees.
LIMITS: dict[str, tuple[float, float, float | None]] = {
    "pitch_min_deg": (-90.0, -180.0, 0.0),
    "pitch_max_deg": (30.0, 0.0, 180.0),
    "yaw_min_deg": (-180.0, -360.0, 0.0),
    "yaw_max_deg": (180.0, 0.0, 360.0),
    "roll_min_deg": (-45.0, -90.0, 0.0),
    "roll_max_deg": (45.0, 0.0, 90.0),
}

_NUMBERS: dict[str, tuple[float, float, float | None]] = {
    **LIMITS,
    "camera_frame_width": (1280.0, 1.0, None),
    "camera_frame_height": (720.0, 1.0, None),
    "camera_hfov_deg": (66.0, 1.0, 180.0),
    "camera_vfov_deg": (41.0, 1.0, 180.0),
    "aim_gain": (0.3, 0.05, 1.0),
    "aim_deadband_frac": (0.04, 0.0, 0.3),
}

_SWITCHES = ("aim_invert_pitch", "aim_invert_yaw")

CAMERA_KEY = "designate_camera"

SETTING_KEYS = (*_NUMBERS, *_SWITCHES, CAMERA_KEY)

# Up to 1.5 the travel limits were stored as one map under this key.
_NESTED_LIMITS = "limits"

# Set once the stored pitch invert means "against the MAVLink sign". Up to 1.6
# the aim loop tilted away from the target unless the invert was on.
_PITCH_SIGN_CARRIED = "aim_pitch_sign_carried"


class SettingsReader:
    """Reads the settings from the plugin's live config."""

    def __init__(self, config: Any) -> None:
        self._config = config
        # The value last refused per key, so a bad one is logged once and not
        # every second.
        self._refused: dict[str, Any] = {}

    async def read(self) -> dict[str, Any]:
        """Every setting by key. The GCS bounds what an operator types; an MCP
        client, a restored config file or a direct write is not bounded, so
        each number is checked here before it reaches a gimbal command."""
        settings: dict[str, Any] = {}
        for key, (default, low, high) in _NUMBERS.items():
            settings[key] = self._bounded(key, await self._get(key, default), default, low, high)
        for key in _SWITCHES:
            settings[key] = bool(await self._get(key, False))
        settings[CAMERA_KEY] = await self._get(CAMERA_KEY, "auto")
        return settings

    async def carry_nested_limits(self) -> None:
        """Move travel limits stored as one map to their own keys, once. A key
        that already holds a value keeps it."""
        nested = await self._config.get(_NESTED_LIMITS, None)
        if not isinstance(nested, dict):
            return
        for key in LIMITS:
            if key not in nested or await self._config.get(key, None) is not None:
                continue
            try:
                await self._config.set(key, nested[key])
            except Exception as exc:  # noqa: BLE001
                log.warning("gimbal %s=%r could not be carried over: %s", key, nested[key], exc)
        await self._config.set(_NESTED_LIMITS, None)

    async def carry_pitch_invert(self) -> None:
        """Turn off, once, a pitch invert that was on to make the aim loop tilt
        the right way. The loop now does that by itself."""
        if await self._config.get(_PITCH_SIGN_CARRIED, None):
            return
        if await self._config.get("aim_invert_pitch", None):
            await self._config.set("aim_invert_pitch", False)
        await self._config.set(_PITCH_SIGN_CARRIED, True)

    async def _get(self, key: str, default: Any) -> Any:
        value = await self._config.get(key, self._config.static(key, default))
        return default if value is None else value

    def _bounded(
        self, key: str, raw: Any, default: float, low: float, high: float | None
    ) -> float:
        """``raw`` as a number in ``[low, high]``, else the default. Clamping
        would leave the aim model on geometry the operator never chose."""
        try:
            value = float(raw)
        except (TypeError, ValueError):
            value = math.nan
        if math.isfinite(value) and value >= low and (high is None or value <= high):
            self._refused.pop(key, None)
            return value
        if self._refused.get(key) != raw:
            self._refused[key] = raw
            log.warning(
                "gimbal config %s=%r is outside %s to %s; using %s",
                key,
                raw,
                low,
                "any" if high is None else high,
                default,
            )
        return default


def aim_config(settings: dict[str, Any]) -> AimConfig:
    """The aim model the settings make."""
    return AimConfig(
        optics=FrameOptics(
            width=settings["camera_frame_width"],
            height=settings["camera_frame_height"],
            hfov_deg=settings["camera_hfov_deg"],
            vfov_deg=settings["camera_vfov_deg"],
        ),
        gain=settings["aim_gain"],
        deadband_frac=settings["aim_deadband_frac"],
        invert_pitch=settings["aim_invert_pitch"],
        invert_yaw=settings["aim_invert_yaw"],
        pitch_min_deg=settings["pitch_min_deg"],
        pitch_max_deg=settings["pitch_max_deg"],
        yaw_min_deg=settings["yaw_min_deg"],
        yaw_max_deg=settings["yaw_max_deg"],
    )
