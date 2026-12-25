"""Per-model capability negotiation for the SIYI optical-pod line.

Every SIYI pod answers the same hardware-id request (command 0x02) with an
ASCII string whose first two characters are the model code in hexadecimal. The
driver resolves that code to a :class:`CapabilityProfile` and then gates every
control, UI surface, and MAVLink message on the profile, so one plugin drives an
A2 mini (a fixed EO camera) and a ZT30 (a four-sensor pod) from the same code
with no per-model branches in the call sites.

A code that is not in the table, and a pod that never answers the query at all,
both resolve to :data:`FALLBACK_PROFILE`, which supports nothing: an
unidentified device has no known mechanical range and no known feature set, and
guessing one drives it against limits that belong to no real model.
"""

from __future__ import annotations

import string
from dataclasses import dataclass, field

# Hardware-id codes of the SIYI SDK's model table.
HW_A2_MINI = 0x75
HW_A8_MINI = 0x73
HW_ZR10 = 0x6B
HW_ZR30 = 0x78
HW_ZT6 = 0x83
HW_ZT30 = 0x7A

# The highest factor the absolute-zoom command carries.
_ABSOLUTE_ZOOM_MAX = 30.0


@dataclass(frozen=True)
class CapabilityProfile:
    """What one pod model can physically do."""

    model: str
    hw_id: int | None
    yaw_min_deg: float
    yaw_max_deg: float
    pitch_min_deg: float
    pitch_max_deg: float
    has_gimbal_control: bool
    has_optical_zoom: bool
    max_zoom: float
    has_thermal: bool
    has_laser: bool
    # Physical sensors the pod carries: a subset of eo_zoom / eo_wide / ir.
    sensors: tuple[str, ...] = field(default_factory=tuple)
    known: bool = True

    def supports(self, feature: str) -> bool:
        """Feature gate used by the pod facade and the surfaces.

        ``feature`` is one of: gimbal, zoom, thermal, laser.
        """
        return {
            "gimbal": self.has_gimbal_control,
            # Any zoom (optical or digital); the console distinguishes them via
            # ``has_optical_zoom``.
            "zoom": self.max_zoom > 1.0,
            "thermal": self.has_thermal,
            "laser": self.has_laser,
        }.get(feature, False)


# The lineup. Ranges, sensor sets and the commands each model answers follow the
# published SIYI SDK document; only the ZT30 has a rangefinder.
PROFILES: dict[int, CapabilityProfile] = {
    HW_A2_MINI: CapabilityProfile(
        model="A2 mini",
        hw_id=HW_A2_MINI,
        yaw_min_deg=0.0,
        yaw_max_deg=0.0,  # fixed mount
        pitch_min_deg=-90.0,
        pitch_max_deg=25.0,
        has_gimbal_control=False,
        has_optical_zoom=False,
        max_zoom=1.0,
        has_thermal=False,
        has_laser=False,
        sensors=("eo_zoom",),
    ),
    HW_A8_MINI: CapabilityProfile(
        model="A8 mini",
        hw_id=HW_A8_MINI,
        yaw_min_deg=-135.0,
        yaw_max_deg=135.0,
        pitch_min_deg=-90.0,
        pitch_max_deg=25.0,
        has_gimbal_control=True,
        has_optical_zoom=False,  # digital only
        max_zoom=6.0,
        has_thermal=False,
        has_laser=False,
        sensors=("eo_zoom",),
    ),
    HW_ZR10: CapabilityProfile(
        model="ZR10",
        hw_id=HW_ZR10,
        yaw_min_deg=-135.0,
        yaw_max_deg=135.0,
        pitch_min_deg=-90.0,
        pitch_max_deg=25.0,
        has_gimbal_control=True,
        has_optical_zoom=True,
        max_zoom=_ABSOLUTE_ZOOM_MAX,
        has_thermal=False,
        has_laser=False,
        sensors=("eo_zoom",),
    ),
    HW_ZR30: CapabilityProfile(
        model="ZR30",
        hw_id=HW_ZR30,
        yaw_min_deg=-270.0,
        yaw_max_deg=270.0,
        pitch_min_deg=-90.0,
        pitch_max_deg=25.0,
        has_gimbal_control=True,
        has_optical_zoom=True,
        max_zoom=_ABSOLUTE_ZOOM_MAX,
        has_thermal=False,
        has_laser=False,
        sensors=("eo_zoom",),
    ),
    HW_ZT6: CapabilityProfile(
        model="ZT6",
        hw_id=HW_ZT6,
        yaw_min_deg=-135.0,
        yaw_max_deg=135.0,
        pitch_min_deg=-90.0,
        pitch_max_deg=25.0,
        has_gimbal_control=True,
        has_optical_zoom=False,
        max_zoom=1.0,
        has_thermal=True,
        has_laser=False,
        sensors=("eo_zoom", "ir"),
    ),
    HW_ZT30: CapabilityProfile(
        model="ZT30",
        hw_id=HW_ZT30,
        yaw_min_deg=-360.0,  # limitless yaw
        yaw_max_deg=360.0,
        pitch_min_deg=-90.0,
        pitch_max_deg=25.0,
        has_gimbal_control=True,
        has_optical_zoom=True,
        max_zoom=_ABSOLUTE_ZOOM_MAX,
        has_thermal=True,
        has_laser=True,
        sensors=("eo_zoom", "eo_wide", "ir"),
    ),
}

# The fallback for a pod that has not identified itself: a device that has not
# answered the hardware-id query has no known mechanical range, no known sensor
# set and no known feature set, so it supports nothing and is flagged unknown.
# Assuming a gimbal-capable profile here would drive an unidentified device
# against limits that belong to no real model — and on a non-SIYI listener it
# would spray SDK frames at an unrelated service. Every control stays closed
# until the pod says what it is.
FALLBACK_PROFILE = CapabilityProfile(
    model="Unknown SIYI pod",
    hw_id=None,
    yaw_min_deg=0.0,
    yaw_max_deg=0.0,
    pitch_min_deg=0.0,
    pitch_max_deg=0.0,
    has_gimbal_control=False,
    has_optical_zoom=False,
    max_zoom=1.0,
    has_thermal=False,
    has_laser=False,
    sensors=(),
    known=False,
)


def resolve_hardware_code(reply_data: bytes) -> int | None:
    """The model code of a hardware-id (0x02) reply.

    The reply is a string such as ``"8302202229"``: the bytes ``38 33`` spell
    the code 0x83. ``None`` when it does not start with two hexadecimal
    characters, so nothing is known about the device that sent it.
    """
    code = reply_data[:2].decode("ascii", errors="replace")
    if len(code) != 2 or any(c not in string.hexdigits for c in code):
        return None
    return int(code, 16)


def profile_for(hw_code: int | None) -> CapabilityProfile:
    """Resolve a hardware code to its capability profile (or the fallback)."""
    if hw_code is None:
        return FALLBACK_PROFILE
    return PROFILES.get(hw_code, FALLBACK_PROFILE)
