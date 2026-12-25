"""The follow camera: where it pointed and how wide it saw when a frame was
exposed, and that instant.

The agent reads each camera's pose at the exposure of every frame and stamps
it on the detection batch (``camera_pose``): the boresight, whether a gimbal
carries the camera, and the field of view after zoom. A camera whose field of
view or mount pitch is not in the camera roster is not calibrated, and nothing
is ranged through it, unless the operator's ``camera_hfov_deg`` and
``mount_pitch_deg`` settings give what is missing for a camera fixed to the
airframe.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from ados.sdk.vision import CameraPose

from follow_me.projection import CameraAttitude
from follow_me.state import (
    HOLD_CAMERA_POSE_UNKNOWN,
    HOLD_CAMERA_UNCALIBRATED,
    HOLD_GIMBAL_UNKNOWN,
    HOLD_ZOOM_UNKNOWN,
    HOLD_ZOOMED_IN,
)

GEOMETRY_ROSTER = "roster"
GEOMETRY_SETTINGS = "settings"

# A zoom factor above this is zoomed in; the rest absorbs a lens reporting its
# wide end a hair above 1.
_ZOOM_WIDE_MAX = 1.02

# A sensor stamp further than this from the host stamp mapped onto the
# flight-controller clock is on some other clock and is not used.
SENSOR_STAMP_MAX_SKEW_S = 1.0


@dataclass(frozen=True)
class FollowCamera:
    """The follow camera at one frame's exposure. ``pose`` is the agent's
    (``None`` when none covers the frame); the angles and the field of view are
    what the follow projects with, ``None`` where nothing gives them."""

    pose: CameraPose | None = None
    hfov_deg: float | None = None
    # Negative looks down, as in the pose.
    pitch_deg: float | None = None
    yaw_deg: float | None = None
    # Where the field of view and the pitch came from; None while either is
    # missing.
    source: str | None = None

    @property
    def usable(self) -> bool:
        """Whether a box of this camera can be placed in the world."""
        return self.range_refusal() is None

    @property
    def gimbal(self) -> bool:
        """Whether a gimbal carries the camera."""
        return self.pose is not None and self.pose.gimbal

    def range_refusal(self) -> str | None:
        """Why no range can be read through this camera, as a hold reason."""
        if self.pose is None:
            return HOLD_CAMERA_POSE_UNKNOWN
        if self.source is None and not self.pose.calibrated:
            return HOLD_CAMERA_UNCALIBRATED
        if self.pitch_deg is None or self.yaw_deg is None:
            return HOLD_GIMBAL_UNKNOWN if self.gimbal else HOLD_CAMERA_UNCALIBRATED
        return HOLD_ZOOM_UNKNOWN if self.hfov_deg is None else None

    def engage_refusal(self) -> str | None:
        """Why the follow must not take the vehicle on this camera: no range,
        or a lens zoomed in, whose narrow view loses a subject at the first
        turn."""
        refusal = self.range_refusal()
        if refusal is not None:
            return refusal
        assert self.pose is not None
        if self.pose.zoom is None:
            return HOLD_ZOOM_UNKNOWN
        return HOLD_ZOOMED_IN if self.pose.zoom > _ZOOM_WIDE_MAX else None

    def attitude(self, vehicle_rpy: tuple[float, float, float]) -> CameraAttitude:
        """The camera's attitude on a vehicle at ``vehicle_rpy`` (radians);
        only for a :attr:`usable` camera."""
        assert self.pose is not None and self.pitch_deg is not None and self.yaw_deg is not None
        return CameraAttitude(
            roll_rad=vehicle_rpy[0],
            pitch_rad=vehicle_rpy[1],
            yaw_rad=vehicle_rpy[2],
            camera_pitch_deg=self.pitch_deg,
            camera_yaw_deg=self.yaw_deg,
            stabilised=self.pose.stabilised,
            yaw_from_north=self.pose.yaw_frame == "earth",
        )


NO_CAMERA = FollowCamera()


def _finite(v: Any) -> float | None:
    if v is None or isinstance(v, bool):
        return None
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return f if math.isfinite(f) else None


def _hfov(v: Any) -> float | None:
    f = _finite(v)
    return f if f is not None and 1.0 <= f <= 179.0 else None


def _pitch(v: Any) -> float | None:
    f = _finite(v)
    return f if f is not None and -90.0 <= f <= 90.0 else None


def zoomed_hfov_deg(hfov_deg: float, zoom: float) -> float:
    """The field of view left of ``hfov_deg`` at ``zoom``."""
    half = math.tan(math.radians(hfov_deg) / 2.0) / zoom
    return math.degrees(2.0 * math.atan(half))


def follow_camera(batch: Any, cfg: Any) -> FollowCamera:
    """The camera of ``batch`` (``None`` before the first), with the
    operator's settings (``cfg``, a FollowConfig or ``None``) filling what the
    roster leaves out for a camera fixed to the airframe. The
    ``mount_pitch_deg`` setting is the tilt below the horizon, positive
    down."""
    pose: CameraPose | None = getattr(batch, "camera_pose", None)
    if pose is None:
        return NO_CAMERA
    hfov, pitch, yaw = _hfov(pose.hfov_deg), _finite(pose.pitch_deg), _finite(pose.yaw_deg)
    source: str | None = GEOMETRY_ROSTER if pose.calibrated else None
    if not pose.calibrated and not pose.gimbal:
        set_hfov = _hfov(getattr(cfg, "camera_hfov_deg", None))
        set_down = _pitch(getattr(cfg, "mount_pitch_deg", None))
        if hfov is None and set_hfov is not None and pose.zoom:
            hfov = zoomed_hfov_deg(set_hfov, pose.zoom)
        if pitch is None and set_down is not None:
            pitch, yaw = -set_down, 0.0 if yaw is None else yaw
        if hfov is not None and pitch is not None:
            source = GEOMETRY_SETTINGS
    return FollowCamera(pose=pose, hfov_deg=hfov, pitch_deg=pitch, yaw_deg=yaw, source=source)


def sensor_ts_ms(batch: Any) -> int | None:
    """The frame's sensor-clock stamp, or None."""
    v = _finite(getattr(batch, "ts_sensor_ms", None))
    return None if v is None or v <= 0 else int(v)


def exposure_fc_s(
    ts_ms: int, ts_sensor_ms: int | None, offset_s: float | None
) -> float | None:
    """A frame's exposure on the flight-controller clock, seconds.

    ``ts_ms`` is the host monotonic stamp; ``offset_s`` the host-minus-FC
    clock offset (None while unknown). The sensor stamp is used when it lies
    within :data:`SENSOR_STAMP_MAX_SKEW_S` of the host stamp mapped onto the
    FC clock (a simulator camera stamps its frames with the FC's time and its
    host stamp is the frame's late arrival); otherwise the mapped host stamp.
    """
    if offset_s is None or ts_ms <= 0:
        return None
    mapped = ts_ms / 1000.0 - offset_s
    if ts_sensor_ms is not None:
        sensor = ts_sensor_ms / 1000.0
        if abs(sensor - mapped) <= SENSOR_STAMP_MAX_SKEW_S:
            return sensor
    return mapped


__all__ = [
    "GEOMETRY_ROSTER",
    "GEOMETRY_SETTINGS",
    "NO_CAMERA",
    "FollowCamera",
    "exposure_fc_s",
    "follow_camera",
    "sensor_ts_ms",
    "zoomed_hfov_deg",
]
