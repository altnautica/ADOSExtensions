"""Visual-servo aim controller for the gimbal (pure, no I/O).

Given a detected target's bounding box in the camera frame, the
controller nudges an absolute gimbal pitch/yaw setpoint so the target
drifts toward the frame centre. It is a small incremental controller,
not a full PID: each call moves the commanded angle by a gain-scaled
fraction of the current angular error, and the commanded angle is the
running integral of those nudges, seeded from the angle the gimbal
reports. In closed loop (the gimbal moves, the camera re-centres the
target) the pixel error shrinks each step, so the commanded angle
converges and the per-step nudge decays to zero.

* A dead-band around centre returns ``None`` (no command) so a
  well-centred target does not produce jitter commands.
* ``gain`` defaults to a conservative 0.3 so the loop is stable and does
  not overshoot when the closed-loop model does not perfectly match the
  physical optics.
* Every commanded angle is clamped to the configured pitch/yaw limits.

Signs follow the MAVLink gimbal protocol: positive pitch looks up and
positive yaw turns right, while image rows count down. A target below the
centre therefore lowers the pitch. ``invert_pitch`` / ``invert_yaw`` are
for a camera mounted upside down or mirrored.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class FrameOptics:
    """The frame the bounding boxes are expressed in: its size in pixels and
    the camera's fields of view, which map a pixel offset to an angle."""

    width: float
    height: float
    hfov_deg: float
    vfov_deg: float


@dataclass
class AimConfig:
    """Static configuration for :class:`GimbalAimController`.

    ``optics`` holds what applies when a detection batch does not carry its
    own frame size or field of view. The pitch / yaw limits bound the
    commanded angle and normally mirror the driver's own clamp so the
    controller model and the driver agree.
    """

    optics: FrameOptics
    gain: float = 0.3
    deadband_frac: float = 0.04
    invert_pitch: bool = False
    invert_yaw: bool = False
    pitch_min_deg: float = -90.0
    pitch_max_deg: float = 30.0
    yaw_min_deg: float = -180.0
    yaw_max_deg: float = 180.0


# Scale that turns the per-step angular error (degrees) into a rate command
# (degrees/second) for the rate-control mode. A conservative constant so the
# rate servo is stable; the gimbal integrates the rate against its own clock.
_RATE_SCALE_HZ = 5.0


def _clamp(value: float, lo: float, hi: float) -> float:
    if value < lo:
        return lo
    if value > hi:
        return hi
    return value


class GimbalAimController:
    """Incremental absolute-angle visual servo. Pure and unit-testable.

    Holds the running commanded pitch/yaw. :meth:`seed` starts them at the
    gimbal's reported angle and :meth:`update` advances them toward centring
    the given box.
    """

    def __init__(self, config: AimConfig) -> None:
        self._cfg = config
        self.cmd_pitch: float = 0.0
        self.cmd_yaw: float = 0.0

    def configure(self, config: AimConfig) -> None:
        """Take new settings. The commanded angle stays where it is, inside
        the new limits."""
        self._cfg = config
        self.seed(self.cmd_pitch, self.cmd_yaw)

    def seed(self, pitch_deg: float, yaw_deg: float) -> None:
        """Continue from this angle, held inside the limits."""
        cfg = self._cfg
        self.cmd_pitch = _clamp(pitch_deg, cfg.pitch_min_deg, cfg.pitch_max_deg)
        self.cmd_yaw = _clamp(yaw_deg, cfg.yaw_min_deg, cfg.yaw_max_deg)

    def optics(self, batch: Any) -> FrameOptics:
        """The optics of the frame ``batch`` was detected in.

        The size and the horizontal field of view (as zoomed when the frame was
        exposed) come from the batch, and the vertical one follows from them
        (square pixels). What the batch leaves out comes from the settings.
        """
        fallback = self._cfg.optics
        width = getattr(batch, "frame_width", None)
        height = getattr(batch, "frame_height", None)
        if not width or not height or width < 0 or height < 0:
            width, height = fallback.width, fallback.height
        hfov = getattr(getattr(batch, "camera_pose", None), "hfov_deg", None)
        if hfov is None or not 0.0 < hfov < 180.0:
            return FrameOptics(width, height, fallback.hfov_deg, fallback.vfov_deg)
        half_vertical = math.atan(math.tan(math.radians(hfov) / 2.0) * height / width)
        return FrameOptics(width, height, hfov, 2.0 * math.degrees(half_vertical))

    def _error_deg(self, bbox: Any, optics: FrameOptics) -> tuple[float, float] | None:
        """How far the gimbal must turn to centre ``bbox``: pitch (positive
        up) and yaw (positive right), in degrees.

        ``None`` when no command should be sent this step: the target is
        inside the dead-band (already centred). Shared by :meth:`update`
        (position servo) and :meth:`rate` (rate servo) so both use one error
        model.
        """

        cfg = self._cfg
        w, h = float(optics.width), float(optics.height)

        # Box centre, clamped into the frame so a partially-out-of-frame
        # box cannot drive the normalized offset past the frame edge.
        cx = _clamp(float(bbox.x) + float(bbox.width) / 2.0, 0.0, w)
        cy = _clamp(float(bbox.y) + float(bbox.height) / 2.0, 0.0, h)

        # Offset from centre in [-1, 1]: positive right, positive down.
        nx = (cx - w / 2.0) / (w / 2.0)
        ny = (cy - h / 2.0) / (h / 2.0)

        if abs(nx) < cfg.deadband_frac and abs(ny) < cfg.deadband_frac:
            # On target: hold, emit no command (avoids centre jitter).
            return None
        yaw = nx * (optics.hfov_deg / 2.0)
        pitch = -ny * (optics.vfov_deg / 2.0)
        return (
            -pitch if cfg.invert_pitch else pitch,
            -yaw if cfg.invert_yaw else yaw,
        )

    def update(self, bbox: Any, optics: FrameOptics) -> tuple[float, float] | None:
        """Advance the commanded angle toward centring ``bbox``.

        ``bbox`` is any object exposing ``x`` / ``y`` / ``width`` /
        ``height`` (pixels, origin top-left, in the ``optics`` frame).
        Returns the new ``(cmd_pitch, cmd_yaw)`` in degrees, or ``None``
        inside the dead-band, in which case the gimbal holds.
        """

        err = self._error_deg(bbox, optics)
        if err is None:
            return None
        gain = self._cfg.gain
        self.seed(self.cmd_pitch + gain * err[0], self.cmd_yaw + gain * err[1])
        return (self.cmd_pitch, self.cmd_yaw)

    def rate(self, bbox: Any, optics: FrameOptics) -> tuple[float, float] | None:
        """A proportional angular rate (deg/s) that drives ``bbox`` toward
        the frame centre, for the rate-control mode.

        Same error model and signs as :meth:`update`, but returns a rate
        command instead of an integrated absolute angle, so the gimbal slews
        continuously toward the target rather than to a computed setpoint.
        Returns ``(pitch_rate, yaw_rate)`` in degrees/second, or ``None``
        inside the dead-band. The rate is not integrated here; the gimbal
        device integrates it against its own clock.
        """

        err = self._error_deg(bbox, optics)
        if err is None:
            return None
        scale = self._cfg.gain * _RATE_SCALE_HZ
        return (scale * err[0], scale * err[1])


__all__ = ["AimConfig", "FrameOptics", "GimbalAimController"]
