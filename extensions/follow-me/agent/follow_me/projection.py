"""Image-to-world projection and range estimation for the follow loop.

Pure math, no IPC. Given the tracked subject's bounding box, the camera
intrinsics (derived from a horizontal field of view), the vehicle attitude,
the camera mount or gimbal angles and the height above ground, this resolves
where the subject stands relative to the vehicle in the flight controller's
local NED frame, with an honest range uncertainty.

The pipeline:

1. A pinhole model turns the box **bottom-centre** (the subject's feet, the
   point that actually touches the ground) into a unit ray in the camera
   optical frame.
2. The ray is rotated by the camera's own pitch and yaw, then, for a camera
   the airframe carries, by the vehicle's attitude. A stabilised gimbal holds
   its pitch against the horizon, so there only a heading is added.
3. Up to three independent range cues are formed:

   * ``ground``: the ray intersected with flat ground ``agl_m`` below the
     vehicle. Its error grows with the height error over the tangent of the
     depression angle, so a height the rangefinder reads now is trusted far
     more than one held from its last reading or taken from the EKF.
   * ``box_height``: an adult subject is about 1.70 m tall, so the slant
     range is ``f_y * 1.70 / h_px``. Only used when the box touches no frame
     edge (a clipped box is shorter than the subject).
   * ``lidar``: the planar scan return at the subject's bearing, accepted only
     when it agrees with the other cues within 25 % and the beam is between
     :data:`LIDAR_BODY_MIN_M` and the subject's height above the ground at
     that range. A planar scanner at follow height passes over the subject
     unless the vehicle leans toward it, and what it then sees is the scenery.

4. The cues are fused by inverse variance. The fused horizontal range and the
   feet-ray bearing give the subject's north/east offset from the vehicle.

All angles are radians internally; attitude is radians (as in the MAVLink
ATTITUDE message) and camera angles are degrees at the public edges.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from follow_me.height import AGL_HELD, AGL_RANGEFINDER
from follow_me.ranging import (
    RangeCue,
    Scan,
    fuse,
    fused_noise,
    lidar_range_at,
    range_bearing_covariance,
)

# Nominal adult standing height, metres. The box-height range cue and the
# predicted box drawn while coasting both use it.
SUBJECT_HEIGHT_M = 1.70
# Width-to-height ratio of a standing person's box, for the predicted box.
SUBJECT_ASPECT = 0.41

# Height-error sigma of each AGL source, metres. A downward ToF rangefinder is
# good to a few centimetres; a ground level held through a dropout is off by
# what the ground rose or fell since; the EKF height drifts and does not
# follow the terrain at all.
_AGL_SIGMA_RANGEFINDER_M = 0.3
_AGL_SIGMA_HELD_M = 1.0
_AGL_SIGMA_EKF_M = 1.5
# Proportional floor on the ground cue: pixel quantisation, lens distortion
# and attitude error grow with range.
_GROUND_SIGMA_FRAC = 0.05
# The box-height cue's error, a share of the range: what the detector's box
# adds, and what the 1.70 m height it assumes does. A rendered forest walk's
# detector boxes were 7-8 % off the walker's true box height (1 sigma),
# 4.6-4.9 % from one frame to the next; real people's height and posture
# spread about 12 % round 1.70 m among adults (more for a child or someone
# crouching), which ranges a person short of 1.70 m long. Both together
# (14 %) weigh the cue against the ground cue; only the detector's part
# changes from frame to frame, and the subject filter fuses each fix with
# that (the height's part is the same in every frame: it scales the range
# and the walk alike, and fused as noise it held a walker's speed 18 %
# short a second into the track). Against an EKF height (the ground
# cue's error 1.5 m over the depression's tangent) the box carries most of
# the weight (85 % at 10 m from 5 m up).
_BOX_DETECTOR_FRAC = 0.08
_BOX_PERSON_FRAC = 0.12
_BOX_SIGMA_FRAC = math.hypot(_BOX_DETECTOR_FRAC, _BOX_PERSON_FRAC)
# A return off the subject is anywhere on a moving body and its clothes.
_LIDAR_SIGMA_M = 0.3
# The lowest beam that hits the subject rather than the ground around it, m.
LIDAR_BODY_MIN_M = 0.3
# A lidar return is accepted only within this fraction of the other cues.
_LIDAR_GATE_FRAC = 0.25
# Pixels a box edge must clear to count as not touching the frame edge.
_EDGE_MARGIN_PX = 2.0
# Angular error of the bearing beyond pixel quantisation: attitude and mount
# calibration.
_BEARING_SIGMA_RAD = 0.02
# Cross-range floor, metres, so a subject almost under the vehicle still gets
# a usable measurement covariance.
_MIN_CROSS_SIGMA_M = 0.1

CUE_GROUND = "ground"
CUE_BOX_HEIGHT = "box_height"
CUE_LIDAR = "lidar"


@dataclass(frozen=True)
class CameraIntrinsics:
    """Focal lengths in pixels for a frame, derived from a field of view."""

    fx: float
    fy: float
    cx: float
    cy: float

    @classmethod
    def from_fov(
        cls,
        frame_width: int,
        frame_height: int,
        horizontal_fov_deg: float,
    ) -> "CameraIntrinsics":
        """Build intrinsics from the horizontal FOV and frame size.

        ``fx`` follows directly from the horizontal FOV. ``fy`` is set so
        the vertical FOV matches the same angular pixel density (square
        pixels), which is the correct assumption for a UVC sensor whose
        only published spec is the horizontal angle of view.
        """
        w = float(max(1, frame_width))
        h = float(max(1, frame_height))
        hfov = math.radians(_clamp(horizontal_fov_deg, 1.0, 179.0))
        fx = (w / 2.0) / math.tan(hfov / 2.0)
        return cls(fx=fx, fy=fx, cx=w / 2.0, cy=h / 2.0)


@dataclass(frozen=True)
class CameraAttitude:
    """Everything that orients the camera relative to local NED: the
    vehicle's attitude, and the camera's pitch (negative looks down) and yaw
    (clockwise seen from above).

    The camera's angles are against the body, its yaw from the nose. While
    ``stabilised`` they are against the horizon, the yaw from the vehicle's
    heading, or from north with ``yaw_from_north``."""

    roll_rad: float
    pitch_rad: float
    yaw_rad: float
    camera_pitch_deg: float = 0.0
    camera_yaw_deg: float = 0.0
    stabilised: bool = False
    yaw_from_north: bool = False


@dataclass(frozen=True)
class TargetFix:
    """The subject's position relative to the vehicle, from one box."""

    offset_north_m: float
    offset_east_m: float
    range_m: float
    range_sigma_m: float
    bearing_rad: float
    depression_rad: float
    cues: tuple[RangeCue, ...]
    agl_m: float | None
    agl_source: str | None
    cross_sigma_m: float
    # The part of the range error that changes from frame to frame (what the
    # subject filter fuses each fix with); the whole when ``None``.
    range_noise_m: float | None = None

    @property
    def has_lidar(self) -> bool:
        return any(c.kind == CUE_LIDAR for c in self.cues)

    def covariance(self) -> tuple[tuple[float, float], tuple[float, float]]:
        """2x2 north/east measurement covariance: the range sigma along the
        line of sight, the bearing sigma across it."""
        return range_bearing_covariance(
            self.bearing_rad, self.range_sigma_m, self.cross_sigma_m
        )


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def _normalize3(v: tuple[float, float, float]) -> tuple[float, float, float]:
    n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if n <= 1e-12:
        return (0.0, 0.0, 1.0)
    return (v[0] / n, v[1] / n, v[2] / n)


Mat3 = tuple[tuple[float, float, float], ...]


def _rot_x(a: float) -> Mat3:
    c, s = math.cos(a), math.sin(a)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def _rot_y(a: float) -> Mat3:
    c, s = math.cos(a), math.sin(a)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rot_z(a: float) -> Mat3:
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _transpose(m: Mat3) -> Mat3:
    return tuple(tuple(m[j][i] for j in range(3)) for i in range(3))  # type: ignore[return-value]


def _matvec(m: Mat3, v: tuple[float, float, float]) -> tuple[float, float, float]:
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def _matmul(a: Mat3, b: Mat3) -> Mat3:
    return tuple(  # type: ignore[return-value]
        tuple(
            a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j]
            for j in range(3)
        )
        for i in range(3)
    )


def bbox_feet(
    bbox_x: float, bbox_y: float, bbox_w: float, bbox_h: float
) -> tuple[float, float]:
    """Pixel of the box bottom-centre: where a standing subject meets the
    ground. The box centre sits about 0.85 m above the ground and projects
    long, past the subject, by ``0.85 / tan(depression)``."""
    return (bbox_x + bbox_w / 2.0, bbox_y + bbox_h)


def pixel_to_camera_ray(
    px: float, py: float, intr: CameraIntrinsics
) -> tuple[float, float, float]:
    """Unit ray in the camera optical frame for a pixel.

    Optical-frame convention: +x right, +y down, +z forward (out of the
    lens).
    """
    x = (px - intr.cx) / intr.fx
    y = (py - intr.cy) / intr.fy
    return _normalize3((x, y, 1.0))


def _body_to_ned(cam: CameraAttitude) -> Mat3:
    # R = Rz(yaw) Ry(pitch) Rx(roll), the ZYX aerospace convention.
    return _matmul(
        _rot_z(cam.yaw_rad), _matmul(_rot_y(cam.pitch_rad), _rot_x(cam.roll_rad))
    )


def _camera_to_ned(cam: CameraAttitude) -> Mat3:
    """Camera (forward, right, down) to local NED. ``_rot_y(a)`` sends forward
    to ``(cos a, 0, -sin a)``: a positive pitch looks up."""
    yaw = math.radians(cam.camera_yaw_deg)
    pitch = _rot_y(math.radians(cam.camera_pitch_deg))
    if cam.stabilised:
        heading = yaw if cam.yaw_from_north else cam.yaw_rad + yaw
        return _matmul(_rot_z(heading), pitch)
    return _matmul(_body_to_ned(cam), _matmul(_rot_z(yaw), pitch))


def camera_ray_to_ned(
    ray_cam: tuple[float, float, float], cam: CameraAttitude
) -> tuple[float, float, float]:
    """Rotate a camera-optical-frame ray (x-right, y-down, z-forward) into
    local NED."""
    cx, cy, cz = ray_cam
    return _matvec(_camera_to_ned(cam), (cz, cx, cy))


def ned_to_pixel(
    vec_ned: tuple[float, float, float],
    cam: CameraAttitude,
    intr: CameraIntrinsics,
) -> tuple[float, float] | None:
    """The inverse of :func:`camera_ray_to_ned` followed by the pinhole:
    the pixel a NED offset from the camera lands on, or ``None`` when the
    point is behind the lens."""
    oz, ox, oy = _matvec(_transpose(_camera_to_ned(cam)), vec_ned)
    if oz <= 1e-6:
        return None
    return (intr.cx + intr.fx * ox / oz, intr.cy + intr.fy * oy / oz)


def _agl_sigma_m(agl_source: str | None) -> float:
    if agl_source == AGL_RANGEFINDER:
        return _AGL_SIGMA_RANGEFINDER_M
    return _AGL_SIGMA_HELD_M if agl_source == AGL_HELD else _AGL_SIGMA_EKF_M


def ground_cue(
    ray_ned: tuple[float, float, float], agl_m: float | None, agl_source: str | None
) -> RangeCue | None:
    """Horizontal range where the feet ray meets flat ground ``agl_m`` below.

    ``None`` when the ray does not point down or there is no height. The
    error is ``0.05 r`` plus the AGL error over ``tan(depression)``.
    """
    down = ray_ned[2]
    horiz = math.hypot(ray_ned[0], ray_ned[1])
    if agl_m is None or agl_m <= 0.0 or down <= 1e-4:
        return None
    r = agl_m * horiz / down
    tan_dep = down / max(horiz, 1e-6)
    return RangeCue(
        CUE_GROUND, r, _GROUND_SIGMA_FRAC * r + _agl_sigma_m(agl_source) / tan_dep
    )


def box_height_cue(
    *,
    bbox_x: float,
    bbox_y: float,
    bbox_w: float,
    bbox_h: float,
    frame_width: int,
    frame_height: int,
    intr: CameraIntrinsics,
    depression_rad: float,
) -> RangeCue | None:
    """Horizontal range from the box height of a ~1.70 m subject, or ``None``
    when the box is clipped by any frame edge or degenerate."""
    if bbox_h <= 1.0:
        return None
    if (
        bbox_x <= _EDGE_MARGIN_PX
        or bbox_y <= _EDGE_MARGIN_PX
        or bbox_x + bbox_w >= frame_width - _EDGE_MARGIN_PX
        or bbox_y + bbox_h >= frame_height - _EDGE_MARGIN_PX
    ):
        return None
    slant = intr.fy * SUBJECT_HEIGHT_M / bbox_h
    r = slant * math.cos(depression_rad)
    return RangeCue(CUE_BOX_HEIGHT, r, _BOX_SIGMA_FRAC * r, noise_m=_BOX_DETECTOR_FRAC * r)


def lidar_cue(
    scan: Scan,
    cam: CameraAttitude,
    bearing_rad: float,
    agl_m: float | None,
    other_range_m: float,
) -> RangeCue | None:
    """The horizontal range of the scan return at ``bearing_rad``, when it can
    be the subject: within 25 % of ``other_range_m``, the range the other cues
    give, and hit by a beam that is on the subject's body there. ``None``
    without a height: the beam's is then not known."""
    azimuth = bearing_rad - cam.yaw_rad
    reach = lidar_range_at(scan, azimuth)
    if reach is None or agl_m is None:
        return None
    # The scan turns with the vehicle: the beam climbs or dips with its lean.
    beam = _matvec(_body_to_ned(cam), (math.cos(azimuth), math.sin(azimuth), 0.0))
    r = reach * math.hypot(beam[0], beam[1])
    height = agl_m - reach * beam[2]
    if not LIDAR_BODY_MIN_M <= height <= SUBJECT_HEIGHT_M:
        return None
    if abs(r - other_range_m) > _LIDAR_GATE_FRAC * other_range_m:
        return None
    return RangeCue(CUE_LIDAR, r, _LIDAR_SIGMA_M)


def measure_target(
    *,
    bbox_x: float,
    bbox_y: float,
    bbox_w: float,
    bbox_h: float,
    frame_width: int,
    frame_height: int,
    horizontal_fov_deg: float,
    cam: CameraAttitude,
    agl_m: float | None,
    agl_source: str | None,
    scan: Scan | None = None,
) -> TargetFix | None:
    """Resolve one subject box into a north/east offset from the vehicle.

    ``None`` only when every range cue is unavailable.
    """
    intr = CameraIntrinsics.from_fov(frame_width, frame_height, horizontal_fov_deg)
    px, py = bbox_feet(bbox_x, bbox_y, bbox_w, bbox_h)
    ray = camera_ray_to_ned(pixel_to_camera_ray(px, py, intr), cam)
    horiz = math.hypot(ray[0], ray[1])
    depression = math.atan2(ray[2], horiz)
    bearing = math.atan2(ray[1], ray[0])

    cues: list[RangeCue] = []
    g = ground_cue(ray, agl_m, agl_source)
    if g is not None:
        cues.append(g)
    b = box_height_cue(
        bbox_x=bbox_x,
        bbox_y=bbox_y,
        bbox_w=bbox_w,
        bbox_h=bbox_h,
        frame_width=frame_width,
        frame_height=frame_height,
        intr=intr,
        depression_rad=depression,
    )
    if b is not None:
        cues.append(b)
    others = fuse(cues)
    if others is None:
        return None
    if scan is not None:
        beam = lidar_cue(scan, cam, bearing, agl_m, others[0])
        if beam is not None:
            cues.append(beam)
    fused = fuse(cues)
    assert fused is not None  # cues is non-empty here
    r, sigma = fused
    bearing_sigma = math.hypot(1.0 / intr.fx, _BEARING_SIGMA_RAD)
    return TargetFix(
        offset_north_m=r * math.cos(bearing),
        offset_east_m=r * math.sin(bearing),
        range_m=r,
        range_sigma_m=sigma,
        bearing_rad=bearing,
        depression_rad=depression,
        cues=tuple(cues),
        agl_m=agl_m,
        agl_source=agl_source,
        cross_sigma_m=max(r * bearing_sigma, _MIN_CROSS_SIGMA_M),
        range_noise_m=fused_noise(cues),
    )


def predict_bbox(
    *,
    offset_north_m: float,
    offset_east_m: float,
    agl_m: float,
    cam: CameraAttitude,
    frame_width: int,
    frame_height: int,
    horizontal_fov_deg: float,
) -> tuple[float, float, float, float] | None:
    """The box ``(x, y, w, h)`` a standing subject at a ground offset would
    occupy in the frame, or ``None`` when its feet fall outside the frame or
    behind the lens. Used to draw the predicted box while coasting."""
    intr = CameraIntrinsics.from_fov(frame_width, frame_height, horizontal_fov_deg)
    feet = ned_to_pixel((offset_north_m, offset_east_m, agl_m), cam, intr)
    head = ned_to_pixel(
        (offset_north_m, offset_east_m, agl_m - SUBJECT_HEIGHT_M), cam, intr
    )
    if feet is None or head is None:
        return None
    fx, fy = feet
    if not (0.0 <= fx <= frame_width and 0.0 <= fy <= frame_height):
        return None
    h = fy - head[1]
    if h <= 1.0:
        return None
    w = SUBJECT_ASPECT * h
    return (fx - w / 2.0, head[1], w, h)


__all__ = [
    "CUE_BOX_HEIGHT",
    "CUE_GROUND",
    "CUE_LIDAR",
    "SUBJECT_HEIGHT_M",
    "LIDAR_BODY_MIN_M",
    "CameraAttitude",
    "CameraIntrinsics",
    "TargetFix",
    "bbox_feet",
    "box_height_cue",
    "camera_ray_to_ned",
    "ground_cue",
    "lidar_cue",
    "measure_target",
    "ned_to_pixel",
    "pixel_to_camera_ray",
    "predict_bbox",
]
