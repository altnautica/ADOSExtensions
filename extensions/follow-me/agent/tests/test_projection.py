"""Projection tests: pinhole ray, feet ray, height sources, range cues, fusion."""

from __future__ import annotations

import dataclasses
import math

import pytest

from follow_me import projection, ranging
from follow_me.height import AGL_EKF, AGL_HELD, AGL_RANGEFINDER
from follow_me.projection import CameraAttitude
from follow_me.ranging import RangeCue, Scan

_LEVEL = CameraAttitude(roll_rad=0.0, pitch_rad=0.0, yaw_rad=0.0)


def _cam(down_deg: float = 0.0, pitch_rad: float = 0.0) -> CameraAttitude:
    """A camera ``down_deg`` below the nose, heading north."""
    return CameraAttitude(
        roll_rad=0.0, pitch_rad=pitch_rad, yaw_rad=0.0, camera_pitch_deg=-down_deg
    )


def _box_for_feet(px: float, py: float, h: float = 60.0) -> tuple[float, float, float, float]:
    """A box whose bottom-centre is at (px, py)."""
    w = 0.4 * h
    return (px - w / 2.0, py - h, w, h)


def test_intrinsics_from_fov_center_and_focal() -> None:
    intr = projection.CameraIntrinsics.from_fov(640, 480, 70.0)
    assert (intr.cx, intr.cy) == (320.0, 240.0)
    assert abs(intr.fx - 320.0 / math.tan(math.radians(35.0))) < 1e-9
    assert intr.fy == intr.fx


def test_feet_is_the_box_bottom_centre() -> None:
    assert projection.bbox_feet(100.0, 50.0, 20.0, 80.0) == (110.0, 130.0)


def test_ned_to_pixel_inverts_the_ray() -> None:
    intr = projection.CameraIntrinsics.from_fov(1280, 720, 87.0)
    fixed = CameraAttitude(
        roll_rad=0.05, pitch_rad=-0.1, yaw_rad=1.0, camera_pitch_deg=-15.0, camera_yaw_deg=20.0
    )
    for cam in (
        fixed,
        dataclasses.replace(fixed, stabilised=True),
        dataclasses.replace(fixed, stabilised=True, yaw_from_north=True),
    ):
        ray = projection.camera_ray_to_ned(
            projection.pixel_to_camera_ray(900.0, 500.0, intr), cam
        )
        px = projection.ned_to_pixel(tuple(10.0 * c for c in ray), cam, intr)  # type: ignore[arg-type]
        assert px is not None
        assert abs(px[0] - 900.0) < 1e-6 and abs(px[1] - 500.0) < 1e-6


def _boresight(cam: CameraAttitude) -> tuple[float, float]:
    """Bearing and depression of the middle of the frame, degrees."""
    n, e, d = projection.camera_ray_to_ned((0.0, 0.0, 1.0), cam)
    return math.degrees(math.atan2(e, n)), math.degrees(math.atan2(d, math.hypot(n, e)))


def test_a_stabilised_camera_does_not_lean_with_the_vehicle() -> None:
    # The vehicle heads 30° and leans 12° forward; the camera looks 20° down
    # and 40° right.
    cam = CameraAttitude(
        roll_rad=0.1,
        pitch_rad=math.radians(-12.0),
        yaw_rad=math.radians(30.0),
        camera_pitch_deg=-20.0,
        camera_yaw_deg=40.0,
        stabilised=True,
    )
    assert _boresight(cam) == pytest.approx((70.0, 20.0))
    # The same angle given from north has no heading to add.
    assert _boresight(dataclasses.replace(cam, yaw_from_north=True)) == pytest.approx((40.0, 20.0))
    # Fixed to the airframe, straight ahead: it leans with the vehicle.
    fixed = CameraAttitude(
        roll_rad=0.0, pitch_rad=math.radians(-12.0), yaw_rad=math.radians(30.0), camera_pitch_deg=-20.0
    )
    assert _boresight(fixed) == pytest.approx((30.0, 32.0))


def test_flat_ground_feet_ray_gives_the_ground_range() -> None:
    # Camera pitched 45 deg down, 10 m up: feet at the frame centre are 10 m
    # ahead, due north.
    x, y, w, h = _box_for_feet(320.0, 240.0)
    fix = projection.measure_target(
        bbox_x=x, bbox_y=y, bbox_w=w, bbox_h=h,
        frame_width=640, frame_height=480, horizontal_fov_deg=70.0,
        cam=_cam(45.0), agl_m=10.0, agl_source=AGL_RANGEFINDER,
    )
    assert fix is not None
    ground = next(c for c in fix.cues if c.kind == projection.CUE_GROUND)
    assert abs(ground.range_m - 10.0) < 1e-6
    assert abs(fix.bearing_rad) < 1e-9
    assert abs(math.degrees(fix.depression_rad) - 45.0) < 1e-6
    assert fix.offset_north_m > 0.0 and abs(fix.offset_east_m) < 1e-6


def test_feet_not_centre_is_projected() -> None:
    # The same box: projecting its centre would land further away than its
    # feet. The ground cue must come from the feet.
    x, y, w, h = _box_for_feet(320.0, 240.0, h=100.0)
    fix = projection.measure_target(
        bbox_x=x, bbox_y=y, bbox_w=w, bbox_h=h,
        frame_width=640, frame_height=480, horizontal_fov_deg=70.0,
        cam=_cam(45.0), agl_m=10.0, agl_source=AGL_RANGEFINDER,
    )
    assert fix is not None
    ground = next(c for c in fix.cues if c.kind == projection.CUE_GROUND)
    centre_ray = projection.camera_ray_to_ned(
        projection.pixel_to_camera_ray(
            320.0, 190.0, projection.CameraIntrinsics.from_fov(640, 480, 70.0)
        ),
        _cam(45.0),
    )
    centre = projection.ground_cue(centre_ray, 10.0, AGL_RANGEFINDER)
    assert centre is not None and centre.range_m > ground.range_m


def test_the_ground_cue_trusts_a_height_by_its_source() -> None:
    ray = projection.camera_ray_to_ned((0.0, 0.0, 1.0), _cam(30.0))
    cues = [
        projection.ground_cue(ray, 6.0, source)
        for source in (AGL_RANGEFINDER, AGL_HELD, AGL_EKF)
    ]
    for cue in cues:
        assert cue is not None
        assert abs(cue.range_m - 6.0 / math.tan(math.radians(30.0))) < 1e-6
    read, held, ekf = (cue.sigma_m for cue in cues if cue is not None)
    assert read < held < ekf
    # An unknown height ranges nothing.
    assert projection.ground_cue(ray, None, None) is None


def test_box_height_cue_skips_a_clipped_box() -> None:
    intr = projection.CameraIntrinsics.from_fov(640, 480, 70.0)
    inside = projection.box_height_cue(
        bbox_x=300, bbox_y=100, bbox_w=40, bbox_h=100, frame_width=640,
        frame_height=480, intr=intr, depression_rad=0.0,
    )
    assert inside is not None
    assert abs(inside.range_m - intr.fy * 1.70 / 100.0) < 1e-9
    assert abs(inside.sigma_m - math.hypot(0.08, 0.12) * inside.range_m) < 1e-9
    clipped = projection.box_height_cue(
        bbox_x=300, bbox_y=380, bbox_w=40, bbox_h=100, frame_width=640,
        frame_height=480, intr=intr, depression_rad=0.0,
    )
    assert clipped is None


def test_fusion_is_inverse_variance() -> None:
    r, s = ranging.fuse(
        [RangeCue("ground", 10.0, 1.0), RangeCue("box_height", 12.0, 2.0)]
    )  # type: ignore[misc]
    assert abs(r - (10.0 / 1 + 12.0 / 4) / (1 + 0.25)) < 1e-9
    assert abs(s - math.sqrt(1.0 / 1.25)) < 1e-9
    assert ranging.fuse([]) is None


def _scan_with(bearing_deg: float, r: float) -> Scan:
    ranges = [0.0] * 360
    ranges[int(round(bearing_deg)) % 360] = r
    return Scan(0.0, math.radians(1.0), tuple(ranges))


def _fix_with_scan(reach_m: float | None, *, lean_deg: float) -> projection.TargetFix:
    """The fix of a subject 6 m north of a vehicle 4 m up leaning
    ``lean_deg`` toward it, with a scan return ``reach_m`` along the beam."""
    cam = _cam(15.0, pitch_rad=math.radians(-lean_deg))
    box = projection.predict_bbox(
        offset_north_m=6.0, offset_east_m=0.0, agl_m=4.0, cam=cam,
        frame_width=640, frame_height=480, horizontal_fov_deg=87.0,
    )
    assert box is not None
    x, y, w, h = box
    fix = projection.measure_target(
        bbox_x=x, bbox_y=y, bbox_w=w, bbox_h=h,
        frame_width=640, frame_height=480, horizontal_fov_deg=87.0,
        cam=cam, agl_m=4.0, agl_source=AGL_RANGEFINDER,
        scan=None if reach_m is None else _scan_with(0.0, reach_m),
    )
    assert fix is not None
    return fix


def test_a_lidar_return_counts_only_where_the_beam_is_on_the_subject() -> None:
    # Level, the beam passes 4 m up, over anyone: a return at the subject's
    # range is a trunk beside it.
    assert not _fix_with_scan(6.0, lean_deg=0.0).has_lidar
    # Leaning 28° the beam is 0.8 m up at 6 m: on the body.
    on_body = 6.0 / math.cos(math.radians(28.0))
    hit = _fix_with_scan(on_body, lean_deg=28.0)
    cue = next(c for c in hit.cues if c.kind == projection.CUE_LIDAR)
    assert cue.range_m == pytest.approx(6.0)
    assert cue.sigma_m == pytest.approx(0.3)
    # Leaning 33° it is in the ground there (0.1 m up).
    assert not _fix_with_scan(6.0 / math.cos(math.radians(33.0)), lean_deg=33.0).has_lidar
    # On the body's height but a third too far: what stands behind.
    assert not _fix_with_scan(on_body * 1.3, lean_deg=18.0).has_lidar


def test_a_lidar_return_needs_a_height() -> None:
    cam = _cam(15.0, pitch_rad=math.radians(-28.0))
    assert projection.lidar_cue(_scan_with(0.0, 6.8), cam, 0.0, None, 6.0) is None


def test_lidar_bin_is_body_relative() -> None:
    # Bins are body-frame bearings: a return at 0 deg is straight ahead.
    scan = _scan_with(0.0, 7.0)
    assert ranging.lidar_range_at(scan, 0.0) == 7.0
    assert ranging.lidar_range_at(scan, math.radians(10.0)) is None
    # A return within +/-2 degrees counts.
    assert ranging.lidar_range_at(_scan_with(2.0, 5.0), 0.0) == 5.0


def test_no_cue_returns_none() -> None:
    # Level camera, box at the top edge, no AGL: nothing to range from.
    fix = projection.measure_target(
        bbox_x=300, bbox_y=0, bbox_w=40, bbox_h=100,
        frame_width=640, frame_height=480, horizontal_fov_deg=70.0,
        cam=_LEVEL, agl_m=0.0, agl_source=AGL_EKF,
    )
    assert fix is None


def test_predicted_box_round_trips_a_subject() -> None:
    cam = _cam(30.0)
    box = projection.predict_bbox(
        offset_north_m=8.0, offset_east_m=0.0, agl_m=4.0, cam=cam,
        frame_width=640, frame_height=480, horizontal_fov_deg=70.0,
    )
    assert box is not None
    x, y, w, h = box
    fix = projection.measure_target(
        bbox_x=x, bbox_y=y, bbox_w=w, bbox_h=h,
        frame_width=640, frame_height=480, horizontal_fov_deg=70.0,
        cam=cam, agl_m=4.0, agl_source=AGL_RANGEFINDER,
    )
    assert fix is not None
    ground = next(c for c in fix.cues if c.kind == projection.CUE_GROUND)
    assert abs(ground.range_m - 8.0) < 0.05
    # Off-frame (behind) predicts no box.
    assert projection.predict_bbox(
        offset_north_m=-8.0, offset_east_m=0.0, agl_m=4.0, cam=cam,
        frame_width=640, frame_height=480, horizontal_fov_deg=70.0,
    ) is None
