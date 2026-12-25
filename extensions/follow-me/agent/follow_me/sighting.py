"""The designated subject's sightings: what each one measures, how a fix is
fused, and where the camera aims. A mixin of :class:`follow_me.FollowMePlugin`."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from follow_me import fc_state, setpoint
from follow_me.camera import NO_CAMERA, FollowCamera, exposure_fc_s
from follow_me.projection import TargetFix
from follow_me.ranging import range_bearing_covariance
from follow_me.reacquire import (
    OVERLAP_IOU,
    PERSON,
    Embedding,
    OthersSeen,
    blend_template,
    box_iou,
    embedding_of,
    template_may_update,
)
from follow_me.standoff import StillSubject
from follow_me.state import LOCK_LOCKED
from follow_me.target_filter import Cov2, TargetFilter, subject_max_speed_mps

# The camera is turned toward the latest sighting's measured bearing while
# that sighting is at most this old (through a short unsure spell too);
# after that the estimate's bearing takes over.
_SIGHTING_YAW_S = 3.0
# A frame stamp more than this before its batch arrived is a clock mismatch:
# the fix is placed at the batch's arrival instead.
_MAX_EXPOSURE_AGE_S = 1.0
# The range sigma a fix is fused with at the least. A recorded forest follow
# measured 0.7-1.5 m (median) between consecutive fixes of a subject 7-30 m
# away where the cues claimed about 0.4 m; fused at the cues' own figure that
# noise went straight into the estimate and the goal.
_MIN_RANGE_SIGMA_M = 0.75
_MIN_RANGE_SIGMA_FRAC = 0.06


def fix_range_sigma(fix: TargetFix) -> float:
    """The range sigma a fix is fused with: the part of its own that changes
    from frame to frame, held to the measured floor."""
    own = fix.range_sigma_m if fix.range_noise_m is None else fix.range_noise_m
    return max(own, _MIN_RANGE_SIGMA_M, _MIN_RANGE_SIGMA_FRAC * fix.range_m)


def fix_covariance(fix: TargetFix) -> Cov2:
    """The north/east covariance a fix is fused with: its own, with the range
    sigma held to the measured floor."""
    return range_bearing_covariance(fix.bearing_rad, fix_range_sigma(fix), fix.cross_sigma_m)


@dataclass(frozen=True)
class Sighting:
    """The engine-designated detection from the newest batch, with what the
    shared lock gate does not keep."""

    track_id: int
    bbox: Any
    camera_id: str
    frame_wh: tuple[int, int] | None
    ts_ms: int
    received_s: float
    confidence: float
    class_label: str
    embedding: Embedding | None
    # The frame's sensor-clock stamp (ms), when the camera has one.
    ts_sensor_ms: int | None = None
    # The camera at the frame's exposure.
    camera: FollowCamera = NO_CAMERA


class SightingMixin:
    """Measures the newest sighting of the locked subject."""

    _pose: fc_state.Pose
    _fc_clock: fc_state.FcClock
    _camera: FollowCamera
    _filter: TargetFilter
    _template: Embedding | None
    _others: OthersSeen
    _sighting: Sighting | None
    _measured_bbox: Any
    _latest_batch: Any
    _last_fix: TargetFix | None
    _last_fix_s: float
    # Where the last sighting put the subject (north, east), aimed at.
    _sighted_ne: tuple[float, float] | None
    # When the last fix was fused (its arrival on the loop's clock).
    _fused_s: float
    _still: StillSubject
    _subject_motion: Any
    _range_tier: Any
    _pending_latency_ts_ms: int | None

    def _measure_sighting(self, now: float, bbox: Any) -> None:
        self._measured_bbox = bbox
        s = self._sighting if (self._sighting and self._sighting.bbox is bbox) else None
        frame_w, frame_h = s.frame_wh if (s and s.frame_wh) else self._frame_size()
        # The box is projected through the attitude its frame was exposed at,
        # and through the camera as it was then.
        exposed_s = self._exposure_s(s.ts_ms, s.ts_sensor_ms) if s else None
        camera = s.camera if s else self._camera
        fix = self._measure_box(now, bbox, frame_w, frame_h, camera, exposed_s)
        if fix is None:
            return
        if s is not None:
            self._filter.max_speed_mps = subject_max_speed_mps(s.class_label)
        # The fix is placed from where the vehicle was when the frame was
        # exposed, and at that time; the filter carries it on to now, which
        # also takes the detector's latency out of the estimate.
        t_fix = s.received_s if s else now
        t_exposed = self._host_exposure_s(s, exposed_s) if s else None
        if t_exposed is not None:
            t_fix = t_exposed
        back = max(0.0, now - t_fix)
        north = self._pose.north_m - self._pose.vn_mps * back + fix.offset_north_m
        east = self._pose.east_m - self._pose.ve_mps * back + fix.offset_east_m
        cov = fix_covariance(fix)
        # What a lidar return adds is the sensor's own steadiness, not how well
        # the camera ranges this subject: it says nothing of the range tier.
        fused = self._filter.update(t_fix, north, east, cov, scatter=not fix.has_lidar)
        if fused:
            self._fused_s = now
        scatter = self._filter.scatter_measured
        if scatter is not None and not fix.has_lidar:
            # The range scatter in metres: how far the fixes really scatter
            # along the line of sight (see follow_me.range_tier).
            self._range_tier.update(scatter * fix_range_sigma(fix), settled=self._filter.scatter_settled)
        # Every fix, fused or gated out: a subject breaking into a run puts
        # its first fixes outside the gate.
        est = self._filter.last_estimate()
        speed = math.hypot(est[2], est[3]) if est is not None else 0.0
        self._still.add_fix(now, north, east, cov, speed, fused=fused)
        # The measured motion, unclamped by the filter's speed cap, for the
        # faster-than-the-limit check.
        self._subject_motion.record(t_fix, north, east, fix.range_m)
        self._last_fix = fix
        self._last_fix_s = now
        self._sighted_ne = (north, east)
        if s is not None:
            if s.ts_ms > 0:
                self._pending_latency_ts_ms = s.ts_ms
            others = self._others_in_view(bbox)
            near = sum(1 for box, _e in others if box_iou(bbox, box) > OVERLAP_IOU)
            if s.embedding is not None and template_may_update(
                lock_state=LOCK_LOCKED,
                confidence=s.confidence,
                occlusion_hint=None,
                others_near=near,
            ):
                self._template = blend_template(self._template, s.embedding)
            for box, seen in others:
                # A box over the subject's holds some of the subject.
                if seen is not None and box_iou(bbox, box) <= OVERLAP_IOU:
                    self._others.add(seen)

    def _host_exposure_s(self, s: Sighting, exposed_fc_s: float | None) -> float | None:
        """A sighting's exposure on the host clock, or None when no stamp
        places it within _MAX_EXPOSURE_AGE_S before its receipt."""
        offset = self._fc_clock.offset_s
        if exposed_fc_s is not None and offset is not None:
            t = exposed_fc_s + offset
        elif s.ts_ms > 0:
            t = s.ts_ms / 1000.0
        else:
            return None
        return t if 0.0 <= s.received_s - t <= _MAX_EXPOSURE_AGE_S else None

    def _exposure_s(self, ts_ms: int, ts_sensor_ms: int | None) -> float | None:
        """A frame's exposure on the flight-controller clock, or None (the
        latest attitude) while that clock is not yet known."""
        return exposure_fc_s(ts_ms, ts_sensor_ms, self._fc_clock.offset_s)

    def _others_in_view(self, bbox: Any) -> list[tuple[Any, Embedding | None]]:
        """The other people in the newest batch: each one's box and look."""
        out: list[tuple[Any, Embedding | None]] = []
        for det in getattr(self._latest_batch, "detections", None) or ():
            other = getattr(det, "bbox", None)
            if other is None or other is bbox or getattr(det, "class_label", None) != PERSON:
                continue
            out.append((other, embedding_of(det)))
        return out

    def _sighted_bearing(self, now: float) -> float | None:
        """The bearing from the vehicle to where the latest sighting put the
        subject, while it is recent enough to aim at.

        The camera is aimed along the measured line of sight, not at the
        filtered position: where the frame was taken from, the bearing to that
        point is the box's own, which a wrong range or velocity cannot turn.
        The vehicle has moved since, so it is taken again from where it is."""
        ne = self._sighted_ne
        if ne is None or (now - self._last_fix_s) > _SIGHTING_YAW_S:
            return None
        return setpoint.bearing(self._pose.north_m, self._pose.east_m, ne[0], ne[1])


__all__ = ["Sighting", "SightingMixin", "fix_covariance", "fix_range_sigma"]
