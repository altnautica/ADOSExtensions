"""Geometry helpers bound to the plugin's cached state, and the
``follow.state`` read-back. A mixin of :class:`follow_me.FollowMePlugin`."""

from __future__ import annotations

import math
from typing import Any

from follow_me import fc_state, projection
from follow_me.camera import FollowCamera, follow_camera, sensor_ts_ms
from follow_me.height import PilotHeight
from follow_me.loop import SETPOINT_RATE_WINDOW_S
from follow_me.predict import MAX_PATH_POINTS, predicted_path, search_ellipse, target_of
from follow_me.projection import CameraAttitude, TargetFix
from follow_me.ranging import Scan
from follow_me.speed_limit import effective_limit, faster_than
from follow_me.state import (
    FOLLOW_STATE_TOPIC,
    HOLD_CONFIRM_SUBJECT,
    OUTPACED_AFTER_S,
    PHASE_SEARCHING,
    RECOVERY_PHASES,
    FollowConfig,
    FollowState,
)
from follow_me.target_filter import position_sigma

# Fallback frame size when no detection batch carried source-frame dimensions.
# The common UVC capture size.
_DEFAULT_FRAME_W = 640
_DEFAULT_FRAME_H = 480

# A planar scan is a range cue only while younger than this (three periods of
# the 10 Hz scan topic).
_SCAN_MAX_AGE_S = 0.3
# The read-back names the last goal's kind while goals have gone out within
# this (the pilot's lease window: a lease with no goal for 1 s is revoked).
_GOAL_KIND_WINDOW_S = 1.0

# A slow heartbeat for the read-back even when nothing changed, so the GCS
# knows the agent is alive; and the fastest it is re-published when only the
# continuous values (range, speed, prediction) moved. A change of phase,
# hold reason, lock or commanding flag is published at once.
_STATE_HEARTBEAT_S = 1.0
_STATE_MIN_PERIOD_S = 0.1
_DISCRETE_KEYS = (
    "active",
    "phase",
    "lock_state",
    "commanding",
    "hold_reason",
    "refusal",
    "target_id",
    "candidate_track_id",
    "reacquire_mode",
    "agl_source",
    "follow_mode",
    "orbit_direction",
    "lease_id",
    "nudged",
    "camera_geometry_source",
    "search_step",
    "vantage_state",
    "uncertain_mode",
    "predictive_search",
    "operator_resume_seq",
    "outpaced",
    "height_reason",
    "subject_source",
)


def _r(v: float | None, nd: int = 2) -> float | None:
    return None if v is None or not math.isfinite(v) else round(v, nd)


class ReadbackMixin:
    """Camera pose, AGL, measurement and read-back for the follow loop."""

    _ctx: Any
    _pose: fc_state.Pose
    _fc: fc_state.FcState
    _height: PilotHeight
    _last_frame_wh: tuple[int, int] | None
    _scan: Scan | None
    _scan_at: float
    _published: FollowState
    _last_heartbeat: float
    _last_publish_s: float
    _phase: str
    _tracker: Any
    _filter: Any
    _last_fix: TargetFix | None
    _sighting: Any
    _latency_ms: int | None
    _active_camera: str | None
    _setpoint_times: Any
    _goal_kind: str | None
    _lease_id: str | None
    _nudges: Any
    _orbit_phase: float | None
    _camera: FollowCamera
    _background: Any
    _refusal: str | None
    _latest_batch: Any
    _recovery: Any
    # Since when the subject has been measured faster than the limit, the
    # feeds that say which limit is in force, and the measured motion.
    _outpaced_since_s: float | None
    _nav_feed: Any
    _subject_motion: Any

    def _setpoint_rate_hz(self, now: float) -> float:
        """Setpoints sent per second over the last SETPOINT_RATE_WINDOW_S."""
        times = self._setpoint_times
        while times and (now - times[0]) > SETPOINT_RATE_WINDOW_S:
            times.popleft()
        return round(len(times) / SETPOINT_RATE_WINDOW_S, 1)

    def _frame_size(self) -> tuple[int, int]:
        """The source-frame size the bbox pixels live in: the real dimensions
        the newest sized batch carried, else the common UVC 640x480."""
        if self._last_frame_wh is not None:
            return self._last_frame_wh
        return (_DEFAULT_FRAME_W, _DEFAULT_FRAME_H)

    def _camera_attitude(
        self, camera: FollowCamera, exposed_s: float | None = None
    ) -> CameraAttitude:
        """The camera's attitude, on the vehicle's at ``exposed_s`` (a
        frame's exposure on the flight controller's clock) when given, else the
        latest. A box is a picture of where the subject was when its frame was
        exposed; the vehicle has pitched and yawed since, and projecting the
        box through the newer attitude moves the subject by metres."""
        if exposed_s is not None:
            return camera.attitude(self._pose.attitude_at(exposed_s))
        return camera.attitude((self._pose.roll, self._pose.pitch, self._pose.yaw))

    def _agl(self, now: float) -> tuple[float, str] | None:
        """The pilot's height above ground and its source, ``None`` while it
        is unknown."""
        return self._height.at(now)

    def _fresh_scan(self, now: float) -> Scan | None:
        if self._scan is None or (now - self._scan_at) > _SCAN_MAX_AGE_S:
            return None
        return self._scan

    def _measure_box(
        self,
        now: float,
        bbox: Any,
        frame_w: int,
        frame_h: int,
        camera: FollowCamera,
        exposed_s: float | None = None,
    ) -> TargetFix | None:
        """Where the subject of ``bbox`` stands; ``None`` through a camera
        whose angles or field of view are not known."""
        if not camera.usable or camera.hfov_deg is None:
            return None
        agl, source = self._agl(now) or (None, None)
        return projection.measure_target(
            bbox_x=float(bbox.x),
            bbox_y=float(bbox.y),
            bbox_w=float(bbox.width),
            bbox_h=float(bbox.height),
            frame_width=frame_w,
            frame_height=frame_h,
            horizontal_fov_deg=camera.hfov_deg,
            cam=self._camera_attitude(camera, exposed_s),
            agl_m=agl,
            agl_source=source,
            scan=self._fresh_scan(now),
        )

    def _predicted_bbox(self, now: float, x: list[float]) -> dict[str, object] | None:
        height = self._agl(now)
        camera = self._camera
        if height is None or not camera.usable or camera.hfov_deg is None:
            return None
        sighting = self._sighting
        frame_w, frame_h = (
            sighting.frame_wh
            if sighting is not None and sighting.frame_wh
            else self._frame_size()
        )
        box = projection.predict_bbox(
            offset_north_m=x[0] - self._pose.north_m,
            offset_east_m=x[1] - self._pose.east_m,
            agl_m=height[0],
            cam=self._camera_attitude(camera),
            frame_width=frame_w,
            frame_height=frame_h,
            horizontal_fov_deg=camera.hfov_deg,
        )
        if box is None:
            return None
        camera_id = (
            self._sighting.camera_id
            if self._sighting is not None
            else (self._active_camera or "")
        )
        return {
            "camera_id": camera_id,
            "frame_w": frame_w,
            "frame_h": frame_h,
            "x": round(box[0], 1),
            "y": round(box[1], 1),
            "w": round(box[2], 1),
            "h": round(box[3], 1),
        }

    def _publish_state(
        self,
        cfg: FollowConfig | None,
        *,
        now: float | None = None,
        active: bool = False,
        phase: str,
        lock_state: str | None = None,
        commanding: bool = False,
        hold_reason: str | None = None,
        predicted_bbox: dict[str, object] | None = None,
        force: bool = False,
    ) -> None:
        # Callers inside a tick pass that tick's clock so the published FC
        # flags are aged against the same instant the command gate used.
        if now is None:
            now = fc_state.monotonic()
        self._phase = phase
        new = self._build_state(
            cfg,
            now,
            active=active,
            phase=phase,
            lock_state=lock_state,
            commanding=commanding,
            hold_reason=hold_reason,
            predicted_bbox=predicted_bbox,
        )
        prev = self._published.to_dict()
        cur = new.to_dict()
        discrete_changed = any(prev[k] != cur[k] for k in _DISCRETE_KEYS)
        heartbeat_due = (now - self._last_heartbeat) >= _STATE_HEARTBEAT_S
        continuous_due = cur != prev and (now - self._last_publish_s) >= _STATE_MIN_PERIOD_S
        if not (force or discrete_changed or heartbeat_due or continuous_due):
            return
        self._published = new
        self._last_publish_s = now
        self._last_heartbeat = now
        if self._ctx is None:
            return
        # A report not out yet is replaced by this one, so a slow host gets the
        # newest and no backlog.
        self._background.post(
            "publish",
            lambda: self._ctx.events.publish(FOLLOW_STATE_TOPIC, cur),
            replaces=FOLLOW_STATE_TOPIC,
        )

    def _publish_event(self, topic: str, payload: dict[str, object]) -> None:
        """Publish a one-shot event, in order with the reports around it."""
        self._background.post("publish", lambda: self._ctx.events.publish(topic, payload))

    def _build_state(
        self,
        cfg: FollowConfig | None,
        now: float,
        *,
        active: bool,
        phase: str,
        lock_state: str | None,
        commanding: bool,
        hold_reason: str | None,
        predicted_bbox: dict[str, object] | None,
    ) -> FollowState:
        state = FollowState(
            active=active,
            phase=phase,
            lock_state=lock_state,
            target_id=self._tracker.track_id,
            track_id=self._tracker.track_id,
            commanding=commanding,
            # Aged, not remembered: once the HEARTBEAT is stale the read-back
            # stops asserting an arm/mode state nothing has confirmed.
            fc_armed=self._fc.armed_at(now),
            fc_guided=self._fc.guided_at(now),
            hold_reason=None if commanding else hold_reason,
            refusal=self._refusal,
            predicted_bbox=predicted_bbox,
            pipeline_latency_ms=self._latency_ms,
            setpoint_rate_hz=self._setpoint_rate_hz(now),
        )
        state.lease_id = self._lease_id
        # Holds (`position`) and searches (`vantage`) included: commanding or
        # not, the kind of what the pilot flies while goals keep going out.
        sent = self._setpoint_times
        state.goal_kind = (
            self._goal_kind
            if self._lease_id is not None and sent and now - sent[-1] <= _GOAL_KIND_WINDOW_S
            else None
        )
        state.nudged = self._nudges.nudged
        if self._orbit_phase is not None:
            state.orbit_phase_deg = _r(math.degrees(self._orbit_phase) % 360.0, 1)
        # After a settings change, what the next frame will be projected with.
        camera = self._camera if cfg is None else follow_camera(self._latest_batch, cfg)
        state.camera_hfov_deg = _r(camera.hfov_deg, 1)
        state.camera_mount_pitch_deg = _r(camera.pitch_deg, 1)
        state.camera_geometry_source = camera.source
        if cfg is not None:
            state.reacquire_mode = cfg.reacquire_mode
            state.follow_mode = cfg.follow_mode
            state.follow_angle_deg = _r(cfg.follow_angle_deg, 1)
            state.orbit_radius_m = _r(cfg.orbit_radius_m)
            state.orbit_rate_dps = _r(cfg.orbit_rate_dps, 1)
            state.orbit_direction = cfg.orbit_direction
            state.uncertain_mode = cfg.uncertain_mode
            state.predictive_search = cfg.predictive_search
            state.operator_resume_seq = cfg.operator_resume_seq
            state.search_budget_s = cfg.search_budget_s
            state.height_raised = cfg.follow_height_raised
            state.height_lowered = cfg.follow_height_lowered
            state.height_reason = cfg.follow_height_reason
            state.standoff_min_m = _r(cfg.standoff_min_m)
            state.standoff_raised = cfg.standoff_raised
            state.standoff_reason = cfg.standoff_reason
            if commanding:
                # In orbit the flown geometry is the orbit radius (already
                # published); the follow distance is not a setpoint there.
                if cfg.follow_mode != "orbit":
                    state.distance_setpoint_m = cfg.follow_distance_m
                state.height_setpoint_m = cfg.follow_height_m
        if self._sighting is not None and self._tracker.has_lock:
            state.confidence = _r(float(self._sighting.confidence), 3)
            state.target_bbox = _sighting_box(self._sighting)
        height = self._agl(now)
        if height is not None:
            state.agl_m = _r(height[0])
            state.agl_source = height[1]
        # The estimate the goals are built on: the engine's subject state
        # while it is fresh, else the follow's own filter.
        subject = self._subject_view(now)
        state.subject_source = None if subject is None else subject.source
        if subject is not None:
            pred = subject.at(now)
        else:
            pred = self._filter.predicted(now) if self._filter.initialized else None
        if pred is not None:
            x, p = pred
            state.target_ned = [round(x[0], 2), round(x[1], 2)]
            state.target_vel_ned = [round(x[2], 2), round(x[3], 2)]
            state.target_speed_mps = _r(math.hypot(x[2], x[3]))
            state.predicted_ned = subject.path_ne(now) if subject is not None else _predicted_ned(self._filter, now)
        if cfg is not None:
            limit = effective_limit(cfg.max_speed_mps, self._nav_feed, now)
            state.speed_limit_mps = limit
            vehicle_speed = math.hypot(self._pose.vn_mps, self._pose.ve_mps)
            if faster_than(self._subject_motion.rates(now), limit, vehicle_speed):
                if self._outpaced_since_s is None:
                    self._outpaced_since_s = now
                state.outpaced = now - self._outpaced_since_s >= OUTPACED_AFTER_S
            else:
                self._outpaced_since_s = None
        fix = self._last_fix
        self._recovery_readback(state, now, phase)
        # On the beacon alone the newest box's range is stale: the range is
        # the beacon's estimate's, as in a recovery.
        beacon = subject is not None and subject.beacon_only
        if (phase in RECOVERY_PHASES or beacon) and pred is not None:
            x, p = pred
            dn = x[0] - self._pose.north_m
            de = x[1] - self._pose.east_m
            state.range_m = _r(math.hypot(dn, de))
            state.range_sigma_m = _r(position_sigma(p))
            state.bearing_deg = _r(math.degrees(math.atan2(de, dn)) % 360.0, 1)
        elif fix is not None:
            state.range_m = _r(fix.range_m)
            state.range_sigma_m = _r(fix.range_sigma_m)
            state.range_cues = [c.to_dict() for c in fix.cues]
            state.bearing_deg = _r(math.degrees(fix.bearing_rad) % 360.0, 1)
            state.depression_deg = _r(math.degrees(fix.depression_rad), 1)
        return state

    def _recovery_readback(self, state: FollowState, now: float, phase: str) -> None:
        """The search budget left, the predicted path and search area, the
        pilot's vantage, and the latched hover point."""
        rec = self._recovery
        if rec is None:
            return
        if rec.hold_ne is not None:
            state.hold_ne = [rec.hold_ne[0], rec.hold_ne[1]]
        if rec.hold_reason == HOLD_CONFIRM_SUBJECT:
            state.candidate_track_id = rec.asked_track
            state.candidate_bbox = _track_box(self._latest_batch, rec.asked_track)
        if phase not in RECOVERY_PHASES:
            # Holding for the operator: the pilot's last vantage no longer
            # applies.
            return
        if rec.vantage_ne is not None:
            state.vantage_ne = [round(rec.vantage_ne[0], 2), round(rec.vantage_ne[1], 2)]
        state.vantage_state = rec.vantage_state
        state.occluder = rec.occluder
        state.reacquire_remaining_s = round(rec.remaining_s(now), 2)
        if phase == PHASE_SEARCHING:
            state.search_step = rec.step_index
        pred = self._search_prediction(now)
        if pred is None:
            return
        area = search_ellipse(target_of(pred, now), rec.sigma_k)
        state.search_area = {
            "center_ne": [round(area.center_ne[0], 2), round(area.center_ne[1], 2)],
            "semi_major_m": round(area.semi_major_m, 2),
            "semi_minor_m": round(area.semi_minor_m, 2),
            "heading_deg": round(area.heading_deg, 1),
        }
        subject = self._subject_view(now)
        if subject is not None:
            path = subject.path_ne(now)[:MAX_PATH_POINTS]
        else:
            path = [
                [n, e] for n, e in predicted_path(self._filter, now, vehicle_ne=self._vehicle_at_loss())
            ]
        state.predicted_path_ne = path or None


# The read-back's predicted subject positions: every PREDICTED_STEP_S over
# PREDICTED_HORIZON_S from now.
PREDICTED_STEP_S = 0.5
PREDICTED_HORIZON_S = 5.0


def _predicted_ned(filt: Any, now: float) -> list[list[float]] | None:
    """The filter's predicted subject position (north, east) at now and every
    PREDICTED_STEP_S after it, up to PREDICTED_HORIZON_S or as far as it
    still predicts."""
    out: list[list[float]] = []
    for k in range(int(PREDICTED_HORIZON_S / PREDICTED_STEP_S) + 1):
        pred = filt.predicted(now + k * PREDICTED_STEP_S)
        if pred is None:
            break
        out.append([round(pred[0][0], 2), round(pred[0][1], 2)])
    return out or None


def _sighting_box(s: Any) -> dict[str, object]:
    """The followed track's box as the read-back carries it, with its frame
    size and capture times."""
    return _box(s.camera_id, s.track_id, s.bbox, s.frame_wh, s.ts_ms, s.ts_sensor_ms)


def _track_box(batch: Any, track_id: int | None) -> dict[str, object] | None:
    """The box of ``track_id`` in ``batch``, as :func:`_sighting_box`'s;
    ``None`` when it is not there."""
    for det in getattr(batch, "detections", None) or ():
        if track_id is None or det.track_id != track_id or det.bbox is None:
            continue
        w, h = batch.frame_width, batch.frame_height
        size = (int(w), int(h)) if w and h else None
        return _box(
            str(batch.camera_id), track_id, det.bbox, size, int(batch.ts_ms or 0), sensor_ts_ms(batch)
        )
    return None


def _box(
    camera_id: str,
    track_id: int,
    b: Any,
    frame_wh: tuple[int, int] | None,
    ts_ms: int,
    ts_sensor_ms: int | None,
) -> dict[str, object]:
    w, h = frame_wh if frame_wh else (None, None)
    return {
        "camera_id": camera_id,
        "track_id": track_id,
        "frame_w": w,
        "frame_h": h,
        "x": round(float(b.x), 1),
        "y": round(float(b.y), 1),
        "w": round(float(b.width), 1),
        "h": round(float(b.height), 1),
        "ts_ms": ts_ms,
        "ts_sensor_ms": ts_sensor_ms,
    }


__all__ = ["ReadbackMixin"]
