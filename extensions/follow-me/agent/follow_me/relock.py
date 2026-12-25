"""Re-locking the lost subject: matching each new batch, and designating the
match with the vision engine. A mixin of :class:`follow_me.FollowMePlugin`,
driven by :mod:`follow_me.recovery`; the matching rules are
:mod:`follow_me.reacquire`'s."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any

from follow_me.background import Background
from follow_me.camera import follow_camera, sensor_ts_ms
from follow_me.reacquire import (
    COLOUR_MODEL,
    COLOUR_ONLY_MAX_S,
    PERSON,
    Candidate,
    best_candidate,
    required_similarity,
)
from follow_me.state import FollowConfig

if TYPE_CHECKING:
    from follow_me.recovery import Recovery


class RelockMixin:
    """Finds the lost subject again."""

    _ctx: Any
    _recovery: Recovery | None
    _pose: Any
    _filter: Any
    _template: Any
    _others: Any
    _background: Background
    _latest_batch: Any
    _latest_batch_s: float
    _fused_s: float

    def _try_reacquire(self, cfg: FollowConfig, now: float, rec: Recovery) -> None:
        """Match the newest batch, and designate the person who has been the
        match in enough of them. On colours alone, too long after the loss, ask
        the operator instead (``rec.asked_track``)."""
        batch = self._latest_batch
        if batch is None or self._latest_batch_s <= rec.last_batch_s:
            return
        rec.last_batch_s = self._latest_batch_s
        fw = getattr(batch, "frame_width", None)
        fh = getattr(batch, "frame_height", None)
        frame_w, frame_h = (int(fw), int(fh)) if fw and fh else self._frame_size()
        # The boxes are projected through the attitude their frame was
        # exposed at, and through the camera as it was then.
        ts_ms = int(getattr(batch, "ts_ms", 0) or 0)
        exposed_s = self._exposure_s(ts_ms, sensor_ts_ms(batch))
        camera = follow_camera(batch, cfg)

        def measure(bbox: Any) -> tuple[float, float, Any] | None:
            fix = self._measure_box(now, bbox, frame_w, frame_h, camera, exposed_s)
            if fix is None:
                return None
            return (
                self._pose.north_m + fix.offset_north_m,
                self._pose.east_m + fix.offset_east_m,
                fix.covariance(),
            )

        cand = best_candidate(
            getattr(batch, "detections", None) or (),
            template=self._template,
            min_similarity=required_similarity(cfg.reacquire_min_similarity, now - rec.lost_s),
            measure=measure,
            gate=lambda n, e, cov: self._filter.mahalanobis(now, n, e, cov, self._vehicle_at_loss()),
            others=self._others,
            rejected=rec.rejected_tracks,
        )
        if cand is None and getattr(batch, "crop_window", None) is not None:
            # Only a window of the frame was looked in: whoever is outside it
            # was not missed.
            return
        if not rec.streak.note(None if cand is None else cand.track_id) or cand is None:
            return
        if cand.model == COLOUR_MODEL and now - rec.lost_s > COLOUR_ONLY_MAX_S:
            rec.asked_track = cand.track_id
            return
        rec.designates_sent += 1
        number = rec.designates_sent
        # The engine may apply the designate before it answers, or lose its
        # answer: from here on a new lock is this recovery's own, announced,
        # and not taken for the operator's.
        rec.designated = True
        rec.designated_track = None
        rec.designated_s = now
        rec.candidate, rec.candidate_s, rec.candidate_taken = cand, now, False
        self._background.post(
            "designate", lambda: self._designate(rec, number, batch.camera_id, cand)
        )

    async def _designate(self, rec: Recovery, number: int, camera_id: str, cand: Candidate) -> None:
        """Designate ``cand`` as the operator's subject seen again."""
        det = cand.detection
        try:
            result = await self._ctx.vision.designate_track(
                camera_id,
                det.bbox,
                class_label=PERSON,
                confidence=float(det.confidence),
                continues=True,
            )
        except Exception as exc:  # noqa: BLE001
            self._ctx.log.warning("follow_me_reacquire_designate_failed", error=str(exc))
            return
        reply = result if isinstance(result, dict) else {}
        raw = reply.get("track_id")
        track = raw if reply.get("designated") and isinstance(raw, int) else None
        if self._recovery is not rec:
            return
        if not rec.designated or number != rec.designates_sent:
            # Given up on before the engine answered.
            if track is not None:
                rec.excluded_tracks.add(track)
            return
        if not reply.get("designated"):
            rec.designated = False
            rec.candidate = None
            return
        rec.designated_track = track
        self._take_candidate(rec)
        self._ctx.log.info(
            "follow_me_reacquire_designated",
            track_id=track,
            similarity=round(cand.similarity, 3),
            continued=bool(reply.get("continued")),
            phase=rec.phase,
        )

    def _take_candidate(self, rec: Recovery) -> None:
        """Start the estimate over where the designated candidate was seen: it
        already passed the re-lock position check, so with no outlier gate."""
        cand = rec.candidate
        if cand is None or rec.candidate_taken:
            return
        rec.candidate_taken = True
        self._filter.update(rec.candidate_s, cand.north_m, cand.east_m, cand.covariance, gated=False)
        self._fused_s = rec.candidate_s


__all__ = ["RelockMixin"]
