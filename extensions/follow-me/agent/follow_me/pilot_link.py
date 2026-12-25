"""The pilot's side of the follow: its motion lease, the goals sent under it,
the operator's sticks, and the gimbal. A mixin of
:class:`follow_me.FollowMePlugin`."""

from __future__ import annotations

import asyncio
import math
from collections import deque
from dataclasses import replace
from typing import Any

from ados.sdk import clock

from follow_me import fc_state, mavlink_frames
from follow_me.background import Background
from follow_me.camera import FollowCamera
from follow_me.motion import (
    BUSY,
    ENDING_REFUSALS,
    GOAL_TIMEOUT,
    GOAL_TIMEOUT_S,
    LEASE_RETRY_S,
    NOT_HOLDER,
    SKILL_ID,
    Nudges,
    lease_error_reason,
)
from follow_me.state import (
    FOLLOW_STOPPED_TOPIC,
    HOLD_LEASE_BUSY,
    HOLD_LEASE_REFUSED,
    FollowConfig,
)

# Gimbal pointing is re-sent at most this often, and only while a frame this
# recent showed where the gimbal points: the follow places the subject by that
# angle, and a gimbal it cannot see move would turn the camera off unnoticed.
_GIMBAL_PERIOD_S = 0.2
_GIMBAL_SEEN_S = 1.0
# How long after a failed write the follow tries again to switch itself off.
_SWITCH_OFF_RETRY_S = 1.0


class PilotLinkMixin:
    """Holds the motion lease and sends the goals."""

    _ctx: Any
    _cfg: FollowConfig | None
    _config_epoch: int
    _pose: fc_state.Pose
    _background: Background
    _camera: FollowCamera
    _latest_batch_s: float
    # The pilot's lease id as it sent it (pilot.v1: an unsigned integer),
    # passed back unchanged to goal_send and lease_release.
    _lease_id: int | str | None
    _lease_tried_s: float
    _lease_refusal: str | None
    _revoked_reason: str | None
    # The pilot's or the host's own word for refusing the lease or the goals.
    _refusal: str | None
    _nudges: Nudges
    _range_tier: Any
    _recovery: Any
    _uncertain_since_s: float | None
    # Where the current hold began (n, e, d, yaw), or None while not holding.
    _hold_point: tuple[float, float, float, float] | None
    _setpoint_times: deque[float]
    _goal_kind: str | None
    _goal_refusal: tuple[str | None, str] | None
    _last_gimbal_s: float

    async def _ensure_lease(self, now: float) -> str | None:
        """Hold the pilot's motion lease; the hold reason when it is refused."""
        if self._lease_id is not None:
            return None
        if self._lease_refusal is not None and (now - self._lease_tried_s) < LEASE_RETRY_S:
            return self._lease_refusal
        self._lease_tried_s = now
        camera = self._camera.engage_refusal()
        if camera is not None:
            # Asked again with the next frame, not with the pilot.
            self._lease_refusal = None
            self._refusal = None
            return camera
        try:
            reply = await self._ctx.flight.lease_acquire(kind="motion", skill_id=SKILL_ID)
        except Exception as exc:  # noqa: BLE001
            self._ctx.log.warning("follow_me_lease_error", error=str(exc))
            reply = None
        if isinstance(reply, dict) and reply.get("ok") and reply.get("lease_id"):
            self._lease_id = reply["lease_id"]
            self._lease_refusal = None
            self._refusal = None
            self._ctx.log.info("follow_me_lease_acquired", lease_id=self._lease_id)
            return None
        err = lease_error_reason(reply)
        self._lease_refusal = HOLD_LEASE_BUSY if err == BUSY else HOLD_LEASE_REFUSED
        self._refusal = err
        self._ctx.log.info("follow_me_lease_refused", err=err)
        if err in ENDING_REFUSALS:
            # The switch-on no longer stands, as after a revoke: asking again
            # would take the vehicle as soon as the cause passed, whoever flies
            # it by then.
            self._revoked_reason = err
        return self._lease_refusal

    async def _release_lease(self) -> None:
        lease_id = self._lease_id
        self._lease_refusal = None
        self._refusal = None
        if lease_id is None:
            return
        self._lease_id = None
        try:
            await self._ctx.flight.lease_release(lease_id)
        except Exception as exc:  # noqa: BLE001
            self._ctx.log.warning("follow_me_lease_release_error", error=str(exc))

    def _on_lease_revoked(self, payload: dict[str, Any]) -> None:
        if self._lease_id is None or str(payload.get("lease_id")) != str(self._lease_id):
            return
        self._lease_id = None
        self._revoked_reason = str(payload.get("reason") or "revoked")

    def _on_sticks(self, payload: dict[str, Any]) -> None:
        if self._lease_id is None or str(payload.get("lease_id")) != str(self._lease_id):
            return
        if self._cfg is None:
            return
        # A distance or radius is nudged from the one flown, never below the
        # range's minimum.
        self._nudges.on_sticks(
            self._nudges.apply_to(self._cfg),
            payload.get("axes"),
            fc_state.monotonic(),
            least_standoff_m=self._range_tier.min_standoff_m,
        )

    def _on_revoked_stop(self) -> None:
        """The pilot took the vehicle back, or will not give it: switch the
        skill off so every surface's toggle follows, and say why."""
        reason = self._revoked_reason
        self._revoked_reason = None
        self._ctx.log.info("follow_me_lease_revoked", reason=reason)
        if self._cfg is not None:
            self._cfg = replace(self._cfg, active=False)
        # On the config lane: no read sees the switch still on after this, and
        # one already out no longer counts.
        self._config_epoch += 1
        self._background.post("config", self._write_inactive)
        self._recovery = None
        self._uncertain_since_s = None
        self._publish_event(FOLLOW_STOPPED_TOPIC, {"reason": reason})

    async def _write_inactive(self) -> None:
        """Switch the skill off in the config, however long that takes: read
        as still on, the follow would ask for the vehicle again."""
        while True:
            try:
                await self._ctx.config.set("active", False)
                return
            except Exception as exc:  # noqa: BLE001
                self._ctx.log.warning("follow_me_switch_off_failed", error=str(exc))
            await clock.sleep(_SWITCH_OFF_RETRY_S)

    async def _send_goal(self, goal: dict[str, Any], now: float) -> bool:
        """Send one goal under the lease and count it toward the published
        send rate (the read-back is where a bench reads the rate); whether it
        was refused. Any goal but a hold ends the hold, so the next one latches
        where it begins. A refused goal is logged once per kind and reason and
        leaves no `goal_kind`: the pilot is not flying it. A lease that is no
        longer this follow's is dropped, and asked for again."""
        lease_id = self._lease_id
        if lease_id is None:
            return True
        kind = goal.get("kind")
        if kind != "position":
            self._hold_point = None
        try:
            reply = await asyncio.wait_for(
                self._ctx.flight.goal_send(lease_id, goal), GOAL_TIMEOUT_S
            )
        except TimeoutError:
            reply = {"ok": False, "err": GOAL_TIMEOUT}
        except Exception as exc:  # noqa: BLE001 - the host rejected it at decode
            reply = {"ok": False, "err": str(exc)}
        self._setpoint_times.append(now)
        if isinstance(reply, dict) and not reply.get("ok", True):
            refusal = (kind, lease_error_reason(reply))
            if refusal != self._goal_refusal:
                self._ctx.log.warning("follow_me_goal_refused", kind=kind, err=refusal[1])
            self._goal_refusal = refusal
            self._goal_kind = None
            self._refusal = refusal[1]
            if refusal[1] == NOT_HOLDER and self._lease_id == lease_id:
                self._lease_id = None
            return True
        if self._goal_refusal is not None:
            self._ctx.log.info("follow_me_goal_accepted", kind=kind)
        self._goal_refusal = None
        self._goal_kind = kind
        self._refusal = None
        return False

    def _gimbal_seen(self, now: float) -> bool:
        """Whether a recent frame showed where a gimbal points the camera."""
        return (
            self._camera.gimbal
            and self._camera.usable
            and now - self._latest_batch_s <= _GIMBAL_SEEN_S
        )

    def _point_gimbal(
        self, cfg: FollowConfig, now: float, north: float, east: float, agl: float
    ) -> None:
        if not cfg.gimbal_point:
            return
        dn = north - self._pose.north_m
        de = east - self._pose.east_m
        pitch_deg, yaw_deg = mavlink_frames.gimbal_angles_for_target(
            slant_range_m=math.hypot(math.hypot(dn, de), agl),
            agl_m=agl,
            bearing_rad=math.atan2(de, dn),
            vehicle_yaw_rad=self._pose.yaw,
        )
        self._send_gimbal(now, pitch_deg, yaw_deg)

    def _send_gimbal(self, now: float, pitch_deg: float, yaw_deg: float) -> None:
        """Point the gimbal (pitch negative = down, yaw relative to the
        vehicle), at most every _GIMBAL_PERIOD_S and only while a recent frame
        shows where it points."""
        if (now - self._last_gimbal_s) < _GIMBAL_PERIOD_S or not self._gimbal_seen(now):
            return
        frame = mavlink_frames.build_gimbal_pitchyaw(pitch_deg=pitch_deg, yaw_deg=yaw_deg)
        if self._background.start("gimbal", lambda: self._ctx.mavlink.send(frame)):
            self._last_gimbal_s = now


__all__ = ["PilotLinkMixin"]
