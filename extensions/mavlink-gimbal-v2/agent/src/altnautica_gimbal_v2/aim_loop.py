"""The aim loop: the safety gate between the vision engine and the gimbal.

A mixin of :class:`altnautica_gimbal_v2.plugin.GimbalV2Plugin`. The loop
commands the gimbal ONLY while the engine reports a target that is tracked and
``locked`` and the gimbal reports its own attitude. On anything else it stops
commanding.

In rate mode "stops commanding" is not enough: a gimbal keeps turning at the
last rate it was given. Every path out of a rate therefore sends a zero rate,
repeated because a single command can be lost, and a deadman sends it when the
detections themselves stop.
"""

from __future__ import annotations

import asyncio
import logging
import time
from collections.abc import Callable
from typing import Any

from ados.sdk.tracking import LOCK_LOCKED, EffectiveLock, LockedTargetTracker

from altnautica_gimbal_v2.aim import GimbalAimController
from altnautica_gimbal_v2.attitude import GimbalAttitude

log = logging.getLogger("altnautica_gimbal_v2.plugin")

# A rate not renewed by a detection within this long is stopped.
_RATE_DEADMAN_S = 0.4

# A stop is sent again this many times, this far apart.
_STOP_REPEATS = 2
_STOP_REPEAT_S = 0.2

# The aim loop moves the gimbal only from an attitude report younger than this.
ATTITUDE_FRESH_S = 1.0


class AimLoopMixin:
    """Aim half of the gimbal plugin."""

    _ctx: Any
    _loop: asyncio.AbstractEventLoop | None
    _driver: Any
    _session: Any
    _controller: GimbalAimController | None
    _tracker: LockedTargetTracker
    _aim_active: bool
    _rate_mode: bool
    _aim_camera: str | None
    # The gimbal's last attitude report and when it arrived (monotonic).
    _attitude: GimbalAttitude | None
    _attitude_at: float
    # The aim model has been started from the gimbal's reported attitude.
    _aim_seeded: bool
    # The last command sent to the gimbal was a rate, so it may be turning.
    _slewing: bool
    _rate_timer: asyncio.TimerHandle | None
    _last_aim_state: tuple[Any, ...] | None

    # -- detections ----------------------------------------------------

    async def _on_batch(self, batch: Any) -> None:
        controller, driver, session = self._controller, self._driver, self._session
        if self._ctx is None or controller is None or driver is None or session is None:
            return
        if self._aim_camera is not None and str(batch.camera_id) != self._aim_camera:
            return

        # Hand the batch to the shared safety gate. It adopts the engine's
        # designated target (never our own) and applies the coast window.
        now = time.monotonic()
        self._tracker.record(batch, now)
        if not self._aim_active:
            return

        target = self._tracker.locked_target(now)
        if target is None:
            await self._hold_aim(now)
            return
        attitude = self._attitude
        if (
            attitude is None
            or now - self._attitude_at > ATTITUDE_FRESH_S
            or (self._rate_mode and not session.manager.rate_ready)
        ):
            # Without a report there is no angle to continue from and no way to
            # keep a rate inside the travel limits.
            self._disengage()
            await self._publish_aim_state(False, LOCK_LOCKED, target.track_id)
            return

        optics = controller.optics(batch)
        if self._rate_mode:
            result = controller.rate(target.bbox, optics)
        else:
            if not self._aim_seeded:
                controller.seed(attitude.pitch_deg, attitude.yaw_deg)
                self._aim_seeded = True
            result = controller.update(target.bbox, optics)
        if result is None:
            # Inside the dead-band: on target, hold.
            self._stop_rate()
            await self._publish_aim_state(False, LOCK_LOCKED, target.track_id)
            return

        try:
            if self._rate_mode:
                self._slewing = True
                await driver.command_rate(session, *result)
                self._start_rate_timer(_RATE_DEADMAN_S, self._stop_rate)
            else:
                self._stop_rate(repeats=0)
                await driver.command_attitude(session, *result)
        except Exception:  # noqa: BLE001
            log.warning("gimbal aim command failed", exc_info=True)
            self._disengage()
            await self._publish_aim_state(False, LOCK_LOCKED, target.track_id)
            return
        await self._publish_aim_state(
            not session.manager.refused, LOCK_LOCKED, target.track_id
        )

    async def _hold_aim(self, now: float) -> None:
        """Stop commanding while there is no locked target.

        Lost (tracker-reported, or the coast window elapsed) also drops the
        lock, so a fresh operator designate is required.
        """
        self._disengage()
        lock = self._tracker.effective_lock(now)
        if lock is EffectiveLock.LOST:
            self._tracker.drop()
        await self._publish_aim_state(False, lock.value, self._tracker.track_id)

    async def _check_lock_expired(self) -> None:
        """Report the target lost when the detections themselves stopped."""
        now = time.monotonic()
        if self._aim_active and self._tracker.effective_lock(now) is EffectiveLock.LOST:
            await self._hold_aim(now)

    # -- stopping ------------------------------------------------------

    def _disengage(self, *, repeats: int = _STOP_REPEATS) -> None:
        """Stop the aim's motion; the next aim command starts again from the
        gimbal's reported attitude."""
        self._aim_seeded = False
        self._stop_rate(repeats=repeats)

    def _stop_rate(self, *, repeats: int = _STOP_REPEATS) -> None:
        """Send a zero rate if the gimbal may still be turning.

        ``repeats=0`` is for a caller about to send another pointing command,
        which a repeated stop would interrupt.
        """
        if self._slewing:
            self._slewing = False
            self._send_stop(repeats)
        elif repeats == 0:
            self._cancel_rate_timer()

    def _send_stop(self, repeats: int) -> None:
        self._cancel_rate_timer()
        if self._driver is None or self._session is None:
            return
        self._driver.stop_rate(self._session)
        if repeats > 0:
            self._start_rate_timer(_STOP_REPEAT_S, self._send_stop, repeats - 1)

    def _start_rate_timer(self, delay_s: float, call: Callable[..., None], *args: Any) -> None:
        self._cancel_rate_timer()
        if self._loop is not None:
            self._rate_timer = self._loop.call_later(delay_s, call, *args)

    def _cancel_rate_timer(self) -> None:
        if self._rate_timer is not None:
            self._rate_timer.cancel()
            self._rate_timer = None

    # -- read-back -----------------------------------------------------

    async def _publish_aim_state(
        self, commanding: bool, lock_state: str | None, target_id: int | None
    ) -> None:
        """Publish the aim read-back, gated on change to avoid spamming
        the event bus on every detection batch. Best-effort."""

        state = (self._aim_active, commanding, lock_state, target_id)
        if state == self._last_aim_state:
            return
        self._last_aim_state = state
        ctx = self._ctx
        if ctx is None:
            return
        try:
            await ctx.events.publish(
                "sensor.gimbal.aim",
                {
                    # `state` drives the aim Skill's Bar state (active when the
                    # aim behaviour is armed); the rest is the panel read-back.
                    "state": "active" if self._aim_active else "idle",
                    "aim_active": self._aim_active,
                    "commanding": commanding,
                    "lock_state": lock_state,
                    "target_id": target_id,
                },
            )
        except Exception:  # noqa: BLE001
            log.warning("gimbal aim-state publish failed", exc_info=True)


__all__ = ["ATTITUDE_FRESH_S", "AimLoopMixin"]
