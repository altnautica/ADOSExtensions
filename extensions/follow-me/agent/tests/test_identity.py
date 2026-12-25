"""Who is taken for the lost subject again: a match held over several batches,
judged harder the longer the subject has been gone, never one of the people
seen beside them, and never on colours alone once a few seconds have passed."""

from __future__ import annotations

import asyncio
import math
from typing import Any

import pytest
from ados.sdk.vision import BoundingBox, Detection, DetectionBatch
from follow_fakes import (
    FRONT,
    _Ctx,
    _events,
    _install_clock,
    _state_events,
    tick,
)
from follow_me.reacquire import COLOUR_MODEL, COLOUR_ONLY_MAX_S, CONFIRM_BATCHES
from follow_me.state import (
    FOLLOW_LOST_TOPIC,
    FOLLOW_REACQUIRED_TOPIC,
    LOCK_LOCKED,
    LOCK_LOST,
    PHASE_AWAIT_OPERATOR,
    PHASE_FOLLOWING,
)
from test_follow_v03 import _fresh
from test_recovery import _cfg, _plugin

_REID = "osnet_x0_25"
_BOX = BoundingBox(x=315.0, y=235.0, width=10.0, height=10.0)
# Beside the subject, clear of its box, near enough to be where it could be.
_BESIDE = BoundingBox(x=330.0, y=235.0, width=10.0, height=10.0)


def _look(alike: float) -> list[float]:
    """An embedding of cosine ``alike`` to the subject's."""
    return [alike, math.sqrt(1.0 - alike * alike), 0.0]


def _det(
    track_id: int,
    alike: float = 1.0,
    *,
    lock: str | None = None,
    model: str = _REID,
    bbox: BoundingBox = _BOX,
) -> Detection:
    return Detection(
        # A fresh box object per sighting: the loop measures each new one once.
        bbox=BoundingBox(bbox.x, bbox.y, bbox.width, bbox.height),
        class_label="person",
        confidence=0.9,
        track_id=track_id,
        lock_state=lock,
        attributes={"embedding": _look(alike), "embedding_model": model},
    )


async def _see(
    plugin: Any, clock: Any, *dets: Detection, dt: float = 0.1, window: BoundingBox | None = None
) -> None:
    clock.advance(dt)
    _fresh(plugin)
    plugin._on_batch(
        DetectionBatch(
            model_id="person",
            camera_id="uvc-0",
            camera_pose=FRONT,
            frame_id=1,
            ts_ms=0,
            frame_width=640,
            frame_height=480,
            crop_window=window,
            detections=list(dets),
        )
    )
    await tick(plugin)


async def _lost(
    monkeypatch: Any, *beside: Detection, model: str = _REID, **config: Any
) -> tuple[Any, _Ctx, Any]:
    """A subject followed as track 7, with ``beside`` in view, then lost."""
    ctx = _Ctx(
        config=_cfg(search_budget_s=30.0, **config),
        designate_result={"designated": True, "track_id": 9, "camera_id": "uvc-0"},
    )
    plugin = _plugin(ctx)
    clock = _install_clock(monkeypatch)
    for _ in range(3):
        await _see(plugin, clock, _det(7, lock=LOCK_LOCKED, model=model), *beside)
    await _see(plugin, clock, _det(7, lock=LOCK_LOST, model=model))
    assert plugin._recovery is not None
    return plugin, ctx, clock


async def _nobody_for(plugin: Any, clock: Any, seconds: float) -> None:
    for _ in range(round(seconds / 0.5)):
        await _see(plugin, clock, dt=0.5)


def _designates(ctx: _Ctx) -> list[dict[str, Any]]:
    return ctx.vision.designate_calls


# -- evidence over time -------------------------------------------------------


@pytest.mark.asyncio
async def test_a_match_is_designated_on_its_third_batch_in_a_row(monkeypatch: Any) -> None:
    plugin, ctx, clock = await _lost(monkeypatch)
    for _ in range(CONFIRM_BATCHES - 1):
        await _see(plugin, clock, _det(30))
    # One frame without the person starts the count over.
    await _see(plugin, clock)
    for _ in range(CONFIRM_BATCHES - 1):
        await _see(plugin, clock, _det(30))
    assert _designates(ctx) == []
    await _see(plugin, clock, _det(30))
    (call,) = _designates(ctx)
    # The operator's subject seen again, not a target of the follow's own.
    assert call["continues"] is True


@pytest.mark.asyncio
async def test_a_match_that_moves_to_another_track_starts_over(monkeypatch: Any) -> None:
    plugin, ctx, clock = await _lost(monkeypatch)
    for track in (30, 30, 31, 31):
        await _see(plugin, clock, _det(track))
    assert _designates(ctx) == []
    await _see(plugin, clock, _det(31))
    assert len(_designates(ctx)) == 1


@pytest.mark.asyncio
async def test_a_crop_batch_that_looked_elsewhere_is_no_miss(monkeypatch: Any) -> None:
    plugin, ctx, clock = await _lost(monkeypatch)
    window = BoundingBox(0.0, 0.0, 200.0, 200.0)
    for _ in range(CONFIRM_BATCHES - 1):
        await _see(plugin, clock, _det(30))
        await _see(plugin, clock, window=window)
    assert _designates(ctx) == []
    await _see(plugin, clock, _det(30))
    assert len(_designates(ctx)) == 1


@pytest.mark.asyncio
async def test_the_same_likeness_is_enough_early_and_not_late(monkeypatch: Any) -> None:
    # 0.80 passes the 0.75 setting; 12 s after the loss 0.81 is asked for.
    plugin, ctx, clock = await _lost(monkeypatch)
    for _ in range(CONFIRM_BATCHES):
        await _see(plugin, clock, _det(30, 0.80))
    assert len(_designates(ctx)) == 1

    plugin, ctx, clock = await _lost(monkeypatch)
    await _nobody_for(plugin, clock, 12.0)
    for _ in range(2 * CONFIRM_BATCHES):
        await _see(plugin, clock, _det(30, 0.80))
    assert _designates(ctx) == []
    for _ in range(CONFIRM_BATCHES):
        await _see(plugin, clock, _det(31, 0.90))
    assert len(_designates(ctx)) == 1


@pytest.mark.asyncio
async def test_a_bystander_seen_during_the_follow_is_never_the_subject(monkeypatch: Any) -> None:
    # Someone alike enough to pass on their own, but seen beside the subject.
    plugin, ctx, clock = await _lost(monkeypatch, _det(12, 0.86, bbox=_BESIDE))
    for _ in range(2 * CONFIRM_BATCHES):
        await _see(plugin, clock, _det(40, 0.86))
    assert _designates(ctx) == []
    # The subject itself is still found.
    for _ in range(CONFIRM_BATCHES):
        await _see(plugin, clock, _det(41, 0.99))
    assert len(_designates(ctx)) == 1

    # The same person never seen beside the subject would have passed.
    plugin, ctx, clock = await _lost(monkeypatch)
    for _ in range(CONFIRM_BATCHES):
        await _see(plugin, clock, _det(40, 0.86))
    assert len(_designates(ctx)) == 1


# -- colours alone --------------------------------------------------------------


async def _asked(monkeypatch: Any) -> tuple[Any, _Ctx, Any]:
    """Four seconds after the loss, someone in the same colours is found."""
    plugin, ctx, clock = await _lost(monkeypatch, model=COLOUR_MODEL)
    await _nobody_for(plugin, clock, 4.0)
    for _ in range(CONFIRM_BATCHES):
        await _see(plugin, clock, _det(30, model=COLOUR_MODEL))
    return plugin, ctx, clock


@pytest.mark.asyncio
async def test_on_colours_alone_a_match_is_followed_only_at_first(monkeypatch: Any) -> None:
    assert COLOUR_ONLY_MAX_S == 3.0
    plugin, ctx, clock = await _lost(monkeypatch, model=COLOUR_MODEL)
    await _nobody_for(plugin, clock, 2.0)
    for _ in range(CONFIRM_BATCHES):
        await _see(plugin, clock, _det(30, model=COLOUR_MODEL))
    assert len(_designates(ctx)) == 1
    # A re-identification model is trusted throughout.
    plugin, ctx, clock = await _lost(monkeypatch)
    await _nobody_for(plugin, clock, 4.0)
    for _ in range(CONFIRM_BATCHES):
        await _see(plugin, clock, _det(30))
    assert len(_designates(ctx)) == 1


@pytest.mark.asyncio
async def test_later_the_operator_is_asked_and_shown_who(monkeypatch: Any) -> None:
    plugin, ctx, clock = await _asked(monkeypatch)
    assert _designates(ctx) == []
    st = _state_events(ctx)[-1]
    assert (st["phase"], st["hold_reason"]) == (PHASE_AWAIT_OPERATOR, "confirm-subject")
    assert st["commanding"] is False and st["candidate_track_id"] == 30
    assert (st["candidate_bbox"]["track_id"], st["candidate_bbox"]["x"]) == (30, 315.0)
    (lost,) = _events(ctx, FOLLOW_LOST_TOPIC)
    assert lost["reason"] == "confirm_subject" and lost["candidate_track_id"] == 30
    assert ctx.flight.setpoints[-1]["kind"] == "position"
    # However long they stay in view, it waits.
    for _ in range(20):
        await _see(plugin, clock, _det(30, model=COLOUR_MODEL))
    assert _designates(ctx) == [] and _events(ctx, FOLLOW_REACQUIRED_TOPIC) == []
    # Out of view: still named, with no box to draw.
    await _see(plugin, clock, dt=1.1)
    st = _state_events(ctx)[-1]
    assert st["candidate_track_id"] == 30 and st["candidate_bbox"] is None


@pytest.mark.parametrize("track", [30, 50], ids=["same-id", "fresh-id"])
@pytest.mark.asyncio
async def test_the_operators_designate_confirms(monkeypatch: Any, track: int) -> None:
    plugin, ctx, clock = await _asked(monkeypatch)
    await _see(plugin, clock, _det(track, model=COLOUR_MODEL, lock=LOCK_LOCKED))
    st = _state_events(ctx)[-1]
    assert st["phase"] == PHASE_FOLLOWING and plugin._recovery is None
    assert st["candidate_track_id"] is None and st["candidate_bbox"] is None


@pytest.mark.asyncio
async def test_searching_on_turns_the_match_down(monkeypatch: Any) -> None:
    plugin, ctx, clock = await _asked(monkeypatch)
    await ctx.config.set("operator_resume_seq", 1)
    await _see(plugin, clock, dt=1.1)
    assert _state_events(ctx)[-1]["phase"] != PHASE_AWAIT_OPERATOR
    # The one turned down is not asked about again; somebody else is.
    for _ in range(2 * CONFIRM_BATCHES):
        await _see(plugin, clock, _det(30, model=COLOUR_MODEL))
    assert _state_events(ctx)[-1]["phase"] != PHASE_AWAIT_OPERATOR
    for _ in range(CONFIRM_BATCHES):
        await _see(plugin, clock, _det(33, model=COLOUR_MODEL))
    assert _state_events(ctx)[-1]["candidate_track_id"] == 33


# -- the designate itself -------------------------------------------------------


@pytest.mark.asyncio
async def test_a_slow_designate_holds_no_goal_up_and_a_late_answer_is_not_adopted(
    monkeypatch: Any,
) -> None:
    plugin, ctx, clock = await _lost(monkeypatch)
    answer = asyncio.Event()
    reply = ctx.vision.designate_track

    async def slow(*a: Any, **k: Any) -> dict:
        result = await reply(*a, **k)
        await answer.wait()
        return result

    ctx.vision.designate_track = slow  # type: ignore[method-assign]

    async def step(*dets: Detection) -> None:
        # As the loop runs: nothing settles between iterations.
        clock.advance(0.1)
        _fresh(plugin)
        plugin._on_batch(
            DetectionBatch(
                model_id="person",
                camera_id="uvc-0",
                camera_pose=FRONT,
                frame_id=1,
                ts_ms=0,
                frame_width=640,
                frame_height=480,
                detections=list(dets),
            )
        )
        await plugin._tick()
        await asyncio.sleep(0)

    for _ in range(CONFIRM_BATCHES):
        await step(_det(30))
    assert len(_designates(ctx)) == 1
    sent = len(ctx.flight.setpoints)
    # Given up on after 3 s without a lock, its goals still going out.
    for _ in range(32):
        await step()
    assert len(ctx.flight.setpoints) == sent + 32
    rec = plugin._recovery
    assert rec is not None and rec.designated is False
    answer.set()
    await plugin._background.settle()
    # The answer names a track given up on: locked later, it is not taken for
    # the operator's designate.
    assert 9 in rec.excluded_tracks
    await _see(plugin, clock, _det(9, lock=LOCK_LOCKED))
    assert plugin._recovery is rec


@pytest.mark.asyncio
async def test_a_refused_designate_lets_the_search_go_on(monkeypatch: Any) -> None:
    plugin, ctx, clock = await _lost(monkeypatch)
    ctx.vision._designate_result = {"designated": False}
    before = plugin._filter.last_estimate()
    for _ in range(CONFIRM_BATCHES):
        await _see(plugin, clock, _det(30))
    assert len(_designates(ctx)) == 1
    assert plugin._recovery.designated is False
    # Nobody was locked, so the estimate did not move to them.
    assert plugin._filter.last_estimate() == before
