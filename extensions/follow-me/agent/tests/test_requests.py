"""What the follow loop waits for: its goal, and that for no longer than the
pilot can spare. Every other request runs beside it, a refusal is read back
as it was given, and the follow does not take the vehicle on a camera it
cannot range through."""

from __future__ import annotations

import asyncio
import dataclasses
from typing import Any

import pytest
from ados.sdk.vision import BoundingBox
from follow_fakes import (
    _arm_guided,
    _Ctx,
    _events,
    _install_clock,
    _level_pose,
    _make_plugin,
    _see_camera,
    _seed_lock,
    _state_events,
    _telemetry_config,
    camera_pose,
    tick,
)
from follow_me.background import Background
from follow_me.motion import GOAL_TIMEOUT_S
from follow_me.projection import CUE_LIDAR
from follow_me.ranging import RangeCue
from follow_me.state import FOLLOW_STOPPED_TOPIC


def _ready(plugin: Any, clock: Any) -> None:
    _level_pose(plugin)
    _arm_guided(plugin)
    _seed_lock(plugin, at=clock.now)


async def _following(monkeypatch: Any, **config: Any) -> tuple[Any, _Ctx, Any]:
    """A plugin flying a follow under lease 7."""
    ctx = _Ctx(config={**_telemetry_config(), **config})
    plugin = _make_plugin(ctx)
    clock = _install_clock(monkeypatch)
    _ready(plugin, clock)
    await tick(plugin)
    assert plugin._lease_id == 7
    return plugin, ctx, clock


async def _never(*_a: Any, **_k: Any) -> Any:
    await asyncio.Event().wait()


# -- the lanes ----------------------------------------------------------------


@pytest.mark.asyncio
async def test_a_lane_runs_in_order_and_keeps_only_the_newest_of_a_kind() -> None:
    errors: list[str] = []
    lanes = Background(lambda lane, exc: errors.append(f"{lane}: {exc}"))
    gate = asyncio.Event()
    done: list[str] = []

    async def say(word: str) -> None:
        done.append(word)

    async def fail() -> None:
        raise RuntimeError("refused")

    lanes.post("publish", gate.wait)
    await asyncio.sleep(0)
    lanes.post("publish", lambda: say("state 1"), replaces="state")
    lanes.post("publish", fail)
    lanes.post("publish", lambda: say("event"))
    lanes.post("publish", lambda: say("state 2"), replaces="state")
    assert lanes.start("publish", lambda: say("late")) is False
    # Another lane is not held up.
    assert lanes.start("config", lambda: say("config")) is True
    await asyncio.sleep(0)
    assert done == ["config"]
    gate.set()
    await lanes.settle()
    assert done == ["config", "event", "state 2"]
    assert errors == ["publish: refused"]


@pytest.mark.asyncio
async def test_goals_go_on_while_every_other_request_is_stuck(monkeypatch: Any) -> None:
    plugin, ctx, clock = await _following(monkeypatch)
    ctx.vision.request_detection = _never
    ctx.config.get = _never  # type: ignore[method-assign]
    ctx.events.publish = _never  # type: ignore[method-assign]
    ctx.mavlink.send = _never  # type: ignore[method-assign]
    sent = len(ctx.flight.setpoints)

    async def loop() -> None:
        for _ in range(20):
            clock.advance(0.05)
            _ready(plugin, clock)
            plugin._housekeeping(clock.now)
            plugin._refresh_config(clock.now)
            await plugin._tick()

    await asyncio.wait_for(loop(), 5.0)
    assert len(ctx.flight.setpoints) == sent + 20
    # The reports waiting behind the stuck one are one, not twenty.
    assert len(plugin._background._waiting["publish"]) == 1
    await plugin._background.close()


# -- the goal -----------------------------------------------------------------


@pytest.mark.asyncio
async def test_a_goal_the_host_does_not_answer_is_given_up_on(monkeypatch: Any) -> None:
    plugin, ctx, clock = await _following(monkeypatch)
    assert GOAL_TIMEOUT_S == 0.2
    answered = ctx.flight.goal_send
    ctx.flight.goal_send = _never  # type: ignore[method-assign]
    clock.advance(0.05)
    _ready(plugin, clock)
    await asyncio.wait_for(tick(plugin), 2.0)
    st = _state_events(ctx)[-1]
    assert st["commanding"] is False
    assert (st["hold_reason"], st["refusal"]) == ("goal-refused", "goal_timeout")
    # The lease is still this follow's: the next goal is tried under it.
    ctx.flight.goal_send = answered  # type: ignore[method-assign]
    clock.advance(0.05)
    _ready(plugin, clock)
    await tick(plugin)
    st = _state_events(ctx)[-1]
    assert st["commanding"] is True and st["refusal"] is None
    assert len(ctx.flight.acquires) == 1


@pytest.mark.asyncio
async def test_a_lease_that_is_not_ours_any_more_is_dropped(monkeypatch: Any) -> None:
    # The revoke never arrived: every goal would be refused for good.
    plugin, ctx, clock = await _following(monkeypatch)
    ctx.flight.goal_reply = {"ok": False, "err": "not_holder"}
    clock.advance(0.05)
    _ready(plugin, clock)
    await tick(plugin)
    st = _state_events(ctx)[-1]
    assert plugin._lease_id is None and st["lease_id"] is None
    assert (st["commanding"], st["refusal"]) == (False, "not_holder")
    # Asked for again, and the pilot has its say.
    ctx.flight.acquire_reply = {"ok": False, "err": "operator_hold"}
    for _ in range(2):
        clock.advance(0.05)
        _ready(plugin, clock)
        await tick(plugin)
    assert _events(ctx, FOLLOW_STOPPED_TOPIC) == [{"reason": "operator_hold"}]


@pytest.mark.asyncio
async def test_a_refused_lease_reads_back_the_pilots_own_word(monkeypatch: Any) -> None:
    ctx = _Ctx(config=_telemetry_config())
    ctx.flight.acquire_reply = {"ok": False, "err": "landed"}
    plugin = _make_plugin(ctx)
    clock = _install_clock(monkeypatch)
    _ready(plugin, clock)
    await tick(plugin)
    st = _state_events(ctx)[-1]
    assert (st["hold_reason"], st["refusal"]) == ("lease-refused", "landed")
    ctx.flight.acquire_reply = {"ok": True, "lease_id": 8}
    clock.advance(1.1)
    _ready(plugin, clock)
    await tick(plugin)
    st = _state_events(ctx)[-1]
    assert st["commanding"] is True and st["refusal"] is None


# -- switching off --------------------------------------------------------------


@pytest.mark.asyncio
async def test_a_config_read_from_before_a_revoke_does_not_switch_the_follow_on(
    monkeypatch: Any,
) -> None:
    plugin, ctx, clock = await _following(monkeypatch)
    answer = asyncio.Event()
    read = ctx.config.get

    async def slow(key: str, default: Any = None) -> Any:
        value = await read(key, default)
        await answer.wait()
        return value

    ctx.config.get = slow  # type: ignore[method-assign]
    clock.advance(0.05)
    plugin._refresh_config(clock.now)
    await asyncio.sleep(0)
    plugin._on_lease_revoked({"lease_id": 7, "reason": "pause"})
    await plugin._tick()
    # The read's answer, from before the pause, still says on.
    answer.set()
    await plugin._background.settle()
    assert plugin._cfg.active is False
    assert await read("active") is False


@pytest.mark.asyncio
async def test_a_failed_switch_off_is_tried_again_before_the_config_is_read(
    monkeypatch: Any,
) -> None:
    plugin, ctx, clock = await _following(monkeypatch)
    write = ctx.config.set
    tries: list[Any] = []

    async def flaky(key: str, value: Any, scope: str = "drone") -> dict:
        tries.append(value)
        if len(tries) == 1:
            raise RuntimeError("host busy")
        return await write(key, value, scope)

    async def no_wait(_s: float) -> None:
        return None

    ctx.config.set = flaky  # type: ignore[method-assign]
    monkeypatch.setattr("follow_me.pilot_link.clock.sleep", no_wait)
    plugin._on_lease_revoked({"lease_id": 7, "reason": "pause"})
    clock.advance(0.05)
    _ready(plugin, clock)
    await tick(plugin)
    assert tries == [False, False]
    assert await ctx.config.get("active") is False
    assert _state_events(ctx)[-1]["phase"] == "idle"


# -- taking the vehicle ---------------------------------------------------------


@pytest.mark.parametrize(
    ("pose", "reason"),
    [
        (camera_pose(zoom=2.0, hfov_deg=50.0), "zoomed-in"),
        (camera_pose(zoom=None), "zoom-unknown"),
        (camera_pose(None, None, hfov_deg=None, calibrated=False), "camera-uncalibrated"),
        (camera_pose(None, None, gimbal=True, stabilised=True), "gimbal-unknown"),
        (None, "camera-pose-unknown"),
    ],
    ids=["zoomed", "zoom-unknown", "uncalibrated", "gimbal-silent", "no-pose"],
)
@pytest.mark.asyncio
async def test_the_follow_does_not_take_the_vehicle_on_a_camera_it_cannot_trust(
    monkeypatch: Any, pose: Any, reason: str
) -> None:
    ctx = _Ctx(config=_telemetry_config())
    plugin = _make_plugin(ctx)
    clock = _install_clock(monkeypatch)
    _see_camera(plugin, pose)
    _ready(plugin, clock)
    await tick(plugin)
    assert ctx.flight.acquires == [] and ctx.flight.setpoints == []
    st = _state_events(ctx)[-1]
    assert (st["hold_reason"], st["refusal"]) == (reason, None)
    # The next good frame is enough: no wait, no new designate.
    _see_camera(plugin, camera_pose())
    clock.advance(0.05)
    moved = BoundingBox(x=316.0, y=236.0, width=10.0, height=10.0)
    _seed_lock(plugin, at=clock.now, bbox=moved)
    await tick(plugin)
    assert len(ctx.flight.acquires) == 1
    assert _state_events(ctx)[-1]["commanding"] is True


@pytest.mark.asyncio
async def test_zooming_in_under_way_is_followed_on(monkeypatch: Any) -> None:
    # The field of view after zoom comes with the frame, so the range holds.
    plugin, ctx, clock = await _following(monkeypatch)
    _see_camera(plugin, camera_pose(zoom=2.0, hfov_deg=50.0))
    clock.advance(0.05)
    _ready(plugin, clock)
    await tick(plugin)
    assert _state_events(ctx)[-1]["commanding"] is True


@pytest.mark.parametrize(("lidar", "measured"), [(False, True), (True, None)])
@pytest.mark.asyncio
async def test_a_lidar_return_in_the_fixes_does_not_open_the_measured_tier(
    monkeypatch: Any, lidar: bool, measured: bool | None
) -> None:
    # Fixes that agree to the centimetre: a range that steady is a measured
    # one, unless the steadiness is a lidar's.
    plugin = _make_plugin(_Ctx())
    clock = _install_clock(monkeypatch)
    _level_pose(plugin)
    real = plugin._measure_box

    def fix(*a: Any, **k: Any) -> Any:
        f = real(*a, **k)
        cues = (*f.cues, RangeCue(CUE_LIDAR, f.range_m, 0.3)) if lidar else f.cues
        return dataclasses.replace(f, cues=cues)

    monkeypatch.setattr(plugin, "_measure_box", fix)
    for _ in range(60):
        clock.advance(0.2)
        _level_pose(plugin)
        box = BoundingBox(x=315.0, y=235.0, width=10.0, height=10.0)
        plugin._measure_sighting(clock.now, box)
    assert plugin._range_tier.measured is measured
