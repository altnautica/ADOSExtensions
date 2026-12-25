"""Follow behaviour tests: local-frame setpoints, terrain-following height,
holds, setpoint rate and latency, and strict / smart lock loss with
synthetic batches.
"""

from __future__ import annotations

import math
from typing import Any

import pytest

from ados.sdk.vision import BoundingBox, Detection, DetectionBatch

import follow_me
from follow_me.reacquire import CONFIRM_BATCHES
from follow_me.state import (
    FOLLOW_LOST_TOPIC,
    FOLLOW_REACQUIRED_TOPIC,
    HOLD_AWAIT_OPERATOR,
    HOLD_HEIGHT_UNKNOWN,
    LOCK_LOCKED,
    LOCK_LOST,
    PHASE_AWAIT_OPERATOR,
    PHASE_FOLLOWING,
    PHASE_HOLDING,
    PHASE_PREDICTING,
    FollowConfig,
)
from follow_fakes import (
    FRONT,
    _Ctx,
    _events,
    _level_pose,
    _arm_guided,
    _bbox_center_frame,
    _make_plugin,
    _pilot_height,
    _Clock,
    _install_clock,
    _state_events,
    _telemetry_config,
    tick,
)


# ---------------------------------------------------------------------------
# Local-frame setpoints, holds, height above ground, rates and latency.
# ---------------------------------------------------------------------------

_EMB = [1.0, 0.0, 0.0, 0.0]
_OTHER_EMB = [0.0, 1.0, 0.0, 0.0]


def _follow_config(**over: Any) -> dict[str, Any]:
    cfg = _telemetry_config()
    cfg.update(over)
    return cfg


def _person(
    *,
    track_id: int | None,
    lock_state: str | None,
    bbox: BoundingBox | None = None,
    embedding: list[float] | None = None,
) -> Detection:
    attrs = (
        {"embedding": list(embedding), "embedding_model": "osnet_x0_25"}
        if embedding is not None
        else None
    )
    return Detection(
        bbox=bbox if bbox is not None else _bbox_center_frame(),
        class_label="person",
        confidence=0.9,
        track_id=track_id,
        lock_state=lock_state,
        attributes=attrs,
    )


def _feed(plugin: follow_me.FollowMePlugin, *dets: Detection, ts_ms: int = 0) -> None:
    plugin._on_batch(
        DetectionBatch(
            model_id="coco-person",
            camera_pose=FRONT,
            camera_id="uvc-0",
            frame_id=1,
            ts_ms=ts_ms,
            frame_width=640,
            frame_height=480,
            detections=list(dets),
        )
    )


def _fresh(plugin: follow_me.FollowMePlugin) -> None:
    _level_pose(plugin)
    _arm_guided(plugin)


async def _follow_one(
    plugin: follow_me.FollowMePlugin, clock: _Clock, *, track_id: int = 7
) -> None:
    """One live sighting and one commanding tick."""
    _fresh(plugin)
    _feed(
        plugin,
        _person(track_id=track_id, lock_state=LOCK_LOCKED, embedding=_EMB),
        ts_ms=int(clock.now * 1000) - 80,
    )
    await tick(plugin)


async def _match(plugin: follow_me.FollowMePlugin, clock: _Clock, *, track_id: int = 30, **person: Any) -> None:
    """The lost subject back in view as another track, for as many batches as
    a match takes to be believed."""
    for _ in range(CONFIRM_BATCHES):
        clock.advance(0.1)
        _fresh(plugin)
        _feed(plugin, _person(track_id=track_id, lock_state=None, **{"embedding": _EMB, **person}))
        await tick(plugin)


@pytest.mark.asyncio
async def test_follow_sends_a_goal_under_the_lease_and_publishes_state(
    monkeypatch: Any,
) -> None:
    ctx = _Ctx(config=_follow_config())
    plugin = _make_plugin(ctx)
    plugin._active_camera = "uvc-0"
    clock = _install_clock(monkeypatch)
    await _follow_one(plugin, clock)

    sp = ctx.flight.setpoints[-1]
    assert sp["kind"] == "follow"
    assert ctx.flight.acquires == [{"kind": "motion", "skill_id": "follow-me"}]
    assert ctx.flight.goal_leases[-1] == 7
    assert sp["subject_ne"] is not None and sp["candidates"]["angle_span_deg"] == 90.0
    assert sp["margin_m"] == 1.5
    state = _state_events(ctx)[-1]
    assert state["phase"] == PHASE_FOLLOWING
    assert state["commanding"] is True
    assert state["range_m"] is not None and state["range_sigma_m"] is not None
    assert {c["kind"] for c in state["range_cues"]} >= {"ground"}
    assert state["agl_source"] == "ekf"
    assert state["target_ned"] is not None
    assert 80 <= state["pipeline_latency_ms"] <= 81
    assert state["setpoint_rate_hz"] == 0.5
    assert state["lease_id"] == 7


def test_loop_runs_at_20_hz() -> None:
    assert follow_me.loop._LOOP_HZ == 20.0


@pytest.mark.asyncio
async def test_setpoint_rate_counts_the_last_two_seconds(monkeypatch: Any) -> None:
    ctx = _Ctx(config=_follow_config())
    plugin = _make_plugin(ctx)
    plugin._active_camera = "uvc-0"
    clock = _install_clock(monkeypatch)
    await _follow_one(plugin, clock)
    for _ in range(9):
        clock.advance(0.05)
        _fresh(plugin)
        await tick(plugin)
    assert len(ctx.flight.setpoints) == 10
    assert plugin._setpoint_rate_hz(clock.now) == 5.0
    clock.advance(3.0)
    assert plugin._setpoint_rate_hz(clock.now) == 0.0


async def _tick_at_height(
    plugin: follow_me.FollowMePlugin, clock: _Clock, agl_m: float | None, source: str | None
) -> None:
    """One live sighting and one tick with the pilot at 20 m above the
    take-off point, reporting ``agl_m``."""
    _fresh(plugin)
    _pilot_height(plugin, agl_m, source)
    _feed(
        plugin,
        _person(track_id=7, lock_state=LOCK_LOCKED, embedding=_EMB),
        ts_ms=int(clock.now * 1000) - 80,
    )
    await tick(plugin)


@pytest.mark.asyncio
async def test_goals_are_built_on_the_pilots_height_through_a_dropout(monkeypatch: Any) -> None:
    ctx = _Ctx(config=_follow_config())
    plugin = _make_plugin(ctx)
    plugin._active_camera = "uvc-0"
    clock = _install_clock(monkeypatch)
    # 20 m above the take-off point over ground 14 m above it: 6 m up,
    # want 4 m, so the goal is 2 m lower.
    await _tick_at_height(plugin, clock, 6.0, "rangefinder")
    state = _state_events(ctx)[-1]
    assert (state["agl_m"], state["agl_source"]) == (pytest.approx(6.0), "rangefinder")
    assert ctx.flight.setpoints[-1]["d"] == pytest.approx(-20.0 + 2.0)

    # The rangefinder drops out: the pilot holds the ground it last read, and
    # the goal stays where it was instead of dropping to 4 m above take-off.
    for _ in range(40):
        clock.advance(0.05)
        await _tick_at_height(plugin, clock, 6.0, "held")
        assert ctx.flight.setpoints[-1]["d"] == pytest.approx(-20.0 + 2.0)
    assert _state_events(ctx)[-1]["agl_source"] == "held"


@pytest.mark.asyncio
@pytest.mark.parametrize("report", [(None, None), (math.nan, "rangefinder"), None])
async def test_an_unknown_height_holds_and_never_falls_back(
    monkeypatch: Any, report: tuple[float | None, str | None] | None
) -> None:
    # Unreported, unreadable, or no longer published: the plugin has the
    # height above take-off (20 m) and must not follow on it.
    ctx = _Ctx(config=_follow_config())
    plugin = _make_plugin(ctx)
    plugin._active_camera = "uvc-0"
    clock = _install_clock(monkeypatch)
    await _tick_at_height(plugin, clock, 6.0, "rangefinder")
    if report is None:
        monkeypatch.setattr(plugin, "_on_height", lambda _payload: None)
        clock.advance(0.6)
    clock.advance(0.05)
    await _tick_at_height(plugin, clock, *(report or (6.0, "rangefinder")))
    state = _state_events(ctx)[-1]
    assert state["phase"] == PHASE_HOLDING
    assert state["hold_reason"] == HOLD_HEIGHT_UNKNOWN
    assert state["agl_m"] is None and state["agl_source"] is None
    # The lease is kept with a hold at the vehicle's own height.
    hold = ctx.flight.setpoints[-1]
    assert (hold["kind"], hold["d"]) == ("position", pytest.approx(-20.0))


@pytest.mark.asyncio
async def test_switching_off_releases_the_lease_and_sends_nothing_more(
    monkeypatch: Any,
) -> None:
    ctx = _Ctx(config=_follow_config())
    plugin = _make_plugin(ctx)
    plugin._active_camera = "uvc-0"
    clock = _install_clock(monkeypatch)
    await _follow_one(plugin, clock)
    sent = len(ctx.flight.setpoints)

    await ctx.config.set("active", False)
    for _ in range(8):
        clock.advance(0.05)
        _fresh(plugin)
        await tick(plugin)
    # The pilot brakes to its own hold once the lease is released.
    assert ctx.flight.setpoints[sent:] == []
    assert ctx.flight.releases == [7]
    assert _state_events(ctx)[-1]["phase"] == "idle"


async def _stop_then_reactivate(
    plugin: follow_me.FollowMePlugin, ctx: _Ctx, clock: _Clock, stop: str
) -> dict[str, Any]:
    """Switch the follow off (``switch-off``) or have the pilot revoke the
    lease (``revoke``), then switch it back on with the same track still
    locked; the first goal after re-activation."""
    if stop == "revoke":
        plugin._on_lease_revoked({"lease_id": 7, "reason": "takeover"})
    else:
        await ctx.config.set("active", False)
    clock.advance(0.05)
    _fresh(plugin)
    await tick(plugin)
    assert ctx.config._values["active"] is False
    await ctx.config.set("active", True)
    clock.advance(0.05)
    sent = len(ctx.flight.setpoints)
    await _follow_one(plugin, clock)
    (goal,) = ctx.flight.setpoints[sent:]
    return goal


def _drone_bearing(plugin: follow_me.FollowMePlugin, goal: dict[str, Any]) -> float:
    cn, ce = goal["candidates"]["ring_center_ne"]
    here = follow_me.setpoint.bearing(cn, ce, plugin._pose.north_m, plugin._pose.east_m)
    assert here is not None
    return here


def _off_by_deg(angle_deg: float, here_rad: float) -> float:
    return abs(math.degrees(follow_me.setpoint.wrap_pi(math.radians(angle_deg) - here_rad)))


@pytest.mark.asyncio
@pytest.mark.parametrize("stop", ["switch-off", "revoke"])
async def test_reactivating_restarts_the_orbit_at_the_drone(monkeypatch: Any, stop: str) -> None:
    # The pilot flew the drone elsewhere while the follow was off, so the
    # phase from before lies far ahead of it. Re-activation starts the orbit
    # where the drone is, as engaging does.
    ctx = _Ctx(config=_follow_config(follow_mode="orbit"))
    plugin = _make_plugin(ctx)
    plugin._active_camera = "uvc-0"
    clock = _install_clock(monkeypatch)
    await _follow_one(plugin, clock)
    assert plugin._orbit_phase is not None
    plugin._orbit_phase = follow_me.setpoint.wrap_pi(plugin._orbit_phase + math.radians(150.0))
    goal = await _stop_then_reactivate(plugin, ctx, clock, stop)
    assert goal["kind"] == "orbit"
    # Within one rate step (10 °/s over the 0.5 s longest step).
    assert _off_by_deg(goal["candidates"]["angle_deg"], _drone_bearing(plugin, goal)) <= 5.0 + 1e-6


@pytest.mark.asyncio
@pytest.mark.parametrize("stop", ["switch-off", "revoke"])
async def test_reactivating_reseeds_the_follow_reference_without_a_swing(
    monkeypatch: Any, stop: str
) -> None:
    ctx = _Ctx(config=_follow_config(follow_mode="follow"))
    plugin = _make_plugin(ctx)
    plugin._active_camera = "uvc-0"
    clock = _install_clock(monkeypatch)
    await _follow_one(plugin, clock)
    assert plugin._ref_heading is not None
    plugin._ref_heading = follow_me.setpoint.wrap_pi(plugin._ref_heading + math.radians(150.0))
    goal = await _stop_then_reactivate(plugin, ctx, clock, stop)
    assert goal["kind"] == "follow"
    # The follow angle is measured from where the drone already is.
    assert _off_by_deg(goal["candidates"]["angle_deg"], _drone_bearing(plugin, goal)) <= 1e-6


@pytest.mark.asyncio
async def test_strict_loss_gives_up_announces_and_holds(monkeypatch: Any) -> None:
    ctx = _Ctx(config=_follow_config(reacquire_mode="strict"))
    plugin = _make_plugin(ctx)
    plugin._active_camera = "uvc-0"
    clock = _install_clock(monkeypatch)
    await _follow_one(plugin, clock)
    sent = len(ctx.flight.setpoints)

    clock.advance(0.05)
    _fresh(plugin)
    _feed(plugin, _person(track_id=7, lock_state=LOCK_LOST))
    await tick(plugin)

    assert plugin._tracker.has_lock is False
    assert _events(ctx, FOLLOW_LOST_TOPIC) == [
        {"track_id": 7, "reason": "lock_lost", "awaiting_operator": True, "hold_ne": [0.0, 0.0]}
    ]
    state = _state_events(ctx)[-1]
    assert state["phase"] == PHASE_AWAIT_OPERATOR
    assert state["hold_reason"] == HOLD_AWAIT_OPERATOR
    assert state["hold_ne"] == [0.0, 0.0]
    hold = ctx.flight.setpoints[sent]
    assert hold["kind"] == "position"
    assert (hold["vn"], hold["ve"]) == (0.0, 0.0)
    assert (hold["n"], hold["e"], hold["d"]) == (0.0, 0.0, -20.0)

    # The engine keeps reporting the lost track: no repeat announcement.
    clock.advance(0.05)
    _fresh(plugin)
    _feed(plugin, _person(track_id=7, lock_state=LOCK_LOST))
    await tick(plugin)
    assert len(_events(ctx, FOLLOW_LOST_TOPIC)) == 1


async def _lose_in_smart(
    plugin: follow_me.FollowMePlugin, clock: _Clock
) -> None:
    await _follow_one(plugin, clock)
    clock.advance(0.05)
    _fresh(plugin)
    _feed(plugin, _person(track_id=7, lock_state=LOCK_LOST))
    await tick(plugin)


@pytest.mark.asyncio
async def test_smart_loss_predicts_at_reduced_feed_forward(monkeypatch: Any) -> None:
    ctx = _Ctx(config=_follow_config(reacquire_mode="smart"))
    plugin = _make_plugin(ctx)
    plugin._active_camera = "uvc-0"
    clock = _install_clock(monkeypatch)
    await _lose_in_smart(plugin, clock)

    assert plugin._recovery is not None
    state = _state_events(ctx)[-1]
    assert state["phase"] == PHASE_PREDICTING
    assert state["commanding"] is True
    assert 0.0 < state["reacquire_remaining_s"] <= 25.0
    assert not _events(ctx, FOLLOW_LOST_TOPIC)
    # The lost track does not re-latch the gate during the recovery.
    _feed(plugin, _person(track_id=7, lock_state=LOCK_LOST))
    assert plugin._tracker.has_lock is False


@pytest.mark.asyncio
async def test_smart_reacquires_a_matching_person_with_an_announced_designate(
    monkeypatch: Any,
) -> None:
    ctx = _Ctx(
        config=_follow_config(reacquire_mode="smart"),
        designate_result={"designated": True, "track_id": 9, "camera_id": "uvc-0"},
    )
    plugin = _make_plugin(ctx)
    plugin._active_camera = "uvc-0"
    clock = _install_clock(monkeypatch)
    await _lose_in_smart(plugin, clock)

    # The subject reappears, as another track, where the prediction says it is.
    await _match(plugin, clock)

    assert len(ctx.vision.designate_calls) == 1
    assert ctx.vision.designate_calls[0]["class_label"] == "person"
    # Nothing is announced until the engine locks the designate.
    assert _events(ctx, FOLLOW_REACQUIRED_TOPIC) == []

    # The engine locks the designate; the follow resumes on track 9 with the
    # same subject filter, and the re-lock is announced.
    clock.advance(0.05)
    _fresh(plugin)
    _feed(plugin, _person(track_id=9, lock_state=LOCK_LOCKED, embedding=_EMB))
    await tick(plugin)
    assert plugin._recovery is None
    assert plugin._filter_track_id == 9
    assert _state_events(ctx)[-1]["phase"] == PHASE_FOLLOWING
    (event,) = _events(ctx, FOLLOW_REACQUIRED_TOPIC)
    assert event["track_id"] == 9
    assert event["similarity"] == pytest.approx(1.0)
    assert event["gap_s"] == pytest.approx(0.35)


@pytest.mark.asyncio
async def test_smart_ignores_a_person_who_looks_different(monkeypatch: Any) -> None:
    ctx = _Ctx(config=_follow_config(reacquire_mode="smart"))
    plugin = _make_plugin(ctx)
    plugin._active_camera = "uvc-0"
    clock = _install_clock(monkeypatch)
    await _lose_in_smart(plugin, clock)

    await _match(plugin, clock, embedding=_OTHER_EMB)
    assert ctx.vision.designate_calls == []


@pytest.mark.asyncio
async def test_smart_ignores_a_lookalike_far_from_the_prediction(
    monkeypatch: Any,
) -> None:
    ctx = _Ctx(config=_follow_config(reacquire_mode="smart"))
    plugin = _make_plugin(ctx)
    plugin._active_camera = "uvc-0"
    clock = _install_clock(monkeypatch)
    await _lose_in_smart(plugin, clock)

    # Same appearance, but at the far left edge of the frame.
    far = BoundingBox(x=5.0, y=100.0, width=10.0, height=10.0)
    await _match(plugin, clock, bbox=far)
    assert ctx.vision.designate_calls == []


def test_reacquire_settings_resolve_and_clamp() -> None:
    cfg = FollowConfig.resolve(
        {
            "reacquire_mode": "SMART",
            "max_speed_mps": "3",
            "uncertain_mode": "HOLD",
            "predictive_search": False,
            "search_budget_s": 99,
            "search_radius_m": 1,
            "search_speed_mps": 9,
            "operator_resume_seq": "4",
        },
        {},
    )
    assert cfg.reacquire_mode == "smart"
    assert cfg.max_speed_mps == 3.0
    assert cfg.uncertain_mode == "hold" and cfg.predictive_search is False
    assert (cfg.search_budget_s, cfg.search_radius_m, cfg.search_speed_mps) == (60.0, 3.0, 4.0)
    assert cfg.operator_resume_seq == 4
    # Unknown modes resolve to the conservative choices: strict, and hold.
    assert FollowConfig.resolve({"reacquire_mode": "bogus"}, {}).reacquire_mode == "strict"
    assert FollowConfig.resolve({"uncertain_mode": "bogus"}, {}).uncertain_mode == "hold"
    assert FollowConfig.resolve({}, {}).uncertain_mode == "follow"
    default = FollowConfig.resolve({}, {})
    assert default.reacquire_mode == "smart" and default.predictive_search is True
    assert (default.search_budget_s, default.search_radius_m, default.search_speed_mps) == (25.0, 12.0, 2.0)
    assert FollowConfig.resolve({}, {}).follow_distance_m == 6.0


def test_scan_payload_parses_only_body_frame_scans() -> None:
    ok = follow_me.parse_scan(
        {
            "t_ns": 0,
            "frame": "body_frd",
            "angle_start_rad": 0.0,
            "angle_increment_rad": 0.017453,
            "ranges_m": [1.0] * 360,
        }
    )
    assert ok is not None and len(ok.ranges_m) == 360
    assert follow_me.parse_scan({"frame": "map_ned", "ranges_m": [1.0]}) is None
    assert follow_me.parse_scan({"frame": "body_frd"}) is None


@pytest.mark.asyncio
async def test_on_start_wires_telemetry_embeddings_and_the_scan(monkeypatch: Any) -> None:
    ctx = _Ctx(config={"active": False})
    plugin = follow_me.FollowMePlugin()
    await plugin.on_start(ctx)
    try:
        # The height above ground is the pilot's, never the plugin's own.
        assert "DISTANCE_SENSOR" not in ctx.mavlink.subscriptions
        assert "GLOBAL_POSITION_INT" not in ctx.mavlink.subscriptions
        ctx.events.subscriptions["flight.height"]({"agl_m": 5.0, "agl_source": "held"})
        assert plugin._agl(follow_me.fc_state.monotonic()) == (5.0, "held")
        for name in ("ATTITUDE", "LOCAL_POSITION_NED", "HEARTBEAT"):
            assert name in ctx.mavlink.subscriptions
        # The router owns the stream rates; the plugin sends nothing at start.
        assert ctx.mavlink.sent == []
        assert ctx.vision.embeddings is True
        assert follow_me.SCAN_TOPIC in ctx.events.subscriptions
        plugin._on_scan(
            {
                "frame": "body_frd",
                "angle_start_rad": 0.0,
                "angle_increment_rad": 0.017453,
                "ranges_m": [2.0] * 360,
            }
        )
        assert plugin._fresh_scan(follow_me.fc_state.monotonic()) is not None
    finally:
        await plugin.on_stop(ctx)


@pytest.mark.asyncio
async def test_template_is_not_learned_while_another_person_overlaps(monkeypatch: Any) -> None:
    ctx = _Ctx(config=_follow_config())
    plugin = _make_plugin(ctx)
    plugin._active_camera = "uvc-0"
    clock = _install_clock(monkeypatch)
    _fresh(plugin)
    overlapping = BoundingBox(x=318.0, y=235.0, width=10.0, height=10.0)
    _feed(
        plugin,
        _person(track_id=7, lock_state=LOCK_LOCKED, embedding=_EMB),
        _person(track_id=None, lock_state=None, bbox=overlapping, embedding=_OTHER_EMB),
        ts_ms=int(clock.now * 1000),
    )
    await tick(plugin)
    assert plugin._filter.initialized and plugin._template is None
    clock.advance(0.05)
    await _follow_one(plugin, clock)
    assert plugin._template is not None
