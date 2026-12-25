"""The laser rangefinder fires only while the operator has armed it
(``laser_enabled``), every range is published with the time it was taken, and a
shot is placed on the map only from a pose of the same moment."""

from __future__ import annotations

import time

import pytest

from altnautica_siyi_pod import commands as C
from altnautica_siyi_pod.laser import POSE_MAX_AGE_S
from altnautica_siyi_pod.plugin import SiyiPodPlugin
from test_plugin import _attitude, _Ctx, _global_position, _zt30_factory


async def _started(*, armed: bool):
    ctx = _Ctx(with_tools=True)
    plugin = SiyiPodPlugin(transport_factory=_zt30_factory)
    await plugin.on_start(ctx)
    if armed:
        ctx.config.set("laser_enabled", True)
    await plugin.apply_config_once()
    return ctx, plugin


async def test_disarmed_laser_does_not_fire_from_panel_or_skill():
    ctx, plugin = await _started(armed=False)
    ctx.config.set("laser_fire_nonce", 1)
    ctx.config.set("laser_fire", True)
    await plugin.apply_config_once()
    assert plugin.state.laser_range_m is None
    assert plugin.state.laser_range_at is None
    await plugin.on_stop(ctx)


async def test_disarmed_laser_tools_refuse_with_reason():
    ctx, plugin = await _started(armed=False)
    lr = await ctx.tools.handlers["laser_range"]({})
    assert lr["ok"] is False
    assert "armed" in lr["reason"]
    geo = await ctx.tools.handlers["geolocate_target"]({})
    assert geo["ok"] is False
    assert "armed" in geo["reason"]
    await plugin.on_stop(ctx)


async def test_disarmed_laser_skill_is_published_disabled():
    ctx, plugin = await _started(armed=False)
    await plugin.poll_telemetry_once()
    events = dict(ctx.events.published)
    assert events["siyi.pod.laser"]["state"] == "disabled"
    assert "settings" in events["siyi.pod.laser"]["reason"]
    assert events["siyi.pod.state"]["laser_enabled"] is False

    ctx.config.set("laser_enabled", True)
    plugin._state_cfg = None  # force the next tick to re-read the config
    await plugin.apply_config_once()
    await plugin.poll_telemetry_once()
    events = dict(ctx.events.published)
    assert events["siyi.pod.laser"]["state"] == "idle"
    assert events["siyi.pod.state"]["laser_enabled"] is True
    await plugin.on_stop(ctx)


async def test_armed_range_is_published_with_its_time():
    ctx, plugin = await _started(armed=True)
    before = int(time.time() * 1000)
    lr = await ctx.tools.handlers["laser_range"]({})
    assert lr == {"ok": True, "range_m": 42.0}
    await plugin.poll_telemetry_once()
    state = dict(ctx.events.published)["siyi.pod.state"]
    assert state["laser_range_m"] == 42.0
    assert before <= state["laser_range_at"] <= time.time() * 1000
    await plugin.on_stop(ctx)


async def _posed():
    """An armed pod over a vehicle that knows where it is and faces north."""
    ctx, plugin = await _started(armed=True)
    plugin._telemetry_task.cancel()
    plugin._control_task.cancel()
    plugin._on_global_position(_global_position(12.0, 77.0, 50.0))
    plugin._on_attitude(_attitude(yaw=0.0))
    return ctx, plugin, plugin._session._transport


async def test_a_pod_turned_right_places_the_target_to_the_right():
    ctx, plugin, transport = await _posed()
    # The pod reports 45 degrees to the right as -45.
    transport.yaw_deg = -45.0
    geo = await ctx.tools.handlers["geolocate_target"]({})
    assert geo["ok"] is True
    assert geo["bearing_deg"] == pytest.approx(45.0)
    assert geo["lat_deg"] > 12.0 and geo["lon_deg"] > 77.0
    await plugin.on_stop(ctx)


async def test_no_return_is_not_a_range_of_zero():
    ctx, plugin, transport = await _posed()
    await ctx.tools.handlers["geolocate_target"]({})
    transport.laser_range_m = 0.0
    for tool in ("laser_range", "geolocate_target"):
        reply = await ctx.tools.handlers[tool]({})
        assert reply["ok"] is False
        assert "No return" in reply["reason"]
    # The earlier shot is gone, and the state says one was fired since.
    assert plugin._last_laser_target is None
    assert plugin.state.laser_range_m is None
    assert plugin.state.laser_range_at is not None
    await plugin.on_stop(ctx)


@pytest.mark.parametrize("field, word", [("position_at", "position"), ("yaw_at", "heading")])
@pytest.mark.parametrize("age", [None, POSE_MAX_AGE_S + 0.1])
async def test_a_stale_or_missing_pose_places_nothing(field: str, word: str, age: float | None):
    ctx, plugin, _transport = await _posed()
    at = None if age is None else getattr(plugin._pose, field) - age
    setattr(plugin._pose, field, at)
    geo = await ctx.tools.handlers["geolocate_target"]({})
    assert geo["ok"] is False
    assert word in geo["reason"]
    # The range itself is good.
    assert plugin.state.laser_range_m == 42.0
    await plugin.on_stop(ctx)


async def test_a_flight_controller_without_a_fix_has_no_position():
    ctx, plugin = await _started(armed=True)
    plugin._on_global_position(_global_position(0.0, 0.0, 0.0))
    plugin._on_attitude(_attitude(yaw=0.0))
    geo = await ctx.tools.handlers["geolocate_target"]({})
    assert "position" in geo["reason"]
    await plugin.on_stop(ctx)


async def test_a_shot_without_a_gimbal_angle_places_nothing():
    ctx, plugin, transport = await _posed()
    real = transport._reply_for
    transport._reply_for = lambda f: None if f.cmd_id == C.CMD_GIMBAL_ATTITUDE else real(f)
    plugin._session._timeout_s = 0.01
    # The last angle the telemetry read is not the angle of this shot.
    plugin.state.yaw_deg, plugin.state.pitch_deg = 0.0, -30.0
    geo = await ctx.tools.handlers["geolocate_target"]({})
    assert geo["ok"] is False
    assert "pointing" in geo["reason"]
    await plugin.on_stop(ctx)


async def test_a_shot_is_not_sent_to_the_flight_controller_as_a_height():
    ctx, plugin, _transport = await _posed()
    ctx.mavlink.sent.clear()
    await ctx.tools.handlers["laser_range"]({})
    assert ctx.mavlink.sent == []
    await plugin.on_stop(ctx)
