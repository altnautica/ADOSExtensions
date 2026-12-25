"""The aim loop on the wire: a rate is ended by a zero rate on every path, and
the position servo starts from the angle the gimbal reports."""

from __future__ import annotations

import asyncio
import math

import pytest

from altnautica_gimbal_v2 import aim_loop
from altnautica_gimbal_v2.plugin import GimbalV2Plugin
from ados.sdk.vision import BoundingBox, Detection, DetectionBatch

from .test_manager import PITCHYAW, heartbeat, sent
from .test_plugin import FakeCtx, _attitude_delivery, _locked_batch

ARDUPILOT = 3
PX4 = 12


def batch(cx: float, cy: float, **frame) -> DetectionBatch:
    box = BoundingBox(x=cx - 20.0, y=cy - 20.0, width=40.0, height=40.0)
    target = Detection(
        bbox=box, class_label="person", confidence=0.9, track_id=7, lock_state="locked"
    )
    return DetectionBatch(
        model_id="m", camera_id="uvc-0", frame_id=1, ts_ms=1, detections=[target], **frame
    )


async def start(autopilot: int = ARDUPILOT, **config) -> tuple[FakeCtx, GimbalV2Plugin]:
    ctx = FakeCtx(live={"aim": True, **config})
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    await ctx.mavlink.deliver(heartbeat(autopilot))
    await ctx.mavlink.deliver(_attitude_delivery(0.0, 0.0))
    await sent(ctx)
    return ctx, plugin


def rates(frames: list) -> list[tuple[float, float]]:
    """The (pitch, yaw) rates of the pointing frames, each of which must leave
    the angles unset."""
    out = []
    for msg in frames:
        if msg.get_type() == "GIMBAL_MANAGER_SET_ATTITUDE":
            assert all(math.isnan(v) for v in msg.q)
            out.append((msg.angular_velocity_y, msg.angular_velocity_z))
        elif msg.command == PITCHYAW:
            assert math.isnan(msg.param1) and math.isnan(msg.param2)
            out.append((msg.param3, msg.param4))
    return out


async def _lost(ctx, plugin) -> None:
    await ctx.vision.callback(_locked_batch("lost", track_id=7))


async def _uncertain(ctx, plugin) -> None:
    await ctx.vision.callback(_locked_batch("uncertain", track_id=7))


async def _centred(ctx, plugin) -> None:
    await ctx.vision.callback(batch(640.0, 360.0))


async def _aim_off(ctx, plugin) -> None:
    await ctx.config.set("aim", False)
    plugin._state_refreshed_at = None
    await plugin.poll_control_once()


async def _rate_mode_off(ctx, plugin) -> None:
    await ctx.config.set("rate_mode", False)
    plugin._state_refreshed_at = None
    await plugin.poll_control_once()


async def _attitude_stale(ctx, plugin) -> None:
    plugin._attitude_at -= 2 * aim_loop.ATTITUDE_FRESH_S
    await ctx.vision.callback(batch(1000.0, 360.0))


async def _plugin_stopped(ctx, plugin) -> None:
    await plugin.on_stop(ctx)


@pytest.mark.parametrize("autopilot", [ARDUPILOT, PX4])
@pytest.mark.parametrize(
    "end",
    [_lost, _uncertain, _centred, _aim_off, _rate_mode_off, _attitude_stale, _plugin_stopped],
)
async def test_every_way_out_of_a_rate_sends_a_zero_rate(autopilot: int, end) -> None:
    ctx, plugin = await start(autopilot, rate_mode=True)
    try:
        await ctx.vision.callback(batch(1000.0, 500.0))
        ((pitch, yaw),) = rates(await sent(ctx))
        # Below and right of centre: down is negative, right positive.
        assert pitch < 0.0 < yaw

        await end(ctx, plugin)
        assert rates(await sent(ctx)) == [(0.0, 0.0)]
    finally:
        await plugin.on_stop(ctx)


async def test_the_gimbal_stops_when_detections_stop(monkeypatch) -> None:
    monkeypatch.setattr(aim_loop, "_RATE_DEADMAN_S", 0.02)
    monkeypatch.setattr(aim_loop, "_STOP_REPEAT_S", 0.01)
    ctx, plugin = await start(rate_mode=True)
    try:
        await ctx.vision.callback(batch(1000.0, 360.0))
        await sent(ctx)
        await asyncio.sleep(0.15)
        # The stop is repeated, because one command can be lost, and then ends.
        assert rates(await sent(ctx)) == [(0.0, 0.0)] * 3
        await asyncio.sleep(0.05)
        assert await sent(ctx) == []
    finally:
        await plugin.on_stop(ctx)


async def test_a_repeated_stop_never_follows_a_newer_command(monkeypatch) -> None:
    monkeypatch.setattr(aim_loop, "_STOP_REPEAT_S", 0.01)
    ctx, plugin = await start(rate_mode=True)
    try:
        await ctx.vision.callback(batch(1000.0, 360.0))
        await _uncertain(ctx, plugin)
        await sent(ctx)
        await plugin._point_at(-30.0, 10.0)
        await asyncio.sleep(0.05)
        (point,) = await sent(ctx)
        assert (point.param1, point.param2) == (-30.0, 10.0)
    finally:
        await plugin.on_stop(ctx)


async def test_nothing_is_stopped_that_was_not_turning() -> None:
    ctx, plugin = await start(rate_mode=True)
    try:
        await _lost(ctx, plugin)
        await _aim_off(ctx, plugin)
        assert await sent(ctx) == []
    finally:
        await plugin.on_stop(ctx)


async def test_a_rate_waits_for_the_autopilot_to_be_known() -> None:
    ctx = FakeCtx(live={"aim": True, "rate_mode": True})
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    try:
        await ctx.mavlink.deliver(_attitude_delivery(0.0, 0.0))
        await sent(ctx)
        await ctx.vision.callback(batch(1000.0, 360.0))
        assert await sent(ctx) == []
        await ctx.mavlink.deliver(heartbeat(ARDUPILOT))
        await ctx.vision.callback(batch(1000.0, 360.0))
        assert len(rates(await sent(ctx))) == 1
    finally:
        await plugin.on_stop(ctx)


async def test_aim_continues_from_the_reported_angle() -> None:
    ctx, plugin = await start()
    try:
        await ctx.mavlink.deliver(_attitude_delivery(-40.0, 70.0))
        await ctx.vision.callback(batch(960.0, 360.0))
        (msg,) = await sent(ctx)
        assert msg.param1 == pytest.approx(-40.0, abs=0.01)
        assert msg.param2 == pytest.approx(70.0 + 0.3 * 0.5 * 33.0, abs=0.01)

        # The operator points it elsewhere: the next aim starts from there.
        await plugin._point_at(-90.0, 0.0)
        await ctx.mavlink.deliver(_attitude_delivery(-90.0, 0.0))
        await sent(ctx)
        await ctx.vision.callback(batch(640.0, 180.0))
        (msg,) = await sent(ctx)
        assert msg.param1 == pytest.approx(-90.0 + 0.3 * 0.5 * 20.5, abs=0.01)
        assert msg.param2 == pytest.approx(0.0, abs=0.01)
    finally:
        await plugin.on_stop(ctx)


async def test_aim_sends_nothing_without_a_fresh_attitude_report() -> None:
    ctx, plugin = await start()
    try:
        plugin._attitude_at -= 2 * aim_loop.ATTITUDE_FRESH_S
        await ctx.vision.callback(batch(960.0, 360.0))
        assert await sent(ctx) == []
        assert ctx.events.published[-1][1]["commanding"] is False
    finally:
        await plugin.on_stop(ctx)


async def test_the_batch_names_the_frame_the_box_is_in() -> None:
    ctx, plugin = await start()
    try:
        # The middle of a 640x480 frame is far left in the default settings.
        await ctx.vision.callback(batch(320.0, 240.0, frame_width=640, frame_height=480))
        assert await sent(ctx) == []
    finally:
        await plugin.on_stop(ctx)


async def test_turning_aim_off_is_published() -> None:
    ctx, plugin = await start()
    try:
        await ctx.vision.callback(batch(960.0, 360.0))
        assert ctx.events.published[-1][1]["state"] == "active"
        await _aim_off(ctx, plugin)
        aim = [p for topic, p in ctx.events.published if topic == "sensor.gimbal.aim"]
        assert (aim[-1]["state"], aim[-1]["commanding"]) == ("idle", False)
    finally:
        await plugin.on_stop(ctx)
