"""Which component the gimbal commands go to, and in which form.

Every message is a packed wire frame from the component it claims to be from,
and every assertion reads the frames the plugin put on the wire.
"""

from __future__ import annotations

import math

import pytest
from pymavlink.dialects.v20 import common as mavlink2

from altnautica_gimbal_v2.plugin import GimbalV2Plugin

from .test_plugin import (
    FakeCtx,
    _attitude_delivery,
    _decode,
    _delivery,
    _locked_batch,
    _settle,
)

AUTOPILOT = 1
GIMBAL = 154
US = (1, 191)

CONFIGURE = 1001
PITCHYAW = 1000


def heartbeat(autopilot: int) -> dict:
    msg = mavlink2.MAVLink_heartbeat_message(2, autopilot, 0, 0, 0, 3)
    return _delivery(msg, AUTOPILOT)


def information(component: int) -> dict:
    msg = mavlink2.MAVLink_gimbal_manager_information_message(
        0, 0, 1, 0.0, 0.0, -1.5, 0.5, -3.1, 3.1
    )
    return _delivery(msg, component)


def status(component: int, holder: tuple[int, int]) -> dict:
    msg = mavlink2.MAVLink_gimbal_manager_status_message(0, 0, 1, *holder, 0, 0)
    return _delivery(msg, component)


def ack(component: int, result: int, addressee: tuple[int, int] = US) -> dict:
    msg = mavlink2.MAVLink_command_ack_message(PITCHYAW, result, 0, 0, *addressee)
    return _delivery(msg, component)


async def sent(ctx: FakeCtx) -> list:
    """The frames sent since the last call, decoded."""
    await _settle()
    frames = [_decode(frame) for frame, _ in ctx.mavlink.sent]
    ctx.mavlink.sent.clear()
    return frames


@pytest.fixture
async def started():
    ctx = FakeCtx(live={"aim": True}, with_tools=True)
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    yield ctx, plugin
    await plugin.on_stop(ctx)


async def test_the_manager_is_asked_for_and_the_autopilot_assumed(started) -> None:
    ctx, plugin = started
    claim, request = await sent(ctx)
    assert (claim.command, claim.target_component) == (CONFIGURE, AUTOPILOT)
    assert (claim.param1, claim.param2) == US
    # Asked of every component: MAV_CMD_REQUEST_MESSAGE for message 280.
    assert (request.command, request.param1, request.target_component) == (512, 280.0, 0)
    assert (await plugin._tool_status({}))["manager_component"] is None

    # Asked again until somebody answers.
    plugin._manager_asked_at -= 5.0
    plugin._ask_for_manager()
    assert [m.command for m in await sent(ctx)] == [512]
    await ctx.mavlink.deliver(information(AUTOPILOT))
    plugin._manager_asked_at -= 5.0
    plugin._ask_for_manager()
    assert await sent(ctx) == []
    assert (await plugin._tool_status({}))["manager_component"] == AUTOPILOT


async def test_commands_go_to_the_manager_that_announced_itself(started) -> None:
    ctx, plugin = started
    await sent(ctx)
    await ctx.mavlink.deliver(information(GIMBAL))
    await plugin._point_at(-10.0, 0.0)
    claim, point = await sent(ctx)
    assert (claim.command, claim.target_component) == (CONFIGURE, GIMBAL)
    assert (point.command, point.target_component) == (PITCHYAW, GIMBAL)
    # Roll and pitch held to the horizon, yaw relative to the vehicle's nose.
    assert point.param5 == 4 + 8 + 32

    # The flight controller's manager, once heard, is the one to command.
    await ctx.mavlink.deliver(status(AUTOPILOT, US))
    await plugin._point_at(-10.0, 0.0)
    (point,) = await sent(ctx)
    assert (point.command, point.target_component) == (PITCHYAW, AUTOPILOT)


async def test_control_is_taken_back_before_the_next_command(started) -> None:
    ctx, plugin = started
    await ctx.mavlink.deliver(status(AUTOPILOT, US))
    await sent(ctx)
    await plugin._point_at(-10.0, 0.0)
    assert [m.command for m in await sent(ctx)] == [PITCHYAW]

    await ctx.mavlink.deliver(status(AUTOPILOT, (1, 1)))
    await plugin._point_at(-10.0, 0.0)
    assert [m.command for m in await sent(ctx)] == [CONFIGURE, PITCHYAW]


async def test_a_refused_command_is_not_reported_as_commanding(started) -> None:
    ctx, plugin = started
    await ctx.mavlink.deliver(_attitude_delivery(0.0, 0.0))
    # Somebody else's refusal says nothing about this plugin's commands.
    await ctx.mavlink.deliver(ack(AUTOPILOT, 2, addressee=(255, 190)))
    await ctx.vision.callback(_locked_batch("locked", track_id=7))
    assert ctx.events.published[-1][1]["commanding"] is True

    await sent(ctx)
    await ctx.mavlink.deliver(ack(AUTOPILOT, 2))
    await ctx.vision.callback(_locked_batch("locked", track_id=7))
    assert ctx.events.published[-1][1]["commanding"] is False
    assert [m.command for m in await sent(ctx)] == [CONFIGURE, PITCHYAW]

    await ctx.mavlink.deliver(ack(AUTOPILOT, 0))
    await ctx.vision.callback(_locked_batch("locked", track_id=7))
    assert ctx.events.published[-1][1]["commanding"] is True


async def test_px4_gets_a_rate_as_set_attitude_without_an_angle(started) -> None:
    ctx, plugin = started
    await ctx.mavlink.deliver(heartbeat(12))
    await sent(ctx)
    await plugin.driver.command_rate(plugin.session, 20.0, -10.0)
    (msg,) = await sent(ctx)
    assert msg.get_type() == "GIMBAL_MANAGER_SET_ATTITUDE"
    assert (msg.target_system, msg.target_component) == (1, AUTOPILOT)
    assert all(math.isnan(v) for v in msg.q)
    assert msg.angular_velocity_y == pytest.approx(math.radians(20.0))
    assert msg.angular_velocity_z == pytest.approx(math.radians(-10.0))


# GIMBAL_DEVICE_FLAGS: yaw lock 16, yaw in vehicle frame 32, in earth frame 64.
@pytest.mark.parametrize(
    "flags, delta_yaw, expected",
    [
        (0, 0.0, 170.0),
        (32, math.nan, 170.0),
        (32 | 16, math.nan, 170.0),
        # Relative to north; the nose points 160 degrees west of it.
        (64, math.radians(-160.0), -30.0),
        (64, math.nan, 80.0),
        # The old form: the lock names the frame and delta_yaw is ignored.
        (16, math.radians(-160.0), 80.0),
    ],
)
async def test_yaw_is_read_in_the_frame_the_report_names(
    started, flags: int, delta_yaw: float, expected: float
) -> None:
    ctx, _plugin = started
    report = _attitude_delivery(-10.0, 170.0, flags, delta_yaw)
    await ctx.mavlink.deliver(report)
    if "ATTITUDE" in ctx.mavlink.subscriptions:
        # The heading was needed and not known yet: nothing was reported.
        assert ctx.telemetry.extended == []
        heading = mavlink2.MAVLink_attitude_message(0, 0.0, 0.0, math.radians(90.0), 0, 0, 0)
        await ctx.mavlink.deliver(_delivery(heading, AUTOPILOT))
        await ctx.mavlink.deliver(report)
    _, state = ctx.telemetry.extended[-1]
    assert state["yawDeg"] == pytest.approx(expected, abs=0.01)
    assert state["pitchDeg"] == pytest.approx(-10.0, abs=0.01)
