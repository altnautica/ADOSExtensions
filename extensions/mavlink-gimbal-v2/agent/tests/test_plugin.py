"""Tests for the plugin lifecycle + the aim safety gate.

A fake ``PluginContext`` mocks the four surfaces the plugin touches
(``mavlink``, ``vision``, ``config_kv``, ``events``). The tests assert
that ``on_start`` wires the detection subscription and registers the
gimbal component, that a vision-locked target produces a gimbal command,
and -- the safety gate -- that an uncertain / lost / untracked target, or
an inactive aim flag, produces NO command.
"""

from __future__ import annotations

import asyncio
import math

import pytest
from pymavlink.dialects.v20 import common as mavlink2

from ados.sdk.vision import BoundingBox, Detection, DetectionBatch
from altnautica_gimbal_v2.mavlink_messages import (
    MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
    MAV_CMD_DO_SET_ROI_LOCATION,
)
from altnautica_gimbal_v2.plugin import GimbalV2Plugin


class FakeMavlink:
    def __init__(self) -> None:
        self.sent: list[tuple[bytes, int | None]] = []
        self.registered: list[tuple[int, str]] = []
        self.subscriptions: dict = {}

    async def send(self, msg_bytes: bytes, component_id: int | None = None) -> dict:
        # The host's rule: a declared component_id must be one this plugin
        # registered, or the send is refused.
        if component_id is not None and component_id not in {c for c, _ in self.registered}:
            raise RuntimeError(f"component_id {component_id} not reserved")
        self.sent.append((bytes(msg_bytes), component_id))
        return {}

    async def register_component(self, comp_id: int, kind: str) -> dict:
        self.registered.append((comp_id, kind))
        return {}

    async def subscribe(self, msg_name: str, callback) -> None:
        self.subscriptions[msg_name] = callback

    async def deliver(self, delivery: dict) -> None:
        result = self.subscriptions[delivery["msg_name"]](delivery)
        if asyncio.iscoroutine(result):
            await result


class FakeTelemetry:
    def __init__(self) -> None:
        self.extended: list[tuple[str, dict]] = []

    async def extend(self, channel: str, payload: dict) -> dict:
        self.extended.append((channel, payload))
        return {}


class FakeVision:
    def __init__(self) -> None:
        self.callback = None
        self.camera_id: object = "UNSET"

    async def subscribe_detections(self, callback, *, camera_id=None) -> None:
        self.callback = callback
        self.camera_id = camera_id


class FakeConfigKv:
    def __init__(self, live=None, static=None) -> None:
        self._live = dict(live or {})
        self._static = dict(static or {})

    def static(self, key, default=None):
        return self._static.get(key, default)

    async def get(self, key, default=None):
        return self._live.get(key, default)

    async def set(self, key, value, scope="drone"):
        self._live[key] = value
        return {"ok": True}


class FakeTools:
    def __init__(self) -> None:
        self.handlers: dict = {}

    def register(self, name, handler) -> None:
        self.handlers[name] = handler


class FakeEvents:
    def __init__(self) -> None:
        self.published: list[tuple[str, dict]] = []

    async def publish(self, topic, payload=None) -> int:
        self.published.append((topic, payload))
        return 0


class FakeCtx:
    def __init__(self, live=None, static=None, with_tools=False) -> None:
        self.mavlink = FakeMavlink()
        self.vision = FakeVision()
        self.config = FakeConfigKv(live=live, static=static)
        self.events = FakeEvents()
        self.telemetry = FakeTelemetry()
        if with_tools:
            self.tools = FakeTools()


def _locked_batch(lock_state: str | None, track_id: int | None) -> DetectionBatch:
    """A single off-centre detection (right of frame centre) so, when the
    gate passes, the controller yields a non-zero command."""
    det = Detection(
        bbox=BoundingBox(x=900.0, y=350.0, width=40.0, height=40.0),
        class_label="person",
        confidence=0.9,
        track_id=track_id,
        lock_state=lock_state,
    )
    return DetectionBatch(
        model_id="coco-person",
        camera_id="uvc-0",
        frame_id=1,
        ts_ms=1,
        detections=[det],
    )


async def _settle() -> None:
    for _ in range(5):
        await asyncio.sleep(0)


@pytest.mark.asyncio
async def test_on_start_subscribes_and_registers_component() -> None:
    ctx = FakeCtx(live={"aim": False})
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    try:
        assert ctx.vision.callback is not None
        # Every camera is subscribed; the aim loop filters to the pinned one.
        assert ctx.vision.camera_id is None
        assert (154, "gimbal") in ctx.mavlink.registered
        assert any(t == "sensor.gimbal.health" for t, _ in ctx.events.published)
    finally:
        await plugin.on_stop(ctx)


@pytest.mark.asyncio
async def test_locked_target_produces_a_gimbal_command() -> None:
    ctx = FakeCtx(live={"aim": True})
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    try:
        await ctx.mavlink.deliver(_attitude_delivery(0.0, 0.0))
        await _settle()  # drain the open-time configure send
        ctx.mavlink.sent.clear()

        await ctx.vision.callback(_locked_batch("locked", track_id=7))
        await _settle()

        assert len(ctx.mavlink.sent) == 1
        frame, comp = ctx.mavlink.sent[0]
        # Sent as the companion (header 191) without reserving that shared id.
        assert comp is None
        # It is a real gimbal-manager pitch/yaw command.
        msg = mavlink2.MAVLink(None).decode(bytearray(frame))
        assert msg.get_srcComponent() == 191
        assert msg.get_type() == "COMMAND_LONG"
        assert msg.command == MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW
    finally:
        await plugin.on_stop(ctx)


@pytest.mark.asyncio
@pytest.mark.parametrize(
    "lock_state, track_id",
    [
        ("uncertain", 7),
        ("lost", 7),
        (None, 7),
        ("locked", None),  # locked but not tracked -> not eligible
    ],
)
async def test_unlocked_target_produces_no_command(
    lock_state: str | None, track_id: int | None
) -> None:
    ctx = FakeCtx(live={"aim": True})
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    try:
        await _settle()
        ctx.mavlink.sent.clear()

        await ctx.vision.callback(_locked_batch(lock_state, track_id))
        await _settle()

        assert ctx.mavlink.sent == []  # the safety gate blocks the command
    finally:
        await plugin.on_stop(ctx)


@pytest.mark.asyncio
async def test_aim_inactive_produces_no_command() -> None:
    ctx = FakeCtx(live={"aim": False})
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    try:
        await _settle()
        ctx.mavlink.sent.clear()

        # Even a perfectly locked target is ignored while aim is off.
        await ctx.vision.callback(_locked_batch("locked", track_id=7))
        await _settle()

        assert ctx.mavlink.sent == []
    finally:
        await plugin.on_stop(ctx)


@pytest.mark.asyncio
async def test_on_stop_closes_cleanly_and_is_idempotent() -> None:
    ctx = FakeCtx(live={"aim": False})
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    assert plugin.session is not None
    assert plugin.driver is not None

    await plugin.on_stop(ctx)
    assert plugin.session is None
    assert plugin.driver is None

    # A second on_stop must not raise.
    await plugin.on_stop(ctx)


def _decode(frame: bytes):
    return mavlink2.MAVLink(None).decode(bytearray(frame))


@pytest.mark.asyncio
async def test_recenter_action_centres_and_resets_the_key() -> None:
    ctx = FakeCtx(live={"aim": False, "recenter": True})
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    try:
        await _settle()
        ctx.mavlink.sent.clear()

        await plugin.poll_control_once()
        await _settle()

        # One gimbal-manager command to (0, 0).
        assert len(ctx.mavlink.sent) == 1
        msg = _decode(ctx.mavlink.sent[0][0])
        assert msg.command == MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW
        assert msg.param1 == 0.0 and msg.param2 == 0.0
        # The one-shot key is cleared so a re-press fires again.
        assert await ctx.config.get("recenter", False) is False
    finally:
        await plugin.on_stop(ctx)


@pytest.mark.asyncio
async def test_nadir_action_points_straight_down() -> None:
    ctx = FakeCtx(live={"aim": False, "nadir": True})
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    try:
        await _settle()
        ctx.mavlink.sent.clear()

        await plugin.poll_control_once()
        await _settle()

        assert len(ctx.mavlink.sent) == 1
        msg = _decode(ctx.mavlink.sent[0][0])
        # Nadir points to the driver's lower pitch limit (straight down).
        assert msg.param1 == plugin._nadir_pitch
        assert msg.param1 <= -90.0 or msg.param1 < 0.0
        assert await ctx.config.get("nadir", False) is False
    finally:
        await plugin.on_stop(ctx)


@pytest.mark.asyncio
async def test_only_the_pinned_camera_drives_the_aim() -> None:
    ctx = FakeCtx(live={"aim": True, "designate_camera": "uvc-1"})
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    try:
        await ctx.mavlink.deliver(_attitude_delivery(0.0, 0.0))
        await _settle()
        ctx.mavlink.sent.clear()
        # The batch comes from uvc-0.
        await ctx.vision.callback(_locked_batch("locked", track_id=7))
        await _settle()
        assert ctx.mavlink.sent == []

        await ctx.config.set("designate_camera", "uvc-0")
        await plugin.poll_control_once(now=5000.0)
        await ctx.vision.callback(_locked_batch("locked", track_id=7))
        await _settle()
        assert len(ctx.mavlink.sent) == 1
    finally:
        await plugin.on_stop(ctx)


@pytest.mark.asyncio
async def test_a_changed_travel_limit_bounds_the_next_command() -> None:
    ctx = FakeCtx(live={"aim": False})
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    try:
        await ctx.config.set("pitch_min_deg", -40)
        await ctx.config.set("nadir", True)
        await _settle()
        ctx.mavlink.sent.clear()
        await plugin.poll_control_once(now=5000.0)
        await _settle()
        assert _decode(ctx.mavlink.sent[0][0]).param1 == -40.0
    finally:
        await plugin.on_stop(ctx)


@pytest.mark.asyncio
async def test_stored_nested_limits_are_carried_to_their_own_keys_once() -> None:
    ctx = FakeCtx(
        live={"limits": {"pitch_min_deg": -60, "yaw_max_deg": 90}, "yaw_max_deg": 45}
    )
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    try:
        caps = plugin.driver.capabilities(plugin.session)
        # A key that already had a value of its own keeps it.
        assert (caps.pitch_min_deg, caps.yaw_max_deg) == (-60.0, 45.0)
        assert await ctx.config.get("pitch_min_deg") == -60
        assert await ctx.config.get("limits") is None
    finally:
        await plugin.on_stop(ctx)

    # Taking the value back to its default later is not undone by a restart.
    ctx.config._live.pop("pitch_min_deg")
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    try:
        assert plugin.driver.capabilities(plugin.session).pitch_min_deg == -90.0
    finally:
        await plugin.on_stop(ctx)


@pytest.mark.asyncio
async def test_a_stored_pitch_invert_is_turned_off_once() -> None:
    ctx = FakeCtx(live={"aim_invert_pitch": True})
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    await plugin.on_stop(ctx)
    assert await ctx.config.get("aim_invert_pitch") is False

    # An invert turned on later is the operator's and stays.
    await ctx.config.set("aim_invert_pitch", True)
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    await plugin.on_stop(ctx)
    assert await ctx.config.get("aim_invert_pitch") is True


@pytest.mark.asyncio
async def test_mcp_tools_registered_and_callable() -> None:
    ctx = FakeCtx(live={"aim": False}, with_tools=True)
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    try:
        assert set(ctx.tools.handlers) == {"status", "point_at", "recenter"}

        status = await ctx.tools.handlers["status"]({})
        assert status["connected"] is True
        assert status["rate_mode"] is False

        await _settle()
        ctx.mavlink.sent.clear()
        result = await ctx.tools.handlers["point_at"](
            {"pitch_deg": -20.0, "yaw_deg": 15.0}
        )
        assert result["ok"] is True
        await _settle()
        assert len(ctx.mavlink.sent) == 1
        msg = _decode(ctx.mavlink.sent[0][0])
        assert msg.param1 == -20.0 and msg.param2 == 15.0
    finally:
        await plugin.on_stop(ctx)


@pytest.mark.asyncio
async def test_tools_absent_when_ctx_has_no_tools() -> None:
    # No tools surface (mcp.expose not granted) -> registration is skipped, no
    # crash.
    ctx = FakeCtx(live={"aim": False})
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    try:
        assert not hasattr(ctx, "tools")
    finally:
        await plugin.on_stop(ctx)


def _delivery(msg, component: int) -> dict:
    """``msg`` exactly as the host delivers it: the raw wire frame."""
    frame = msg.pack(mavlink2.MAVLink(None, srcSystem=1, srcComponent=component))
    return {"msg_name": msg.get_type(), "frame": bytes(frame), "timestamp_ms": 0}


def _attitude_delivery(
    pitch_deg: float, yaw_deg: float, flags: int = 0, delta_yaw: float = 0.0
) -> dict:
    """A GIMBAL_DEVICE_ATTITUDE_STATUS from the gimbal component."""
    half_p, half_y = math.radians(pitch_deg) / 2, math.radians(yaw_deg) / 2
    q = [
        math.cos(half_p) * math.cos(half_y),
        -math.sin(half_p) * math.sin(half_y),
        math.sin(half_p) * math.cos(half_y),
        math.cos(half_p) * math.sin(half_y),
    ]
    msg = mavlink2.MAVLink_gimbal_device_attitude_status_message(
        1, 1, 0, flags, q, 0.0, 0.0, 0.0, 0, delta_yaw, 0.0, 0
    )
    return _delivery(msg, 154)


@pytest.mark.asyncio
async def test_gimbal_attitude_reaches_the_gimbal_telemetry_channel() -> None:
    ctx = FakeCtx(live={"aim": False})
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    try:
        callback = ctx.mavlink.subscriptions["GIMBAL_DEVICE_ATTITUDE_STATUS"]
        await callback(_attitude_delivery(-30.0, 20.0))

        channel, state = ctx.telemetry.extended[-1]
        assert channel == "gimbal"
        assert state["pitchDeg"] == pytest.approx(-30.0, abs=1e-3)
        assert state["yawDeg"] == pytest.approx(20.0, abs=1e-3)
        assert state["rollDeg"] == pytest.approx(0.0, abs=1e-3)

        # A frame that does not decode publishes nothing.
        broken = _attitude_delivery(10.0, 0.0)
        broken["frame"] = broken["frame"][:-2]
        count = len(ctx.telemetry.extended)
        plugin._last_telemetry_at = None
        await callback(broken)
        assert len(ctx.telemetry.extended) == count
    finally:
        await plugin.on_stop(ctx)


@pytest.mark.asyncio
async def test_panel_point_and_roi_commands_run_once() -> None:
    ctx = FakeCtx(
        live={
            "aim": False,
            "point": {"pitch_deg": -20.0, "yaw_deg": 15.0},
            "roi": {"lat_deg": 47.39, "lon_deg": 8.54, "alt_m": 10.0},
        }
    )
    plugin = GimbalV2Plugin()
    await plugin.on_start(ctx)
    try:
        await _settle()
        ctx.mavlink.sent.clear()

        await plugin.poll_control_once()
        await _settle()

        commands = [_decode(frame).command for frame, _ in ctx.mavlink.sent]
        assert commands == [MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, MAV_CMD_DO_SET_ROI_LOCATION]
        assert await ctx.config.get("point", None) is False
        assert await ctx.config.get("roi", None) is False

        ctx.mavlink.sent.clear()
        await plugin.poll_control_once()
        await _settle()
        assert ctx.mavlink.sent == []
    finally:
        await plugin.on_stop(ctx)
