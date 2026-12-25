"""Photo, record and motion mode: commands the pod never acks. Each goes out
once, and what came of it is read back from the pod."""

from __future__ import annotations

import pytest

from altnautica_siyi_pod import commands as C
from altnautica_siyi_pod import control
from altnautica_siyi_pod.capability_profile import HW_ZT30
from altnautica_siyi_pod.framing import build_frame, parse_frame
from altnautica_siyi_pod.plugin import SiyiPodPlugin
from altnautica_siyi_pod.transport import MockTransport
from helpers import make_pod
from test_plugin import _Ctx


def functions(transport: MockTransport) -> list[int]:
    """The 0x0C sub-functions sent so far."""
    frames = [parse_frame(f) for f in transport.sent]
    return [f.data[0] for f in frames if f.cmd_id == C.CMD_FUNCTION]


@pytest.fixture
async def started(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(control, "_monotonic", lambda: now[0])
    ctx = _Ctx()
    transport = MockTransport(model=HW_ZT30)
    plugin = SiyiPodPlugin(transport_factory=lambda _cfg: transport, session_timeout_s=0.02)
    await plugin.on_start(ctx)
    # Drive the loops by hand.
    plugin._control_task.cancel()
    plugin._telemetry_task.cancel()

    async def tick(seconds: float = 1.0) -> None:
        now[0] += seconds
        await plugin.apply_config_once()
        await plugin.poll_telemetry_once()

    yield ctx, plugin, transport, tick
    await plugin.on_stop(ctx)


async def test_a_photo_is_taken_once() -> None:
    pod, session, transport = await make_pod()
    await pod.take_photo()
    assert transport.photos_taken == 1
    assert functions(transport) == [C.FUNC_TAKE_PHOTO]
    await session.stop()


async def test_a_record_press_sends_one_toggle(started) -> None:
    ctx, plugin, transport, tick = started
    ctx.config.set("record_nonce", 1)
    await tick()
    assert functions(transport) == [C.FUNC_RECORD_TOGGLE]
    assert transport.recording is True
    assert plugin.state.recording is True


async def test_recording_is_toggled_only_when_the_pod_does_the_other(started) -> None:
    ctx, plugin, transport, tick = started
    # Started on the pod itself, before the operator asked for it.
    transport.recording = True
    ctx.config.set("recording", True)
    await tick()
    assert functions(transport) == []
    assert plugin.state.recording is True
    ctx.config.set("recording", False)
    await tick()
    assert functions(transport) == [C.FUNC_RECORD_TOGGLE]
    assert transport.recording is False


async def test_recording_waits_for_a_pod_that_does_not_say_what_it_does(started) -> None:
    ctx, _plugin, transport, tick = started
    real = transport._reply_for
    transport._reply_for = lambda f: None if f.cmd_id == C.CMD_CAMERA_INFO else real(f)
    ctx.config.set("recording", True)
    await tick()
    assert functions(transport) == []
    transport._reply_for = real
    await tick()
    assert functions(transport) == [C.FUNC_RECORD_TOGGLE]


async def test_no_card_is_not_recording_and_the_setting_says_so(started) -> None:
    ctx, plugin, transport, tick = started
    transport.has_card = False
    ctx.config.set("recording", True)
    await tick()
    assert functions(transport) == []
    assert plugin.state.recording is False
    assert await ctx.config.get("recording") is False

    # The next press, with a card in, is a new request.
    transport.has_card = True
    ctx.config.set("recording", True)
    await tick()
    assert transport.recording is True


async def test_a_pod_that_stops_by_itself_is_not_started_again(started) -> None:
    ctx, plugin, transport, tick = started
    ctx.config.set("recording", True)
    await tick()
    transport.recording = False  # the card is full
    await tick()
    # Within the settling time a toggle may simply not have shown yet.
    assert await ctx.config.get("recording") is True
    await tick(3.0)
    await tick()
    assert await ctx.config.get("recording") is False
    assert functions(transport) == [C.FUNC_RECORD_TOGGLE]
    assert plugin.state.recording is False


async def test_the_gimbal_mode_shown_is_the_one_the_pod_is_in(started) -> None:
    ctx, plugin, transport, tick = started
    ctx.config.set("gimbal_mode", "lock")
    await tick()
    assert functions(transport) == [C.FUNC_MOTION_LOCK]
    assert plugin.state.gimbal_mode == "lock"
    transport.gimbal_mode = "fpv"  # changed from another controller
    await tick()
    assert plugin.state.gimbal_mode == "fpv"


async def test_a_reply_is_matched_by_command_whatever_its_sequence() -> None:
    pod, session, transport = await make_pod()

    def reply(f):
        if f.cmd_id != C.CMD_CURRENT_ZOOM:
            return None
        # A feedback frame that happens to carry the request's number, then the
        # reply under a number of the pod's own.
        return build_frame(0x0B, b"\x00", seq=f.seq) + build_frame(
            C.CMD_CURRENT_ZOOM, bytes([4, 5]), seq=9000
        )

    transport._reply_for = reply
    assert await pod.read_zoom() == 4.5
    await session.stop()
