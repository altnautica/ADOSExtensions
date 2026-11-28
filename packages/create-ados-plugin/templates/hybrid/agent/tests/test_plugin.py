"""Unit test for the hello hybrid agent half, driven by the SDK test harness.

``PluginTestHarness`` builds a real :class:`ados.sdk.PluginContext` over an
in-process host: the live config is the dict the GCS native settings would
write, capabilities are enforced as on a node, and the read-back events the
GCS tab subscribes to are captured.
"""

from __future__ import annotations

import asyncio

import pytest
from ados.sdk import PluginTestHarness
from plugin import PLUGIN_ID, STATE_TOPIC, HelloPlugin


async def _run(live_config: dict[str, object]) -> list[dict]:
    async with PluginTestHarness(
        plugin_id=PLUGIN_ID,
        granted_capabilities={"event.publish"},
        live_config=live_config,
    ) as harness:
        plugin = HelloPlugin()
        await plugin.on_start(harness.context)
        # Let the high-rate loop publish a few times, then stop it.
        await asyncio.sleep(0.06)
        await plugin.on_stop(harness.context)
        return [p for t, p in harness.published_events() if t == STATE_TOPIC]


@pytest.mark.asyncio
async def test_publishes_state_and_counts_ticks_while_active() -> None:
    published = await _run({"active": True, "greeting": "namaste", "rate_hz": 50})
    assert published, "expected at least one read-back publish"
    assert published[-1]["active"] is True
    assert published[-1]["greeting"] == "namaste"
    assert published[-1]["ticks"] >= 1


@pytest.mark.asyncio
async def test_does_not_count_ticks_while_inactive() -> None:
    published = await _run({"active": False, "rate_hz": 50})
    assert published
    assert published[-1]["active"] is False
    assert published[-1]["ticks"] == 0
