"""Unit test for the hello agent plugin, driven by the SDK test harness.

``PluginTestHarness`` builds a real :class:`ados.sdk.PluginContext` over an
in-process host: capabilities are enforced as on a node, the live config is a
dict the test sets, and published events are captured.
"""

from __future__ import annotations

import asyncio

import pytest
from ados.sdk import PluginTestHarness
from plugin import HEARTBEAT_TOPIC, PLUGIN_ID, HelloPlugin


@pytest.mark.asyncio
async def test_publishes_heartbeats_at_the_configured_interval() -> None:
    async with PluginTestHarness(
        plugin_id=PLUGIN_ID,
        granted_capabilities={"event.publish"},
        live_config={"interval_s": 0.01},
    ) as harness:
        plugin = HelloPlugin()
        await plugin.on_start(harness.context)
        await asyncio.sleep(0.06)
        await plugin.on_stop(harness.context)

        beats = [p for t, p in harness.published_events() if t == HEARTBEAT_TOPIC]
        assert len(beats) >= 2
        assert beats[-1]["beats"] == len(beats)


@pytest.mark.asyncio
async def test_publishes_nothing_without_the_capability() -> None:
    async with PluginTestHarness(
        plugin_id=PLUGIN_ID, live_config={"interval_s": 0.01}
    ) as harness:
        plugin = HelloPlugin()
        await plugin.on_start(harness.context)
        await asyncio.sleep(0.03)
        await plugin.on_stop(harness.context)

        assert harness.published_events() == []
