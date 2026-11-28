"""Hello agent plugin.

Runs as a subprocess under the agent's plugin host, which calls the lifecycle
hooks below with a :class:`ados.sdk.PluginContext`. Every host surface on the
context is gated by a capability the manifest declares: this plugin publishes
a heartbeat on the event bus (``event.publish``) at the rate the per-node
config key ``interval_s`` sets.
"""

from __future__ import annotations

import asyncio
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    # The host imports the SDK into the plugin's process; at type-check time it
    # comes from your ADOSDroneAgent checkout.
    from ados.sdk import PluginContext

PLUGIN_ID = "__PLUGIN_ID__"
HEARTBEAT_TOPIC = "hello.heartbeat"
DEFAULT_INTERVAL_S = 5.0


class HelloPlugin:
    """Lifecycle hooks the plugin host calls."""

    def __init__(self) -> None:
        self._task: asyncio.Task[None] | None = None
        self._beats = 0

    async def on_start(self, ctx: PluginContext) -> None:
        ctx.log.info("hello_plugin_started")
        self._task = asyncio.create_task(self._loop(ctx))

    async def on_stop(self, ctx: PluginContext) -> None:
        if self._task is not None:
            self._task.cancel()
            self._task = None
        ctx.log.info("hello_plugin_stopped")

    async def _loop(self, ctx: PluginContext) -> None:
        while True:
            # A failed cycle is logged and retried next tick; it never ends the
            # loop. Cancellation still propagates (CancelledError is not an
            # Exception).
            interval = DEFAULT_INTERVAL_S
            try:
                interval = max(float(await ctx.config.get("interval_s", DEFAULT_INTERVAL_S)), 0.01)
                self._beats += 1
                await ctx.events.publish(HEARTBEAT_TOPIC, {"beats": self._beats})
            except Exception as exc:  # noqa: BLE001 - keep the loop alive
                ctx.log.warning("hello_heartbeat_failed", error=str(exc))
            await asyncio.sleep(interval)
