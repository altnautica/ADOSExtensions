"""Hello hybrid agent plugin.

Runs as a subprocess under ados-supervisor. Demonstrates the contract the
GCS half pairs with:

- ``active`` is the per-node config key the cockpit Skill toggles. The loop
  reads it live each cycle, so arming/disarming takes effect with no restart.
- ``hello.state`` is the one-way read-back event the GCS tab subscribes to.
- ``greeting`` / ``rate_hz`` are the native settings the GCS renders from the
  manifest's ``contributes.parameters``; the agent reads the same keys.
- ``detector`` is the shared vision-detector selection (bound to
  ``engine.detector`` in the manifest); the picker offers every registered
  detection model, plus ``coco-person`` once the manifest's ``models`` block
  is enabled.

The plugin host calls the hooks with an :class:`ados.sdk.PluginContext`:
``ctx.config`` (live per-node config), ``ctx.events`` (the host event bus)
and ``ctx.log`` (structured logging). See the SDK reference at
``docs.altnautica.com/developers/sdk-python``.
"""

from __future__ import annotations

import asyncio
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    # The host imports the SDK into the plugin's process; at type-check time it
    # comes from your ADOSDroneAgent checkout.
    from ados.sdk import PluginContext

PLUGIN_ID = "__PLUGIN_ID__"

# The read-back event topic. Must equal the manifest skill `state.topic`
# and the GCS half's STATE_TOPIC.
STATE_TOPIC = "hello.state"

# Defaults mirror the manifest `contributes.parameters` defaults so the loop
# behaves the same before the operator changes anything.
_DEFAULT_RATE_HZ = 5.0
_DEFAULT_GREETING = "hello"


class HelloPlugin:
    """Lifecycle hooks the plugin host calls."""

    def __init__(self) -> None:
        self._task: asyncio.Task[None] | None = None
        self._ticks = 0

    async def on_start(self, ctx: PluginContext) -> None:
        ctx.log.info("hello_plugin_started")
        self._task = asyncio.create_task(self._loop(ctx))

    async def on_stop(self, ctx: PluginContext) -> None:
        if self._task is not None:
            self._task.cancel()
            self._task = None
        ctx.log.info("hello_plugin_stopped")

    async def _read_config(self, ctx: PluginContext) -> dict[str, Any]:
        """Read the per-node config the GCS native settings write."""

        async def pick(key: str, default: Any) -> Any:
            try:
                value = await ctx.config.get(key, None)
            except Exception:  # noqa: BLE001 - config read is best-effort
                value = None
            return default if value is None else value

        return {
            "active": bool(await pick("active", False)),
            "rate_hz": _as_float(await pick("rate_hz", _DEFAULT_RATE_HZ)),
            "greeting": str(await pick("greeting", _DEFAULT_GREETING)),
        }

    async def _loop(self, ctx: PluginContext) -> None:
        period = 1.0 / _DEFAULT_RATE_HZ
        while True:
            # One failed cycle (a config read or publish error) is logged and
            # retried next tick; it never ends the loop. Cancellation still
            # propagates because CancelledError is not an Exception.
            try:
                cfg = await self._read_config(ctx)
                if cfg["active"]:
                    self._ticks += 1
                await ctx.events.publish(
                    STATE_TOPIC,
                    {
                        "active": cfg["active"],
                        "greeting": cfg["greeting"],
                        "ticks": self._ticks,
                    },
                )
                period = 1.0 / max(cfg["rate_hz"], 1.0)
            except Exception as exc:  # noqa: BLE001 - keep the loop alive
                ctx.log.warning("hello_loop_cycle_failed", error=str(exc))
            await asyncio.sleep(period)


def _as_float(value: Any, fallback: float = 0.0) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return fallback
