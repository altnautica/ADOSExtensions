"""The spot meter measures at the point the operator stored."""

from __future__ import annotations

import asyncio

from altnautica_thermal_camera.plugin import ThermalUsbPlugin

from .test_plugin import _channel, _Ctx, _factory


def _spot(**stored) -> dict:
    ctx = _Ctx()
    plugin = ThermalUsbPlugin(backend_factory=_factory(peak_celsius=60.0))

    async def _run() -> None:
        for key, value in stored.items():
            await ctx.config.set(key, value)
        await plugin.on_start(ctx)
        await plugin.apply_config_once()
        await plugin.on_stop(ctx)

    asyncio.run(_run())
    return _channel(ctx, "camera.thermal.frame")[-1]["spot"]


def test_spot_is_measured_where_it_was_placed() -> None:
    spot = _spot(spot_x=0, spot_y=5)
    assert (spot["x"], spot["y"]) == (0, 5)
    # The corner is background, not the hot disc in the middle.
    assert abs(spot["temperatureC"] - 22.0) < 1.0


def test_a_point_off_the_frame_is_brought_back_to_its_edge() -> None:
    spot = _spot(spot_x=500, spot_y=-3)
    assert (spot["x"], spot["y"]) == (159, 0)
