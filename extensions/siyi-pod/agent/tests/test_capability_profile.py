"""Per-model capability-negotiation tests across the whole SIYI lineup."""

from __future__ import annotations

import pytest

from altnautica_siyi_pod import capability_profile as CP


@pytest.mark.parametrize(
    "hw_id,model,zoom,thermal,laser,gimbal",
    [
        (CP.HW_A2_MINI, "A2 mini", False, False, False, False),
        (CP.HW_A8_MINI, "A8 mini", True, False, False, True),
        (CP.HW_ZR10, "ZR10", True, False, False, True),
        (CP.HW_ZR30, "ZR30", True, False, False, True),
        (CP.HW_ZT6, "ZT6", False, True, False, True),
        (CP.HW_ZT30, "ZT30", True, True, True, True),
    ],
)
def test_profiles(hw_id, model, zoom, thermal, laser, gimbal):
    p = CP.profile_for(hw_id)
    assert p.model == model
    assert p.known is True
    assert p.supports("zoom") is zoom
    assert p.supports("thermal") is thermal
    assert p.supports("laser") is laser
    assert p.supports("gimbal") is gimbal


def test_zt30_is_the_full_pod():
    p = CP.profile_for(CP.HW_ZT30)
    assert set(p.sensors) == {"eo_zoom", "eo_wide", "ir"}
    assert p.max_zoom == 30.0  # what the absolute-zoom command carries
    assert p.yaw_max_deg == 360.0  # limitless


def test_a_code_outside_the_table_is_read_but_not_guessed_at():
    assert CP.resolve_hardware_code(b"8502202229\0\0") == 0x85
    assert CP.profile_for(0x85) is CP.FALLBACK_PROFILE


@pytest.mark.parametrize(
    "reply", [b"", b"7", b"\x7a\x00", b"\x01\x02\x03", b"+7ZT30", b"\0\0\0\0", b"\xff\xff"]
)
def test_a_reply_that_is_no_hardware_string_names_nothing(reply: bytes):
    assert CP.resolve_hardware_code(reply) is None


def test_unidentified_pod_supports_nothing():
    # A device that has not identified itself has no known mechanical range and
    # no known feature set, so every control is closed. Assuming a
    # gimbal-capable profile here would command an unknown device against
    # limits that belong to no real model.
    p = CP.profile_for(None)
    assert p is CP.FALLBACK_PROFILE
    assert p.known is False
    for feature in ("gimbal", "zoom", "thermal", "laser"):
        assert p.supports(feature) is False
    assert p.sensors == ()
    assert p.yaw_min_deg == 0.0
    assert p.yaw_max_deg == 0.0
    assert p.pitch_min_deg == 0.0
    assert p.pitch_max_deg == 0.0
