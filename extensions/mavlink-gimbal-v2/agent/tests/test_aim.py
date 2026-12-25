"""Unit tests for the pure visual-servo aim controller.

No I/O, no MAVLink, no SDK: the controller takes a duck-typed bounding
box and returns absolute gimbal setpoints. These tests pin the sign
conventions (MAVLink: pitch up and yaw right are positive), the dead-band
hold, axis clamping, closed-loop convergence and the optics taken from a
detection batch.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from altnautica_gimbal_v2.aim import AimConfig, FrameOptics, GimbalAimController

OPTICS = FrameOptics(width=1280.0, height=720.0, hfov_deg=66.0, vfov_deg=41.0)


def _bbox(cx: float, cy: float, w: float = 40.0, h: float = 40.0) -> SimpleNamespace:
    """A box centred at ``(cx, cy)`` in frame pixels."""
    return SimpleNamespace(x=cx - w / 2.0, y=cy - h / 2.0, width=w, height=h)


def _ctrl(**overrides) -> GimbalAimController:
    base = dict(optics=OPTICS, gain=0.3, deadband_frac=0.04)
    base.update(overrides)
    return GimbalAimController(AimConfig(**base))


CENTRE = _bbox(640.0, 360.0)
RIGHT = _bbox(960.0, 360.0)
BELOW = _bbox(640.0, 540.0)


def test_centred_target_is_held_within_deadband() -> None:
    ctrl = _ctrl()
    assert ctrl.update(CENTRE, OPTICS) is None
    # Slightly off but inside the 0.04 dead-band on both axes.
    near = _bbox(640.0 + 0.02 * 640.0, 360.0 + 0.02 * 360.0)
    assert ctrl.update(near, OPTICS) is None
    assert ctrl.rate(near, OPTICS) is None
    # The controller commanded nothing, so its model stays where it was.
    assert (ctrl.cmd_pitch, ctrl.cmd_yaw) == (0.0, 0.0)


def test_a_target_to_the_right_turns_the_gimbal_right() -> None:
    pitch, yaw = _ctrl().update(RIGHT, OPTICS)  # type: ignore[misc]
    assert yaw > 0.0
    assert pitch == 0.0


def test_a_target_below_centre_tilts_the_gimbal_down() -> None:
    pitch, yaw = _ctrl().update(BELOW, OPTICS)  # type: ignore[misc]
    assert pitch < 0.0
    assert yaw == 0.0


def test_a_rate_has_the_same_signs_and_leaves_the_model_alone() -> None:
    ctrl = _ctrl()
    pitch_rate, yaw_rate = ctrl.rate(RIGHT, OPTICS)  # type: ignore[misc]
    assert (pitch_rate, yaw_rate > 0.0) == (0.0, True)
    pitch_rate, yaw_rate = ctrl.rate(BELOW, OPTICS)  # type: ignore[misc]
    assert (pitch_rate < 0.0, yaw_rate) == (True, 0.0)
    assert (ctrl.cmd_pitch, ctrl.cmd_yaw) == (0.0, 0.0)


@pytest.mark.parametrize("servo", ["update", "rate"])
def test_the_inverts_flip_their_axis_only(servo: str) -> None:
    corner = _bbox(960.0, 540.0)
    plain = getattr(_ctrl(), servo)(corner, OPTICS)
    assert getattr(_ctrl(invert_pitch=True), servo)(corner, OPTICS) == (-plain[0], plain[1])
    assert getattr(_ctrl(invert_yaw=True), servo)(corner, OPTICS) == (plain[0], -plain[1])


def test_command_is_clamped_to_the_travel_limits() -> None:
    ctrl = _ctrl(gain=1.0, yaw_min_deg=-5.0, yaw_max_deg=5.0, pitch_min_deg=-4.0, pitch_max_deg=6.0)
    # The full-right, full-top corner asks for far more than the limits.
    assert ctrl.update(_bbox(1280.0, 0.0), OPTICS) == (6.0, 5.0)
    assert ctrl.update(_bbox(0.0, 720.0), OPTICS) == (-4.0, -5.0)


def test_the_model_continues_from_the_seeded_angle() -> None:
    ctrl = _ctrl()
    ctrl.seed(-40.0, 70.0)
    pitch, yaw = ctrl.update(RIGHT, OPTICS)  # type: ignore[misc]
    assert pitch == -40.0
    assert yaw == pytest.approx(70.0 + 0.3 * 0.5 * 33.0)
    ctrl.seed(-120.0, 0.0)
    assert ctrl.cmd_pitch == -90.0


@pytest.mark.parametrize("target", [(0.0, 20.0), (-25.0, 0.0), (12.0, -15.0)])
def test_closed_loop_converges_on_a_fixed_target(target: tuple[float, float]) -> None:
    """A world-fixed target seen by a camera that is where the gimbal was last
    told to be: the pixel offset shrinks on both axes until the dead-band."""
    optics = FrameOptics(width=1280.0, height=720.0, hfov_deg=60.0, vfov_deg=60.0)
    ctrl = _ctrl(optics=optics)
    half = 30.0
    errors: list[float] = []
    for _ in range(60):
        pitch_err, yaw_err = target[0] - ctrl.cmd_pitch, target[1] - ctrl.cmd_yaw
        errors.append(abs(pitch_err) + abs(yaw_err))
        # Right of the axis is a higher column, above it a lower row.
        seen = _bbox(640.0 * (1.0 + yaw_err / half), 360.0 * (1.0 - pitch_err / half))
        if ctrl.update(seen, optics) is None:
            break
    else:
        pytest.fail("the loop never settled")
    assert len(errors) >= 4
    assert all(a > b for a, b in zip(errors, errors[1:], strict=False))


def test_optics_come_from_the_batch() -> None:
    ctrl = _ctrl()
    pose = SimpleNamespace(hfov_deg=90.0)
    batch = SimpleNamespace(frame_width=640, frame_height=480, camera_pose=pose)
    optics = ctrl.optics(batch)
    assert (optics.width, optics.height, optics.hfov_deg) == (640, 480, 90.0)
    # tan(45 deg) * 480 / 640 = 0.75, so half the vertical view is 36.87 deg.
    assert optics.vfov_deg == pytest.approx(73.74, abs=0.01)
    # The middle of that frame is on target.
    assert ctrl.update(_bbox(320.0, 240.0), optics) is None


def test_settings_fill_in_what_the_batch_leaves_out() -> None:
    ctrl = _ctrl()
    assert ctrl.optics(SimpleNamespace()) == OPTICS
    unknown = SimpleNamespace(
        frame_width=0, frame_height=0, camera_pose=SimpleNamespace(hfov_deg=None)
    )
    assert ctrl.optics(unknown) == OPTICS
    sized = ctrl.optics(SimpleNamespace(frame_width=640, frame_height=360, camera_pose=None))
    assert sized == FrameOptics(640, 360, 66.0, 41.0)
