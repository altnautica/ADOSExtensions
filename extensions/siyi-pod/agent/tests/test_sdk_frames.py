"""The byte strings of the vendor's SDK document, both ways.

The frames are the document's communication examples, start marker to CRC, and
the replies its own worked values. None of them was captured from a pod.
"""

from __future__ import annotations

import pytest

from altnautica_siyi_pod import commands as C
from altnautica_siyi_pod.capability_profile import (
    HW_ZT6,
    profile_for,
    resolve_hardware_code,
)
from altnautica_siyi_pod.framing import build_frame


@pytest.mark.parametrize(
    "command, frame",
    [
        (C.request_firmware(), "55 66 01 00 00 00 00 01 64 C4"),
        (C.request_hardware_id(), "55 66 01 00 00 00 00 02 07 F4"),
        (C.manual_zoom(1), "55 66 01 01 00 00 00 05 01 8D 64"),
        (C.manual_zoom(0), "55 66 01 01 00 00 00 05 00 AC 74"),
        (C.manual_zoom(-1), "55 66 01 01 00 00 00 05 FF 5C 6A"),
        (C.gimbal_speed(100, 100), "55 66 01 02 00 00 00 07 64 64 3D CF"),
        (C.gimbal_speed(0, 0), "55 66 01 02 00 00 00 07 00 00 F1 24"),
        (C.center(), "55 66 01 01 00 00 00 08 01 D1 12"),
        (C.request_camera_info(), "55 66 01 00 00 00 00 0A 0F 75"),
        (C.take_photo(), "55 66 01 01 00 00 00 0C 00 34 CE"),
        (C.record_toggle(), "55 66 01 01 00 00 00 0C 02 76 EE"),
        (C.set_gimbal_mode("lock"), "55 66 01 01 00 00 00 0C 03 57 FE"),
        (C.set_gimbal_mode("follow"), "55 66 01 01 00 00 00 0C 04 B0 8E"),
        (C.set_gimbal_mode("fpv"), "55 66 01 01 00 00 00 0C 05 91 9E"),
        (C.request_gimbal_attitude(), "55 66 01 00 00 00 00 0D E8 05"),
        (C.set_gimbal_attitude(0.0, -90.0), "55 66 01 04 00 00 00 0E 00 00 7C FC 4F A4"),
        # The document's "yaw 30, pitch 20", in the pod's own yaw sign.
        (C.set_gimbal_attitude(-30.0, 20.0), "55 66 01 04 00 00 00 0E 2C 01 C8 00 59 17"),
        (C.absolute_zoom(1.0), "55 66 01 02 00 00 00 0F 01 00 61 BE"),
        (C.absolute_zoom(7.5), "55 66 01 02 00 00 00 0F 07 05 62 44"),
        (C.request_laser_range(), "55 66 01 00 00 00 00 15 D1 96"),
        (C.request_current_zoom(), "55 66 01 00 00 00 00 18 7C 47"),
        (C.set_thermal_palette(3), "55 66 01 01 00 00 00 1B 03 B3 64"),
        (C.set_thermal_gain(False), "55 66 01 01 00 00 00 38 00 65 07"),
        (C.set_thermal_gain(True), "55 66 01 01 00 00 00 38 01 44 17"),
    ],
)
def test_a_command_is_the_documents_frame(command: C.Command, frame: str) -> None:
    assert build_frame(command.cmd_id, command.data) == bytes.fromhex(frame)


def test_the_hardware_id_is_a_string_that_spells_the_model_code() -> None:
    reply = bytes.fromhex("38 33 30 32 32 30 32 32 32 39 00 00")
    code = resolve_hardware_code(reply)
    assert code == HW_ZT6 == 0x83
    assert profile_for(code).model == "ZT6"


def test_the_firmware_version_reads_from_the_high_byte_down() -> None:
    # 0x6E030203 is v3.2.3 and 0x82010001 is v1.0.1, low byte first.
    assert C.decode_firmware(bytes.fromhex("03 02 03 6E 00 00 00 00")) == "v3.2.3"
    assert C.decode_firmware(bytes.fromhex("01 00 01 82 00 00 00 00")) == "v1.0.1"
    # A camera still starting reports v0.0.0.
    assert C.decode_firmware(bytes(12)) is None


@pytest.mark.parametrize(
    "decimetres, metres",
    [(0, None), (49, None), (50, 5.0), (12000, 1200.0)],
)
def test_the_laser_reports_zero_for_no_return(decimetres: int, metres: float | None) -> None:
    assert C.decode_laser_range(decimetres.to_bytes(2, "little")) == metres


@pytest.mark.parametrize(
    "record, mode, recording, name",
    [(0, 0, False, "lock"), (1, 1, True, "follow"), (2, 2, False, "fpv"), (3, 9, False, None)],
)
def test_camera_information_fields(record: int, mode: int, recording: bool, name) -> None:
    info = C.decode_camera_info(bytes([0, 0, 0, record, mode, 1, 0, 0]))
    assert (info.recording, info.gimbal_mode) == (recording, name)
    with pytest.raises(ValueError):
        C.decode_camera_info(bytes(4))
