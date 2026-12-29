"""Unit tests for device firmware version detection and compatibility policy."""
from __future__ import annotations

import json
import subprocess

import pytest

from collector.core.compatibility import (
    STATUS_LEGACY,
    STATUS_OK,
    STATUS_UNSUPPORTED,
    evaluate_device_compatibility,
    evaluate_ego_compatibility,
    evaluate_fingertip_compatibility,
    evaluate_glove_compatibility,
    glove_release_tuple,
)
from collector.core.packet import CaptureError
from collector.devices.ego_yctc.control import YctcControl
from collector.devices.glove.device import Glove
from collector.devices.glove.simfw import SimGloveTransport


def test_glove_release_tuple_strips_hand_digit() -> None:
    assert glove_release_tuple("1.2.201") == (1, 2, 20)
    assert glove_release_tuple("1.2.131") == (1, 2, 13)
    assert glove_release_tuple("1.4.11") == (1, 4, 1)
    assert glove_release_tuple("1.4.22") == (1, 4, 2)
    assert glove_release_tuple("2.0.6") == (2, 0, 6)
    assert glove_release_tuple("2.0.61") == (2, 0, 6)


@pytest.mark.parametrize(
    ("fw", "expected"),
    [
        ("1.2.9", STATUS_UNSUPPORTED),
        ("1.2.101", STATUS_UNSUPPORTED),
        ("1.2.122", STATUS_UNSUPPORTED),
        ("1.2.131", STATUS_LEGACY),
        ("1.2.161", STATUS_LEGACY),
        ("1.2.192", STATUS_LEGACY),
        ("1.2.201", STATUS_OK),
        ("1.2.212", STATUS_OK),
        ("1.4.11", STATUS_UNSUPPORTED),
        ("1.4.12", STATUS_UNSUPPORTED),
        ("1.4.21", STATUS_OK),
        ("1.4.22", STATUS_OK),
        ("2.0.6", STATUS_OK),
        ("2.0.61", STATUS_OK),
    ],
)
def test_glove_compatibility_boundaries(fw: str, expected: str) -> None:
    res = evaluate_glove_compatibility(fw)
    assert res["status"] == expected
    assert res["firmware"] == fw
    assert res["supported"]
    if expected == STATUS_OK:
        assert res["reason"] == ""
    else:
        assert res["reason"]


def test_glove_device_blocks_unsupported_versions() -> None:
    for bad_ver in ((1, 2, 121), (1, 4, 11)):
        dev = Glove("left", transport=SimGloveTransport(side="left", version=bad_ver), side="left", probe_s=0.6)
        try:
            with pytest.raises(CaptureError, match="禁止录制"):
                dev.prepare()
        finally:
            dev.stop()


def test_glove_device_accepts_v142_and_legacy_1216() -> None:
    for ver, expected_status in (((1, 4, 21), STATUS_OK), ((1, 2, 161), STATUS_LEGACY)):
        dev = Glove("left", transport=SimGloveTransport(side="left", version=ver), side="left", probe_s=0.6)
        try:
            prep = dev.prepare()
            assert prep["compatibility"]["status"] == expected_status
        finally:
            dev.stop()


def test_ego_compatibility_v8_v7_legacy() -> None:
    v8 = evaluate_ego_compatibility({"protocol_generation": "v8", "firmware": "V8 (1.0.5)"})
    assert v8["status"] == STATUS_OK and v8["reason"] == ""

    v7 = evaluate_ego_compatibility({"protocol_generation": "v7", "firmware": "V7"})
    assert v7["status"] == STATUS_OK and v7["reason"] == ""

    old = evaluate_ego_compatibility({"protocol_generation": "legacy", "firmware": "V6/更早"})
    assert old["status"] == STATUS_UNSUPPORTED and "禁止录制" in old["reason"]


def test_yctc_control_get_firmware_info_v8_v7_legacy(tmp_path) -> None:
    fake_script = tmp_path / "fake_xu.py"
    fake_script.write_text("# dummy", encoding="utf-8")

    # V8 unified firmware-info succeeds
    def runner_v8(cmd, **_kw):
        assert "--get-firmware-info" in cmd
        return subprocess.CompletedProcess(
            cmd, 0,
            stdout=json.dumps({"ok": True, "decoded": {"version_name": "2.1.0", "version_code": "20100"}}),
            stderr="",
        )

    info_v8 = YctcControl("/dev/video0", fake_script, runner=runner_v8).get_firmware_info()
    assert info_v8["protocol_generation"] == "v8"
    assert "2.1.0" in info_v8["firmware"]

    # V7: --get-firmware-info fails, --probe reports imu_config supported
    def runner_v7(cmd, **_kw):
        if "--get-firmware-info" in cmd:
            return subprocess.CompletedProcess(cmd, 1, stdout='{"ok":false}', stderr="")
        return subprocess.CompletedProcess(
            cmd, 0,
            stdout=json.dumps({
                "ok": True,
                "selectors": {
                    "imu_config": {"selector": 11, "get_supported": True},
                    "unified": {"selector": 15, "error": "ENOENT"},
                },
            }),
            stderr="",
        )

    info_v7 = YctcControl("/dev/video0", fake_script, runner=runner_v7).get_firmware_info()
    assert info_v7 == {"protocol_generation": "v7", "firmware": "V7"}

    # Legacy (<V7): neither unified nor imu_config supported
    def runner_legacy(cmd, **_kw):
        if "--get-firmware-info" in cmd:
            return subprocess.CompletedProcess(cmd, 1, stdout='{"ok":false}', stderr="")
        return subprocess.CompletedProcess(
            cmd, 0,
            stdout=json.dumps({
                "ok": True,
                "selectors": {
                    "imu_config": {"selector": 11, "error": "ENOENT"},
                    "unified": {"selector": 15, "error": "ENOENT"},
                },
            }),
            stderr="",
        )

    info_old = YctcControl("/dev/video0", fake_script, runner=runner_legacy).get_firmware_info()
    assert info_old["protocol_generation"] == "legacy"
    assert evaluate_device_compatibility("ego_yctc", info_old)["status"] == STATUS_UNSUPPORTED


@pytest.mark.parametrize(
    ("fw", "expected"),
    [
        ("0.2.172", STATUS_OK),
        ("0.2.171", STATUS_OK),
        ("0.0.171", STATUS_OK),
        ("0.0.172", STATUS_OK),
        ("0.2.181", STATUS_OK),
        ("0.0.151", STATUS_LEGACY),
        ("0.0.152", STATUS_LEGACY),
        ("0.0.131", STATUS_LEGACY),
        ("0.0.121", STATUS_LEGACY),
        ("0.0.111", STATUS_UNSUPPORTED),
        ("0.0.112", STATUS_UNSUPPORTED),
        ("0.0.101", STATUS_UNSUPPORTED),
    ],
)
def test_fingertip_plan_a_boundaries(fw: str, expected: str) -> None:
    res = evaluate_fingertip_compatibility(fw)
    assert res["status"] == expected
    assert res["firmware"] == fw
    assert "v17" in res["supported"]
    if expected == STATUS_OK:
        assert res["reason"] == ""
    elif expected == STATUS_LEGACY:
        assert "建议升级" in res["reason"]
    else:
        assert "禁止录制" in res["reason"]


def test_fingertip_v15_supports_both_320b_and_240b() -> None:
    from collector.devices.fingertip import protocol as FP
    vals = [500 + (i * 7) % 3000 for i in range(160)]
    assert FP.unpack_pressure(FP.pack_u16le(vals), version=(0, 0, 152)) == vals
    assert FP.unpack_pressure(FP.pack_12bit(vals), version=(0, 0, 152)) == vals
