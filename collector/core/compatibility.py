"""Centralized firmware version parsing and compatibility policy for capture devices.

Keep all version boundaries in one declarative module so the SDK, board service,
Android controller, and PC UI stay strictly aligned.
"""
from __future__ import annotations

from typing import Any

STATUS_OK = "ok"
STATUS_LEGACY = "legacy"
STATUS_UNSUPPORTED = "unsupported"

EGO_SUPPORTED_HINT = "V7 / V8"
GLOVE_SUPPORTED_HINT = "≥1.2.20 / v1.4.2+ / 2.0.6（兼容 1.2.13~1.2.19）"
FINGERTIP_SUPPORTED_HINT = "v17+（0.2.17x / 0.0.17x，兼容 0.0.12x~0.0.15x）"


def parse_version_tuple(version: tuple[int, int, int] | str | None) -> tuple[int, int, int] | None:
    if version is None:
        return None
    if isinstance(version, str):
        parts = version.strip().lstrip("vV").split(".")
        if len(parts) != 3:
            return None
        try:
            return (int(parts[0]), int(parts[1]), int(parts[2]))
        except ValueError:
            return None
    if isinstance(version, (tuple, list)) and len(version) == 3:
        try:
            return (int(version[0]), int(version[1]), int(version[2]))
        except (TypeError, ValueError):
            return None
    return None


def glove_release_tuple(version: tuple[int, int, int] | str | None) -> tuple[int, int, int] | None:
    """Convert wire version bytes to semantic (major, minor, patch).

    Stouch G-i encodes hand side in the ones digit of the patch byte:
      1.2.201 -> (1, 2, 20)   (left)
      1.4.11  -> (1, 4, 1)    (v1.4.1 left)
      1.4.21  -> (1, 4, 2)    (v1.4.2 left)
      2.0.61  -> (2, 0, 6)    (left)
    Plain 3-part versions without a hand code (e.g. 2.0.6, 1.4.2, 1.2.9) have
    patch_byte < 10 and are kept verbatim.
    """
    parsed = parse_version_tuple(version)
    if parsed is None:
        return None
    major, minor, patch_byte = parsed
    patch = patch_byte if patch_byte < 10 else patch_byte // 10
    return (major, minor, patch)


def evaluate_ego_compatibility(identity: dict[str, Any] | None) -> dict[str, str]:
    ident = identity or {}
    gen = str(ident.get("protocol_generation") or "").strip().lower()
    fw = str(ident.get("firmware") or "").strip()
    if not gen and fw:
        upper = fw.upper()
        if upper.startswith("V8"):
            gen = "v8"
        elif upper.startswith("V7"):
            gen = "v7"
        elif upper.startswith("V6") or upper.startswith("<V7"):
            gen = "legacy"

    if gen == "v8":
        return {
            "status": STATUS_OK,
            "firmware": fw or "V8",
            "supported": EGO_SUPPORTED_HINT,
            "reason": "",
        }
    if gen == "v7":
        return {
            "status": STATUS_OK,
            "firmware": fw or "V7",
            "supported": EGO_SUPPORTED_HINT,
            "reason": "",
        }
    if gen == "legacy":
        return {
            "status": STATUS_UNSUPPORTED,
            "firmware": fw or "V6/更早",
            "supported": EGO_SUPPORTED_HINT,
            "reason": "Ego 固件过旧（不支持 0x0B IMU 量程读取），禁止录制，请升级至 V7/V8",
        }
    return {
        "status": STATUS_OK,
        "firmware": fw,
        "supported": EGO_SUPPORTED_HINT,
        "reason": "",
    }


def evaluate_glove_compatibility(version: tuple[int, int, int] | str | None) -> dict[str, str]:
    parsed = parse_version_tuple(version)
    fw_text = ".".join(str(x) for x in parsed) if parsed is not None else str(version or "").strip()
    rel = glove_release_tuple(parsed)
    if rel is None:
        return {
            "status": STATUS_OK,
            "firmware": fw_text,
            "supported": GLOVE_SUPPORTED_HINT,
            "reason": "",
        }
    major, minor, patch = rel
    family = (major, minor)
    if family == (1, 2):
        if patch < 13:
            return {
                "status": STATUS_UNSUPPORTED,
                "firmware": fw_text,
                "supported": GLOVE_SUPPORTED_HINT,
                "reason": f"手套固件过旧（{fw_text} < 1.2.13），禁止录制，请升级至 ≥ 1.2.20 或 v1.4.2+",
            }
        if patch < 20:
            return {
                "status": STATUS_LEGACY,
                "firmware": fw_text,
                "supported": GLOVE_SUPPORTED_HINT,
                "reason": f"手套固件偏旧（{fw_text} < 1.2.20），建议升级至 ≥ 1.2.20 或 v1.4.2+",
            }
        return {
            "status": STATUS_OK,
            "firmware": fw_text,
            "supported": GLOVE_SUPPORTED_HINT,
            "reason": "",
        }
    if family == (1, 4):
        if patch <= 1:
            return {
                "status": STATUS_UNSUPPORTED,
                "firmware": fw_text,
                "supported": GLOVE_SUPPORTED_HINT,
                "reason": f"手套固件 v1.4.1（{fw_text}）存在压力矩阵映射缺陷，禁止录制，请升级至 v1.4.2+",
            }
        return {
            "status": STATUS_OK,
            "firmware": fw_text,
            "supported": GLOVE_SUPPORTED_HINT,
            "reason": "",
        }
    if family == (2, 0):
        return {
            "status": STATUS_OK,
            "firmware": fw_text,
            "supported": GLOVE_SUPPORTED_HINT,
            "reason": "",
        }
    return {
        "status": STATUS_UNSUPPORTED,
        "firmware": fw_text,
        "supported": GLOVE_SUPPORTED_HINT,
        "reason": f"未支持的手套固件版本（{fw_text}），禁止录制，请升级至 ≥ 1.2.20 或 v1.4.2+",
    }


def evaluate_fingertip_compatibility(version: tuple[int, int, int] | str | None) -> dict[str, str]:
    """Plan A fingertip policy:
      - Recommended (ok): v17+ (0.2.17x / 0.0.17x and newer)
      - Compatible (legacy): 0.0.12x / 0.0.13x / 0.0.15x (upgrade reminder)
      - Unsupported (blocked): <= 0.0.11x (cycle_offset timestamps) or unknown generation
    """
    parsed = parse_version_tuple(version)
    fw_text = ".".join(str(x) for x in parsed) if parsed is not None else str(version or "").strip()
    if parsed is None:
        return {
            "status": STATUS_OK,
            "firmware": fw_text,
            "supported": FINGERTIP_SUPPORTED_HINT,
            "reason": "",
        }
    major, minor, patch_byte = parsed
    family = (major, minor)
    gen = patch_byte // 10
    if family in ((0, 0), (0, 2)) and gen >= 17:
        return {
            "status": STATUS_OK,
            "firmware": fw_text,
            "supported": FINGERTIP_SUPPORTED_HINT,
            "reason": "",
        }
    if family == (0, 0) and gen in (12, 13, 15):
        return {
            "status": STATUS_LEGACY,
            "firmware": fw_text,
            "supported": FINGERTIP_SUPPORTED_HINT,
            "reason": f"指套固件偏旧（{fw_text} < v17），建议升级至 v17（0.2.17x / 0.0.17x）",
        }
    return {
        "status": STATUS_UNSUPPORTED,
        "firmware": fw_text,
        "supported": FINGERTIP_SUPPORTED_HINT,
        "reason": f"指套固件过旧或不受支持（{fw_text}，无法硬件同步对齐），禁止录制，请升级至 v17（0.2.17x / 0.0.17x）",
    }


def evaluate_device_compatibility(
    device_type: str,
    identity: dict[str, Any] | None = None,
) -> dict[str, str]:
    ident = identity or {}
    if device_type == "ego_yctc":
        return evaluate_ego_compatibility(ident)
    if device_type == "glove":
        return evaluate_glove_compatibility(ident.get("firmware"))
    if device_type == "fingertip":
        return evaluate_fingertip_compatibility(ident.get("firmware"))
    return {
        "status": STATUS_OK,
        "firmware": str(ident.get("firmware") or "").strip(),
        "supported": "",
        "reason": "",
    }
