"""YCTC control protocol shared by the platform adapters."""
from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import threading
import time
from typing import Any, Callable

from .sei import normalize_imu_config

_XU_MODULES: dict[str, Any] = {}
_XU_LOCK = threading.Lock()


def _load_xu_module(sdk_script: Path):
    resolved = sdk_script.resolve()
    key = str(resolved)
    with _XU_LOCK:
        mod = _XU_MODULES.get(key)
        if mod is not None:
            return mod
        parent = str(resolved.parent)
        if parent not in sys.path:
            sys.path.insert(0, parent)
        spec = importlib.util.spec_from_file_location('_collector_yctc_xu', key)
        if spec is None or spec.loader is None:
            return None
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        _XU_MODULES[key] = mod
        return mod


class YctcError(RuntimeError):
    """A checked camera operation failed; callers must stop the session."""


class YctcControl:
    """Call the unmodified vendor protocol tool and verify control readback."""

    def __init__(self, device: str, sdk_script: str | Path, *,
                 runner: Callable[..., Any] = subprocess.run, timeout_s: float = 8.0):
        self.device = device
        self.sdk_script = Path(sdk_script)
        self.runner = runner
        self.timeout_s = timeout_s

    def _call(self, *arguments: str, retries: int = 4) -> dict[str, Any]:
        max_attempts = max(1, int(retries))
        if self.runner is subprocess.run and self.sdk_script.is_file():
            mod = _load_xu_module(self.sdk_script)
            if mod is not None and hasattr(mod, 'run_device_operation'):
                for attempt in range(max_attempts):
                    try:
                        parser = mod.build_arg_parser()
                        args = parser.parse_args(["--backend", "linux-ioctl", "--device", self.device, *arguments])
                        mod.validate_args(args)
                        operation = mod.determine_operation(args)
                        response, rc = mod.run_device_operation(args, operation)
                    except SystemExit as exc:
                        raise YctcError(f"YCTC control argument error: {exc}") from exc
                    except Exception as exc:
                        if attempt + 1 < max_attempts:
                            time.sleep(0.35 * (attempt + 1))
                            continue
                        raise YctcError(f"YCTC control failed: {exc}") from exc
                    if rc != 0 or not isinstance(response, dict) or response.get("ok") is not True:
                        if attempt + 1 < max_attempts:
                            time.sleep(0.35 * (attempt + 1))
                            continue
                        raise YctcError(f"YCTC SDK operation rejected: {response!r}")
                    return response
        result = self.runner(
            [sys.executable, str(self.sdk_script), "--backend", "linux-ioctl",
             "--device", self.device, *arguments],
            capture_output=True, text=True, timeout=self.timeout_s, check=False,
        )
        if result.returncode:
            raise YctcError(f"YCTC control failed: {result.stderr or result.stdout}")
        try:
            response = json.loads(result.stdout)
        except (ValueError, TypeError) as exc:
            raise YctcError("YCTC SDK returned invalid JSON") from exc
        if not isinstance(response, dict) or response.get("ok") is not True:
            raise YctcError(f"YCTC SDK operation rejected: {response!r}")
        return response

    def get_output_mode(self) -> dict[str, Any]:
        response = self._call("--get-output-mode")
        if response.get("mode") not in (1, 2):
            raise YctcError(f"Unknown YCTC output mode: {response!r}")
        return response

    def set_output_mode(self, mode: str) -> dict[str, Any]:
        expected = {"internal": 1, "external": 2}.get(mode.lower())
        if expected is None:
            raise ValueError("YCTC mode must be internal or external")
        response = self._call("--set-output-mode", mode.lower())
        if response.get("mode") != expected:
            raise YctcError(f"YCTC output mode readback mismatch: {response!r}")
        # A second, independent read also catches SDK versions returning only
        # an echo of the request in the set response.
        readback = self.get_output_mode()
        if readback["mode"] != expected:
            raise YctcError(f"YCTC output mode changed after setting: {readback!r}")
        return readback

    def calib_info(self) -> dict[str, Any]:
        """Calibration transport descriptor, not a persistent camera identity.

        Use the full snapshot's in-camera serial and SHA-256 to distinguish
        cameras; the USB serial can be shared and a CRC is not an identity.
        """
        response = self._call("--calib-info")
        return {key: response.get(key) for key in
                ("payload_crc32", "payload_length", "calibration_version", "schema_version")}

    def read_calibration(self):
        """Read full calibration via the existing checked, read-only XU protocol."""
        from .calibration import checked_snapshot
        with TemporaryDirectory(prefix='collector-yctc-calibration-') as directory:
            root = Path(directory)
            response = self._call('--out', str(root/'calibration.bin'),
                                  '--json-out', str(root/'calibration.json'))
            return checked_snapshot((root/'calibration.bin').read_bytes(),
                                    (root/'calibration.json').read_bytes(), response)

    def set_fixed_exposure_us(self, exposure_us: int) -> dict[str, Any]:
        if exposure_us <= 0:
            raise ValueError("Exposure must be positive microseconds")
        response = self._call("--set-exposure-range-us", str(exposure_us), str(exposure_us))
        if response.get("min_us") != exposure_us or response.get("max_us") != exposure_us:
            raise YctcError(f"YCTC exposure readback mismatch: {response!r}")
        return response

    def get_imu_config(self) -> dict[str, Any] | None:
        """Read active IMU full-scale ranges (requires video stream started on device).

        Tries ZXCZ UVC SDK V8 unified selector 0x0F first, then V7 compat selector 0x0B.
        Returns ``None`` on older firmware that does not implement IMU XU queries.
        """
        for args, source in (
            (("--unified", "--get-imu-config"), "xu_unified"),
            (("--get-imu-config",), "xu_v7"),
        ):
            try:
                response = self._call(*args, retries=1)
            except Exception:
                continue
            normalized = normalize_imu_config(response, source=source)
            if normalized is not None:
                return normalized
        return None

    def get_firmware_info(self) -> dict[str, Any]:
        """Read Ego firmware version via V8 unified XU (0x0F), or classify V7 / legacy via XU probe."""
        try:
            resp = self._call("--get-firmware-info", retries=1)
            decoded = resp.get("decoded") if isinstance(resp, dict) else None
            if isinstance(decoded, dict):
                version_name = str(decoded.get("version_name") or "").strip()
                version_code = str(decoded.get("version_code") or "").strip()
                build_type = str(decoded.get("build_type") or "").strip()
                iq_version = str(decoded.get("iq_version") or "").strip()
                label = version_name or version_code
                fw = f"V8 ({label})" if label and not label.upper().startswith("V8") else (label or "V8")
                return {
                    "protocol_generation": "v8",
                    "firmware": fw,
                    "version_name": version_name,
                    "version_code": version_code,
                    "build_type": build_type,
                    "iq_version": iq_version,
                }
        except Exception:
            pass
        try:
            probe = self._call("--probe", retries=1)
            selectors = probe.get("selectors") if isinstance(probe, dict) else None
            if isinstance(selectors, dict):
                unified = selectors.get("unified")
                if isinstance(unified, dict) and unified.get("get_supported"):
                    return {"protocol_generation": "v8", "firmware": "V8"}
                imu_cfg = selectors.get("imu_config")
                if isinstance(imu_cfg, dict) and imu_cfg.get("get_supported"):
                    return {"protocol_generation": "v7", "firmware": "V7"}
                return {"protocol_generation": "legacy", "firmware": "V6/更早"}
        except Exception:
            pass
        return {"protocol_generation": "", "firmware": ""}

