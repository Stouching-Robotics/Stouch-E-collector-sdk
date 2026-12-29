"""YCTC stereo camera: internal (reference or free-running) or external trigger.

Start-up order (the one validated on the PC three-camera rig):
  prepare(): read one initialization frame for an internal source, stop/close it,
             then EXTERNAL -> exposure -> allocate fresh buffers -> INTERNAL
  start():   wait until ``settle_s`` has passed since INTERNAL, then STREAMON
             (frames and sync pulses begin)
  stop():    STREAMOFF, then EXTERNAL

The firmware ignores OUTPUT_MODE writes while streaming, so modes are only
changed with the stream stopped.

Exposure: some cameras accept an exposure write while stopped and keep it; others
(same model, same USB serial and version number) ignore it while stopped and
fall back to their default at every stream start. With ``exposure_when="auto"``
the write is tried while stopped and, if the readback disagrees, repeated right
after STREAMON. Either way a control readback is not proof: the exposure the
sensor really used is in every frame's SEI, and the first trigger number at
which it reached the requested value is reported in the manifest.

Each H.264 access unit is stored byte-exact. The trigger number and exposure
start come from the camera's SEI and are only used when their valid bits are
set. Buffers the kernel flags as bad before the first good frame are counted
and reported in the manifest; after the first good frame they are fatal.
"""
from __future__ import annotations

from ...platforms.clock import host_time_ns

from pathlib import Path
import threading
import time
from typing import Any

from ...core.device import (Device, DeviceSpec, PAIR_NONE, PAIR_SOURCE, PAIR_TRIGGER,
                            StreamSpec, SYNC_NONE, SYNC_SOURCE, SYNC_HW)
from ...core.packet import CaptureError, Packet
from ...core.registry import register
from ...core.exposure import DEFAULT_MAX_EXPOSURE_US,exposure_accepted
from .sei import (SENSOR_FLAG_EXPOSURE_START_PTS_VALID, SENSOR_FLAG_EXPOSURE_TIME_VALID,
                  SENSOR_FLAG_GPIO_TRIGGER_INDEX_VALID, normalize_imu_config, parse_annex_b)
from ...platforms.camera import ego_capture, ego_control

MAX_STARTUP_SKIPS = 30
EXPOSURE_WHEN = ("auto", "stopped", "streaming")
DEFAULT_XU_TOOL = Path(__file__).resolve().parents[3] / "vendor" / "yctc" / "zxcz_uvc_xu_protocol.py"


class EgoYctc(Device):
    def __init__(self, name: str = "ego", *, device: str = "/dev/video0",
                 width: int = 3200, height: int = 1200, fps: int = 30,
                 exposure_us: int | None = 1000, buffer_count: int = 32,
                 stream: str | None = None, require_first_trigger: int | None = None,
                 settle_s: float = 1.3, exposure_when: str = "auto",
                 xu_tool: str | Path | None = None,
                 control: Any = None, capture: Any = None,
                 trigger_mode: str = 'internal', require_calibration: bool = False,
                 expected_serial: str | None = None,
                 max_exposure_us: int = DEFAULT_MAX_EXPOSURE_US,
                 warmup: bool = True, warmup_timeout_s: float = 5.0,
                 umi_owner: str | None = None, as_source: bool | None = None):
        if trigger_mode not in ('internal','external'):
            raise ValueError('YCTC trigger_mode must be internal or external')
        internal = trigger_mode == 'internal'
        if as_source is None:
            as_source = internal
        if type(as_source) is not bool or (as_source and not internal):
            raise ValueError('only an internally triggered YCTC can be a sync source')
        if as_source:
            sync, pairing = SYNC_SOURCE, PAIR_SOURCE
        elif internal:
            sync, pairing = SYNC_NONE, PAIR_NONE
        else:
            sync, pairing = SYNC_HW, PAIR_TRIGGER
        if exposure_us is not None and not 250 <= exposure_us <= 10000:
            raise ValueError("YCTC exposure range is 250..10000 us")
        if not 0 <= settle_s <= 10:
            raise ValueError("settle_s must be 0..10 seconds")
        if exposure_when not in EXPOSURE_WHEN:
            raise ValueError(f"exposure_when must be one of {EXPOSURE_WHEN}")
        self.name = name
        if type(warmup) is not bool or isinstance(warmup_timeout_s,bool) or not 0<warmup_timeout_s<=30:
            raise ValueError('warmup must be boolean; warmup_timeout_s must be within (0,30]')
        self.warmup,self.warmup_timeout_s=warmup,warmup_timeout_s
        self._warmup_report={'enabled':warmup,'status':
            'pending' if warmup and trigger_mode=='internal' else
            'skipped_external_follower' if trigger_mode=='external' else 'disabled'}
        if not exposure_accepted(max_exposure_us,10000):
            raise ValueError('max_exposure_us must be positive and at most 10000 us')
        self.max_exposure_us=max_exposure_us
        self.device = device
        self.trigger_mode = trigger_mode
        self.require_calibration = require_calibration
        self.expected_serial = expected_serial
        self.calibration = None
        self.exposure_when = exposure_when
        self._exposure_deferred = False
        self._exposure: dict[str, Any] = {"requested_us": exposure_us, "first_us": None,
                                          "reached_at_trigger": None, "reached_at_seq": None,
                                          "frames_before_reached": 0,
                                          "frames_off_after_reached": 0, "last_us": None,
                                          'max_allowed_us':max_exposure_us,
                                          'acceptance_policy':'positive actual exposure <= max_allowed_us'}
        self.settle_s = settle_s
        self._internal_at = 0.0
        if stream is None:
            # The reference gripper is gripper1 regardless of its SDK alias.
            stream = "gripper1/stereo" if umi_owner is not None else "ego/stereo"
        self.stream = stream
        self.exposure_us = exposure_us
        self.control = control or ego_control(device, xu_tool or DEFAULT_XU_TOOL)
        self.capture = capture or ego_capture(device, width, height, fps, buffer_count)
        self.spec = DeviceSpec(
            type="ego_yctc", standalone=internal, sync=sync,
            max_count=1 if as_source else 2,
            require_first_trigger=require_first_trigger if as_source else None,
            streams=(StreamSpec(stream, "h264", nominal_hz=float(fps),
                                pairing=pairing,
                                silent_without_pulses=trigger_mode=='external', device_clock="yctc_pts_us"),),
            notes={**({'umi_owner': umi_owner} if umi_owner is not None else {}),
                   'capture_resources':[device],"software_clock": {"kind": "exposure" if trigger_mode=='internal' else 'trigger',
                    'trigger_field':'trigger_id', "exposure_meta": "left_exposure_us",
                    'parameter_source':'YCTC_SEI_exposure' if internal else 'YCTC_SEI_GPIO_trigger_counter'}})
        self._lock = threading.RLock()
        self._prepared = self._started = self._stopped = False
        self._capture_open = self._mode_touched = False
        self._good_frames = 0
        self._skipped: list[dict[str, int]] = []
        self._first: dict[str, Any] | None = None
        self.imu_config: dict[str, Any] | None = None
        self._imu_config_probed_streaming = False

    def _probe_imu_config(self) -> dict[str, Any] | None:
        """Query active IMU FSR from the camera while streaming (non-fatal on old firmware)."""
        if self.imu_config is not None:
            return self.imu_config
        getter = getattr(self.control, "get_imu_config", None)
        if getter is None:
            return None
        try:
            raw = getter()
        except Exception:
            return None
        normalized = normalize_imu_config(raw)
        if normalized is not None:
            self.imu_config = normalized
        return self.imu_config

    def prepare(self) -> dict[str, Any]:
        with self._lock:
            if self._prepared:
                raise CaptureError("ego already prepared")
            self._mode_touched = True
            initial = self.control.set_output_mode("external")
            identity = None
            calibration_error = None
            if hasattr(self.control, 'read_calibration'):
                try:
                    self.calibration = self.control.read_calibration()
                    identity = {**self.calibration.descriptor, **self.calibration.identity}
                    if self.expected_serial and identity['serial']!=self.expected_serial:
                        raise CaptureError(f'{self.name}: stereo calibration identity changed since selection')
                except Exception as exc:
                    calibration_error = str(exc).strip()[:300]
                    if self.require_calibration or self.expected_serial:
                        raise CaptureError(f'{self.name}: calibration read failed: {calibration_error}') from exc
            elif self.require_calibration or self.expected_serial:
                raise CaptureError(f'{self.name}: control backend cannot read full calibration')
            if identity is None and hasattr(self.control, "calib_info"):
                try:
                    identity = self.control.calib_info()
                except Exception as exc:          # identification only; never blocks capture
                    identity = {"error": str(exc).strip()[:200]}
            fw_compat = None
            if hasattr(self.control, "get_firmware_info"):
                try:
                    fw_info = self.control.get_firmware_info()
                except Exception:
                    fw_info = None
                if isinstance(fw_info, dict) and (fw_info.get("protocol_generation") or fw_info.get("firmware")):
                    from ...core.compatibility import STATUS_UNSUPPORTED, evaluate_ego_compatibility
                    fw_compat = evaluate_ego_compatibility(fw_info)
                    if isinstance(identity, dict):
                        identity = {**identity, **{k: v for k, v in fw_info.items() if v}, "compatibility": fw_compat}
                    if fw_compat["status"] == STATUS_UNSUPPORTED:
                        raise CaptureError(f"{self.name}: {fw_compat['reason']}")
            exposure, exposure_error = None, None
            if self.exposure_us is not None and self.exposure_when != "streaming":
                try:
                    exposure = self.control.set_fixed_exposure_us(self.exposure_us)
                except Exception as exc:
                    if self.exposure_when == "stopped":
                        raise
                    exposure_error = str(exc).strip()[:300]
            self._exposure_deferred = (self.exposure_us is not None and exposure is None)
            if self.warmup and self.trigger_mode=='internal':
                self._warmup_once()
            self._capture_open = True
            capture = self.capture.prepare()
            mode = self.control.set_output_mode("internal") if self.trigger_mode=='internal' else initial
            self._internal_at = time.monotonic()
            self._prepared = True
            return {"initial_output_mode": initial, "output_mode": mode,
                    "requested_exposure_us": self.exposure_us,
                    'max_exposure_us':self.max_exposure_us,
                    "exposure_readback": exposure,
                    "exposure_set_while_stopped": (None if self.exposure_us is None
                                                   else not self._exposure_deferred),
                    "exposure_error_while_stopped": exposure_error,
                    "camera_identity": identity, "capture": capture,
                    'trigger_mode':self.trigger_mode,'calibration_error':calibration_error,
                    'warmup':dict(self._warmup_report),
                    'imu_config': dict(self.imu_config) if self.imu_config else None,
                    "pulse_gate": getattr(self.capture, "pulse_gate", "v4l2_streamon_off")}

    def _warmup_once(self):
        """Finish a separate source burst before Session prepares any followers."""
        report=self._warmup_report
        report.update(status='running',started_monotonic_ns=host_time_ns(),
                      frames_delivered_to_recording=0,skipped_buffers=0)
        failure=None;cleanup=[]
        try:
            self._capture_open=True
            self.capture.prepare()
            self.control.set_output_mode('internal')
            if self.settle_s:time.sleep(self.settle_s)
            self.capture.start()
            if self._exposure_deferred:
                report['exposure_readback']=self.control.set_fixed_exposure_us(self.exposure_us)
            deadline=time.monotonic()+self.warmup_timeout_s
            while time.monotonic()<deadline:
                raw=self.capture.read(min(.2,max(0,deadline-time.monotonic())))
                if raw is None:continue
                records=parse_annex_b(raw.payload) if raw.payload else []
                valid=(len(records)==1 and
                       records[0].left_valid_flags&SENSOR_FLAG_GPIO_TRIGGER_INDEX_VALID and
                       records[0].right_valid_flags&SENSOR_FLAG_GPIO_TRIGGER_INDEX_VALID and
                       records[0].left_gpio_trigger_index>0 and
                       records[0].left_gpio_trigger_index==records[0].right_gpio_trigger_index)
                if valid:
                    imu_cfg = self._probe_imu_config()
                    if imu_cfg is not None:
                        report['imu_config'] = dict(imu_cfg)
                    report.update(first_frame={'seq':raw.sequence,
                        'left_trigger':records[0].left_gpio_trigger_index,
                        'right_trigger':records[0].right_gpio_trigger_index,
                        'host_ns':raw.received_monotonic_ns,'bytes':len(raw.payload)},
                        status='complete')
                    break
                report['skipped_buffers']+=1
                if report['skipped_buffers']>MAX_STARTUP_SKIPS:
                    raise CaptureError('too many invalid YCTC initialization buffers')
            else:raise CaptureError(f'no valid initialization frame within {self.warmup_timeout_s:g}s')
        except BaseException as exc:
            failure=exc;report.update(status='failed',error=str(exc))
        finally:
            if self._capture_open:
                try:self.capture.close();self._capture_open=False
                except Exception as exc:cleanup.append(f'close initialization stream: {exc}')
            time.sleep(0.25)
            try:report['stopped_output_mode']=self.control.set_output_mode('external')
            except Exception as exc:cleanup.append(f'restore EXTERNAL after initialization: {exc}')
            report['finished_monotonic_ns']=host_time_ns()
        if cleanup:
            report.update(status='failed',cleanup_errors=cleanup)
            raise CaptureError('; '.join(cleanup)) from failure
        if failure is not None:raise failure

    def start(self) -> dict[str, Any]:
        with self._lock:
            if not self._prepared or self._started:
                raise CaptureError("prepare ego before starting it")
            # Let the mode switch settle with the stream stopped before
            # STREAMON (the PC three-camera rig waited >= 1.3 s here; the board
            # switched and started back to back and lost its first frames).
            remaining = self._internal_at + self.settle_s - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            settled = time.monotonic() - self._internal_at
            before = host_time_ns()
            self.capture.start()
            self._started = True
            after = host_time_ns()
            report = {"streamon_before_ns": before, "streamon_after_ns": after,
                      "settle_s_requested": self.settle_s, "settle_s_actual": settled}
            if self._exposure_deferred:
                # This camera ignores exposure writes while stopped: write it now.
                # Frames keep queueing in the kernel buffers meanwhile.
                try:
                    report["exposure_readback_after_streamon"] = \
                        self.control.set_fixed_exposure_us(self.exposure_us)
                except Exception as exc:
                    raise CaptureError(f"exposure {self.exposure_us} us could not be set while "
                                       f"stopped nor while streaming: {str(exc).strip()[:200]}")
                report["exposure_set_after_streamon_ns"] = host_time_ns()
            if self.imu_config is None:
                self._probe_imu_config()
            if self.imu_config is not None:
                report["imu_config"] = dict(self.imu_config)
            return report

    def read(self, timeout: float) -> Packet:
        with self._lock:
            if self._stopped:
                raise EOFError("ego stopped")
            if not self._started:
                raise TimeoutError("ego not started")
            raw = self.capture.read(timeout)
            if raw is None:
                raise TimeoutError("no ego frame")
            if not raw.payload:
                if self._good_frames:
                    raise CaptureError(
                        f"bad V4L2 buffer at driver sequence {raw.sequence} "
                        f"(flags=0x{raw.flags:x}) after {self._good_frames} good frames")
                self._skipped.append({"seq": raw.sequence, "flags": raw.flags})
                if len(self._skipped) > MAX_STARTUP_SKIPS:
                    raise CaptureError(
                        f"more than {MAX_STARTUP_SKIPS} bad buffers before the first good frame")
                raise TimeoutError("bad start-up buffer skipped")
            self._good_frames += 1
        return self._packet(raw)

    def _packet(self, raw) -> Packet:
        records = parse_annex_b(raw.payload, parse_samples=False)
        meta: dict[str, Any] = {
            "driver_ts_ns": raw.driver_timestamp_ns,
            "driver_ts_clock": raw.driver_timestamp_clock,
            "driver_ts_source": raw.driver_timestamp_source,
            "sei_records": len(records),
        }
        if getattr(self.capture, "backend", "v4l2") == "v4l2":
            meta["v4l2_flags"] = raw.flags
        else:
            meta.update(capture_backend=self.capture.backend, sample_flags=raw.flags,
                        sequence_origin="sdk_packet_counter")
        trigger = exposure_start = None
        warnings = []
        if len(records) == 1:
            sei = records[0]
            left_ok = bool(sei.left_valid_flags & SENSOR_FLAG_GPIO_TRIGGER_INDEX_VALID)
            right_ok = bool(sei.right_valid_flags & SENSOR_FLAG_GPIO_TRIGGER_INDEX_VALID)
            meta.update({
                "sei_seq": sei.user_data_seq,
                "left_flags": sei.left_valid_flags, "right_flags": sei.right_valid_flags,
                "left_trigger": sei.left_gpio_trigger_index if left_ok else None,
                "right_trigger": sei.right_gpio_trigger_index if right_ok else None,
                "imu_samples": sei.imu_sample_count,
            })
            if sei.left_valid_flags & SENSOR_FLAG_EXPOSURE_TIME_VALID:
                meta["left_exposure_us"] = sei.left_exposure_time_us
            if sei.right_valid_flags & SENSOR_FLAG_EXPOSURE_TIME_VALID:
                meta["right_exposure_us"] = sei.right_exposure_time_us
            if sei.right_valid_flags & SENSOR_FLAG_EXPOSURE_START_PTS_VALID:
                meta["right_exposure_start_us"] = sei.right_exposure_start_pts_us
            if left_ok:
                trigger = sei.left_gpio_trigger_index
            else:
                warnings.append("left trigger counter not valid")
            if left_ok and right_ok and sei.left_gpio_trigger_index != sei.right_gpio_trigger_index:
                warnings.append("left/right trigger counters differ")
            if sei.left_valid_flags & SENSOR_FLAG_EXPOSURE_START_PTS_VALID:
                exposure_start = sei.left_exposure_start_pts_us
            if self.imu_config is None and not self._imu_config_probed_streaming and sei.imu_sample_count > 0:
                self._imu_config_probed_streaming = True
                self._probe_imu_config()
        else:
            warnings.append(f"expected one SEI record per buffer, got {len(records)}")
        if self.imu_config is not None:
            meta["imu_config"] = dict(self.imu_config)
        if warnings:
            meta["integrity_warnings"] = warnings
        if self.trigger_mode=='external':
            meta['source_trigger_id'] = trigger
            if not meta.get('right_flags',0) & SENSOR_FLAG_GPIO_TRIGGER_INDEX_VALID:
                meta.setdefault('integrity_warnings',[]).append('right trigger counter not valid')
        measured = meta.get("left_exposure_us")
        if measured is not None:
            state = self._exposure
            if state["first_us"] is None:
                state["first_us"] = measured
            state["last_us"] = measured
            close = exposure_accepted(measured,self.max_exposure_us)
            if state["reached_at_seq"] is None:
                if close:
                    state["reached_at_trigger"], state["reached_at_seq"] = trigger, raw.sequence
                else:
                    state["frames_before_reached"] += 1
            elif not close:
                state["frames_off_after_reached"] += 1
        if self._first is None:
            self._first = {"seq": raw.sequence, "trigger_id": trigger,
                           "host_ns": raw.received_monotonic_ns}
        return Packet(stream=self.stream, seq=raw.sequence,
                      host_ns=raw.received_monotonic_ns, payload=raw.payload,
                      encoding="h264", device_ts=exposure_start,
                      device_clock="yctc_pts_us", trigger_id=trigger, meta=meta)

    def stop(self) -> dict[str, Any]:
        with self._lock:
            self._stopped = True
            report: dict[str, Any] = {"was_streaming": self._started, "tail_may_be_discarded": True}
            problems = []
            if self._capture_open:
                try:
                    self.capture.close()
                    self._capture_open = False
                except Exception as exc:
                    problems.append(f"close: {exc}")
            if self._mode_touched:
                try:
                    report["output_mode"] = self.control.set_output_mode("external")
                    self._mode_touched = False
                except Exception as exc:
                    problems.append(f"restore EXTERNAL: {exc}")
            self._started = False
            if problems:
                raise CaptureError("; ".join(problems))
            return report

    def startup_report(self) -> dict[str, Any]:
        return {"skipped_bad_buffers": len(self._skipped), "skipped": list(self._skipped),
                "first_good_frame": self._first, "good_frames": self._good_frames,
                "exposure": dict(self._exposure), 'trigger_mode':self.trigger_mode,
                'warmup':dict(self._warmup_report),
                'imu_config': dict(self.imu_config) if self.imu_config else None}

    def calibration_assets(self):
        return self.calibration.assets() if self.calibration is not None else ()


@register("ego_yctc")
def _create(name: str, **options: Any) -> Device:
    return EgoYctc(name, **options)
