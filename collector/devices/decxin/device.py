"""DECXIN wrist camera: a hardware-triggered follower of the ego camera.

Start-up order (the session drives it, see core/session.py):
  prepare(): open the SDK, select the camera by USB location, 1280x960 MJPEG,
             HARDWARE trigger mode and exposure, each with readback
  start():   VideoStart. In hardware trigger mode the camera stays silent until
             the ego camera starts pulsing; the session proves that silence.
  read():    one SDK frame -> one packet, MJPEG bytes untouched
  stop():    VideoStop, restore the trigger mode found in prepare(), release

The frames carry no trigger number. Which pulse a frame belongs to is decided
offline (pairing.py) from the driver sequence number relative to the first
buffer delivered after the sync source started (recorded in the manifest, bad
buffers included). Buffers the driver flags as bad before the
first good frame are counted and reported in the manifest; after the first good
frame they are fatal.
"""
from __future__ import annotations

import platform
import threading
from typing import Any

from ...core.device import Device, DeviceSpec, PAIR_INDEX, PAIR_NONE, StreamSpec, SYNC_HW, SYNC_NONE
from ...core.packet import CaptureError, Packet
from ...core.registry import register
from ...core.sync import TriggerCounter
from ...platforms.camera import decxin_capture
from . import nori

MAX_STARTUP_SKIPS = 5
MODE_NAMES = {nori.TRIGGER_NONE: "none", nori.TRIGGER_SOFTWARE: "software",
              nori.TRIGGER_HARDWARE: "hardware", nori.TRIGGER_COMMAND: "command"}


class Decxin(Device):
    def __init__(self, name: str, *, device: str, width: int = 1280, height: int = 960,
                 mode_fps: float = 120.0, nominal_hz: float = 30.0,
                 exposure_us: int | None = 5000, stream: str | None = None,
                 sdk_library: str | None = None, sysfs_root: str = "/sys",
                 sdk: Any = None, location: str | None = None, sync_mode: str = "hardware",
                 associate_triggers: bool = False, first_trigger: int | None = None,
                 backend: str = "auto"):
        if sync_mode not in ("software", "hardware"):
            raise ValueError("DECXIN sync_mode must be software or hardware")
        self.sync_mode = sync_mode
        self._backend_request = backend
        if associate_triggers and (sync_mode!='hardware' or exposure_us is None):
            raise ValueError('trigger association requires hardware mode and fixed exposure')
        self.associate_triggers,self.first_trigger=associate_triggers,first_trigger
        self._trigger_counter=None
        if exposure_us is not None and (type(exposure_us) is not int or not 1 <= exposure_us <= 1_000_000):
            raise ValueError("exposure_us must be 1..1000000 or null (automatic exposure)")
        self.name, self.device = name, device
        self.width, self.height, self.mode_fps = width, height, float(mode_fps)
        self.exposure_us = exposure_us
        self.stream = stream or f"{name}/image"
        self.sdk_library, self.sysfs_root = sdk_library, sysfs_root
        self._injected_sdk, self._location = sdk, location
        self.spec = DeviceSpec(
            type="decxin", standalone=(sync_mode == "software"), sync=SYNC_HW if sync_mode == "hardware" else SYNC_NONE, max_count=2,
            streams=(StreamSpec(self.stream, "mjpeg", nominal_hz=float(nominal_hz),
                                pairing=PAIR_INDEX if sync_mode == "hardware" else PAIR_NONE, device_clock="none",
                                silent_without_pulses=sync_mode == "hardware"),),
            notes={"pairing": "Linux V4L2/libuvc (FID/EOF/ERR seq): P = driver sequence (first_trigger = first_buffer.seq); Windows/sim: P = sequence - first_buffer.seq + 2"})
        if associate_triggers:
            self.spec.notes['software_clock']={'kind':'trigger','streams':[self.stream],
                'first_trigger':first_trigger if first_trigger is not None else 2,'nominal_hz':float(nominal_hz),
                'exposure_us':exposure_us,'parameter_source':'DECXIN_first_buffer_and_driver_pulse_periods'}
        self._lock = threading.RLock()
        self._sdk: Any = None
        self._hybrid: Any = None
        self._used_hybrid = False
        self._id: int | None = None
        self._uses_v4l2_sequence: bool | None = None
        self._initial_mode: int | None = None
        self._video_open = self._streaming = self._started = self._stopped = False
        self._halt = threading.Event()   # lets stop() get the lock from a busy reader
        self._good = 0
        self._skipped: list[dict[str, Any]] = []
        self._first_buffer: dict[str, int] | None = None
        self._first_good: dict[str, int] | None = None

    def prepare(self) -> dict[str, Any]:
        with self._lock:
            if self._sdk is not None or self._hybrid is not None:
                raise CaptureError(f"{self.name} already prepared")
            hybrid = decxin_capture(
                name=self.name, device=self.device, width=self.width, height=self.height,
                mode_fps=self.mode_fps, sync_mode=self.sync_mode, exposure_us=self.exposure_us,
                backend=self._backend_request, sdk_library=self.sdk_library,
                sysfs_root=self.sysfs_root, location=self._location, sdk=self._injected_sdk,
            )
            if hybrid is not None:
                report = hybrid.prepare()
                self._hybrid = hybrid
                self._used_hybrid = True
                self._uses_v4l2_sequence = bool(getattr(hybrid, "uses_v4l2_sequence", True))
                return report
            where = ({"location": self._location} if self._location
                     else nori.usb_location(self.device, self.sysfs_root))
            self._sdk = sdk = self._injected_sdk or nori.shared_session(self.sdk_library)
            self._uses_v4l2_sequence = bool(getattr(sdk, "uses_v4l2_sequence", True))
            info = sdk.find(where["location"])
            self._id = sdk_id = info["sdk_id"]
            wanted = (nori.MEDIA_MJPG, self.width, self.height)
            if not any(mode[:3] == wanted and abs(mode[3] - self.mode_fps) < 0.01
                       for mode in sdk.video_modes(sdk_id)):
                raise CaptureError(f"{self.name}: camera does not offer {self.width}x{self.height} "
                                   f"MJPEG at {self.mode_fps:g} fps")
            self._initial_mode = sdk.get_trigger_mode(sdk_id)
            sdk.video_init(sdk_id, self.width, self.height, self.mode_fps)
            self._video_open = True
            wanted_trigger = nori.TRIGGER_HARDWARE if self.sync_mode == "hardware" else nori.TRIGGER_NONE
            mode = sdk.set_trigger_mode(sdk_id, wanted_trigger)
            if mode != wanted_trigger:
                raise CaptureError(f"{self.name}: {self.sync_mode} trigger mode readback is {mode}")
            wanted_auto = nori.EXPOSURE_MANUAL if self.exposure_us is not None else nori.EXPOSURE_APERTURE_PRIORITY
            auto = sdk.set_exposure_auto(sdk_id, wanted_auto)
            if auto != wanted_auto:
                raise CaptureError(f"{self.name}: exposure mode readback is {auto}, wanted {wanted_auto}")
            shutter = None
            if self.exposure_us is not None:
                shutter = sdk.set_shutter_us(sdk_id, self.exposure_us)
                if shutter != self.exposure_us:
                    raise CaptureError(f"{self.name}: exposure readback {shutter} us, "
                                       f"requested {self.exposure_us} us")
            return {"camera": info, **where, "width": self.width, "height": self.height,
                    "mode_fps": self.mode_fps, "encoding": "mjpeg",
                    "initial_trigger_mode": MODE_NAMES.get(self._initial_mode, self._initial_mode),
                    "trigger_mode": MODE_NAMES[mode], "sync_mode": self.sync_mode, "exposure_auto_readback": auto,
                    "requested_exposure_us": self.exposure_us, "exposure_readback_us": shutter}

    def start(self) -> dict[str, Any]:
        with self._lock:
            if (self._sdk is None and self._hybrid is None) or self._started:
                raise CaptureError(f"prepare {self.name} before starting it")
            if self._hybrid is not None:
                report = self._hybrid.start()
                self._streaming = self._started = True
                return report
            self._sdk.video_start(self._id)
            self._streaming = self._started = True
            return {"video_start": True, "armed_for": "hardware trigger" if self.sync_mode == "hardware" else "free running"}

    def effective_first_trigger(self, first_buffer: dict[str, Any] | None = None) -> int:
        """Resolve hardware trigger number of the first delivered buffer.

        - Explicit ``first_trigger`` always wins.
        - Linux V4L2 (Nori SDK) and patched Linux/RV1126B ``libuvc``
          (``uses_v4l2_sequence=True``): sequence numbers frames from stream
          start across UVC_STREAM_ERR frames so ``first_buffer.seq == 2`` is P2
          and ``3`` is P3 (``P == seq``).
        - Windows (libusb sequence starts at 0), legacy non-P=seq backends
          (``uses_v4l2_sequence=False``), and injected test simulators: keep
          the fixed P2 anchor unless an explicit ``first_trigger`` was configured.
        """
        if self.first_trigger is not None:
            return int(self.first_trigger)
        fb = first_buffer if isinstance(first_buffer, dict) else self._first_buffer
        if isinstance(fb, dict) and type(fb.get("first_trigger")) is int:
            return fb["first_trigger"]
        if platform.system() == "Linux" and self._injected_sdk is None and self._uses_v4l2_sequence is not False:
            seq = fb.get("seq") if isinstance(fb, dict) else None
            if type(seq) is int and seq >= 1:
                return seq
        return 2

    def read(self, timeout: float) -> Packet:
        if self._halt.is_set():
            raise EOFError(f"{self.name} stopped")
        with self._lock:
            if self._stopped:
                raise EOFError(f"{self.name} stopped")
            if not self._started:
                raise TimeoutError(f"{self.name} not started")
            raw = (self._hybrid.read_frame(timeout) if self._hybrid is not None
                   else self._sdk.read_frame(self._id, timeout))
            if raw is None:
                raise TimeoutError(f"no {self.name} frame")
            if self._first_buffer is None:
                fb = {"seq": raw.sequence, "host_ns": raw.received_monotonic_ns,
                      "driver_ts_ns": raw.driver_timestamp_ns}
                fb["first_trigger"] = self.effective_first_trigger(fb)
                self._first_buffer = fb
            if raw.problem:
                if self._good:
                    raise CaptureError(f"{self.name}: {raw.problem} at driver sequence "
                                       f"{raw.sequence} after {self._good} good frames")
                self._skipped.append({"seq": raw.sequence, "flags": raw.flags,
                                      "problem": raw.problem, "host_ns": raw.received_monotonic_ns,
                                      "driver_ts_ns": raw.driver_timestamp_ns})
                if len(self._skipped) > MAX_STARTUP_SKIPS:
                    raise CaptureError(f"{self.name}: more than {MAX_STARTUP_SKIPS} bad buffers "
                                       "before the first good frame")
                raise TimeoutError("bad start-up buffer skipped")
            if (raw.width, raw.height) != (self.width, self.height):
                raise CaptureError(f"{self.name}: frame is {raw.width}x{raw.height}")
            self._good += 1
            if self._first_good is None:
                self._first_good = {"seq": raw.sequence, "host_ns": raw.received_monotonic_ns}
        derived={}
        if self.associate_triggers:
            if self._trigger_counter is None:
                self._trigger_counter=TriggerCounter(self._first_buffer,
                                                    self.effective_first_trigger(self._first_buffer),
                                                    self.spec.streams[0].nominal_hz)
            count=self._trigger_counter.update(raw.sequence,raw.driver_timestamp_ns)
            derived={'source_trigger_id':count['trigger_id'],'hardware_trigger_count':count}
            if count['hidden_missing']:
                derived['integrity_warnings']=[f'hardware trigger periods missing: {count["hidden_missing"]}']
        host_ns = (
            raw.driver_timestamp_ns
            if (raw.driver_timestamp_clock == "monotonic"
                and raw.driver_timestamp_ns > 0)
            else raw.received_monotonic_ns
        )
        return Packet(stream=self.stream, seq=raw.sequence, host_ns=host_ns,
                      payload=raw.payload, encoding="mjpeg", device_clock="none",
                      meta={"v4l2_flags": raw.flags, "driver_ts_ns": raw.driver_timestamp_ns,
                            "driver_ts_clock": raw.driver_timestamp_clock,
                            "driver_ts_source": raw.driver_timestamp_source,
                            "sdk_frame_time_us": raw.sdk_frame_time_us,**derived})

    def stop(self) -> dict[str, Any]:
        self._halt.set()
        with self._lock:
            self._stopped = True
            if self._hybrid is not None:
                hybrid, self._hybrid = self._hybrid, None
                self._streaming = self._video_open = False
                return hybrid.stop()
            report: dict[str, Any] = {"was_streaming": self._streaming}
            problems = []
            sdk, self._sdk = self._sdk, None
            if sdk is None:
                return report
            for flag, action, call in (
                    ("_streaming", "VideoStop", lambda: sdk.video_stop(self._id)),
                    ("_video_open", "restore trigger mode", self._restore_mode(sdk, report)),
                    ("_video_open", "DeviceVideoUnInit", lambda: sdk.video_uninit(self._id))):
                if getattr(self, flag):
                    try:
                        call()
                    except Exception as exc:
                        problems.append(f"{action}: {exc}")
            self._streaming = self._video_open = False
            if self._injected_sdk is None:
                try:
                    nori.release_session(sdk)
                except Exception as exc:
                    problems.append(f"release SDK: {exc}")
            if problems:
                raise CaptureError(f"{self.name}: " + "; ".join(problems))
            return report

    def _restore_mode(self, sdk: Any, report: dict[str, Any]):
        def call() -> None:
            if self._initial_mode is not None:
                mode = sdk.set_trigger_mode(self._id, self._initial_mode)
                report["trigger_mode"] = MODE_NAMES.get(mode, mode)
                if mode != self._initial_mode:
                    raise CaptureError(f"readback is {mode}")
        return call

    def startup_report(self) -> dict[str, Any]:
        return {"skipped_bad_buffers": len(self._skipped), "skipped": list(self._skipped),
                "first_buffer": self._first_buffer, "first_good_frame": self._first_good,
                "good_frames": self._good}

    def finalize_episode(self,root,reports):
        if not self.associate_triggers:return {}
        from ...core.recorder import load_manifest
        from .pairing import inspect_hardware
        manifest=load_manifest(root)
        source=next(name for name,row in manifest['streams'].items() if row['pairing']=='source')
        owner=manifest['streams'][source]['device']
        result=inspect_hardware(root,source,self.stream,first_buffer=self._first_buffer,
            first_trigger=self.effective_first_trigger(self._first_buffer),
            source_exposure_us=reports[owner]['prepare']['requested_exposure_us'])
        result['trigger_anchors']={self.name:self._first_buffer}
        return result


@register("decxin")
def _create(name: str, **options: Any) -> Device:
    return Decxin(name, **options)
