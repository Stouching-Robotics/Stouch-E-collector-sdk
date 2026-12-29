"""Native H.264 DirectShow packets and the vendor's Windows KS controls.

No decode/re-encode or frame-rate conversion participates in recording. The
DirectShow PTS is retained in its own clock domain. Packet sequence is a local
receive counter; only camera SEI counters establish camera-frame continuity.
"""

from ..clock import host_time_ns
from dataclasses import dataclass
import sys
import time

from ...core.packet import CaptureError
from ...devices.ego_yctc.control import YctcControl


class WindowsYctcControl(YctcControl):
    def _call(self, *arguments, retries: int = 1):
        import json
        result = self.runner(
            [sys.executable, '-m', 'collector.platforms.windows.ks',
             '--sdk-script', str(self.sdk_script), '--device', self.device, *arguments],
            capture_output=True, text=True, encoding='utf-8', timeout=self.timeout_s,
            check=False, creationflags=0x08000000)  # CREATE_NO_WINDOW
        if result.returncode:
            raise CaptureError(f'YCTC Windows KS: {result.stderr or result.stdout}')
        response = json.loads(result.stdout)
        if response.get('ok') is not True:
            raise CaptureError(f'YCTC Windows KS rejected the operation: {response}')
        return response


@dataclass(frozen=True)
class RawDirectShowFrame:
    payload: bytes
    sequence: int
    received_monotonic_ns: int
    driver_timestamp_ns: int
    driver_timestamp_clock: str = 'directshow_reference'
    driver_timestamp_source: str = 'directshow_sample'
    flags: int = 0


class DirectShowH264Capture:
    backend = 'windows-directshow'
    pulse_gate = 'directshow_graph_run_stop'

    def __init__(self, device, width, height, fps=30, *, buffer_count=32):
        self.device, self.width, self.height, self.fps = device, width, height, fps
        self.buffer_count = buffer_count
        self.container = None
        self.timer = None
        self.sequence = 0

    def prepare(self):
        self.sequence=0
        # Opening DirectShow runs the graph. Defer it until source.start(),
        # after followers are ready and the stopped-camera controls have run.
        return {'backend': self.backend, 'device': self.device, 'width': self.width,
                'height': self.height, 'fps': self.fps, 'encoding': 'h264',
                'format_validation': 'on_start', 'sequence_origin': 'sdk_packet_counter',
                'camera_sequence': 'SEI gpio_trigger_index',
                'driver_clock': 'directshow_reference'}

    def start(self):
        import av
        self.container = av.open(
            'video=' + self.device, format='dshow',
            options={'video_size': f'{self.width}x{self.height}', 'framerate': str(self.fps),
                     'use_video_device_timestamps': '1', 'fflags': '+noparse+nofillin',
                     'probesize': '32', 'analyzeduration': '0',
                     'rtbufsize': str(self.buffer_count * 1024 * 1024)})
        video = self.container.streams.video[0]
        if (video.codec_context.name, video.width, video.height) != ('h264', self.width, self.height):
            self.close()
            raise CaptureError('DirectShow did not negotiate the requested native H.264 format')
        self.container.flags |= av.container.Flags.non_block.value

    def read(self, timeout_s=0.5):
        import av
        deadline = time.monotonic() + timeout_s
        while True:
            try:
                packet = next(self.container.demux(video=0))
            except av.error.BlockingIOError:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                if self.timer is None:
                    from .timer import PollTimer
                    self.timer = PollTimer()
                self.timer.wait(min(0.001, remaining))
                continue
            except StopIteration:
                raise CaptureError('DirectShow stream ended') from None
            received = host_time_ns()
            if not packet.size:
                raise CaptureError('DirectShow returned an empty/end-of-stream packet')
            if packet.pts is None:
                raise CaptureError('DirectShow sample has no source timestamp')
            stamp = packet.pts * packet.time_base.numerator * 1_000_000_000 // packet.time_base.denominator
            frame = RawDirectShowFrame(bytes(packet), self.sequence, received, stamp,
                                       flags=int(packet.is_corrupt))
            self.sequence += 1
            if packet.is_corrupt:
                raise CaptureError(f'DirectShow sample {frame.sequence} is corrupt')
            return frame

    def close(self):
        if self.container is not None:
            self.container.close()
            self.container = None
        if self.timer is not None:
            self.timer.close()
            self.timer = None
