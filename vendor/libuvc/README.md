# UMI libuvc capture backend

Source: Ubuntu Desktop KSQ_Gripper_no_proc/camera_service/third_party/libuvc.
Includes the existing VID/PID-specific UVC COMMIT/alternate-setting correction:
Sonix 0c45:636f / 640x480 MJPEG 30 Hz defaults to alt 4 / payload 1600 with automatic fallback to alt 3 / payload 800 on USB bandwidth rejection (or LIBUVC_SONIX_ALT=3);
DECXIN 1bcf:2d4f / 1280x960 MJPEG 30/60/120 Hz uses alt 7 / payload 1280.
The full source with BSD license notices is retained in source.tar.gz.
Prebuilt libraries: libuvc.so & lib/x86_64/libuvc.so (Linux x86_64),
lib/aarch64/libuvc.so (RV1126B Linux aarch64); this is a raw capture transport,
not a recorder. Python SDK Session/Recorder own all persisted data.

2026-11-26 streaming & sequence fixes:
- Increased Linux LIBUVC_NUM_TRANSFER_BUFS from 8 to 16 and DECXIN ISO
  packets_per_transfer up to 64 (16 x 64 uframes = 128 ms ring buffer).
- Transient LIBUSB_TRANSFER_ERROR is retried (up to 64 consecutive errors)
  instead of permanently freeing transfer slots; if active_transfers reaches 0,
  uvc_stream_get_frame returns UVC_ERROR_IO immediately instead of timing out.
- _uvc_process_payload now tracks FID/EOF frame boundaries across UVC_STREAM_ERR
  frames and advances strmh->seq without publishing corrupt error frames, and
  _uvc_populate_frame exports 0-based frame->sequence (slot->seq - 1) matching
  Linux uvcvideo (startup garbage=0, P1=1, P2=2, P3=3) so DECXIN hardware-trigger
  sequence strictly satisfies P == seq.
- Replaced single holdbuf slot with an 8-frame zero-copy C FIFO ring buffer
  (LIBUVC_HOLD_QUEUE_LEN = 8, ~266 ms @ 30 Hz) with per-slot CLOCK_MONOTONIC
  capture_time_finished timestamps so temporary Python GIL stalls do not drop
  frames or distort USB end-of-frame arrival timestamps.
- Enabled best-effort SCHED_FIFO (priority 20) on the Linux libusb event thread
  (_uvc_handle_events) and an internal hardware-PTS -> CLOCK_MONOTONIC
  sliding-window lower-convex-hull synchronizer (with 32-bit PTS unwrap, 3 s
  warmup, +-0.2 ms/frame slew guard, and SCR tx-time subtraction) for validated
  Sonix 0c45:636f (15 MHz PTS + SCR ~31 ms tx subtraction) and DECXIN 1bcf:2d4f
  (48 MHz PTS + SCR ~9-13 ms tx subtraction), unifying all libuvc cameras onto
  the physical exposure-start CLOCK_MONOTONIC domain without changing uvc_frame_t
  ABI, frame-matching logic, or any persisted disk schema keys.

## Shared capture queue and DECXIN frame audit

Every stream uses a bounded 24-frame FIFO, including software-triggered and
tactile cameras. The extra 16 buffers per stream are sized by the negotiated
maximum frame size. Running out of memory fails the open instead of silently
shortening the queue. Overflow still causes a visible sequence gap.

The SDK enables the extra-frame check for hardware-triggered DECXIN MJPEG
1280×960 at 30 Hz with a 48 MHz clock. It checks PTS, SCR, sequence, FID and
image boundaries before clock interpolation. Confirmed extra images are
removed. The original ERR+EOF pair correction still counts the trailer once.
Ambiguous images and pending frames at close still fail validation.

After four stable intervals, a gap of 1–3 frames matching both camera clocks
can repeat the previous valid JPEG at equally spaced timestamps between the
two real frames. These copies restore cadence only. They contain no new
image data and are excluded from clock fitting and the raw USB trace.
No fill is attempted across a missing JPEG start marker, USB transfer/ISO
failure, or a longer gap. FIFO eviction remains visible.

Each stream permits one fill event per 10 seconds, up to 5 events and 15
frames in a rolling hour, and 20 events and 60 frames per recording. The
device_reports.<device>.frame_guard summary includes filled_frames,
filled_events, fill_rejected (eligible gaps refused by the limiter), and
max_fill_consec. The last 32 decisions include fill and fill_limit records.
For a fill, filled_seq_start is the first zero-based delivered sequence
number and missing_frames is the number of copies. An error_pair and its
fill are separate decisions. Do not use synthesized images as independent
measurements.

Set COLLECTOR_WRIST_DIAGNOSTICS=1 to capture bounded USB packet history and
80 ms stall snapshots. Raw capture is off by default, independently of the
frame audit. COLLECTOR_WRIST_DIAGNOSTICS_DIR selects a writable directory
(default /var/lib/collector_board_service/wrist_diagnostics). Incident data
can include video and must be handled like the original recordings. Allow
84 MiB for each wrist ring, up to another 84 MiB per wrist on stalls and
up to 48 MiB of Ego payload per window.

The source archive contains the stream implementation, frame_guard.h,
wrist_trace.h and stall_watch.h. Run build.sh natively on each architecture
and run the SDK tests/test_wrist_trace.py suite with libusb headers and cc.

## Linux release builds

From the SDK root, run `FOCAL_SYSROOTS=/absolute/path vendor/build_native.sh all`
to build both the library and the timestamping serial reader. The sysroots are
Ubuntu 20.04 amd64/root and arm64/root with libc development files, libusb
development files and x86_64 libjpeg. Use relative symlinks inside each sysroot.
Host tools include CMake, pkg-config, GCC with the matching cross compiler,
binutils and Python 3.10+. Each component also accepts `build.sh all` or an
individual architecture. A native build without a sysroot must pass the same
ABI checks before replacing the bundled binaries. The GLIBC ceiling is 2.17.
Run `python3 tools/check_elf.py vendor` and `pytest tests/test_native_compat.py`
to verify x86_64 dependencies, the duplicate library, both architectures'
guard exports and pthread dependencies, and a virtual serial port handshake.

On Linux x86_64 and aarch64 a missing or broken serial reader is an explicit
startup error. Set `COLLECTOR_SERIAL_READER=pyserial` only for manual debugging.
The debug backend does not provide C read-time timestamps.
