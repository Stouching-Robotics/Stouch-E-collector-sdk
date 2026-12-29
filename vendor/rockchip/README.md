# RV1126B MPP board support

`native/` is ported from RV1126_hotfix_20261118/source/profiles/umi/native/workers/rv-gst-appsrc. The original main.cpp SHA-256 was cf47e031b77eab718afce75c2c81196f41054b864f2691ec9a77f8eb9244da29. SDK changes add capability probing, RGB input, raw RGB decode output, fragmented MP4, and delivered-AU counts. Original bounded NV12 queues, copied compressed output, startup lock, explicit PTS and EOS checks remain.

```sh
sh vendor/rockchip/build_worker.sh aarch64
# On the matching board (or use the included cross-built worker):
vendor/rockchip/bin/aarch64/collector-mpp-worker --probe
```

The worker uses dynamically loaded GStreamer C ABI, so cross-compiling requires no board GStreamer development headers. The included aarch64 MPP/RGA/GStreamer libraries are copied from the user's existing board dependency snapshot. Provenance and hashes are in `bsp/rv1126b-aarch64/bsp.json`; they are not universal Rockchip libraries. The SDK sets library/plugin paths only for its worker, verifies the board identity and file hashes, and never overwrites system libraries.

The board still needs matching kernel drivers and base GStreamer/GLib/libdrm libraries. RGB conversion and PNG baseline compression can use the CPU; video decoding/encoding uses the selected MPP elements. H.264 camera output is muxed without re-encoding. No board was connected during this change; cross-compilation and PC protocol tests are not hardware throughput validation.

For another SoC/ABI supply a separate BSP directory with its own compatible list and verified dependency hashes. Do not reuse these aarch64 libraries on an ARM32 board or change the board identity check to force acceptance.
