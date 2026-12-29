# Allwinner H618 CedarVE User-Space Runtime & Transcode Worker

This directory contains the self-contained user-space media runtime for the
Allwinner H618 (KickPi K2B, `aarch64`, Linux 5.4) board adapter
(`collector.platforms.board.models.h618`):

- `bsp/h618-aarch64/lib/`: 18 Allwinner CedarC shared libraries (including
  `libMemAdapter.so` and `libcedar_ion_compat.so` bridging CedarC onto the
  `/dev/cedar_heap` CMA allocator).
- `bin/aarch64/collector-cedar-transcode`: RVF1 zero-copy streaming hardware
  MJPEG decode (`libawmjpeg.so`) -> H.264 encode (`libvencoder.so`) worker.
- `native/`: C sources (`collector_cedar_transcode.c`, `hwjpeg_input.h`,
  `h264_colour.h`, `memadapter_dmaheap.c`, `ion_compat.c`).

Kernel-side assets (`cedar_heap.ko`, `/etc/modules-load.d/h618-codec.conf`,
`/etc/udev/rules.d/70-h618-codec.rules`) are deployed by `collector-board-service`
(`H618` branch) during board installation.
