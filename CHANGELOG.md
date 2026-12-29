# Stouch Collector SDK 更新日志

## [v0.3.14] - 2026-12-23

- 新增跨平台编解码路径主动探测接口 `list_encode_paths()` 与 `list_preview_decode_paths()`（支持 RK3588 MPP/RGA、Linux V4L2 M2M、Cedar、RV1126B GStreamer MPP、NVENC/QSV/AMF/VAAPI/VideoToolbox、CUDA/D3D11VA 与 CPU 软编/软解），所有候选均经过 1 帧真实编解码实测，避免仅按编译名虚报。
- `ReferenceConfig` 新增 `encoder_path` 配置项（默认 `auto`），允许指定合法编解码器 ID 并严格拒绝自定义路径；硬件异常时自动回退 CPU 软编。
- 新增 `collector/media/hw_pipe.py` 与 RK3588 板级适配（`collector/platforms/board/models/rk3588`），支持零拷贝 MJPEG→NV12→H.264 硬件录制转码（`mjpeg_rkmpp + scale_rkrga + h264_rkmpp`）及低延迟 H.264 硬件预览解码（`h264_rkmpp + scale_rkrga`，独立输出管道隔离日志污染）。
