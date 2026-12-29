# Stouch Collector SDK 更新日志

## [v0.3.15] - 2026-12-24

- 支持独立 Ego 与一只或两只 UMI 夹爪进行软件同步，分别录制 6 路或 11 路数据。
- 在软件同步的双目帧索引中补齐 `left_exp_start_pts_us`，使三路 IMU 数据的导出格式与硬件同步一致。
- 修复双目相位接近半帧时触发编号反复切换导致的回放闪烁。
- `collector record` 新增 `--encoder-path`，可选择已探测到的录制编码器。
