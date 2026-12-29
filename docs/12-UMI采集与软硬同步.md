# UMI 采集与软硬件同步

更新：2026-11-23（整机命名）；本文保留 11-19 软件阶段记录；最新硬件与共享九路实现、真实验收结果见《13-UMI硬件触发与双夹爪》。原开发、运行环境为 Ubuntu 22.04 / Python 3.10；Windows 只同步源码和文档。

## 当前实现

一套 UMI 的内部双目由现有 `EgoYctc` 插件采集，DECXIN、两个视触觉相机和 ESP32 组成 `Umi` 插件。共同调用 `collector.sdk.record → run_session → EpisodeWriter`；没有独立录制器。新传输层 `LibuvcCapture` 只交付原始 MJPEG，不负责写盘。控制器只查询 `?`，不发送开合、复位、参数写入等执行命令。

| 流 | 内容 | 当前软件模式 |
|---|---|---|
| `ego/stereo` | 3200×1200 H.264，含左右目和原始 SEI | 30 Hz；曝光 1 ms，开流后设置 |
| `umi1/rgb` | DECXIN 原始 MJPEG，1280×960 | 自由运行 30 Hz；曝光 **5 ms** |
| `umi1/tactile_left` | 左视触觉原始 MJPEG，640×480 | 自由运行 30 Hz |
| `umi1/tactile_right` | 右视触觉原始 MJPEG，640×480 | 自由运行 30 Hz |
| `umi1/state` | ESP32 原始 STATE 文本与解析后的数值 | 查询 30 Hz（11-20 起），主机接收时间 |

整套 UMI 不分左右；`umi1`／`umi2` 仅为录制名称，硬件身份来自控制器序列号。`tactile_left/right` 是该单元内部两个视触觉通道，继续按 Flash 身份区分。新 profile 使用 `umi1_*`／`umi2_*`；旧 `umi_left_*`／`umi_right_*` 保留兼容，旧名称只作为别名，旧 `side` 不再赋予整机角色。软件阶段当时仅有一套单元，历史数据与测试记录中的旧流名不改写。共享硬件新配置已接入内部从双目共十一流，仅完成软件验证；原九流真机结果和验证范围见《13》。双目左右目仍保存为同一个原始 H.264 流的左右半幅，未重新编码拆文件。

## 采集入口

在 Ubuntu 项目中运行：

```bash
cd /desktop/stouch_collect_system/collector
.venv/bin/python examples/record_umi.py --profile profiles/umi1_software.json --seconds 10 --output captures/umi_session
```

这个脚本只解析参数、接 Ctrl+C，再调用 SDK。直接使用：

```python
from collector.sdk import record, Episode
manifest = record("profiles/umi1_software.json", "captures/umi_session", duration_s=10)
for frame in Episode("captures/umi_session").frames():
    rgb = frame.samples["umi1/rgb"]
    tactile = frame.samples["umi1/tactile_left"]
    # packet.payload 原始字节；packet.sync_ns 为最终软件时间估计。
```

CLI 与 GUI 选同一个 profile 也走同一套 Session。停止时自动生成 `sync/models.json`、各流时间线和 `sync/frames.jsonl`。原始 `host_ns`、`device_ts`、图像字节和序号保留；关联表中缺失或超容差的样本为 `None`。状态查询已于 11-20 改为 30 Hz；软件轮询独立于相机硬触发，仍按时间容差关联，不按两个流的保存索引一一配对。11-19 历史状态包数量来自当时 20 Hz 配置，保留原样。

## 软件与硬件模式分开

| 参数/入口 | 软件模式（当前使用） | 硬件模式（触发关联已验证，见《13》） |
|---|---|---|
| profile | `umi1_software.json` / `umi2_software.json` | `umi1_hardware.json` / `umi2_hardware.json` |
| `sync_mode` | `software` | `hardware` |
| DECXIN 触发设置 | `TRIGGER_NONE`，自由运行 30 Hz | `TRIGGER_HARDWARE`，120 Hz 模式等待约 30 Hz 外部沿 |
| RGB 对齐 | 驱动曝光开始 + 曝光半时长 + `rgb_offset_ms`，最近样本 | 依据驱动相对序号映射至 source trigger |
| RGB 起流静默检查 | 不要求静默 | 必须在双目起流前保持静默 |
| 视触觉 | 两路始终自由运行 | 两路仍无硬同步线，继续软件补偿 |

不会在收不到硬触发时自动改软件模式。硬件 profile 的 `first_rgb_trigger: 2` 来自旧三相机的经验规则，**软件阶段当时尚未验证**；此后已在单夹爪和共享源双夹爪核对，并增加 SOE 周期补计漏图，详见《13》。初次硬触发尝试 DECXIN 为 0 帧后，按用户要求先做软件模式，不再追加硬件线测试。

## 当前时间参数及验证边界

- 视触觉：依用户要求直接复用手套 RGB 数值，`sync_ns = host_ns − 115.718956 ms`。记录来源为 `user_requested_glove_RGB_reuse`；没有重新做视触觉真值标定。
- 双目：沿用手套 RGB 的 1 ms 曝光参考，换算至 V4L2 锚为减去 114.050264 ms，并用 SEI 设备时间拟合源时钟。当前 UMI 源相机 SN `0152312181647`，此绝对曝光延迟没有在这台相机独立标定；清单明确记录复用来源。
- DECXIN：驱动给 CLOCK_MONOTONIC 曝光开始时间戳；5 ms 曝光增加 2.5 ms，统一为曝光中点，再应用当前 `rgb_offset_ms=0`。早期屏幕读码给出的 **+5.259171 ms 是候选值**，独立起流不能复现，已撤出正式配置，保留 `calibrations/umi_screen_20261119.json` 记录。不能把它当已验证的固定偏移。
- 亮度：最初 DECXIN 固定 1 ms 导致室内欠曝；软件配置已改 5 ms，可通过 `rgb_exposure_us` 调整。

8 秒 SDK 数据 `umi_clock_marker_20261119`：双目 242 帧、RGB 298 帧、两路视触觉各 287 帧、状态 202 包（模块起流更早、停止更晚，数量不必相等）。所有数据连续，Session 完整结束；双目 242 对均读到相同屏幕标记。

**时间指标更正：原文的 P95 16.846 ms、最差 47.685 ms 是屏幕状态标签的生成时间差，被错误地称为曝光误差，现撤回这一解释。** 标签生成、Qt 绘制与显示器实际呈现不是同一个时刻；当前工具没有记录实际呈现时刻。它既不能据此断定真实曝光差为 47.685 ms，也不能据 SDK 时间差断定曝光误差已小于该数。

逐帧回查 242 对，全都选择了估计 `sync_ns` 时间轴上的全局最近帧。修复前估计时间间隔绝对 P95 17.885 ms、最大 18.011 ms。实际发现 DECXIN 用曝光开始、ego 用曝光中点的不一致，已修复固定 5 ms 曝光漏加的 2.5 ms；同段数据修复后绝对 P95 15.830 ms、最大 16.034 ms。**这些是估计时间轴上的采样配对间隔，不是已经测定的真实曝光误差。** 原最差标签对 ego#13/RGB#39 修复后仍存在，不能把中点修正说成 47.685 ms 的已证实根因。

该对双目状态号 312，所选 RGB 状态号 309；修复前估计间隔 −15.897 ms，下一 RGB#40 状态 313、估计间隔 +16.097 ms，原始选择符合最近原则。源帧 PTS 所有权检查排除了此段 H.264 解码重排错配；实际没有 B 帧。SDK 新增 `pairing_delta_ms` 和 `pairing_delta_basis`，明确统计的是估计时间。光学验证工具把状态标签差与估计配对间隔分开，真实曝光误差字段为 `null/unmeasured`。

额外短录用 RGB 25 fps / 双目 30 fps，以及 137 ms 稳定光学状态减少显示过渡影响。观测状态的先后关系只把 RGB 相对原始驱动时间偏移约束到 −11.514～+15.001 ms，区间仍太宽，不能压成高精度单值；未新增经验修正，正式配置恢复 30 fps。UMI 源绝对曝光延迟仍借用了旧 ego 参考，**真实曝光精度尚未完成独立验收**，不将 `software_sync.status=ready` 当作光学通过。

另一次 4 秒录制 `umi_software_final_20261119` 检出 RGB 驱动序号 41→43，SDK 如实标记 `failed`。未关闭序号检查、未补帧、未把该段算作通过。未完成 T6.1 十分钟、T6.2 双单元、T6.5 真实开合验证；本次不据短录推断长录稳定性。

## USB 与复现

Sonix 两只视触觉序列号都为 `0001`，必须按 USB 物理路径区分，不能使用重复的 by-id。当前端口为 hub 的 `2.3.3`、`2.3.4`，DECXIN 在 `2.3.2.2`，双目在 `2.3.1`。

直接内核 V4L2 同开两只 Sonix 时曾报 `ENOSPC`，这是 USB 等时带宽分配，不是磁盘不足。采用桌面现有夹爪 libuvc 中的 Sonix 800-byte payload / alt 3 修正；源码、许可证、原库和构建脚本放在 `vendor/libuvc/`，没有添加自动回退。传输层独立按 PCI + USB 端口识别，所以 libuvc 暂时移除 uvcvideo 节点时仍能再次采集。

屏幕工具 `tools/screen_clock.py` 显示毫秒时间和动态 ArUco 帧标识；`tools/check_screen_clock.py` 只读 SDK 已保存的数据。前期 Gray 码图案受文字重叠和畸变影响，已改为中央动态标记；最终有效核对使用此版本。检查结果见 `docs/test-records/2026-11-19-UMI软件采集.json`。

## 本次更正的文件

- `collector/core/sync.py`：共同时间轴统一曝光中点，验证驱动 SOE 语义；增加逐流估计配对间隔。
- `collector/devices/umi/device.py`：记录 RGB 曝光中点参数，支持软件帧率用于相位检查。
- `tools/check_screen_clock.py`：按解码帧 PTS 追溯原始包，分开标签与时间轴统计，不宣称真实曝光误差。
- 证据：`test-records/2026-11-19-UMI时间指标更正.json`；相关 13 项回归通过。
