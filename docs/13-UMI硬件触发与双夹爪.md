# UMI 硬件触发与双夹爪

更新：2026-11-23（整机命名）；下述硬件验收为 11-19／11-20 的原记录。原开发、采集、检查均在 Ubuntu 的 `/desktop/stouch_collect_system/collector`；Windows 同步源码、记录并转存一份大型数据文件。历史记录中的“左／右单元”仅指当时的 `umi_left`／`umi_right` 别名，整套 UMI 没有左右属性，历史数据与统计不改写。

## 1. 拓扑与绑定

一台独立 Ego 给两个夹爪提供相同触发信号。新配置共同 Session 中包含 1 个 EgoYctc 同步源和 2 个 Umi 复合模块，共十一流：外部 Ego H.264、每套内部双目 H.264、DECXIN MJPEG、两路视触觉 MJPEG、ESP32 STATE。11-19／11-20 真机记录是此前九流，不能作为新增内部双目的验收记录。

| 逻辑设备 | USB 物理位置/串口 |
|---|---|
| 共享双目源 | `1-2.2` |
| `umi1` 内部从双目 | `1-2.3.1` |
| `umi1` RGB | `1-2.3.2.2` |
| `umi1` 两视触觉 | `1-2.3.3`、`1-2.3.4` |
| `umi1` 控制器 | `68:EE:8F:C6:0D:B4` |
| `umi2` 内部从双目 | `1-5.2.1` |
| `umi2` RGB | `1-5.2.2.2` |
| `umi2` 两视触觉 | `1-5.2.3`、`1-5.2.4` |
| `umi2` 控制器 | `68:EE:8F:C6:0D:A0` |

`umi1`／`umi2` 是这份静态 profile 明确绑定的录制名称，不代表左右，硬件身份按控制器序列号区分；发现 API 的默认编号另按所选硬件 ID 排序生成，需要保留此处名称时显式传 `names`。单元内部 `tactile_left/right` 是两个视触觉通道。共享硬件采集时两个内部双目只接收外部 Ego 脉冲，prepare／start 都保持 external，不自行发脉冲。表内是历史绑定路径模板，换电脑须先发现并核对实际设备，不能把路径存在等同于接线已验证。

三台双目的 USB 序列号都为 `0152312181647`，两台 DECXIN 也同为 `01.00.00`。全部相机必须使用 `/dev/v4l/by-path/`，不能用同名 by-id 选择。两台 DECXIN 通过厂商 SDK 的 USB location 分别选择，进程中共用一个 Nori 会话。

## 2. 正式采集与读取

双夹爪共享源：

```bash
cd /desktop/stouch_collect_system/collector
.venv/bin/python examples/record_umi.py --profile profiles/ego_two_umis_hardware.json --seconds 180 --output captures/two_umis
```

单夹爪：`profiles/umi1_hardware.json`，其双目源在 `1-2.3.1`。第二套使用 `profiles/umi2_hardware.json`，其独立源配置已绑定实际端口，但原硬件阶段尚未单测。软件模式仍用 `*_software.json`，不会自动切换模式。旧 `umi_left_*`／`umi_right_*` profile 保留旧名兼容；新共享 profile 的流名前缀为 `umi1`／`umi2`，读取新录制应使用下例。

例程只调用 `collector.sdk.record`，复用原有 Session、Recorder、CLI/GUI 后台、原始 episode 格式。没有独立录制器，也没有绕开 SDK 录制后再合并文件。

新 `ego_two_umis_hardware.json` 录十一流；`ego_two_umis_hardware_legacy9.json` 保留原九流设备名和流集合，用于旧数据重建。单套内置源 profile 仍为五流，内部双目只打开一次。

```python
from collector.sdk import record, Episode
m = record("profiles/ego_two_umis_hardware.json", "captures/two_umis", duration_s=180)
for frame in Episode("captures/two_umis").frames():
    p = frame.camera.trigger_id
    rgb1 = frame.samples["umi1/rgb"]
    rgb2 = frame.samples["umi2/rgb"]
    if rgb1 is not None:
        assert rgb1.trigger_id == p
    if rgb2 is not None:
        assert rgb2.trigger_id == p
    for stream in ("umi1/stereo", "umi2/stereo"):
        stereo = frame.samples[stream]
        if stereo is not None:
            assert stereo.trigger_id == p
```

硬件 RGB 根据重建的源触发编号精确关联；缺图处为 `None`。两路视触觉和控制器按估计时间轴关联。原始 host/device 时间、图像和驱动序号保留，最终关联存 `sync/`，原始索引不改。

内部从双目直接使用原始 SEI GPIO 触发编号，不套用 RGB 的首 P2 推算；左右目编号应有效且一致。Session 先让从相机等待并检查静默，再启动 Ego；停 Ego 后等待从设备排空。缺帧位置保留空配对，后续编号不平移。曝光中点差使用各相机本帧 SEI 的实际曝光；三台相机的 PTS 分属各自设备时钟，原值保留。共同脉冲的编号语义仍须真机核对，自动测试不代表物理同步精度。

三台双目标定在起流前读取并归档：源为 `calib/ego/calibration.bin|json`，从相机为 `calib/umi1/stereo/` 和 `calib/umi2/stereo/`，设备提供 V2 时各增加原始 calibration.yaml。V1 仅保留设备实际提供的参数，不补造相机—IMU 外参。标定读取失败或序列号与选定绑定不符时停止启动。只读读取 API、触觉参数和离线读回见《14》第 4 节。

**新十一流尚未完成真机验收。** 已用模拟同源脉冲和原始 SEI 验证十一流录制、起停顺序、缺帧留空、动态曝光中点、完整标定归档与读回。下面各节的真实帧数和光学结论全部属于历史九流，保持原样。

## 3. 冷启动、漏图及编号重建

单元双目本轮初次起流首图为 P4，后续重开为 P1，与用户说明一致；独立共享双目初次起流实测 P5。统一使用每帧 SEI 的实际 P，不把保存索引当触发编号，也不统一减去首图编号。

本次核对首个 DECXIN 缓冲区对应 P2。单夹爪 181/181 对可读画面为同一光学状态；若起点改为 P1 或 P3，都只剩 67/181 对一致。共享双目下，左右各 182/182 对为同一光学状态。

仅用 `P = sequence - first_sequence + 2` 不足以处理所有漏图。单夹爪 10 分钟发现：

- P10434：驱动序号 10433→10435，明确丢一帧。
- P16225：相机漏出图，但 UVC 驱动序号仍连续。后续原先按序号计算的 1779 帧编号都少 1；原始画面核对证实需要后一触发编号，不能当作纯传输时间抖动。

SDK 增加 `TriggerCounter`，从实际首缓冲区 P2 起步，同时核对驱动序号增量和 SOE 时间经过的触发周期。已知序号跳号与没有跳号的漏图都保留缺失触发位置，后续计数正确推进。在线采集与离线同步使用同一实现；检测到隐藏漏图会记录完整性告警，episode 仍判失败。不会把邻帧借给缺失触发。

SDK 读取的 `Packet.trigger_id`、`meta.source_trigger_id` 为最终重建编号；原始索引保持原样。旧记录中先前算错的值保留为 `meta.capture_source_trigger_id`，用于追溯。重建依赖当前已验证的 30 Hz 触发与单调 SOE 时间契约；若时钟进度与序号相矛盾，会报告数据故障。

## 4. 启动帧与时间含义

启动实际曝光尚未进入标定范围的双目图像继续保留硬件关联。此时 `sync_ns` 可以为 `None`，RGB 仍能按同一 P 找到对应图；自由运行流没有有效时间时不强行配对。

DECXIN 固定 5 ms 曝光以保持亮度，双目请求 1 ms、实际曝光来自 SEI。硬件同步时间估计保留两者曝光中点之差，例如 `(5000 - 1046)/2 = 1977 μs`。这是积分区间中点的差，不是实测硬件残余偏差。

`pairing_methods` 按流记录 `trigger_id` 或 `nearest_estimated_timestamp`。`pairing_delta_ms` 仅是估计时间轴差；不能把共同触发强制关联后的 0 或约 2 ms 报为光学精度。屏幕状态相同也不能证明微秒精度。原《12》的标签时间差与曝光误差混淆已撤回。

四路视触觉继续依用户要求减去 115.718956 ms，并标记来源 `user_requested_glove_RGB_reuse`，不重新做 RGB 真值测试。

## 5. 本轮检查

| 检查 | 结果 |
|---|---|
| 单夹爪冷启动 6 秒 | 182 双目 / 187 RGB；P4 起；182 个硬件关联全部保留，其中 5 个启动图时间未标定；光学 181/181 一致 |
| 单夹爪新版 SDK 热启动 5 秒 | 152 双目 / 154 RGB；P1 合理无 RGB，151 对硬件关联；校验通过 |
| T6.1 单夹爪 600 秒 | 完整录完但未通过：P10434、P16225 缺 RGB；另有源曝光偏离设定值。SDK 已重建编号，两个缺口及 P1 留空，其余 17998 对关联恢复 |
| 共享同步九路 6 秒 | 182 双目、左右各 188 RGB；左右各 182/182 光学同状态；前置静默和结束排空均通过 |
| T6.2 共享同步 180 秒 | 九路无序号/周期缺口；源 5401 帧、左右 RGB 各 5403 帧，P2–P5401 左右各 5400 对精确关联。通用检查因固定曝光稳定性未通过，见下文 |
| 故障回归 | 已覆盖源首图 P1/P4、宽时间容差不借用邻帧、启动无时间图像、显式序号漏帧、序号不跳的漏触发周期 |
| 全部软件测试 | 190 项通过，102.17 秒 |

单夹爪长录 RGB 原文件为 3,661,465,456 字节，因 Linux 剩余空间不足以继续九路长录，已转存 `D:/CodexTemporary/stouch_collect_system/umi_hw_600s_20261119/data.mjpeg`。SHA-256：`97bb52b8b1af1e37fba22b43357e687f793c597b8f9d3535e08005fc1e262632`，两端核对一致后释放 Linux 同一文件。Linux 保留完整索引、清单、其他流和原始丢帧片段 `captures/umi_hw_gap10434_20261119`；原长录重放 RGB 时需从该归档恢复文件。

T6.5 实际开合尚未验证；控制器本轮只查询 STATE，没有发执行命令。没有重开指套、手套测试，也没有据此宣称毫秒或微秒的物理曝光精度。

## 6. SDK 改动位置

- `collector/devices/umi/device.py`：单元复合设备、模式、端口、在线触发计数。
- `collector/devices/umi/pairing.py`：各单元持久化数据校验，覆盖缺图、起点和驱动时间关系。
- `collector/core/sync.py`：通用触发计数、精确 P 关联、曝光中点、启动未知时间保留。
- `collector/core/device.py` / `session.py`：设备结束校验接口，校验结果进入清单和录制状态。
- `collector/sdk.py`：统一读回最终触发编号；离线使用同一重建逻辑，保留旧计算值。
- `profiles/ego_two_umis_hardware.json`、`umi1_*`／`umi2_*`：独立共享源、各套实际物理端口和软硬模式；旧命名文件保留兼容。

## 7. 共享九路 180 秒最终结果

共同 SDK 一次录制完成：双目 5401；左右 RGB 各 5403；左单元两视触觉各 5521；右单元两视触觉各 5530；状态各 3679/3682。帧数因模块起停时序不同，不要求九路相等。源首图 P1，两 RGB 各从 P2 开始，P2–P5401 共 5400 对逐编号关联，P1 留空，尾部 RGB 各多 3 帧。两设备结束校验均通过；没有驱动序号缺口或隐藏漏触发周期。

前 180 个原始帧做光学抽查：左右各 119 对可读同源标记，119/119 状态一致；不是全程光学逐帧检查。全程载荷 CRC、索引范围、序号、帧率等检查已执行。SDK 前 12 个源图的读回也验证了 Packet.trigger_id 与双目 P 一致。

**整体通用检查仍为未通过：独立双目请求固定 1000 μs，达到后又有 126 帧的 SEI 实际曝光超出 ±25% 范围。** 这不是 RGB 编号错位；实际曝光原样记录，相应帧保留硬件关联但没有套用范围外的时间标定。没有放宽曝光阈值来判通过。曝光稳定性与单夹爪长录两处缺图仍是硬件/底层待查项，不能把此轮描述为所有验收项已通过。

## 8. 用户确认验收范围与实拍时钟（11-19）

用户明确此次不继续追查约 1.25–1.38 ms 的小幅曝光波动；该项保留原始统计，不作为本轮共享同步的阻塞。原通用检查结果仍保留，未改写为全部通过。

回查现有 180 秒录像，抽取 P35、P2700、P5370 三组同触发图像。P2700 三路文字时钟均为 `20:34:27.161`，P5370 均为 `20:35:56.152`，支持双目与两 RGB 的帧级同步结论。截图只做透视矫正和裁切放大，时钟内容未改，见 `test-records/2026-11-19-UMI三路时钟抽查.png`。不将此抽查扩展成全程微秒精度测量；四路视触觉仍按用户指定延迟做软件补偿。

## 9. 2026-11-20 参数调整

依用户要求，ESP32 STATE 查询由 20 Hz 改为 30 Hz，左右单元、软/硬模式共同生效。`Controller.POLL_HZ` 同时供轮询间隔、流 nominal_hz 和启动报告使用。以同一 SDK Controller 实测双串口，首包后 5 秒各收 151 包，频率约 29.92 / 29.88 Hz，稳态无超时；初次开口探测曾有右侧 1 次超时，原结果保留在 JSON。没有发夹爪执行命令。

独立 `Decxin` 的默认曝光也由 1000 改为 5000 μs，模拟工厂与 `ego_decxin.json` 两台腕部相机配置同步为 5 ms；UMI 本来已显式使用 5 ms。ego 的曝光配置不在此次修改范围。相关 32 项回归通过。当前原先保存的相机物理节点未能解析，未重新开视频或修改设备绑定；默认值、配置构建及模拟 SDK 回读均已验证，记录在同日期 test-records。
