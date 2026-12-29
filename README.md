![Stouch Collector SDK 多模态采集与时间对齐](docs/assets/collector-sdk.svg)

# Stouch Collector SDK

**Python SDK 与命令行工具** · [v0.3.15](CHANGELOG.md) · Python 3.10+ · Windows / Linux

Stouch Collector SDK 将设备发现、同步录制、数据校验和回放读取封装为 Python 接口与 `collector` 命令。可接入 Ego 双目相机、UMI 夹爪、腕部 RGB、手套和指套。基础采集流程无需安装桌面客户端或 Qt。

[下载 SDK 源码包](https://github.com/Stouching-Robotics/Stouch-E-collector-sdk/releases/download/v0.3.15/Stouch_Collector_SDK_v0.3.15.zip) · [模拟录制](#模拟录制) · [实机采集](#采集真实设备) · [同步方式](#同步方式) · [数据格式](#数据格式) · [API 参考](#api-参考) · [桌面客户端](https://github.com/Stouching-Robotics/Stouch-E-collector-pc-ui)

## 目录导航

| 目录 | 内容 |
| --- | --- |
| [collector/](collector/) | [Python 接口](collector/sdk.py)、[命令行](collector/apps/cli.py)、设备驱动和存储实现 |
| [examples/](examples/) · [profiles/](profiles/) | 可运行的采集示例、模拟设备和实机配置模板 |
| [calibrations/](calibrations/) · [vendor/](vendor/) | 标定配置与分平台运行库 |
| [docs/](docs/) · [tests/](tests/) | 设备协议、同步与数据格式说明，自动化测试 |

## 安装

下载并解压 SDK 源码包，进入包含 `pyproject.toml` 和 `collector/` 的目录。使用 Git 时可执行以下命令。

```bash
git clone --depth 1 https://github.com/Stouching-Robotics/Stouch-E-collector-sdk.git
cd Stouch-E-collector-sdk
```

如果使用桌面客户端自带的 SDK，进入客户端的 `sdk/` 目录即可。下文所有命令均在 SDK 根目录运行。

建议使用独立的虚拟环境。基础安装即可完成模拟录制和原始数据读取。

**Windows · 命令提示符**

```bat
python -m venv .venv
.venv\Scripts\activate.bat
python -m pip install -e .
```

**Linux · Bash**

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
```

## 模拟录制

[三相机示例](profiles/sim_three_cameras.json) 生成一路模拟双目数据和两路模拟腕部相机数据。无需连接硬件，即可验证从录制、写盘到读取首包的完整流程。

```bash
collector record --profile profiles/sim_three_cameras.json --seconds 2 --output captures/demo
collector inspect captures/demo
```

录制结束时检查 `status=complete`，校验结果末行应显示 `PASS`。两秒示例会跳过需要更长采样时间的帧率检查。每次录制请指定一个尚不存在的输出目录。

### 用 Python 读取首包

```python
from collector.sdk import Episode

episode = Episode("captures/demo")
print(episode.manifest["status"])
print(episode.manifest["counts"])

packet = episode.packet("ego/stereo", 0)
print(packet.trigger_id, len(packet.payload))
```

`counts` 按流名列出数据包数量。`packet` 的第二个参数是该数据流内从零开始的索引。不同流的起始帧可能不同，做跨流分析时请按触发编号或同步时间配对。

## 采集真实设备

### 安装硬件依赖

在已激活的虚拟环境中，按平台选择一条命令。以下配置包含串口通信、参考格式导出和 FFmpeg 编解码依赖。

| 平台 | 安装命令 |
| --- | --- |
| Windows | `python -m pip install -e ".[windows,reference,codecs-ffmpeg]"` |
| Linux PC | `python -m pip install -e ".[hardware,reference,codecs-ffmpeg]"` |
| 板端 | `python -m pip install -e ".[board]"`，另需目标平台的驱动及原生运行库 |

先关闭正在使用相机或串口的程序，再检查设备身份与连接状态。

```bash
collector devices --json
```

`devices` 包含可选的逻辑设备，`endpoints` 列出物理连接，`issues` 记录扫描异常。单只 UMI 应包含内置双目、腕部 RGB、左右触觉相机及控制器。请先排除设备缺失或身份冲突，再启动录制。

### 用 Python 录制单只 UMI

下面的示例要求恰好识别到一只 UMI，使用夹爪内置双目作为时间基准。录制 10 秒后，在 `captures/umi_001` 中保存参考格式数据。

```python
from collector.sdk import discover_devices, profile_from_devices, record

report = discover_devices()
if report["issues"]:
    raise RuntimeError(report["issues"])

grippers = [d for d in report["devices"] if d["type"] == "umi"]
if len(grippers) != 1:
    raise RuntimeError(f"需要 1 只 UMI，当前识别到 {len(grippers)} 只")

profile = profile_from_devices(grippers, sync_mode="software")
result = record(
    profile,
    "captures/umi_001",
    duration_s=10,
    output_format="reference",
)
print(result["status"])
```

录制结束后运行 `collector inspect captures/umi_001`。批量采集时，可以加上 `--json` 获取机器可读的检查结果。

### 同步方式

| 场景 | `profile_from_devices` 参数 | 对齐方式 |
| --- | --- | --- |
| 单只或两只 UMI，无独立 Ego | `sync_mode="software"` | 以第一只夹爪的内置双目为基准 |
| 独立 Ego 与一只或两只 UMI | `source=ego, sync_mode="software"` | 以独立 Ego 的曝光时间为基准，保留各夹爪的内置双目 |
| 双夹爪共用硬件触发 | `source=ego, sync_mode="hardware"` | 连接共享触发源，按触发编号配对 |

`ego` 是从 `report["devices"]` 中选取的独立 `ego_yctc` 设备。通过 `source` 传入后，不要再将同一设备放进模块列表。默认别名 `umi1`、`umi2` 按逻辑设备 ID 排序。若需固定工位名称，可用 `names` 参数指定设备 ID 与名称的映射。

[配置模板](profiles/)中的硬件路径与标定文件取决于具体设备。复用模板前请逐项核对。接入新设备时，建议优先使用上面的自动发现示例。

## 数据格式

一次录制对应一个独立目录。Python 使用 `output_format` 指定格式，命令行使用 `--output-format`。未显式指定时按配置文件执行。

| 格式 | 适用场景 | 输出 |
| --- | --- | --- |
| `reference` | 视频回放、数据分析 | 按设备生成 MP4、Parquet、CSV 或 JSONL 文件 |
| `raw` | 协议分析、逐包复查 | 原始载荷、每路数据索引和 `manifest.json` |
| `both` | 分析与原始数据留存 | 默认分别写入 `reference/` 和 `raw/` |

`Episode.packet()` 和 `Episode.packets()` 需要保留原始数据。调用 `Episode.frames()` 还需要确认 `manifest["software_sync"]["status"]` 为 `ready`。超出时间容差或缺失的样本返回 `None`。只保存参考格式时，请使用对应的媒体文件和同步索引。

## API 参考

| 接口 | 用途 |
| --- | --- |
| `discover_devices()` | 获取逻辑设备、物理连接和扫描异常 |
| `profile_from_devices(devices, ...)` | 根据设备、同步源和命名规则生成采集配置 |
| `record(profile, output, duration_s=...)` | 按配置对象或 JSON 文件路径启动采集，结束后返回录制清单 |
| `read_calibrations(device)` | 读取已识别的 Ego 或 UMI 的标定数据 |
| `Episode(path)` | 打开已有录制，读取清单、原始包、同步帧和标定快照 |
| `list_encode_paths()` / `list_preview_decode_paths()` | 查询当前主机可用的录制编码器和预览解码器 |

完整参数见 [`collector.sdk`](collector/sdk.py)。更多示例见 [单夹爪录制](examples/record_umi.py)、[设备发现与录制](examples/record_discovered.py) 和 [双目与手套数据读取](examples/read_ego_gloves.py)。

<details>
<summary>选择录制编码器与预览解码器</summary>

```python
from collector.sdk import list_encode_paths, list_preview_decode_paths

encoders = list_encode_paths()
decoders = list_preview_decode_paths()
print(encoders["recommended"], decoders["recommended"])
```

从 `options` 中选择 `available` 为真的编码器，将其 `id` 传给 `collector record --encoder-path`。此选项适用于 `reference` 或 `both`。更新驱动后，可传入 `force_refresh=True` 重新探测。RK3588 等平台的硬件加速取决于驱动、设备权限和 FFmpeg 支持。

</details>

## 设备兼容性

| 设备 | 数据内容 | 支持条件 |
| --- | --- | --- |
| UMI 夹爪 | 双目、腕部 RGB、左右触觉、开合状态 | 支持软件同步和硬件触发，需识别完整组件 |
| Ego 双目相机 | 双目视频、IMU、曝光时间 | V7 / V8，V6 及更早固件禁止录制 |
| DECXIN 腕部相机 | 1280 × 960 MJPEG，30 fps | 支持硬件或软件同步 |
| Stouch G-i 手套 | 16 × 16 压力矩阵、16 路 IMU 四元数 | 推荐 1.2.20 及以上的 1.2 系列、1.4.2+ 或 2.0.6。1.2.13 至 1.2.19 兼容，1.4.1 禁止录制 |
| Stouch-C 指套 | 压力矩阵、IMU、触发信号 | 推荐 v17+，兼容 0.0.12x、0.0.13x、0.0.15x |

固件识别规则见 [兼容性检查](collector/core/compatibility.py)。采集前请确认设备状态，按提示处理不支持的固件。

[采集架构](docs/01-架构设计.md) · [同步原理](docs/02-同步方案与审计.md) · [设备发现与标定](docs/14-设备发现与标定归档.md) · [编解码与存储](docs/15-编解码与流式落盘契约.md)
