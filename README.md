# Stouch Collector SDK v0.3.14

此版本供 **STOUCH-H618（LPDDR3）** 板端服务构建使用。通过 `list_encode_paths()` 和 `list_preview_decode_paths()` 探测当前主机的编码、解码能力。

[Python 接口](collector/sdk.py) · [示例](examples/) · [配置模板](profiles/) · [技术文档](docs/) · [版本说明](CHANGELOG.md) · [板端服务](https://github.com/Stouching-Robotics/Stouch-E-collector-board-service)

## 使用方式

构建板端镜像时，请保留该板型指定的 SDK 版本。需要在电脑上独立验证采集流程时，请进入包含 `pyproject.toml` 的 SDK 目录，在 Python 3.10 或更高版本的虚拟环境中运行以下命令。

```bash
python -m pip install -e .
collector record --profile profiles/sim_three_cameras.json --seconds 2 --output captures/demo
collector inspect captures/demo
```

[三相机模拟配置](profiles/sim_three_cameras.json) 不需要连接硬件。录制完成后，检查命令应显示 `PASS`。再次运行时请更换输出目录。

## 目录

| 路径 | 用途 |
| --- | --- |
| [collector/](collector/) | 设备发现、同步采集、数据写入与读取 |
| [vendor/](vendor/) · [calibrations/](calibrations/) | 平台运行库、设备标定文件 |
| [tools/](tools/) · [tests/](tests/) | 辅助工具与自动化测试 |
