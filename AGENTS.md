# AGENTS.md — 项目文档索引

本文件仅作为结构化索引，供后续开发 Agent 按任务按需加载对应文档与代码模块。

## 文档导航

| 文档路径 | 内容范围 | 何时阅读 |
| :--- | :--- | :--- |
| [README.md](README.md) | 项目概述、目录结构与 Windows 快速启动命令 | 初次进入仓库、本地搭建与联调 |
| [SPEC.md](SPEC.md) | 地面端与机载端分工规格、UBX-MGA 二进制协议与聚合 UDP 格式、`config.ini` 字段定义、字段量化与时间系映射 | 修改地面端代码、开发机载 3588S 接收/注入程序、核对协议字段 |
| [docs/principle_and_architecture.md](docs/principle_and_architecture.md) | GNSS 星历预热原理、软硬件架构选型、机载按需注入设计、供电/布线与机巢透波约束 | 理解系统边界、设计机载状态机、排查硬件与射频环境问题 |
| [docs/test_and_verification.md](docs/test_and_verification.md) | 9Ps 配置校验过程、室外抓包实测基线、UDP 聚合包联调验证、机载板（`192.168.1.103`）链路验证与冷启动 A/B 收敛测试方案 | 执行硬件配置校验、开发机载测试脚本、执行冷启动对比实验 |

## 代码与配置索引

| 文件路径 | 职责 |
| :--- | :--- |
| [config.ini](config.ini) | 地面端运行参数配置（串口、UDP 目标与聚合上限、2 Hz 频率、星座与健康过滤、日志级别） |
| [ephemeris_broadcaster.py](ephemeris_broadcaster.py) | 地面端核心程序：`pyrtklib5` 解码 `UBX-RXM-SFRBX` + `pyubx2` 打包聚合 `UBX-MGA-*` UDP 广播 |
| [udp_receiver_test.py](udp_receiver_test.py) | 聚合 `UBX-MGA` UDP 接收与逐帧校验工具 |
| [config_9ps_ephemeris.ps1](config_9ps_ephemeris.ps1) | Windows 9Ps（ZED-F9P）USB 口 `UBX-CFG-VALSET` 写入、`RAM/BBR/Flash` 三层回读与实时抓包校验脚本 |
| [requirements.txt](requirements.txt) | 地面端 Python 依赖（`pyrtklib5`、`pyubx2`、`pyserial`） |

## 开发约束

- 所有规格变更必须同步更新 [SPEC.md](SPEC.md)，保持文档与代码实现一致。
- 新增配置文件优先采用 `ini` 格式并保留中文注释；代码注释、日志与 git commit 统一使用中文。
- 开发机载端程序前，先核查 [docs/test_and_verification.md](docs/test_and_verification.md) 中的飞控透传前置验证项（`GPS_RTCM_DATA` 是否过滤非 `0xD3` 字节）。
