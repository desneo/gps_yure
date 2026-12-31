# gps_yure — 无人机 GNSS 星历预热系统

基于地面常电基准站（雷迅 C-RTK 9Ps / u-blox ZED-F9P）提取实时广播星历与精确时空信息，经 UDP 聚合分发至机载计算板（如 RK3588S）并按需注入天空端 u-blox M10 模块，将无人机冷启动首次定位时间（TTFF）从 30 秒以上压缩至数秒内。

## 目录结构

```text
.
├── AGENTS.md                           # Agent 结构化文档索引
├── README.md                           # 项目说明与快速启动
├── SPEC.md                             # 系统与协议规格文档（与代码实现一一对应）
├── config.ini                          # 地面端 INI 配置文件
├── requirements.txt                    # 地面端 Python 依赖
├── ephemeris_broadcaster.py            # 地面端星历解码与聚合 UDP 广播程序
├── udp_receiver_test.py                # 聚合 UBX-MGA UDP 接收校验工具
├── config_9ps_ephemeris.ps1            # 9Ps USB 输出配置与三层校验脚本（Windows）
└── docs/
    ├── principle_and_architecture.md   # 预热原理、系统架构与硬件部署约束
    └── test_and_verification.md        # 配置实测记录、联调步骤与机载对比测试方案
```

## 快速启动（Windows 地面端）

### 1. 准备 Python 环境

推荐使用 `uv`（或标准 Python 3.10+）创建虚拟环境并安装预编译依赖（无需本地 C 编译器）：

```powershell
uv venv .venv --python 3.12
uv pip install --python .venv\Scripts\python.exe -r requirements.txt
```

### 2. 配置 9Ps 输出星历与位置报文（首次使用执行一次）

确保 `u-center` 未占用串口后执行脚本，将 `UBX-NAV-PVT` 与 `UBX-RXM-SFRBX` 的 USB 输出写入 `RAM + BBR + Flash` 并自动三层校验：

```powershell
powershell -ExecutionPolicy Bypass -File .\config_9ps_ephemeris.ps1 -PortName COM9 -ListenSeconds 10
```

仅回读校验（不重复写 Flash）：

```powershell
powershell -ExecutionPolicy Bypass -File .\config_9ps_ephemeris.ps1 -PortName COM9 -ListenSeconds 10 -VerifyOnly
```

### 3. 启动地面端星历广播

编辑 [config.ini](config.ini) 设置目标 `target_ip` 与 `target_port`（或通过命令行覆盖）：

```powershell
# 按 config.ini 启动（默认自动识别 u-blox 串口、2 Hz、1400 B 聚合大包发往 127.0.0.1:14560）
.\.venv\Scripts\python.exe .\ephemeris_broadcaster.py

# 指定发往机载板 IP 与端口
.\.venv\Scripts\python.exe .\ephemeris_broadcaster.py --ip 192.168.1.103 --udp-port 14560
```

### 4. 本机 UDP 聚合包校验

另开一个 PowerShell 窗口运行接收校验工具（加 `-v` 可逐帧打印所有 `UBX-MGA-*` 字段）：

```powershell
.\.venv\Scripts\python.exe .\udp_receiver_test.py --port 14560 -v
```

## 更多文档

- 协议格式与参数定义：见 [SPEC.md](SPEC.md)
- 原理、机载 3588S 按需注入设计与硬件约束：见 [docs/principle_and_architecture.md](docs/principle_and_architecture.md)
- 实测记录与机载冷启动 A/B 对比测试计划：见 [docs/test_and_verification.md](docs/test_and_verification.md)
