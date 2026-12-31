# SPEC.md — 系统与协议规格说明

本文档定义 `gps_yure` 项目的端到端数据链路、地面端实现规格、UDP 聚合封包格式、字段量化规则以及机载端（3588S）按需注入职责边界。所有参数名称与默认值均与当前代码实现保持一致。

---

## 1. 系统边界与职责分工

| 节点 | 硬件/软件形态 | 核心职责 | 实现状态 |
| :--- | :--- | :--- | :--- |
| **地面基准站** | 雷迅 C-RTK 9Ps（u-blox ZED-F9P，USB 虚拟串口） | 室外常电搜星，经 USB 输出 `UBX-NAV-PVT`（1 Hz）与 `UBX-RXM-SFRBX` 原始导航电文子帧 | 已配置并验证 |
| **地面端服务** | Windows + Python（`pyrtklib5` + `pyubx2` + `pyserial`），[ephemeris_broadcaster.py](ephemeris_broadcaster.py) | 读取 9Ps 串口 → RTKLIB C 内核解码 GPS/北斗星历 → 过滤异常星与北斗 `svId > 37` → 打包 `UBX-MGA-*` → 聚合 UDP 2 Hz 广播 + IODE 变更即发 | 已实现 |
| **机载接收注入端** | RK3588S / Firefly（Linux），经 `serial:///dev/ttyS7:230400` 连飞控（或直连 M10 串口） | 接收聚合 UDP 包 → 解析拆分 UBX-MGA 帧 → **按需注入**（未 3D 锁星时注入，锁星后停写，仅 IODE 换新时补写单帧），避免占用 115200 串口带宽 | 待开发（规格见第 6 节） |
| **飞控与天空端 GPS** | 微空 MicoAir743 V2（PX4 / ArduPilot）+ 微空 M10G-5883 / BZ-181（u-blox M10） | 接收 `UBX-MGA-*` 辅助数据完成快速热启动，输出 3D 定位与导航状态 | 硬件已选型 |

---

## 2. 9Ps 基准站配置规格

通过 [config_9ps_ephemeris.ps1](config_9ps_ephemeris.ps1) 或经典版 `u-center`（v26.10，F9 平台专用）经 `UBX-CFG-VALSET` 写入 **`RAM + BBR + Flash`（层掩码 `0x07`）**：

| 配置项 | Key ID | 目标值 | 作用 |
| :--- | :--- | :---: | :--- |
| `CFG-USBOUTPROT-UBX` | `0x10780001` | `1` | 允许 USB 口输出 UBX 二进制协议 |
| `CFG-MSGOUT-UBX_NAV_PVT_USB` | `0x20910009` | `1` | 开启 USB 口 1 Hz 时间与位置输出 |
| `CFG-MSGOUT-UBX_RXM_SFRBX_USB` | `0x20910234` | `1` | 开启 USB 口原始导航电文子帧输出 |

---

## 3. 地面端输出报文与 UDP 聚合封装规范

### 3.1 单帧 UBX-MGA 报文清单

地面端使用 `pyubx2` 构造以下 4 类标准 u-blox MGA（Class `0x13`）二进制帧（每帧自带 `0xB5 0x62` 帧头与 Fletcher-8 校验和）：

| 报文名称 | Class / ID / Type | 帧长 | 来源与过滤规则 |
| :--- | :--- | :---: | :--- |
| `UBX-MGA-INI-TIME-UTC` | `0x13 / 0x40 / 0x10` | 32 B | 来自 `NAV-PVT`（`validDate=1 && validTime=1`），发送前动态叠加 `(t_now - t_rx)` 消除滞后，`leapSecs = -128` |
| `UBX-MGA-INI-POS-LLH` | `0x13 / 0x40 / 0x01` | 28 B | 来自 `NAV-PVT`（`fixType >= 2` 或 `>= 3` 且 `invalidLlh = 0`），`alt = height_mm / 10`（WGS84 椭球高，单位 cm），`posAcc = max(pos_acc_cm, hAcc_mm / 10)` |
| `UBX-MGA-GPS-EPH` | `0x13 / 0x00 / 0x01` | 76 B | `pyrtklib5` 解码 GPS LNAV，`svId ∈ [1, 32]`，跳过 `svh != 0` |
| `UBX-MGA-BDS-EPH` | `0x13 / 0x03 / 0x01` | 96 B | `pyrtklib5` 解码北斗 D1/D2，`svId ∈ [1, bds_max_svid]`（默认 `37`），跳过 `svh != 0` |

### 3.2 聚合 UDP 大包格式

- **负载格式**：在单个 UDP Datagram 内，将多条完整 `UBX-MGA-*` 二进制帧**无额外自定义包头直接首尾拼接**（例如 `[TIME-UTC][POS-LLH][GPS-EPH #1]...[BDS-EPH #N]`）。
- **边界约束**：由 `pack_ubx_datagrams()` 保证按完整 UBX 帧边界切分，**绝不将单条 UBX 帧截断到两个 UDP 包中**。
- **单包上限**：由 `config.ini` 中 `[udp] max_udp_payload` 控制，默认 **`1400` B**（避开常规以太网与自组网 MTU 1500 下的 IP 分片丢包；链路支持巨帧或更小 MTU 时可调）。
  - 典型容量示例：1 帧 TIME（32 B）+ 1 帧 POS（28 B）+ 8 帧 GPS（608 B）+ 7 帧 BDS（672 B）= **1340 B**，可装入单个 UDP 包；超出 `max_udp_payload` 时自动切分为 2 个及以上完整聚合包，包间间隔 `packet_gap_ms`（默认 2 ms）。
- **发送节奏**：
  1. **周期全量广播**：按 `broadcast_hz`（默认 **`2.0` Hz**，每 `0.5` s）发送最新 `TIME-UTC` + `POS-LLH` + 全部未过期星历缓存。
  2. **IODE 变更即时推送**：当 `immediate_on_new_eph = true` 且某颗卫星首次解出或 `(iode, iodc, toe_sec)` 变化时，立即刷新缓存并将 `[TIME-UTC, POS-LLH, 新星历帧]` 聚合推送一次。

---

## 4. `pyrtklib5` → `UBX-MGA` 关键字段映射与量化约定

地面端已处理以下易错协议差异，后续维护不得破坏：

1. **角度单位换算**：RTKLIB `eph_t` 中 `M0, OMG0, i0, omg, deln, OMGd, idot` 为**弧度（rad / rad·s⁻¹）**；`UBX-MGA-GPS-EPH` 与 `UBX-MGA-BDS-EPH` 要求**半周（semi-circles = rad / π）**。
2. **半长轴换算**：RTKLIB 存储 `eph.A`（$A$），`UBX-MGA-*-EPH` 要求 `sqrtA`（$\sqrt{A}$）。
3. **北斗时间系（BDT）转换**：RTKLIB 内部将北斗 `eph.toc` / `eph.toe` 转为 GPST 存储（GPST = BDT + 14 s）；打包 `UBX-MGA-BDS-EPH` 时必须通过 `time2bdt(gpst2bdt(...))` 转回北斗时（BDT）周内秒。
4. **北斗群延迟 `TGD1` 单位**：RTKLIB `eph.tgd[0]` 单位为秒，`UBX-MGA-BDS-EPH.TGD1` 单位为纳秒（分辨率 0.1 ns），转换公式为 `eph.tgd[0] * 1e9`。
5. **GPS `fitInterval` 标志**：RTKLIB 存储拟合小时数（`4.0` 对应 4 小时），`UBX-MGA-GPS-EPH.fitInterval` 为 1-bit 标志（`0` = 4 小时，`1` = > 4 小时）。
6. **`pyubx2` 量化截断保护**：`pyubx2` 序列化缩放字段时内部采用 `int(val / scale)` 向零截断。`_quantize_for_pyubx2()` 先做 `round(val / scale)` 与位宽限幅，再施加 `±0.25 LSB` 偏移，确保写入二进制流的整数精确无 1 LSB 漂移。
7. **`NAV-PVT.nano` 负值回卷**：`NAV-PVT.nano` 取值范围为 `[-5e8, +5e8]` ns，使用 `datetime + timedelta(microseconds=round(nano/1000))` 规范化日期时间进位/借位。

---

## 5. `config.ini` 参数规格

| Section | 参数名 | 默认值 | 说明 |
| :--- | :--- | :--- | :--- |
| `[serial]` | `port` | `auto` | 串口号，`auto` 按 u-blox `VID=0x1546` 自动识别，或填 `COM9` 等 |
| `[serial]` | `baudrate` | `115200` | 波特率 |
| `[serial]` | `timeout` | `0.05` | 串口单次读超时（秒） |
| `[serial]` | `reconnect_interval` | `3.0` | 断线自动重连间隔（秒） |
| `[udp]` | `target_ip` | `127.0.0.1` | 目标 IP |
| `[udp]` | `target_port` | `14560` | 目标 UDP 端口 |
| `[udp]` | `max_udp_payload` | `1400` | 聚合 UDP 单包最大负载字节数（须 `>= 128`） |
| `[udp]` | `packet_gap_ms` | `2` | 单轮多聚合包时的包间间隔（毫秒） |
| `[broadcast]` | `broadcast_hz` | `2.0` | 全量广播频率（Hz） |
| `[broadcast]` | `immediate_on_new_eph` | `true` | 星历 IODE/IODC/toe 更新时是否立即发送 |
| `[broadcast]` | `send_time_pos` | `true` | 是否发送 `TIME-UTC` 与 `POS-LLH` |
| `[broadcast]` | `time_acc_sec` | `2` | `MGA-INI-TIME-UTC.tAccS`（秒） |
| `[broadcast]` | `pos_acc_cm` | `500` | `MGA-INI-POS-LLH.posAcc` 最小值（厘米） |
| `[broadcast]` | `eph_max_age_sec` | `7200` | 缓存星历过期淘汰时间（秒） |
| `[filter]` | `enable_gps` | `true` | 是否输出 GPS 星历 |
| `[filter]` | `enable_bds` | `true` | 是否输出北斗星历 |
| `[filter]` | `bds_max_svid` | `37` | 北斗最大 `svId`（u-blox M10 上限为 37） |
| `[filter]` | `skip_unhealthy` | `true` | 是否过滤 `svh != 0` 卫星 |
| `[filter]` | `require_3d_fix_for_pos` | `false` | `POS-LLH` 是否强制要求 3D Fix |
| `[logging]` | `level` | `INFO` | 日志级别 |
| `[logging]` | `summary_interval_sec` | `5.0` | `INFO` 级别状态汇总输出周期（秒） |

命令行覆盖参数（[ephemeris_broadcaster.py](ephemeris_broadcaster.py)）：`--config`、`--port`、`--ip`、`--udp-port`、`--hz`、`--max-payload`、`--duration`。

---

## 6. 机载端（RK3588S）按需注入设计规格

地面端以 2 Hz 持续推送聚合 UDP 包，保证机载端在无人机上电任意时刻 **≤ 0.5 秒**即可拿到全量有效预热包；机载端自研接收程序**不得无脑 2 Hz 透传写飞控/M10 串口**（否则 115200 串口长期高占用且会干扰定位流），须按以下状态机执行按需注入：

1. **UDP 接收与本地缓存**：
   - 监听目标 UDP 端口（如 `14560`），逐包拆解出内部所有 `UBX-MGA-*` 完整帧（按 `0xB5 0x62` 与校验和拆帧），按 `(msg_type, svId)` 维护最新帧与 `(iode, iodc)` 记录。
2. **定位状态感知**：
   - 通过飞控 MAVLink（`serial:///dev/ttyS7:230400`）读取 `GPS_RAW_INT.fix_type`（或直连 M10 串口读取 `UBX-NAV-PVT.fixType`）。
3. **按需写入策略**：
   - **冷启动 / 未 3D 锁星（`fix_type < 3`）**：收到第一份完整预热数据后，立即按序注入 `TIME-UTC` → `POS-LLH` → 当前缓存的 `GPS-EPH` / `BDS-EPH`（经 MAVLink `GPS_RTCM_DATA #233` 单帧透传，`flags=0`，或直写 M10 UART）；若持续未锁星，按较低补灌周期（如每 5~10 秒）补写一次。
   - **已 3D 锁星（`fix_type >= 3`）**：**停止周期写入**，常驻串口写入占用趋近 0%。
   - **在轨星历换期补写**：若已注入且已锁星，仅当某颗卫星的 `IODE` 发生变化时，按需补写该单帧（或保持不写，由 M10 自身接收卫星播发更新）。
4. **单帧大小与 MAVLink 兼容性**：
   - 每条拆分后的单帧 `UBX-MGA-*` 最大为 96 B（`MGA-BDS-EPH`），小于 MAVLink `GPS_RTCM_DATA (#233)` 单包 180 B 上限，封装时无需分片（`flags = 0`）。
   - 注入前须验证飞控固件是否原样透传非 `0xD3` 字节（见 [docs/test_and_verification.md](docs/test_and_verification.md)）。
