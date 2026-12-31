# 测试、配置验证与收敛时间对比方案

本文档汇总已完成的 9Ps 配置与实测验证记录、Windows 本机联调方法，以及机载板（`192.168.1.103`）链路验证与室外冷启动 A/B 对比测试计划。

---

## 1. 9Ps 硬件识别与配置验证记录（已完成）

### 1.1 USB 驱动与串口识别排查要点
- Windows 标准串口驱动（`usbser`）可直接识别雷迅 9Ps（`VID_1546&PID_01A9`，ZED-F9P），无需额外驱动；安装 `u-center` 时仅勾选 `Standard Driver For Windows`。
- 在 `u-center` 中必须通过 **`Receiver -> Connection -> COMx`** 连接本地串口；`NTRIP Client`（`NTRIP Log` 弹窗）仅用于连接网络 CORS 差分服务器，与 USB 读取星历无关。
- 重新插拔不同 USB 口后 Windows 分配的 COM 号可能变化（例如由 `COM8` 变为 `COM9`），地面端 `config.ini` 默认配置 `port = auto` 按 `VID=0x1546` 自动发现。

### 1.2 脚本化配置与断电三层回读校验
使用 [config_9ps_ephemeris.ps1](../config_9ps_ephemeris.ps1) 完成 9Ps 配置写入与断电重启校验：
- **设备信息（`UBX-MON-VER`）**：`MOD=ZED-F9P`、`FWVER=HPG 1.50`、`PROTVER=27.50`、支持 `GPS; GLO; GAL; BDS; SBAS; QZSS`。
- **写入结果**：`UBX-CFG-VALSET`（`RAM + BBR + Flash`）返回 `UBX-ACK-ACK`。
- **断电重上电回读（`UBX-CFG-VALGET`）**：`RAM`、`BBR`、`Flash` 三层回读全部 `PASS`：
  - `CFG-USBOUTPROT-UBX (0x10780001) = 1`
  - `CFG-MSGOUT-UBX_NAV_PVT_USB (0x20910009) = 1`
  - `CFG-MSGOUT-UBX_RXM_SFRBX_USB (0x20910234) = 1`

### 1.3 室外实测抓包基线（`COM9`，10 秒监听）
- **`UBX-NAV-PVT`**：11 帧（1 Hz），`Fix=3D Fix`，`SVs=22`，UTC 时间与定位坐标正常。
- **`UBX-RXM-SFRBX`**：301 帧原始导航电文子帧：
  - GPS：18 帧（`svIds: 1, 2, 7, 8, 9, 16, 27`）
  - BeiDou：14 帧（`svIds: 7, 8, 23, 24, 25, 38, 56`）— **实测出现 `svId = 38, 56`**，验证了地面端 `bds_max_svid = 37` 过滤规则的必要性。
  - Galileo / GLONASS / SBAS / QZSS 均正常收到（地面端按配置不转发）。

---

## 2. Windows 地面端 UDP 聚合包验证（已完成）

### 2.1 单元测试与回环校验结果
- 已验证 `UBX-MGA-INI-TIME-UTC`（32 B）、`UBX-MGA-INI-POS-LLH`（28 B）、`UBX-MGA-GPS-EPH`（76 B）、`UBX-MGA-BDS-EPH`（96 B）字段量化精度、半周换算、北斗 BDT `toc/toe` 与 `TGD1` 纳秒换算、`NAV-PVT.nano` 负值回卷。
- 已验证 22 帧（1780 B）在 `max_udp_payload = 1400` 约束下按完整 UBX 帧边界拆分为 `1396 B`（18 帧）+ `384 B`（4 帧）两个 UDP 聚合包，经本机 UDP 回环由 [udp_receiver_test.py](../udp_receiver_test.py) 逐帧反解，校验和全部通过且尾部剩余字节为 `0`。

### 2.2 实机联调操作步骤
1. 关闭 `u-center` 释放 9Ps 串口。
2. 窗口 1 启动 UDP 校验端：
   ```powershell
   .\.venv\Scripts\python.exe .\udp_receiver_test.py --port 14560 -v
   ```
3. 窗口 2 启动地面端（室外 9Ps 需等待约 30 秒收齐首轮 GPS/北斗完整子帧 1/2/3）：
   ```powershell
   .\.venv\Scripts\python.exe .\ephemeris_broadcaster.py
   ```
4. 预期结果：校验端以 2 Hz 持续输出 `[OK] UDP #xxxx`，单包长度 `<= 1400 B`，无解析异常，且能看到 `TIME=1 POS=1` 与多颗 `GPS` / `BDS`（`svId <= 37`）星历帧。

---

## 3. 机载板（`192.168.1.103`）链路验证与室外收敛对比测试方案

### 3.1 目标环境信息
- **机载板**：`192.168.1.103`（SSH 账号密码 `firefly` / `firefly`，已确认 `22` 端口可达，与本机同属 `192.168.1.0/24` 网段）。
- **飞控连接**：`serial:///dev/ttyS7:230400`（无其他进程占用）。

### 3.2 必须优先核查的 2 个硬约束
1. **飞控 `GPS_RTCM_DATA (#233)` 是否原样透传非 RTCM 字节**：
   - PX4 经典路径（`gps_inject_data` → `GPS::injectData`）会直接 `::write(_serial_fd, data, len)` 透传 `0xB5 0x62` 开头的 UBX 报文。
   - 部分新版 PX4（带 `CorrectionFramer`）或 ArduPilot（带 `RTCM3_Parser`）可能校验 `0xD3` RTCM 帧头并丢弃 UBX 报文。
   - **验证动作**：连接 `/dev/ttyS7:230400` 先读 `HEARTBEAT` / `AUTOPILOT_VERSION` 确认固件版本；再通过 MAVLink Shell（PX4 `gps status` / `uorb top`）观察 `gps_inject_data` 注入计数，或下发一帧 `UBX-CFG-RST` 观察天空端 GPS 状态响应。若飞控拦截 UBX 字节，则需排查/修正飞控透传路径，或由机载板直连天空端 GPS 串口完成按需注入。
2. **保证每轮对比测试为真冷启动（防 BBR 残留污染）**：
   - 每轮实验开始前须向天空端 M10 下发冷启动复位 **`UBX-CFG-RST`**（`navBbrMask = 0xFFFF` 清空全部星历/历书/时间/位置，`resetMode = 0x02` 软复位 GNSS 内核而不影响 UART），等待飞控回报 `GPS_RAW_INT.fix_type <= 1` 且 `satellites_visible == 0` 作为统一起跑线 $T_0$。

### 3.3 分阶段执行步骤

#### 阶段 A：室内全链路功能验证（飞机 GPS 无星时即可完成）
1. 登录 `192.168.1.103`，核查 Python3、`pymavlink`、`pyserial` 环境与 `/dev/ttyS7:230400` 飞控固件信息。
2. 地面端运行 `ephemeris_broadcaster.py --ip 192.168.1.103 --udp-port 14560` 推送室外 9Ps 真实聚合星历包。
3. 机载端部署验证脚本，完成：
   - 聚合 UDP 包接收与逐帧拆包校验；
   - 按需注入状态机单帧封装为 MAVLink `GPS_RTCM_DATA (#233)`（`flags = 0`，单帧 ≤ 96 B）发送至飞控；
   - 检查飞控侧注入统计（如 PX4 `gps status` 注入字节数/频率）与 `SYSTEM_TIME` / `GPS_RAW_INT` 时间字段变化。

#### 阶段 B：室外预热 vs 不预热收敛时间对比实验（需飞机与 9Ps 均在室外可搜星）
1. 采用**交替轮次**（`不预热 → 预热 → 不预热 → 预热 → 不预热 → 预热`，每组至少 3 轮，单轮超时 90 s），消除天空卫星几何分布随时间变化的影响。
2. 每轮统一记录以下客观指标（均相对冷启动失锁归零时刻 $T_0$）：
   - **`T_3D`**：首次达到 `GPS_RAW_INT.fix_type >= 3` 的耗时（秒）；
   - **`T_stable`**：达到 `fix_type >= 3` 且 `satellites_visible >= 8` 且 `eph <= 2.0 m` 并连续保持 2 秒的耗时（秒）；
   - **`T_global`**：飞控融合后首次稳定输出有效 `GLOBAL_POSITION_INT` 的耗时（秒）。
3. 留存原始 CSV 时序日志并输出统计对比表：

| 实验组 | 轮次 | T_3D (s) | T_stable (s) | T_global (s) | 注入帧数 (TIME/POS/GPS/BDS) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| 不预热（Cold Start） | #1 ~ #3 均值/中位数 | 待室外实测 | 待室外实测 | 待室外实测 | `0` |
| 预热（A-GNSS 注入） | #1 ~ #3 均值/中位数 | 待室外实测 | 待室外实测 | 待室外实测 | 实际写入帧数 |
| **加速效果** | 缩短比例 | `ΔT / %` | `ΔT / %` | `ΔT / %` | — |
