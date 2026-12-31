"""
雷迅 C-RTK 9Ps（u-blox ZED-F9P）星历预热地面端程序。

核心流程：
1. 从 9Ps 的 USB 虚拟串口读取 UBX 二进制流（UBX-NAV-PVT 与 UBX-RXM-SFRBX）。
2. 使用 pyrtklib5（RTKLIB demo5 C 内核）解码 GPS 与北斗原始导航电文子帧，过滤不健康星（svh != 0）及北斗 svId > 37 的卫星。
3. 使用 pyubx2 构造标准辅助预热报文：
   - UBX-MGA-INI-TIME-UTC（时间初始化）
   - UBX-MGA-INI-POS-LLH（粗略位置初始化）
   - UBX-MGA-GPS-EPH（GPS 星历）
   - UBX-MGA-BDS-EPH（北斗星历）
4. 按 config.ini 中的 max_udp_payload（默认 1400 B）以完整 UBX 帧为边界聚合成大包，
   以 broadcast_hz（默认 2 Hz）周期发送最新 TIME/POS + 全量有效星历缓存，并在 IODE 更新时立即推送。
"""

from __future__ import annotations

import argparse
import configparser
import datetime as dt
import logging
import math
import socket
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import pyrtklib5 as rtk
import serial
from pyubx2 import SET, UBXMessage, UBXReader
from serial.tools import list_ports

UBLOX_USB_VID = 0x1546
UBX_SYNC = b"\xb5\x62"


@dataclass
class AppConfig:
    port: str
    baudrate: int
    timeout: float
    reconnect_interval: float
    target_ip: str
    target_port: int
    max_udp_payload: int
    packet_gap_ms: int
    broadcast_hz: float
    immediate_on_new_eph: bool
    send_time_pos: bool
    time_acc_sec: int
    pos_acc_cm: int
    eph_max_age_sec: float
    enable_gps: bool
    enable_bds: bool
    bds_max_svid: int
    skip_unhealthy: bool
    require_3d_fix_for_pos: bool
    log_level: str
    summary_interval_sec: float


@dataclass
class CachedEphemeris:
    sys_name: str
    sv_id: int
    iode: int
    iodc: int
    toe_sec: int
    raw_bytes: bytes
    updated_at: float


@dataclass
class PvtSnapshot:
    utc_dt: Optional[dt.datetime]
    utc_rx_mono: float
    lat_deg: Optional[float]
    lon_deg: Optional[float]
    alt_cm: Optional[int]
    pos_acc_cm: int
    fix_type: int
    num_sv: int


def load_config(config_path: Path) -> AppConfig:
    parser = configparser.ConfigParser()
    if not config_path.exists():
        raise FileNotFoundError(f"未找到配置文件: {config_path}")
    parser.read(config_path, encoding="utf-8")

    broadcast_hz = parser.getfloat("broadcast", "broadcast_hz", fallback=2.0)
    if broadcast_hz <= 0:
        raise ValueError(f"broadcast_hz 必须大于 0，当前值: {broadcast_hz}")

    max_udp_payload = parser.getint("udp", "max_udp_payload", fallback=1400)
    if max_udp_payload < 128:
        raise ValueError(f"max_udp_payload 过小（需 >= 128），当前值: {max_udp_payload}")

    return AppConfig(
        port=parser.get("serial", "port", fallback="auto").strip(),
        baudrate=parser.getint("serial", "baudrate", fallback=115200),
        timeout=parser.getfloat("serial", "timeout", fallback=0.05),
        reconnect_interval=parser.getfloat("serial", "reconnect_interval", fallback=3.0),
        target_ip=parser.get("udp", "target_ip", fallback="127.0.0.1").strip(),
        target_port=parser.getint("udp", "target_port", fallback=14560),
        max_udp_payload=max_udp_payload,
        packet_gap_ms=parser.getint("udp", "packet_gap_ms", fallback=2),
        broadcast_hz=broadcast_hz,
        immediate_on_new_eph=parser.getboolean("broadcast", "immediate_on_new_eph", fallback=True),
        send_time_pos=parser.getboolean("broadcast", "send_time_pos", fallback=True),
        time_acc_sec=parser.getint("broadcast", "time_acc_sec", fallback=2),
        pos_acc_cm=parser.getint("broadcast", "pos_acc_cm", fallback=500),
        eph_max_age_sec=parser.getfloat("broadcast", "eph_max_age_sec", fallback=7200.0),
        enable_gps=parser.getboolean("filter", "enable_gps", fallback=True),
        enable_bds=parser.getboolean("filter", "enable_bds", fallback=True),
        bds_max_svid=parser.getint("filter", "bds_max_svid", fallback=37),
        skip_unhealthy=parser.getboolean("filter", "skip_unhealthy", fallback=True),
        require_3d_fix_for_pos=parser.getboolean("filter", "require_3d_fix_for_pos", fallback=False),
        log_level=parser.get("logging", "level", fallback="INFO").strip().upper(),
        summary_interval_sec=parser.getfloat("logging", "summary_interval_sec", fallback=5.0),
    )


def detect_ublox_port() -> Optional[str]:
    """自动查找 Windows/Linux 上的 u-blox USB 虚拟串口（VID=0x1546）。"""
    ports = list(list_ports.comports())
    for p in ports:
        if p.vid == UBLOX_USB_VID:
            return p.device
    for p in ports:
        desc = f"{p.description} {p.manufacturer or ''}".lower()
        if "u-blox" in desc or "ublox" in desc:
            return p.device
    return None


def _clamp_int(val: int, signed: bool, num_bytes: int) -> int:
    bits = num_bytes * 8
    if signed:
        lo = -(1 << (bits - 1))
        hi = (1 << (bits - 1)) - 1
    else:
        lo = 0
        hi = (1 << bits) - 1
    return max(lo, min(hi, val))


def _quantize_for_pyubx2(val: float, scale: float, signed: bool, num_bytes: int) -> float:
    """
    将浮点物理量四舍五入并限幅到目标位宽，规避 pyubx2 内部 int(val / scale) 截断导致的 1 LSB 偏差。
    """
    raw_int = _clamp_int(int(round(val / scale)), signed=signed, num_bytes=num_bytes)
    if raw_int == 0:
        return 0.0
    nudged = raw_int + 0.25 if raw_int > 0 else raw_int - 0.25
    return nudged * scale


def pack_ubx_datagrams(frames: List[bytes], max_udp_payload: int) -> List[bytes]:
    """
    按完整 UBX 帧边界将多条 UBX-MGA 帧聚合为不超过 max_udp_payload 的 UDP 负载列表。
    保证单个 UBX 帧不会被拆断到两个 UDP 包中。
    """
    datagrams: List[bytes] = []
    buf = bytearray()

    for frame in frames:
        if not frame:
            continue
        if buf and (len(buf) + len(frame) > max_udp_payload):
            datagrams.append(bytes(buf))
            buf.clear()
        buf.extend(frame)
        if len(buf) >= max_udp_payload:
            datagrams.append(bytes(buf))
            buf.clear()

    if buf:
        datagrams.append(bytes(buf))
    return datagrams


def build_mga_gps_eph(prn: int, eph: rtk.eph_t) -> Tuple[bytes, int, int, int]:
    """将 RTKLIB 解出的 GPS eph_t 打包为 UBX-MGA-GPS-EPH（76 字节）。"""
    wk_arr = rtk.Arr1Dint(1)
    toc_sec = int(round(rtk.time2gpst(eph.toc, wk_arr))) % 604800
    toe_sec = int(round(eph.toes)) % 604800
    sqrt_a = math.sqrt(max(float(eph.A), 0.0))
    fit_flag = 0 if abs(float(eph.fit) - 4.0) < 1e-6 else 1
    iodc = int(eph.iodc) & 0x3FF
    iode = int(eph.iode) & 0xFF
    ura_idx = _clamp_int(int(eph.sva), signed=False, num_bytes=1)
    sv_health = _clamp_int(int(eph.svh), signed=False, num_bytes=1)

    msg = UBXMessage(
        "MGA",
        "MGA-GPS-EPH",
        SET,
        type=0x01,
        version=0x00,
        svId=prn,
        fitInterval=fit_flag,
        uraIndex=ura_idx,
        svHealth=sv_health,
        tgd=_quantize_for_pyubx2(float(eph.tgd[0]), 2**-31, True, 1),
        iodc=iodc,
        toc=_quantize_for_pyubx2(float(toc_sec), 16.0, False, 2),
        af2=_quantize_for_pyubx2(float(eph.f2), 2**-55, True, 1),
        af1=_quantize_for_pyubx2(float(eph.f1), 2**-43, True, 2),
        af0=_quantize_for_pyubx2(float(eph.f0), 2**-31, True, 4),
        crs=_quantize_for_pyubx2(float(eph.crs), 2**-5, True, 2),
        deltaN=_quantize_for_pyubx2(float(eph.deln) / math.pi, 2**-43, True, 2),
        m0=_quantize_for_pyubx2(float(eph.M0) / math.pi, 2**-31, True, 4),
        cuc=_quantize_for_pyubx2(float(eph.cuc), 2**-29, True, 2),
        cus=_quantize_for_pyubx2(float(eph.cus), 2**-29, True, 2),
        e=_quantize_for_pyubx2(float(eph.e), 2**-33, False, 4),
        sqrtA=_quantize_for_pyubx2(sqrt_a, 2**-19, False, 4),
        toe=_quantize_for_pyubx2(float(toe_sec), 16.0, False, 2),
        cic=_quantize_for_pyubx2(float(eph.cic), 2**-29, True, 2),
        omega0=_quantize_for_pyubx2(float(eph.OMG0) / math.pi, 2**-31, True, 4),
        cis=_quantize_for_pyubx2(float(eph.cis), 2**-29, True, 2),
        crc=_quantize_for_pyubx2(float(eph.crc), 2**-5, True, 2),
        i0=_quantize_for_pyubx2(float(eph.i0) / math.pi, 2**-31, True, 4),
        omega=_quantize_for_pyubx2(float(eph.omg) / math.pi, 2**-31, True, 4),
        omegaDot=_quantize_for_pyubx2(float(eph.OMGd) / math.pi, 2**-43, True, 4),
        idot=_quantize_for_pyubx2(float(eph.idot) / math.pi, 2**-43, True, 2),
    )
    return msg.serialize(), iode, iodc, toe_sec


def build_mga_bds_eph(prn: int, eph: rtk.eph_t) -> Tuple[bytes, int, int, int]:
    """将 RTKLIB 解出的北斗 eph_t 打包为 UBX-MGA-BDS-EPH（96 字节）。"""
    wk_arr = rtk.Arr1Dint(1)
    # RTKLIB 内部 eph.toc / eph.toe 为 GPST，需转回北斗时（BDT）周内秒
    toc_bdt = int(round(rtk.time2bdt(rtk.gpst2bdt(eph.toc), wk_arr))) % 604800
    toe_bdt = int(round(rtk.time2bdt(rtk.gpst2bdt(eph.toe), wk_arr))) % 604800
    sqrt_a = math.sqrt(max(float(eph.A), 0.0))

    sat_h1 = int(eph.svh) & 0x01
    iodc = int(eph.iodc) & 0x1F
    iode = int(eph.iode) & 0x1F
    urai = int(eph.sva) & 0x0F
    # UBX-MGA-BDS-EPH 的 TGD1 单位为 ns（分辨率 0.1 ns），RTKLIB tgd[0] 单位为秒
    tgd1_ns = float(eph.tgd[0]) * 1e9

    msg = UBXMessage(
        "MGA",
        "MGA-BDS-EPH",
        SET,
        type=0x01,
        version=0x00,
        svId=prn,
        SatH1=sat_h1,
        IODC=iodc,
        a2=_quantize_for_pyubx2(float(eph.f2), 2**-66, True, 2),
        a1=_quantize_for_pyubx2(float(eph.f1), 2**-50, True, 4),
        a0=_quantize_for_pyubx2(float(eph.f0), 2**-33, True, 4),
        toc=_quantize_for_pyubx2(float(toc_bdt), 8.0, False, 4),
        TGD1=_quantize_for_pyubx2(tgd1_ns, 0.1, True, 2),
        URAI=urai,
        IODE=iode,
        toe=_quantize_for_pyubx2(float(toe_bdt), 8.0, False, 4),
        sqrtA=_quantize_for_pyubx2(sqrt_a, 2**-19, False, 4),
        e=_quantize_for_pyubx2(float(eph.e), 2**-33, False, 4),
        omega=_quantize_for_pyubx2(float(eph.omg) / math.pi, 2**-31, True, 4),
        Deltan=_quantize_for_pyubx2(float(eph.deln) / math.pi, 2**-43, True, 2),
        IDOT=_quantize_for_pyubx2(float(eph.idot) / math.pi, 2**-43, True, 2),
        M0=_quantize_for_pyubx2(float(eph.M0) / math.pi, 2**-31, True, 4),
        Omega0=_quantize_for_pyubx2(float(eph.OMG0) / math.pi, 2**-31, True, 4),
        OmegaDot=_quantize_for_pyubx2(float(eph.OMGd) / math.pi, 2**-43, True, 4),
        i0=_quantize_for_pyubx2(float(eph.i0) / math.pi, 2**-31, True, 4),
        Cuc=_quantize_for_pyubx2(float(eph.cuc), 2**-31, True, 4),
        Cus=_quantize_for_pyubx2(float(eph.cus), 2**-31, True, 4),
        Crc=_quantize_for_pyubx2(float(eph.crc), 2**-6, True, 4),
        Crs=_quantize_for_pyubx2(float(eph.crs), 2**-6, True, 4),
        Cic=_quantize_for_pyubx2(float(eph.cic), 2**-31, True, 4),
        Cis=_quantize_for_pyubx2(float(eph.cis), 2**-31, True, 4),
    )
    return msg.serialize(), iode, iodc, toe_bdt


def build_mga_ini_time_utc(utc_dt: dt.datetime, time_acc_sec: int) -> bytes:
    """构造 UBX-MGA-INI-TIME-UTC（32 字节）。"""
    ns = utc_dt.microsecond * 1000
    msg = UBXMessage(
        "MGA",
        "MGA-INI-TIME-UTC",
        SET,
        type=0x10,
        version=0x00,
        source=0,
        fall=0,
        last=0,
        leapSecs=-128,
        year=utc_dt.year,
        month=utc_dt.month,
        day=utc_dt.day,
        hour=utc_dt.hour,
        minute=utc_dt.minute,
        second=utc_dt.second,
        ns=ns,
        tAccS=_clamp_int(time_acc_sec, signed=False, num_bytes=2),
        tAccNs=0,
    )
    return msg.serialize()


def build_mga_ini_pos_llh(lat_deg: float, lon_deg: float, alt_cm: int, pos_acc_cm: int) -> bytes:
    """构造 UBX-MGA-INI-POS-LLH（28 字节）。"""
    msg = UBXMessage(
        "MGA",
        "MGA-INI-POS-LLH",
        SET,
        type=0x01,
        version=0x00,
        lat=_quantize_for_pyubx2(lat_deg, 1e-7, True, 4),
        lon=_quantize_for_pyubx2(lon_deg, 1e-7, True, 4),
        alt=_clamp_int(alt_cm, signed=True, num_bytes=4),
        posAcc=_clamp_int(pos_acc_cm, signed=False, num_bytes=4),
    )
    return msg.serialize()


class UbxFrameExtractor:
    """从混合字节流（可能同时含 NMEA / RTCM / UBX）中增量提取校验通过的完整 UBX 帧。"""

    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, data: bytes):
        self._buf.extend(data)
        while len(self._buf) >= 8:
            idx = self._buf.find(UBX_SYNC)
            if idx < 0:
                if self._buf[-1] == 0xB5:
                    del self._buf[:-1]
                else:
                    self._buf.clear()
                return
            if idx > 0:
                del self._buf[:idx]
            if len(self._buf) < 8:
                return

            payload_len = self._buf[4] | (self._buf[5] << 8)
            if payload_len > 8192:
                del self._buf[0]
                continue

            total_len = 6 + payload_len + 2
            if len(self._buf) < total_len:
                return

            ck_a = 0
            ck_b = 0
            for b in self._buf[2 : 6 + payload_len]:
                ck_a = (ck_a + b) & 0xFF
                ck_b = (ck_b + ck_a) & 0xFF

            if ck_a == self._buf[6 + payload_len] and ck_b == self._buf[7 + payload_len]:
                frame = bytes(self._buf[:total_len])
                del self._buf[:total_len]
                yield frame
            else:
                del self._buf[0]


class EphemerisBroadcaster:
    def __init__(self, cfg: AppConfig) -> None:
        self.cfg = cfg
        self.broadcast_interval = 1.0 / cfg.broadcast_hz
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.target_addr = (cfg.target_ip, cfg.target_port)

        self.raw = rtk.raw_t()
        if rtk.init_raw(self.raw, rtk.STRFMT_UBX) == 0:
            raise RuntimeError("pyrtklib5 init_raw 初始化失败")

        self.extractor = UbxFrameExtractor()
        self.eph_cache: Dict[Tuple[str, int], CachedEphemeris] = {}
        self.pvt: Optional[PvtSnapshot] = None

        now_mono = time.monotonic()
        self.last_broadcast_mono = now_mono
        self.last_summary_mono = now_mono
        self.total_datagrams_sent = 0
        self.total_frames_sent = 0

    def close(self) -> None:
        rtk.free_raw(self.raw)
        self.sock.close()

    def send_aggregated_frames(self, frames: List[bytes], reason: str) -> Tuple[int, int]:
        """将一组 UBX 帧按 max_udp_payload 聚合成大包并经 UDP 发送，返回 (发包数, 总字节数)。"""
        if not frames:
            return 0, 0

        datagrams = pack_ubx_datagrams(frames, self.cfg.max_udp_payload)
        gap_sec = max(self.cfg.packet_gap_ms, 0) / 1000.0
        total_bytes = 0

        for idx, dgram in enumerate(datagrams):
            self.sock.sendto(dgram, self.target_addr)
            self.total_datagrams_sent += 1
            total_bytes += len(dgram)
            if gap_sec > 0 and idx + 1 < len(datagrams):
                time.sleep(gap_sec)

        self.total_frames_sent += len(frames)
        logging.debug(
            "UDP 发送 [%s] -> %s:%d | 帧数=%d, 聚合包=%d, 总字节=%dB",
            reason,
            self.cfg.target_ip,
            self.cfg.target_port,
            len(frames),
            len(datagrams),
            total_bytes,
        )
        return len(datagrams), total_bytes

    def _build_time_pos_frames(self, now_mono: float) -> Tuple[List[bytes], bool, bool]:
        frames: List[bytes] = []
        has_time = False
        has_pos = False
        if not self.cfg.send_time_pos or self.pvt is None:
            return frames, has_time, has_pos

        if self.pvt.utc_dt is not None:
            elapsed = max(0.0, now_mono - self.pvt.utc_rx_mono)
            adj_utc = self.pvt.utc_dt + dt.timedelta(seconds=elapsed)
            frames.append(build_mga_ini_time_utc(adj_utc, self.cfg.time_acc_sec))
            has_time = True

        if (
            self.pvt.lat_deg is not None
            and self.pvt.lon_deg is not None
            and self.pvt.alt_cm is not None
        ):
            frames.append(
                build_mga_ini_pos_llh(
                    self.pvt.lat_deg,
                    self.pvt.lon_deg,
                    self.pvt.alt_cm,
                    self.pvt.pos_acc_cm,
                )
            )
            has_pos = True

        return frames, has_time, has_pos

    def _handle_nav_pvt(self, frame: bytes, now_mono: float) -> None:
        try:
            msg = UBXReader.parse(frame)
        except Exception as exc:
            logging.debug("解析 NAV-PVT 失败: %s", exc)
            return

        if msg.identity != "NAV-PVT":
            return

        utc_dt: Optional[dt.datetime] = None
        if getattr(msg, "validDate", 0) and getattr(msg, "validTime", 0) and msg.year >= 2020:
            try:
                base = dt.datetime(
                    int(msg.year),
                    int(msg.month),
                    int(msg.day),
                    int(msg.hour),
                    int(msg.min),
                    int(msg.second),
                    tzinfo=dt.timezone.utc,
                )
                utc_dt = base + dt.timedelta(microseconds=int(round(int(msg.nano) / 1000.0)))
            except ValueError:
                utc_dt = None

        min_fix = 3 if self.cfg.require_3d_fix_for_pos else 2
        fix_type = int(msg.fixType)
        lat_deg: Optional[float] = None
        lon_deg: Optional[float] = None
        alt_cm: Optional[int] = None
        pos_acc_cm = self.cfg.pos_acc_cm

        if fix_type >= min_fix and not getattr(msg, "invalidLlh", 0):
            lat_deg = float(msg.lat)
            lon_deg = float(msg.lon)
            alt_cm = int(round(int(msg.height) / 10.0))
            h_acc_cm = int(round(int(msg.hAcc) / 10.0))
            pos_acc_cm = max(self.cfg.pos_acc_cm, h_acc_cm)

        self.pvt = PvtSnapshot(
            utc_dt=utc_dt,
            utc_rx_mono=now_mono,
            lat_deg=lat_deg,
            lon_deg=lon_deg,
            alt_cm=alt_cm,
            pos_acc_cm=pos_acc_cm,
            fix_type=fix_type,
            num_sv=int(msg.numSV),
        )

    def _handle_decoded_ephemeris(self, now_mono: float) -> None:
        sat = int(self.raw.ephsat)
        if sat <= 0 or sat > rtk.MAXSAT:
            return

        prn_arr = rtk.Arr1Dint(1)
        sys_id = rtk.satsys(sat, prn_arr)
        prn = int(prn_arr[0])

        eph_idx = sat - 1 + rtk.MAXSAT * int(self.raw.ephset)
        eph = self.raw.nav.eph[eph_idx]

        if self.cfg.skip_unhealthy and int(eph.svh) != 0:
            logging.debug("过滤异常健康状态卫星: sys=%d prn=%d svh=%d", sys_id, prn, int(eph.svh))
            return

        if sys_id == rtk.SYS_GPS:
            if not self.cfg.enable_gps or not (1 <= prn <= 32):
                return
            sys_name = "GPS"
            frame_bytes, iode, iodc, toe_sec = build_mga_gps_eph(prn, eph)
        elif sys_id == rtk.SYS_CMP:
            if not self.cfg.enable_bds:
                return
            if not (1 <= prn <= self.cfg.bds_max_svid):
                logging.debug("过滤超出范围的北斗卫星: BDS svId=%d (> %d)", prn, self.cfg.bds_max_svid)
                return
            sys_name = "BDS"
            frame_bytes, iode, iodc, toe_sec = build_mga_bds_eph(prn, eph)
        else:
            return

        cache_key = (sys_name, prn)
        prev = self.eph_cache.get(cache_key)
        is_new_or_iode_changed = (
            prev is None
            or prev.iode != iode
            or prev.iodc != iodc
            or prev.toe_sec != toe_sec
        )
        self.eph_cache[cache_key] = CachedEphemeris(
            sys_name=sys_name,
            sv_id=prn,
            iode=iode,
            iodc=iodc,
            toe_sec=toe_sec,
            raw_bytes=frame_bytes,
            updated_at=now_mono,
        )

        if is_new_or_iode_changed:
            gps_cnt = sum(1 for k in self.eph_cache if k[0] == "GPS")
            bds_cnt = sum(1 for k in self.eph_cache if k[0] == "BDS")
            logging.info(
                "星历更新: %s svId=%02d (IODE=%d, IODC=%d, toe=%d) | 缓存 GPS=%d BDS=%d",
                sys_name,
                prn,
                iode,
                iodc,
                toe_sec,
                gps_cnt,
                bds_cnt,
            )
            if self.cfg.immediate_on_new_eph:
                tp_frames, _, _ = self._build_time_pos_frames(now_mono)
                self.send_aggregated_frames(
                    tp_frames + [frame_bytes],
                    reason=f"IODE更新-{sys_name}#{prn:02d}",
                )

    def process_bytes(self, chunk: bytes) -> None:
        now_mono = time.monotonic()

        for b in chunk:
            if rtk.input_ubx(self.raw, b) == 2:
                self._handle_decoded_ephemeris(now_mono)

        for frame in self.extractor.feed(chunk):
            if frame[2] == 0x01 and frame[3] == 0x07:
                self._handle_nav_pvt(frame, now_mono)

    def _purge_expired_ephemerides(self, now_mono: float) -> None:
        expired = [
            key
            for key, item in self.eph_cache.items()
            if (now_mono - item.updated_at) > self.cfg.eph_max_age_sec
        ]
        for key in expired:
            del self.eph_cache[key]
            logging.info("移除过期星历缓存: %s svId=%02d", key[0], key[1])

    def maybe_full_broadcast(self) -> None:
        now_mono = time.monotonic()
        if (now_mono - self.last_broadcast_mono) < self.broadcast_interval:
            return
        self.last_broadcast_mono = now_mono
        self._purge_expired_ephemerides(now_mono)

        frames, has_time, has_pos = self._build_time_pos_frames(now_mono)
        gps_cnt = 0
        bds_cnt = 0
        for (_, _), item in sorted(self.eph_cache.items()):
            frames.append(item.raw_bytes)
            if item.sys_name == "GPS":
                gps_cnt += 1
            else:
                bds_cnt += 1

        dgram_cnt, byte_cnt = self.send_aggregated_frames(frames, reason="周期全量")

        if (now_mono - self.last_summary_mono) >= self.cfg.summary_interval_sec:
            self.last_summary_mono = now_mono
            fix_info = f"Fix={self.pvt.fix_type}, SVs={self.pvt.num_sv}" if self.pvt else "等待 NAV-PVT"
            logging.info(
                "运行汇总 -> %s:%d | 单轮 %d包/%dB (TIME=%s POS=%s GPS=%d BDS=%d) | %s | 累计 %d包/%d帧",
                self.cfg.target_ip,
                self.cfg.target_port,
                dgram_cnt,
                byte_cnt,
                "OK" if has_time else "NO",
                "OK" if has_pos else "NO",
                gps_cnt,
                bds_cnt,
                fix_info,
                self.total_datagrams_sent,
                self.total_frames_sent,
            )

    def run(self, duration_sec: Optional[float] = None) -> None:
        start_mono = time.monotonic()
        logging.info(
            "启动 9Ps 星历预热地面端 | 目标 UDP=%s:%d | 频率=%.1fHz | 聚合上限=%dB | GPS=%s BDS(<=%d)=%s",
            self.cfg.target_ip,
            self.cfg.target_port,
            self.cfg.broadcast_hz,
            self.cfg.max_udp_payload,
            self.cfg.enable_gps,
            self.cfg.bds_max_svid,
            self.cfg.enable_bds,
        )

        while True:
            if duration_sec is not None and (time.monotonic() - start_mono) >= duration_sec:
                logging.info("达到指定运行时长 (%.1fs)，正常退出。", duration_sec)
                return

            port_name = detect_ublox_port() if self.cfg.port.lower() == "auto" else self.cfg.port
            if not port_name:
                logging.warning("未检测到 u-blox USB 串口，%.1f 秒后重试...", self.cfg.reconnect_interval)
                time.sleep(self.cfg.reconnect_interval)
                continue

            ser: Optional[serial.Serial] = None
            try:
                logging.info("正在打开串口 %s (baud=%d)...", port_name, self.cfg.baudrate)
                ser = serial.Serial(
                    port=port_name,
                    baudrate=self.cfg.baudrate,
                    timeout=self.cfg.timeout,
                )
                ser.dtr = True
                ser.rts = True
                logging.info("串口 %s 打开成功，开始接收 UBX-NAV-PVT 与 UBX-RXM-SFRBX...", port_name)

                while True:
                    if duration_sec is not None and (time.monotonic() - start_mono) >= duration_sec:
                        logging.info("达到指定运行时长 (%.1fs)，正常退出。", duration_sec)
                        return
                    chunk = ser.read(4096)
                    if chunk:
                        self.process_bytes(chunk)
                    self.maybe_full_broadcast()

            except serial.SerialException as exc:
                logging.error(
                    "串口 %s 读写异常（请确认 u-center 未占用该端口）: %s，%.1f 秒后重试...",
                    port_name,
                    exc,
                    self.cfg.reconnect_interval,
                )
                time.sleep(self.cfg.reconnect_interval)
            finally:
                if ser is not None and ser.is_open:
                    ser.close()
                    logging.info("已关闭串口 %s。", port_name)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="雷迅 C-RTK 9Ps 星历解码与聚合 UBX-MGA UDP 广播程序")
    parser.add_argument(
        "-c",
        "--config",
        type=Path,
        default=Path(__file__).with_name("config.ini"),
        help="INI 配置文件路径（默认同目录 config.ini）",
    )
    parser.add_argument("--port", type=str, default=None, help="覆盖配置文件中的串口号（如 COM9 或 auto）")
    parser.add_argument("--ip", type=str, default=None, help="覆盖目标 UDP IP")
    parser.add_argument("--udp-port", type=int, default=None, help="覆盖目标 UDP 端口")
    parser.add_argument("--hz", type=float, default=None, help="覆盖全量广播频率（Hz）")
    parser.add_argument("--max-payload", type=int, default=None, help="覆盖聚合 UDP 单包字节上限")
    parser.add_argument("--duration", type=float, default=None, help="可选：运行指定秒数后自动退出（用于测试）")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    cfg = load_config(args.config)
    if args.port:
        cfg.port = args.port
    if args.ip:
        cfg.target_ip = args.ip
    if args.udp_port:
        cfg.target_port = args.udp_port
    if args.hz is not None:
        if args.hz <= 0:
            raise ValueError("--hz 必须大于 0")
        cfg.broadcast_hz = args.hz
    if args.max_payload is not None:
        if args.max_payload < 128:
            raise ValueError("--max-payload 必须 >= 128")
        cfg.max_udp_payload = args.max_payload

    logging.basicConfig(
        level=getattr(logging, cfg.log_level, logging.INFO),
        format="%(asctime)s [%(levelname)s] %(message)s",
        datefmt="%H:%M:%S",
    )

    broadcaster = EphemerisBroadcaster(cfg)
    try:
        broadcaster.run(duration_sec=args.duration)
    except KeyboardInterrupt:
        logging.info("收到 Ctrl+C，正在退出...")
    finally:
        broadcaster.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
