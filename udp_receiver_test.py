"""
聚合 UBX-MGA UDP 包接收与校验工具。

支持单包内包含一条或多条连续拼接的 UBX-MGA 二进制帧，使用 pyubx2 逐帧校验帧头、
校验和与字段数值，并检测是否存在帧截断或尾部脏字节。
"""

from __future__ import annotations

import argparse
import io
import socket
import time
from collections import Counter

from pyubx2 import SET, UBXReader


def parse_aggregated_datagram(data: bytes) -> tuple[list, int]:
    """解析单个 UDP 聚合包中的所有 UBX 帧，返回 (解析后的消息列表, 剩余未解析字节数)。"""
    stream = io.BytesIO(data)
    reader = UBXReader(stream, msgmode=SET, quitonerror=2)
    msgs = []
    for _, parsed in reader:
        if parsed is not None:
            msgs.append(parsed)
    remaining = len(data) - stream.tell()
    return msgs, remaining


def main() -> None:
    parser = argparse.ArgumentParser(description="聚合 UBX-MGA UDP 接收与协议校验工具")
    parser.add_argument("--bind-ip", default="0.0.0.0", help="本地监听 IP（默认 0.0.0.0）")
    parser.add_argument("--port", type=int, default=14560, help="本地监听 UDP 端口（默认 14560）")
    parser.add_argument("--duration", type=float, default=0.0, help="运行时长（秒），0 表示持续运行")
    parser.add_argument("-v", "--verbose", action="store_true", help="逐帧打印每个聚合包内部的 UBX-MGA 明细")
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((args.bind_ip, args.port))
    sock.settimeout(0.5)
    print(f"正在监听 UDP {args.bind_ip}:{args.port}，等待聚合 UBX-MGA 数据包...")

    datagram_count = 0
    error_count = 0
    frame_counts: Counter[str] = Counter()
    sv_seen: dict[str, set[int]] = {"MGA-GPS-EPH": set(), "MGA-BDS-EPH": set()}
    start = time.monotonic()

    try:
        while True:
            if args.duration > 0 and (time.monotonic() - start) >= args.duration:
                break
            try:
                data, addr = sock.recvfrom(65535)
            except socket.timeout:
                continue

            datagram_count += 1
            try:
                msgs, remaining = parse_aggregated_datagram(data)
            except Exception as exc:
                error_count += 1
                print(f"[ERROR] UDP 包 #{datagram_count} ({len(data)}B, 来自 {addr}) 解析失败: {exc}")
                continue

            if remaining != 0:
                error_count += 1
                print(f"[WARN] UDP 包 #{datagram_count} ({len(data)}B) 存在 {remaining}B 尾部未解析字节")

            per_pkt = Counter()
            for msg in msgs:
                frame_counts[msg.identity] += 1
                per_pkt[msg.identity] += 1
                if msg.identity == "MGA-GPS-EPH":
                    sv_seen["MGA-GPS-EPH"].add(msg.svId)
                elif msg.identity == "MGA-BDS-EPH":
                    sv_seen["MGA-BDS-EPH"].add(msg.svId)

            print(
                f"[OK] UDP #{datagram_count:04d} ({len(data):4d}B, {len(msgs):2d} 帧) "
                f"TIME={per_pkt['MGA-INI-TIME-UTC']} POS={per_pkt['MGA-INI-POS-LLH']} "
                f"GPS={per_pkt['MGA-GPS-EPH']} BDS={per_pkt['MGA-BDS-EPH']}"
            )

            if args.verbose:
                for msg in msgs:
                    if msg.identity == "MGA-INI-TIME-UTC":
                        print(
                            f"     - {msg.identity:16s} "
                            f"{msg.year:04d}-{msg.month:02d}-{msg.day:02d} "
                            f"{msg.hour:02d}:{msg.minute:02d}:{msg.second:02d}.{msg.ns // 1_000_000:03d} UTC "
                            f"tAccS={msg.tAccS}s"
                        )
                    elif msg.identity == "MGA-INI-POS-LLH":
                        print(
                            f"     - {msg.identity:16s} "
                            f"lat={msg.lat:.7f}, lon={msg.lon:.7f}, alt={msg.alt}cm, posAcc={msg.posAcc}cm"
                        )
                    elif msg.identity == "MGA-GPS-EPH":
                        print(
                            f"     - {msg.identity:16s} "
                            f"svId={msg.svId:02d} iodc={msg.iodc} toc={msg.toc} toe={msg.toe} "
                            f"sqrtA={msg.sqrtA:.3f} e={msg.e:.6f} fit={msg.fitInterval} hlth={msg.svHealth}"
                        )
                    elif msg.identity == "MGA-BDS-EPH":
                        print(
                            f"     - {msg.identity:16s} "
                            f"svId={msg.svId:02d} IODE={msg.IODE} IODC={msg.IODC} toc={msg.toc} toe={msg.toe} "
                            f"sqrtA={msg.sqrtA:.3f} e={msg.e:.6f} TGD1={msg.TGD1:.1f}ns SatH1={msg.SatH1}"
                        )
                    else:
                        print(f"     - {msg.identity:16s} {msg}")
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
        print("\n=== 接收汇总 ===")
        print(f"  UDP 聚合包总数 : {datagram_count} (异常: {error_count})")
        for k, v in sorted(frame_counts.items()):
            extra = ""
            if k in sv_seen:
                extra = f" (卫星列表: {sorted(sv_seen[k])})"
            print(f"  {k:18s}: {v} 帧{extra}")


if __name__ == "__main__":
    main()
