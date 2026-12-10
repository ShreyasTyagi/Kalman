#!/usr/bin/env python3
"""
Step 3 — Receive state-only 24 B packets from GAP8 (`pulp-state-wifi-min` INFERENCE=0)
over Wi-Fi to verify `STM32 -> UART1 -> GAP8 -> CPX SPI -> NINA Wi-Fi -> Laptop`.

Usage:
  .venv/bin/python server/state_wifi_check.py --host aideck.local --port 5000
"""

from __future__ import annotations

import argparse
from collections import deque
import csv
from datetime import datetime
import math
from pathlib import Path
import socket
import statistics
import struct
import sys
import time


CPX_VERSION = 0
CPX_F_APP = 0x05
CPX_TCP_MAX_PAYLOAD = 4088
CPX_TCP_HEADER_STRUCT = struct.Struct("<HBB")
STATE_WIFI_STRUCT = struct.Struct("<IIffff")  # rx_seq, stm32_ts_ms, x, y, z, yaw_rad (24 B)
assert STATE_WIFI_STRUCT.size == 24


def recv_exact(sock: socket.socket, n: int) -> bytes | None:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


def iter_state_packets(host: str, port: int):
    while True:
        print(f"[wifi] Connecting to {host}:{port} ...", flush=True)
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.setsockopt(socket.SOL_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(5.0)
            sock.connect((host, port))
            sock.settimeout(None)
        except OSError as exc:
            print(f"[wifi] Connect failed ({exc}); retrying in 2s ...", flush=True)
            time.sleep(2.0)
            continue

        print(f"[wifi] Connected to {host}:{port}", flush=True)
        with sock:
            while True:
                try:
                    hdr = recv_exact(sock, CPX_TCP_HEADER_STRUCT.size)
                    if hdr is None:
                        print("[wifi] Closed by AI-deck", flush=True)
                        break
                    length, _b0, b1 = CPX_TCP_HEADER_STRUCT.unpack(hdr)
                    if length > CPX_TCP_MAX_PAYLOAD:
                        break
                    payload = recv_exact(sock, length)
                    if payload is None:
                        break
                except OSError as exc:
                    print(f"[wifi] Socket error ({exc}); reconnecting", flush=True)
                    break

                fn = b1 & 0x3F
                ver = (b1 >> 6) & 0x03
                if ver == CPX_VERSION and fn == CPX_F_APP and len(payload) == STATE_WIFI_STRUCT.size:
                    yield STATE_WIFI_STRUCT.unpack(payload)


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description="Verify 24B STM32->GAP8->Wi-Fi state stream")
    parser.add_argument("--host", default="aideck.local")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--log", default=None)
    args = parser.parse_args(argv)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = Path(args.log or f"server/logs/state_wifi_{stamp}.csv")
    log_path.parent.mkdir(parents=True, exist_ok=True)

    win = deque()
    dts_ms: list[int] = []
    last_seq: int | None = None
    last_ts: int | None = None
    dropped_seq = 0
    count = 0

    print(f"[log]  Saving state trace to {log_path}", flush=True)
    with log_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(("host_time_s", "rx_seq", "stm32_ts_ms", "stm32_dt_ms", "x_m", "y_m", "z_m", "yaw_deg", "fps_1s"))

        try:
            for rx_seq, ts_ms, x, y, z, yaw_rad in iter_state_packets(args.host, args.port):
                if rx_seq == 0 and ts_ms == 0:
                    print("[gap8] Received GAP8 boot-alive packet (waiting for STM32 24B UART frames ...)", flush=True)
                    continue

                now_m = time.monotonic()
                win.append(now_m)
                while win and win[0] < now_m - 1.0:
                    win.popleft()
                fps = float(len(win))

                dt_ms = 0 if last_ts is None else ((ts_ms - last_ts) & 0xFFFFFFFF)
                if last_ts is not None:
                    dts_ms.append(dt_ms)
                if last_seq is not None and rx_seq > last_seq + 1:
                    dropped_seq += rx_seq - last_seq - 1

                last_ts = ts_ms
                last_seq = rx_seq
                count += 1
                yaw_deg = math.degrees(yaw_rad)

                w.writerow((f"{time.time():.6f}", rx_seq, ts_ms, dt_ms, f"{x:.4f}", f"{y:.4f}", f"{z:.4f}", f"{yaw_deg:.2f}", f"{fps:.1f}"))
                f.flush()

                print(
                    f"[#{rx_seq:05d}] ts={ts_ms:8d} ms (dt={dt_ms:3d} ms) | "
                    f"x={x:+.3f} y={y:+.3f} z={z:+.3f} m  yaw={yaw_deg:+6.1f} deg | "
                    f"{fps:4.1f} Hz",
                    flush=True,
                )
        except KeyboardInterrupt:
            print(f"\n[done] Received {count} state packets (dropped_seq={dropped_seq}).", flush=True)
            if dts_ms:
                print(
                    f"[stat] stm32_dt_ms: min={min(dts_ms)}  median={statistics.median(dts_ms):.1f}  "
                    f"max={max(dts_ms)}  |  saved: {log_path}",
                    flush=True,
                )

    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
