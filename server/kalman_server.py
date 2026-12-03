#!/usr/bin/env python3
"""
World-frame Frontnet Kalman filter server.

1. Connects over Wi-Fi TCP to the AI-deck NINA ESP32 CPX bridge (drone connected
   to the laptop hotspot, NINA listening on TCP port 5000).
2. Receives 48 B CPX_F_APP packets from GAP8 containing:
     - state_msg_t (32 B): latest STM32 !STA state (timestamp, pos, vel, acc, quat, rates)
     - raw Frontnet inference (16 B): x, y, z, phi
3. Converts raw inference to world (cf/odom) coordinates using the exact
   Frontnet / NanoCockpit computeSubjectPoseInOdomFrame() calculation and runs
   frontnet_kf_update() with exact upstream Frontnet defaults.
4. Sends the 16 B filtered world pose (x, y, z, phi) to the STM32 over
   Crazyradio CRTP AppChannel and logs all values to CSV for verification.
"""

from __future__ import annotations

import argparse
import csv
import math
import socket
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional

from frontnet_kf import (
    Attitude,
    FrontnetKf,
    Odometry,
    Point,
    Pose,
    frontnet_kf_default_config,
    frontnet_kf_update,
)

# CPX protocol constants (src/gap/lib/cpx/cpx_types.h, src/nina/main/cpx_wifi.c)
CPX_VERSION = 0
CPX_F_APP = 0x05
CPX_TCP_MAX_PAYLOAD = 4088  # 4092 - sizeof(cpx_tcp_header_t)

# Wire formats (little-endian, packed)
CPX_TCP_HEADER_STRUCT = struct.Struct("<HBB")
WORLD_INFERENCE_STRUCT = struct.Struct("<Ihhhhhhhhhihhhffff")  # 32 B + 16 B = 48 B
FILTERED_POSE_STRUCT = struct.Struct("<ffff")                  # 16 B

assert CPX_TCP_HEADER_STRUCT.size == 4
assert WORLD_INFERENCE_STRUCT.size == 48
assert FILTERED_POSE_STRUCT.size == 16

DEFAULT_HOST = "aideck.local"
DEFAULT_PORT = 5000
DEFAULT_URI = "radio://0/80/2M/E7E7E7E7E7"
DEFAULT_LOG = "server/kf_world_log.csv"

CSV_COLUMNS = (
    "host_time_s",
    "stm32_ts_ms",
    "drone_x",
    "drone_y",
    "drone_z",
    "drone_yaw",
    "inf_x",
    "inf_y",
    "inf_z",
    "inf_phi",
    "raw_world_x",
    "raw_world_y",
    "raw_world_z",
    "raw_world_yaw",
    "filt_x",
    "filt_y",
    "filt_z",
    "filt_phi",
    "filt_vx",
    "filt_vy",
    "filt_vz",
    "filt_vphi",
)


@dataclass(frozen=True)
class WorldInferencePacket:
    stm32_ts_ms: int
    drone_x: float      # [m]
    drone_y: float      # [m]
    drone_z: float      # [m]
    drone_yaw: float    # [rad]
    inf_x: float        # [m]
    inf_y: float        # [m]
    inf_z: float        # [m]
    inf_phi: float      # [rad]


def quatdecompress(comp: int) -> tuple[float, float, float, float]:
    """Decompress 32-bit Crazyflie quaternion to (qx, qy, qz, qw) (quatcompress.h)."""
    comp &= 0xFFFFFFFF
    q = [0.0, 0.0, 0.0, 0.0]
    mask = (1 << 9) - 1
    i_largest = (comp >> 30) & 0x3
    sum_squares = 0.0

    for i in (3, 2, 1, 0):
        if i != i_largest:
            mag = comp & mask
            negbit = (comp >> 9) & 0x1
            comp >>= 10
            val = math.sqrt(0.5) * (mag / mask)
            if negbit == 1:
                val = -val
            q[i] = val
            sum_squares += val * val

    q[i_largest] = math.sqrt(max(0.0, 1.0 - sum_squares))
    return q[0], q[1], q[2], q[3]


def quat_xyzw_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Extract yaw [rad] matching Crazyflie math3d.h :: quat2rpy()."""
    return math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz),
    )


def unpack_world_inference(payload: bytes) -> WorldInferencePacket:
    """Unpack 48-byte world_inference_packet_t sent by GAP8."""
    fields = WORLD_INFERENCE_STRUCT.unpack(payload)
    stm32_ts_ms = fields[0]
    x_mm, y_mm, z_mm = fields[1], fields[2], fields[3]
    quat_comp = fields[10]
    inf_x, inf_y, inf_z, inf_phi = fields[14], fields[15], fields[16], fields[17]

    qx, qy, qz, qw = quatdecompress(quat_comp)
    drone_yaw = quat_xyzw_to_yaw(qx, qy, qz, qw)

    return WorldInferencePacket(
        stm32_ts_ms=stm32_ts_ms,
        drone_x=x_mm / 1000.0,
        drone_y=y_mm / 1000.0,
        drone_z=z_mm / 1000.0,
        drone_yaw=drone_yaw,
        inf_x=inf_x,
        inf_y=inf_y,
        inf_z=inf_z,
        inf_phi=inf_phi,
    )


def compute_subject_pose_in_odom_frame(pkt: WorldInferencePacket, timestamp_s: float) -> Pose:
    """Exact port of NanoCockpit frontnet_main.c :: computeSubjectPoseInOdomFrame()."""
    cos_y = math.cos(pkt.drone_yaw)
    sin_y = math.sin(pkt.drone_yaw)

    return Pose(
        position=Point(
            timestamp=timestamp_s,
            x=pkt.drone_x + cos_y * pkt.inf_x - sin_y * pkt.inf_y,
            y=pkt.drone_y + sin_y * pkt.inf_x + cos_y * pkt.inf_y,
            z=pkt.drone_z + pkt.inf_z,
        ),
        attitude=Attitude(
            timestamp=timestamp_s,
            roll=0.0,
            pitch=0.0,
            yaw=pkt.drone_yaw + pkt.inf_phi + math.pi,
        ),
    )


def pack_filtered_pose(odom: Odometry) -> bytes:
    """Pack 16-byte filtered world pose (x, y, z, phi) for STM32 AppChannel."""
    return FILTERED_POSE_STRUCT.pack(
        odom.pose.position.x,
        odom.pose.position.y,
        odom.pose.position.z,
        odom.pose.attitude.yaw,
    )


def recv_exact(sock: socket.socket, n: int) -> Optional[bytes]:
    """Read exactly n bytes from a TCP socket, or return None on EOF."""
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


def iter_cpx_app_payloads(host: str, port: int):
    """Connect to NINA CPX TCP server and yield payloads for CPX_F_APP packets."""
    while True:
        print(f"[wifi] Connecting to {host}:{port} ...", flush=True)
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.setsockopt(socket.SOL_TCP, socket.TCP_NODELAY, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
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
                    hdr_bytes = recv_exact(sock, CPX_TCP_HEADER_STRUCT.size)
                    if hdr_bytes is None:
                        print("[wifi] Connection closed by AI-deck", flush=True)
                        break

                    length, b0, b1 = CPX_TCP_HEADER_STRUCT.unpack(hdr_bytes)
                    if length > CPX_TCP_MAX_PAYLOAD:
                        print(f"[wifi] Invalid CPX length {length}; reconnecting", flush=True)
                        break

                    payload = recv_exact(sock, length)
                    if payload is None:
                        print("[wifi] Connection closed mid-packet", flush=True)
                        break
                except OSError as exc:
                    print(f"[wifi] Socket error ({exc}); reconnecting", flush=True)
                    break

                function = b1 & 0x3F
                version = (b1 >> 6) & 0x03
                if version != CPX_VERSION:
                    continue
                if function == CPX_F_APP and len(payload) == WORLD_INFERENCE_STRUCT.size:
                    yield payload


class WorldKfProcessor:
    """Stateful packet processor: 48 B -> world transform -> Frontnet KF -> 16 B + CSV."""

    def __init__(
        self,
        send_pose: Callable[[bytes], None],
        csv_writer: Optional[csv.writer] = None,
        csv_file=None,
        kf: Optional[FrontnetKf] = None,
    ) -> None:
        self.kf = kf if kf is not None else frontnet_kf_default_config()
        self.send_pose = send_pose
        self.csv_writer = csv_writer
        self.csv_file = csv_file
        self._last_ts_ms: Optional[int] = None
        self._t_sec: float = 0.0
        self.rx_count: int = 0
        self.skipped_zero_ts: int = 0

    def handle_payload(self, payload: bytes) -> Optional[Odometry]:
        pkt = unpack_world_inference(payload)

        # Ignore packets before the first STM32 !STA arrives
        if pkt.stm32_ts_ms == 0:
            self.skipped_zero_ts += 1
            return None

        if self._last_ts_ms is None:
            self._t_sec = pkt.stm32_ts_ms / 1000.0
        else:
            dt_ms = (pkt.stm32_ts_ms - self._last_ts_ms) & 0xFFFFFFFF
            self._t_sec += dt_ms / 1000.0
        self._last_ts_ms = pkt.stm32_ts_ms

        subject_pose = compute_subject_pose_in_odom_frame(pkt, self._t_sec)
        odom = frontnet_kf_update(self.kf, subject_pose)

        self.send_pose(pack_filtered_pose(odom))
        self.rx_count += 1

        if self.csv_writer is not None:
            self.csv_writer.writerow(
                (
                    f"{time.time():.6f}",
                    pkt.stm32_ts_ms,
                    f"{pkt.drone_x:.4f}",
                    f"{pkt.drone_y:.4f}",
                    f"{pkt.drone_z:.4f}",
                    f"{pkt.drone_yaw:.4f}",
                    f"{pkt.inf_x:.4f}",
                    f"{pkt.inf_y:.4f}",
                    f"{pkt.inf_z:.4f}",
                    f"{pkt.inf_phi:.4f}",
                    f"{subject_pose.position.x:.4f}",
                    f"{subject_pose.position.y:.4f}",
                    f"{subject_pose.position.z:.4f}",
                    f"{subject_pose.attitude.yaw:.4f}",
                    f"{odom.pose.position.x:.4f}",
                    f"{odom.pose.position.y:.4f}",
                    f"{odom.pose.position.z:.4f}",
                    f"{odom.pose.attitude.yaw:.4f}",
                    f"{odom.twist.linear.x:.4f}",
                    f"{odom.twist.linear.y:.4f}",
                    f"{odom.twist.linear.z:.4f}",
                    f"{odom.twist.angular.yaw:.4f}",
                )
            )
            if self.csv_file is not None:
                self.csv_file.flush()

        return odom


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Frontnet world-frame Kalman filter server (Wi-Fi RX -> Crazyradio AppChannel TX)"
    )
    parser.add_argument("--host", default=DEFAULT_HOST, help=f"AI-deck IP or hostname (default: {DEFAULT_HOST})")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"AI-deck CPX TCP port (default: {DEFAULT_PORT})")
    parser.add_argument("--uri", default=DEFAULT_URI, help=f"Crazyradio URI (default: {DEFAULT_URI})")
    parser.add_argument("--log", default=DEFAULT_LOG, help=f"Verification CSV output path (default: {DEFAULT_LOG})")
    return parser.parse_args(argv)


def main(argv: list[str]) -> int:
    args = parse_args(argv)

    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

    cflib.crtp.init_drivers()

    log_path = Path(args.log)
    log_path.parent.mkdir(parents=True, exist_ok=True)

    print(f"[radio] Connecting to {args.uri} ...", flush=True)
    with log_path.open("w", newline="", encoding="utf-8") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(CSV_COLUMNS)
        csv_file.flush()

        with SyncCrazyflie(args.uri, cf=Crazyflie()) as scf:
            print(f"[radio] Connected to {args.uri}", flush=True)
            print(f"[log]   Writing verification CSV to {log_path}", flush=True)

            processor = WorldKfProcessor(
                send_pose=scf.cf.appchannel.send_packet,
                csv_writer=writer,
                csv_file=csv_file,
            )

            try:
                for payload in iter_cpx_app_payloads(args.host, args.port):
                    odom = processor.handle_payload(payload)
                    if odom is not None:
                        print(
                            f"[#{processor.rx_count:05d}] "
                            f"filt=({odom.pose.position.x:+.3f}, {odom.pose.position.y:+.3f}, "
                            f"{odom.pose.position.z:+.3f}, {odom.pose.attitude.yaw:+.3f}) "
                            f"vel=({odom.twist.linear.x:+.3f}, {odom.twist.linear.y:+.3f})",
                            flush=True,
                        )
            except KeyboardInterrupt:
                print(
                    f"\n[server] Stopped after {processor.rx_count} packets "
                    f"(skipped {processor.skipped_zero_ts} zero-timestamp packets).",
                    flush=True,
                )

    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
