#!/usr/bin/env python3
"""
World-frame Frontnet Kalman filter server with local web UI dashboard and
full end-to-end verification logging + statistical reporting.

1. Connects to Crazyflie over Crazyradio PA (single radio owner for AppChannel,
   flight takeoff/hover/tracking/estop control, and live STM32 telemetry logs
   including round-trip echo of kfWorld.x/y/z/phi).
2. Serves a local offline web dashboard (default http://127.0.0.1:8080) showing
   connected drone status, live flight data, top-down world map, Takeoff & Hover
   (kfWorld.fly), Enable Tracking (frontnet.enable_control), and Emergency Stop.
3. Connects over Wi-Fi TCP to the AI-deck NINA ESP32 CPX bridge (port 5000),
   receives 48 B CPX_F_APP packets (32 B state_msg_t + 16 B raw inference),
   runs exact Frontnet world transform + Frontnet KF, sends 16 B filtered world
   pose (x, y, z, phi) over Crazyradio AppChannel, and logs all 38 fields to CSV.
4. On exit (Ctrl+C), automatically computes and saves the full statistical
   analysis report (<log>_stats.json + <log>_report.html) via analyze_log.py.
"""

from __future__ import annotations

import argparse
from collections import deque
import csv
from dataclasses import asdict, dataclass
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import socket
import struct
import sys
import threading
import time
from typing import Callable, Optional

from analyze_log import write_reports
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
WORLD_INFERENCE_STRUCT = struct.Struct("<Ihhhhhhhhhihhhffff")          # 32 B (!STA) + 16 B = 48 B
WORLD_INFERENCE_INSTR_STRUCT = struct.Struct("<IhhhhhhhhhihhhffffII")  # 48 B + gap_cnn_us + pose_age_us = 56 B
MIN_POSE_INFERENCE_STRUCT = struct.Struct("<Iffffffff")                # 20 B (ts,x,y,z,yaw) + 16 B = 36 B
MIN_POSE_INFERENCE_INSTR_STRUCT = struct.Struct("<IffffffffII")        # 36 B + gap_cnn_us + pose_age_us = 44 B
FILTERED_POSE_STRUCT = struct.Struct("<ffff")                          # 16 B
FILTERED_POSE_STAMPED_STRUCT = struct.Struct("<ffffI")                 # 16 B + src_ts_ms = 20 B

assert CPX_TCP_HEADER_STRUCT.size == 4
assert WORLD_INFERENCE_STRUCT.size == 48
assert WORLD_INFERENCE_INSTR_STRUCT.size == 56
assert MIN_POSE_INFERENCE_STRUCT.size == 36
assert MIN_POSE_INFERENCE_INSTR_STRUCT.size == 44
assert FILTERED_POSE_STRUCT.size == 16
assert FILTERED_POSE_STAMPED_STRUCT.size == 20

UART_WIRE_MS_004 = (24.0 * 10.0 / 115200.0) * 1000.0  # 2.0833 ms @ 115200 8N1
UART_WIRE_MS_003 = (40.0 * 10.0 / 115200.0) * 1000.0  # 3.4722 ms @ 115200 8N1
HIMAX_CAPTURE_MS = 16.71                               # 10.00 ms exposure + 6.71 ms readout

DEFAULT_HOST = "aideck.local"
DEFAULT_PORT = 5000
DEFAULT_URI = "radio://0/80/2M/E7E7E7E7E7"
DEFAULT_UI_PORT = 8080
DEFAULT_DESIRED_DIST = 1.50

DASHBOARD_HTML_PATH = Path(__file__).resolve().parent / "dashboard.html"

CSV_COLUMNS = (
    "seq",
    "host_time_s",
    "host_dt_ms",
    "fps_inst",
    "stm32_ts_ms",
    "stm32_dt_ms",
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
    "tgt_x",
    "tgt_y",
    "stm32_tx_cnt",
    "stm32_rx_cnt",
    "stm32_filt_x",
    "stm32_filt_y",
    "stm32_filt_z",
    "stm32_filt_phi",
    "stm32_cmd_vx",
    "stm32_cmd_vy",
    "stm32_cmd_yaw",
    "stm32_state",
    "stm32_fresh",
    "vbat",
    "gap_cnn_ms",
    "pose_age_ms",
    "uart_wire_ms",
    "kf_ms",
    "stm32_rtt_ms",
    "stm32_cmd_ms",
    "stm32_echo_ts_ms",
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
    gap_cnn_us: int = 0
    pose_age_us: int = 0
    uart_wire_ms: float = UART_WIRE_MS_004


@dataclass
class DashboardSnapshot:
    uri: str = DEFAULT_URI
    radio_connected: bool = False
    wifi_host: str = DEFAULT_HOST
    wifi_port: int = DEFAULT_PORT
    wifi_connected: bool = False
    fps: float = 0.0
    rx_count: int = 0
    skipped_zero_ts: int = 0

    fly: int = 0
    enable_control: int = 0
    fsm_state: int = 0
    fresh: int = 0
    vbat: float = 0.0
    stm32_tx_cnt: int = 0
    stm32_rx_cnt: int = 0
    stm32_filt_x: float = 0.0
    stm32_filt_y: float = 0.0
    stm32_filt_z: float = 0.0
    stm32_filt_phi: float = 0.0
    cmd_vx: float = 0.0
    cmd_vy: float = 0.0
    cmd_yaw: float = 0.0
    cmd_ztgt: float = 0.0

    drone_x: float = 0.0
    drone_y: float = 0.0
    drone_z: float = 0.0
    drone_yaw: float = 0.0  # [rad]

    inf_x: float = 0.0
    inf_y: float = 0.0
    inf_z: float = 0.0
    inf_phi: float = 0.0

    raw_world_x: float = 0.0
    raw_world_y: float = 0.0
    raw_world_z: float = 0.0
    raw_world_yaw: float = 0.0

    filt_x: float = 0.0
    filt_y: float = 0.0
    filt_z: float = 0.0
    filt_phi: float = 0.0
    filt_vx: float = 0.0
    filt_vy: float = 0.0
    tgt_x: float = 0.0
    tgt_y: float = 0.0

    gap_cnn_ms: float = 0.0
    pose_age_ms: float = 0.0
    kf_ms: float = 0.0
    stm32_rtt_ms: int = 0
    stm32_cmd_ms: float = 0.0
    stm32_echo_ts_ms: int = 0
    cap_to_cmd_ms: float = 0.0
    exposure_to_cmd_ms: float = 0.0


class DashboardHub:
    """Thread-safe telemetry state + flight control callbacks for the local web UI."""

    def __init__(
        self,
        uri: str,
        wifi_host: str,
        wifi_port: int,
        set_fly_cb: Optional[Callable[[bool], None]] = None,
        set_tracking_cb: Optional[Callable[[bool], None]] = None,
        estop_cb: Optional[Callable[[], None]] = None,
    ) -> None:
        self._lock = threading.Lock()
        self.snap = DashboardSnapshot(uri=uri, wifi_host=wifi_host, wifi_port=wifi_port)
        self._set_fly_cb = set_fly_cb
        self._set_tracking_cb = set_tracking_cb
        self._estop_cb = estop_cb
        self._packet_times: deque[float] = deque()
        self._sent_by_ts: dict[int, tuple[float, float, float]] = {}
        self._sent_ts_order: deque[int] = deque()

    def update_fields(self, **kwargs) -> None:
        with self._lock:
            for k, v in kwargs.items():
                setattr(self.snap, k, v)

    def record_sent_timing(
        self,
        stm32_ts_ms: int,
        uart_wire_ms: float,
        pose_age_ms: float,
        gap_cnn_ms: float,
    ) -> None:
        with self._lock:
            if stm32_ts_ms not in self._sent_by_ts:
                self._sent_ts_order.append(stm32_ts_ms)
                while len(self._sent_ts_order) > 512:
                    old = self._sent_ts_order.popleft()
                    self._sent_by_ts.pop(old, None)
            self._sent_by_ts[stm32_ts_ms] = (uart_wire_ms, pose_age_ms, gap_cnn_ms)

    def update_stm32_echo(self, **kwargs) -> None:
        with self._lock:
            for k, v in kwargs.items():
                setattr(self.snap, k, v)
            echo_ts = self.snap.stm32_echo_ts_ms
            if echo_ts > 0 and echo_ts in self._sent_by_ts:
                uart_wire_ms, pose_age_ms, _ = self._sent_by_ts[echo_ts]
                cap_to_cmd = float(self.snap.stm32_rtt_ms) - uart_wire_ms - pose_age_ms
                self.snap.cap_to_cmd_ms = cap_to_cmd
                self.snap.exposure_to_cmd_ms = HIMAX_CAPTURE_MS + cap_to_cmd

    def read_stm32_telemetry(self) -> dict:
        with self._lock:
            return {
                "stm32_tx_cnt": self.snap.stm32_tx_cnt,
                "stm32_rx_cnt": self.snap.stm32_rx_cnt,
                "stm32_filt_x": self.snap.stm32_filt_x,
                "stm32_filt_y": self.snap.stm32_filt_y,
                "stm32_filt_z": self.snap.stm32_filt_z,
                "stm32_filt_phi": self.snap.stm32_filt_phi,
                "cmd_vx": self.snap.cmd_vx,
                "cmd_vy": self.snap.cmd_vy,
                "cmd_yaw": self.snap.cmd_yaw,
                "fsm_state": self.snap.fsm_state,
                "fresh": self.snap.fresh,
                "vbat": self.snap.vbat,
                "stm32_rtt_ms": self.snap.stm32_rtt_ms,
                "stm32_cmd_ms": self.snap.stm32_cmd_ms,
                "stm32_echo_ts_ms": self.snap.stm32_echo_ts_ms,
                "cap_to_cmd_ms": self.snap.cap_to_cmd_ms,
                "exposure_to_cmd_ms": self.snap.exposure_to_cmd_ms,
            }

    def record_zero_ts_packet(self, pkt: WorldInferencePacket, skipped_zero_ts: int) -> None:
        now = time.monotonic()
        with self._lock:
            self._packet_times.append(now)
            cutoff = now - 1.0
            while self._packet_times and self._packet_times[0] < cutoff:
                self._packet_times.popleft()
            self.snap.fps = float(len(self._packet_times))
            self.snap.skipped_zero_ts = skipped_zero_ts
            self.snap.inf_x = pkt.inf_x
            self.snap.inf_y = pkt.inf_y
            self.snap.inf_z = pkt.inf_z
            self.snap.inf_phi = pkt.inf_phi

    def record_packet(
        self,
        pkt: WorldInferencePacket,
        subject_pose: Pose,
        odom: Odometry,
        tgt_x: float,
        tgt_y: float,
        rx_count: int,
        skipped_zero_ts: int,
        kf_ms: float = 0.0,
    ) -> None:
        now = time.monotonic()
        with self._lock:
            self._packet_times.append(now)
            cutoff = now - 1.0
            while self._packet_times and self._packet_times[0] < cutoff:
                self._packet_times.popleft()
            self.snap.fps = float(len(self._packet_times))
            self.snap.rx_count = rx_count
            self.snap.skipped_zero_ts = skipped_zero_ts

            self.snap.drone_x = pkt.drone_x
            self.snap.drone_y = pkt.drone_y
            self.snap.drone_z = pkt.drone_z
            self.snap.drone_yaw = pkt.drone_yaw

            self.snap.inf_x = pkt.inf_x
            self.snap.inf_y = pkt.inf_y
            self.snap.inf_z = pkt.inf_z
            self.snap.inf_phi = pkt.inf_phi

            self.snap.raw_world_x = subject_pose.position.x
            self.snap.raw_world_y = subject_pose.position.y
            self.snap.raw_world_z = subject_pose.position.z
            self.snap.raw_world_yaw = subject_pose.attitude.yaw

            self.snap.filt_x = odom.pose.position.x
            self.snap.filt_y = odom.pose.position.y
            self.snap.filt_z = odom.pose.position.z
            self.snap.filt_phi = odom.pose.attitude.yaw
            self.snap.filt_vx = odom.twist.linear.x
            self.snap.filt_vy = odom.twist.linear.y
            self.snap.tgt_x = tgt_x
            self.snap.tgt_y = tgt_y
            self.snap.gap_cnn_ms = pkt.gap_cnn_us / 1000.0
            self.snap.pose_age_ms = pkt.pose_age_us / 1000.0
            self.snap.kf_ms = kf_ms

    def snapshot_dict(self) -> dict:
        now = time.monotonic()
        with self._lock:
            cutoff = now - 1.0
            while self._packet_times and self._packet_times[0] < cutoff:
                self._packet_times.popleft()
            self.snap.fps = float(len(self._packet_times))
            return asdict(self.snap)

    def set_fly(self, enable: bool) -> None:
        if self._set_fly_cb is None:
            raise RuntimeError("Radio not connected")
        self._set_fly_cb(enable)
        with self._lock:
            self.snap.fly = 1 if enable else 0
            if not enable:
                self.snap.enable_control = 0

    def set_tracking(self, enable: bool) -> None:
        if self._set_tracking_cb is None:
            raise RuntimeError("Radio not connected")
        self._set_tracking_cb(enable)
        with self._lock:
            self.snap.enable_control = 1 if enable else 0

    def trigger_estop(self) -> None:
        if self._estop_cb is None:
            raise RuntimeError("Radio not connected")
        self._estop_cb()
        with self._lock:
            self.snap.fly = 0
            self.snap.enable_control = 0


def start_dashboard_server(hub: DashboardHub, port: int) -> ThreadingHTTPServer:
    html_bytes = DASHBOARD_HTML_PATH.read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args) -> None:
            return  # Keep terminal clean for flight logs

        def _send_json(self, code: int, payload: dict) -> None:
            body = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            if self.path in ("/", "/index.html"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html_bytes)))
                self.end_headers()
                self.wfile.write(html_bytes)
            elif self.path == "/api/state":
                self._send_json(200, hub.snapshot_dict())
            else:
                self.send_error(404)

        def do_POST(self) -> None:
            try:
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length) if length > 0 else b"{}"
                if self.path == "/api/fly":
                    data = json.loads(raw.decode("utf-8"))
                    enable = bool(data.get("enable", False))
                    hub.set_fly(enable)
                    print(f"[ui] kfWorld.fly -> {int(enable)}", flush=True)
                    self._send_json(200, {"ok": True, "enable": enable})
                elif self.path == "/api/tracking":
                    data = json.loads(raw.decode("utf-8"))
                    enable = bool(data.get("enable", False))
                    hub.set_tracking(enable)
                    print(f"[ui] frontnet.enable_control -> {int(enable)}", flush=True)
                    self._send_json(200, {"ok": True, "enable": enable})
                elif self.path == "/api/estop":
                    hub.trigger_estop()
                    print("[ui] EMERGENCY STOP triggered", flush=True)
                    self._send_json(200, {"ok": True})
                else:
                    self.send_error(404)
            except Exception as exc:
                self._send_json(500, {"ok": False, "error": str(exc)})

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server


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
    """Unpack 36/44 B (004) or 48/56 B (003) CPX_F_APP world-inference packets."""
    plen = len(payload)
    if plen in (MIN_POSE_INFERENCE_STRUCT.size, MIN_POSE_INFERENCE_INSTR_STRUCT.size):
        st = (
            MIN_POSE_INFERENCE_INSTR_STRUCT
            if plen == MIN_POSE_INFERENCE_INSTR_STRUCT.size
            else MIN_POSE_INFERENCE_STRUCT
        )
        fields = st.unpack(payload)
        return WorldInferencePacket(
            stm32_ts_ms=fields[0],
            drone_x=fields[1],
            drone_y=fields[2],
            drone_z=fields[3],
            drone_yaw=fields[4],
            inf_x=fields[5],
            inf_y=fields[6],
            inf_z=fields[7],
            inf_phi=fields[8],
            gap_cnn_us=fields[9] if len(fields) > 9 else 0,
            pose_age_us=fields[10] if len(fields) > 10 else 0,
            uart_wire_ms=UART_WIRE_MS_004,
        )

    st = (
        WORLD_INFERENCE_INSTR_STRUCT
        if plen == WORLD_INFERENCE_INSTR_STRUCT.size
        else WORLD_INFERENCE_STRUCT
    )
    fields = st.unpack(payload)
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
        gap_cnn_us=fields[18] if len(fields) > 18 else 0,
        pose_age_us=fields[19] if len(fields) > 19 else 0,
        uart_wire_ms=UART_WIRE_MS_003,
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


def pack_filtered_pose(odom: Odometry, stm32_ts_ms: Optional[int] = None) -> bytes:
    """Pack 16 B filtered world pose or 20 B stamped pose (x, y, z, phi, src_ts_ms) for AppChannel."""
    if stm32_ts_ms is not None:
        return FILTERED_POSE_STAMPED_STRUCT.pack(
            odom.pose.position.x,
            odom.pose.position.y,
            odom.pose.position.z,
            odom.pose.attitude.yaw,
            stm32_ts_ms & 0xFFFFFFFF,
        )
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


def iter_cpx_app_payloads(
    host: str,
    port: int,
    on_status: Optional[Callable[[bool], None]] = None,
):
    """Connect to NINA CPX TCP server and yield payloads for CPX_F_APP packets."""
    while True:
        if on_status is not None:
            on_status(False)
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

        if on_status is not None:
            on_status(True)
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
                if function == CPX_F_APP and len(payload) in (
                    WORLD_INFERENCE_STRUCT.size,
                    WORLD_INFERENCE_INSTR_STRUCT.size,
                    MIN_POSE_INFERENCE_STRUCT.size,
                    MIN_POSE_INFERENCE_INSTR_STRUCT.size,
                ):
                    yield payload


class WorldKfProcessor:
    """Stateful packet processor: 36/44/48/56 B -> world transform -> Frontnet KF -> 16/20 B + 47-col CSV."""

    def __init__(
        self,
        send_pose: Callable[[bytes], None],
        csv_writer: Optional[csv.writer] = None,
        csv_file=None,
        csv_path: Optional[Path] = None,
        kf: Optional[FrontnetKf] = None,
        hub: Optional[DashboardHub] = None,
        use_stamped_pose: Optional[Callable[[], bool]] = None,
        can_log: Optional[Callable[[], bool]] = None,
    ) -> None:
        self.kf = kf if kf is not None else frontnet_kf_default_config()
        self.send_pose = send_pose
        self.csv_writer = csv_writer
        self.csv_file = csv_file
        self.csv_path = csv_path
        self.hub = hub
        self.use_stamped_pose = use_stamped_pose
        self.can_log = can_log
        self._csv_started: bool = can_log is None
        self._last_ts_ms: Optional[int] = None
        self._last_host_t: Optional[float] = None
        self._last_csv_ts_ms: Optional[int] = None
        self._last_csv_host_t: Optional[float] = None
        self._t_sec: float = 0.0
        self.rx_count: int = 0
        self.logged_count: int = 0
        self.skipped_zero_ts: int = 0
        self.last_kf_ms: float = 0.0
        self.last_gap_cnn_ms: float = 0.0

    def close_csv(self) -> None:
        if self.csv_file is not None:
            try:
                self.csv_file.close()
            finally:
                self.csv_file = None
                self.csv_writer = None

    def handle_payload(self, payload: bytes) -> Optional[Odometry]:
        now_host_t = time.time()
        pkt = unpack_world_inference(payload)

        # Ignore packets before the first STM32 !STA arrives (still update UI FPS + raw inf)
        if pkt.stm32_ts_ms == 0:
            self.skipped_zero_ts += 1
            if self.hub is not None:
                self.hub.record_zero_ts_packet(pkt, self.skipped_zero_ts)
            if self.skipped_zero_ts == 1 or (self.skipped_zero_ts % 60) == 0:
                print(
                    f"[warn] GAP8 Wi-Fi active (skipped {self.skipped_zero_ts} pkts with stm32_ts_ms=0; "
                    f"inf=({pkt.inf_x:+.2f}, {pkt.inf_y:+.2f}, {pkt.inf_z:+.2f}, {pkt.inf_phi:+.2f})) "
                    f"— waiting for STM32 !STA over UART1 ...",
                    flush=True,
                )
            return None

        if self._last_ts_ms is None:
            stm32_dt_ms = 0
            self._t_sec = pkt.stm32_ts_ms / 1000.0
        else:
            stm32_dt_ms = (pkt.stm32_ts_ms - self._last_ts_ms) & 0xFFFFFFFF
            self._t_sec += stm32_dt_ms / 1000.0
        self._last_ts_ms = pkt.stm32_ts_ms

        if self._last_host_t is None:
            host_dt_ms = 0.0
            fps_inst = 0.0
        else:
            host_dt_ms = (now_host_t - self._last_host_t) * 1000.0
            fps_inst = (1000.0 / host_dt_ms) if host_dt_ms > 0.0 else 0.0
        self._last_host_t = now_host_t

        t_kf0 = time.perf_counter()
        subject_pose = compute_subject_pose_in_odom_frame(pkt, self._t_sec)
        odom = frontnet_kf_update(self.kf, subject_pose)
        stamped = bool(self.use_stamped_pose and self.use_stamped_pose())
        pose_bytes = pack_filtered_pose(odom, pkt.stm32_ts_ms if stamped else None)
        kf_ms = (time.perf_counter() - t_kf0) * 1000.0

        gap_cnn_ms = pkt.gap_cnn_us / 1000.0
        pose_age_ms = pkt.pose_age_us / 1000.0
        self.last_kf_ms = kf_ms
        self.last_gap_cnn_ms = gap_cnn_ms

        if self.hub is not None:
            self.hub.record_sent_timing(pkt.stm32_ts_ms, pkt.uart_wire_ms, pose_age_ms, gap_cnn_ms)

        self.send_pose(pose_bytes)
        self.rx_count += 1

        fx = odom.pose.position.x
        fy = odom.pose.position.y
        fphi = odom.pose.attitude.yaw
        tgt_x = fx + DEFAULT_DESIRED_DIST * math.cos(fphi)
        tgt_y = fy + DEFAULT_DESIRED_DIST * math.sin(fphi)

        if self.hub is not None:
            self.hub.record_packet(
                pkt,
                subject_pose,
                odom,
                tgt_x,
                tgt_y,
                self.rx_count,
                self.skipped_zero_ts,
                kf_ms=kf_ms,
            )
            stm32_tel = self.hub.read_stm32_telemetry()
        else:
            stm32_tel = {
                "stm32_tx_cnt": 0, "stm32_rx_cnt": 0,
                "stm32_filt_x": 0.0, "stm32_filt_y": 0.0, "stm32_filt_z": 0.0, "stm32_filt_phi": 0.0,
                "cmd_vx": 0.0, "cmd_vy": 0.0, "cmd_yaw": 0.0,
                "fsm_state": 0, "fresh": 0, "vbat": 0.0,
                "stm32_rtt_ms": 0, "stm32_cmd_ms": 0.0, "stm32_echo_ts_ms": 0,
            }

        if not self._csv_started and (self.can_log is None or self.can_log()):
            self._csv_started = True

        if self._csv_started and self.csv_writer is None and self.csv_path is not None:
            self.csv_path.parent.mkdir(parents=True, exist_ok=True)
            self.csv_file = self.csv_path.open("w", newline="", encoding="utf-8")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(CSV_COLUMNS)
            self.csv_file.flush()
            print(f"[log]   Radio connected — writing verification CSV to {self.csv_path}", flush=True)

        if self._csv_started and self.csv_writer is not None:
            self.logged_count += 1
            if self._last_csv_host_t is None:
                csv_host_dt_ms = 0.0
                csv_fps_inst = 0.0
            else:
                csv_host_dt_ms = (now_host_t - self._last_csv_host_t) * 1000.0
                csv_fps_inst = (1000.0 / csv_host_dt_ms) if csv_host_dt_ms > 0.0 else 0.0
            self._last_csv_host_t = now_host_t

            if self._last_csv_ts_ms is None:
                csv_stm32_dt_ms = 0
            else:
                csv_stm32_dt_ms = (pkt.stm32_ts_ms - self._last_csv_ts_ms) & 0xFFFFFFFF
            self._last_csv_ts_ms = pkt.stm32_ts_ms

            self.csv_writer.writerow(
                (
                    self.logged_count,
                    f"{now_host_t:.6f}",
                    f"{csv_host_dt_ms:.3f}",
                    f"{csv_fps_inst:.2f}",
                    pkt.stm32_ts_ms,
                    csv_stm32_dt_ms,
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
                    f"{fx:.4f}",
                    f"{fy:.4f}",
                    f"{odom.pose.position.z:.4f}",
                    f"{fphi:.4f}",
                    f"{odom.twist.linear.x:.4f}",
                    f"{odom.twist.linear.y:.4f}",
                    f"{odom.twist.linear.z:.4f}",
                    f"{odom.twist.angular.yaw:.4f}",
                    f"{tgt_x:.4f}",
                    f"{tgt_y:.4f}",
                    stm32_tel["stm32_tx_cnt"],
                    stm32_tel["stm32_rx_cnt"],
                    f"{stm32_tel['stm32_filt_x']:.4f}",
                    f"{stm32_tel['stm32_filt_y']:.4f}",
                    f"{stm32_tel['stm32_filt_z']:.4f}",
                    f"{stm32_tel['stm32_filt_phi']:.4f}",
                    f"{stm32_tel['cmd_vx']:.4f}",
                    f"{stm32_tel['cmd_vy']:.4f}",
                    f"{stm32_tel['cmd_yaw']:.2f}",
                    stm32_tel["fsm_state"],
                    stm32_tel["fresh"],
                    f"{stm32_tel['vbat']:.3f}",
                    f"{gap_cnn_ms:.3f}",
                    f"{pose_age_ms:.3f}",
                    f"{pkt.uart_wire_ms:.4f}",
                    f"{kf_ms:.4f}",
                    stm32_tel["stm32_rtt_ms"],
                    f"{stm32_tel['stm32_cmd_ms']:.3f}",
                    stm32_tel["stm32_echo_ts_ms"],
                )
            )
            if self.csv_file is not None:
                self.csv_file.flush()

        return odom


def _start_stm32_telemetry_logs(cf, hub: DashboardHub) -> list:
    from cflib.crazyflie.log import LogConfig

    toc = cf.log.toc.toc
    active_logs = []

    def has_var(group: str, name: str) -> bool:
        return group in toc and name in toc[group]

    # Block 1 (10 Hz, <= 22 B): FSM state, freshness, active/computed velocity commands, battery
    lc_ctrl = LogConfig(name="kf_ctrl", period_in_ms=100)
    ctrl_vars = (
        ("kfWorld", "state"),
        ("kfWorld", "fresh"),
        ("kfWorld", "vx"),
        ("kfWorld", "vy"),
        ("kfWorld", "yawCmd"),
        ("kfWorld", "zTgt"),
        ("pm", "vbat"),
    )
    added_ctrl = 0
    for grp, name in ctrl_vars:
        if has_var(grp, name):
            lc_ctrl.add_variable(f"{grp}.{name}")
            added_ctrl += 1
    if added_ctrl > 0:
        def on_ctrl(_ts, data, _conf):
            updates = {}
            if "kfWorld.state" in data:
                updates["fsm_state"] = int(data["kfWorld.state"])
            if "kfWorld.fresh" in data:
                updates["fresh"] = int(data["kfWorld.fresh"])
            if "kfWorld.vx" in data:
                updates["cmd_vx"] = float(data["kfWorld.vx"])
            if "kfWorld.vy" in data:
                updates["cmd_vy"] = float(data["kfWorld.vy"])
            if "kfWorld.yawCmd" in data:
                updates["cmd_yaw"] = float(data["kfWorld.yawCmd"])
            if "kfWorld.zTgt" in data:
                updates["cmd_ztgt"] = float(data["kfWorld.zTgt"])
            if "pm.vbat" in data:
                updates["vbat"] = float(data["pm.vbat"])
            if updates:
                hub.update_fields(**updates)

        lc_ctrl.data_received_cb.add_callback(on_ctrl)
        cf.log.add_config(lc_ctrl)
        lc_ctrl.start()
        active_logs.append(lc_ctrl)

    # Block 2 (5 Hz, <= 24 B): counters + STM32 drone pose fallback when Wi-Fi idle
    lc_cnt = LogConfig(name="kf_cnt", period_in_ms=200)
    cnt_vars = (
        ("kfWorld", "rxCnt"),
        ("kfWorld", "txCnt"),
        ("stateEstimate", "x"),
        ("stateEstimate", "y"),
        ("stateEstimate", "z"),
        ("stateEstimate", "yaw"),
    )
    added_cnt = 0
    for grp, name in cnt_vars:
        if has_var(grp, name):
            lc_cnt.add_variable(f"{grp}.{name}")
            added_cnt += 1
    if added_cnt > 0:
        def on_cnt(_ts, data, _conf):
            updates = {}
            if "kfWorld.rxCnt" in data:
                updates["stm32_rx_cnt"] = int(data["kfWorld.rxCnt"])
            if "kfWorld.txCnt" in data:
                updates["stm32_tx_cnt"] = int(data["kfWorld.txCnt"])
            if not hub.snap.wifi_connected:
                if "stateEstimate.x" in data:
                    updates["drone_x"] = float(data["stateEstimate.x"])
                if "stateEstimate.y" in data:
                    updates["drone_y"] = float(data["stateEstimate.y"])
                if "stateEstimate.z" in data:
                    updates["drone_z"] = float(data["stateEstimate.z"])
                if "stateEstimate.yaw" in data:
                    updates["drone_yaw"] = math.radians(float(data["stateEstimate.yaw"]))
            if updates:
                hub.update_fields(**updates)

        lc_cnt.data_received_cb.add_callback(on_cnt)
        cf.log.add_config(lc_cnt)
        lc_cnt.start()
        active_logs.append(lc_cnt)

    # Block 3 (10 Hz, <= 24 B): STM32 round-trip echo of filtered pose + single-clock latency telemetry
    lc_echo = LogConfig(name="kf_echo", period_in_ms=100)
    echo_vars = (
        ("kfWorld", "x"),
        ("kfWorld", "y"),
        ("kfWorld", "z"),
        ("kfWorld", "phi"),
        ("kfWorld", "rttMs"),
        ("kfWorld", "cmdUs"),
        ("kfWorld", "echoTs"),
    )
    added_echo = 0
    for grp, name in echo_vars:
        if has_var(grp, name):
            lc_echo.add_variable(f"{grp}.{name}")
            added_echo += 1
    if added_echo > 0:
        def on_echo(_ts, data, _conf):
            updates = {}
            if "kfWorld.x" in data:
                updates["stm32_filt_x"] = float(data["kfWorld.x"])
            if "kfWorld.y" in data:
                updates["stm32_filt_y"] = float(data["kfWorld.y"])
            if "kfWorld.z" in data:
                updates["stm32_filt_z"] = float(data["kfWorld.z"])
            if "kfWorld.phi" in data:
                updates["stm32_filt_phi"] = float(data["kfWorld.phi"])
            if "kfWorld.rttMs" in data:
                updates["stm32_rtt_ms"] = int(data["kfWorld.rttMs"])
            if "kfWorld.cmdUs" in data:
                updates["stm32_cmd_ms"] = float(data["kfWorld.cmdUs"]) / 1000.0
            if "kfWorld.echoTs" in data:
                updates["stm32_echo_ts_ms"] = int(data["kfWorld.echoTs"])
            if updates:
                hub.update_stm32_echo(**updates)

        lc_echo.data_received_cb.add_callback(on_echo)
        cf.log.add_config(lc_echo)
        lc_echo.start()
        active_logs.append(lc_echo)

    return active_logs


def default_log_path() -> str:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return f"server/logs/kf_world_{stamp}.csv"


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Frontnet world-frame Kalman filter server + local web dashboard"
    )
    parser.add_argument("--host", default=DEFAULT_HOST, help=f"AI-deck IP or hostname (default: {DEFAULT_HOST})")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"AI-deck CPX TCP port (default: {DEFAULT_PORT})")
    parser.add_argument("--uri", default=DEFAULT_URI, help=f"Crazyradio URI (default: {DEFAULT_URI})")
    parser.add_argument("--log", default=None, help="CSV output path (default: auto-timestamped under server/logs/)")
    parser.add_argument("--ui-port", type=int, default=DEFAULT_UI_PORT, help=f"Dashboard HTTP port (default: {DEFAULT_UI_PORT})")
    return parser.parse_args(argv)


class CrazyradioBridge:
    """Auto-reconnecting Crazyradio PA owner for AppChannel TX, params, and STM32 logs."""

    def __init__(self, uri: str, hub: DashboardHub) -> None:
        from cflib.crazyflie import Crazyflie

        cache_dir = Path("/tmp/cflib_cache")
        cache_dir.mkdir(parents=True, exist_ok=True)

        self.uri = uri
        self.hub = hub
        self.cf = Crazyflie(rw_cache=str(cache_dir))
        self._lock = threading.Lock()
        self._connected = False
        self.supports_stamped_pose: bool = False
        self._active_logs: list = []
        self._stop_event = threading.Event()
        self._need_reconnect = threading.Event()
        self._need_reconnect.set()

        self.cf.connected.add_callback(self._on_connected)
        self.cf.connection_failed.add_callback(self._on_connection_failed)
        self.cf.connection_lost.add_callback(self._on_connection_lost)
        self.cf.disconnected.add_callback(self._on_disconnected)

        self.hub._set_fly_cb = self.set_fly
        self.hub._set_tracking_cb = self.set_tracking
        self.hub._estop_cb = self.estop

        self._thread = threading.Thread(target=self._reconnect_loop, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def _on_connected(self, link_uri: str) -> None:
        toc = self.cf.log.toc.toc
        self.supports_stamped_pose = ("kfWorld" in toc and "rttMs" in toc["kfWorld"])
        try:
            logs = _start_stm32_telemetry_logs(self.cf, self.hub)
        except Exception as exc:
            print(f"[radio] Warning starting telemetry logs: {exc}", flush=True)
            logs = []
        with self._lock:
            self._active_logs = logs
            self._connected = True
        self.hub.update_fields(radio_connected=True)
        mode_msg = (
            "enabled (20B stamped AppChannel)"
            if self.supports_stamped_pose
            else "legacy (16B AppChannel)"
        )
        print(f"[radio] Connected to {link_uri} | Latency instrumentation: {mode_msg}", flush=True)

    def _on_connection_failed(self, link_uri: str, msg: str) -> None:
        self.supports_stamped_pose = False
        with self._lock:
            self._connected = False
            self._active_logs = []
        self.hub.update_fields(radio_connected=False)
        if not self._stop_event.is_set():
            first_line = msg.splitlines()[0] if msg else "unknown error"
            print(f"[radio] Connect failed on {link_uri} ({first_line}); retrying ...", flush=True)
            self._need_reconnect.set()

    def _on_connection_lost(self, link_uri: str, msg: str) -> None:
        self.supports_stamped_pose = False
        with self._lock:
            self._connected = False
            self._active_logs = []
        self.hub.update_fields(radio_connected=False)
        if not self._stop_event.is_set():
            print(f"[radio] Link lost on {link_uri} ({msg}); auto-reconnecting ...", flush=True)
            self._need_reconnect.set()

    def _on_disconnected(self, _link_uri: str) -> None:
        self.supports_stamped_pose = False
        with self._lock:
            self._connected = False
            self._active_logs = []
        self.hub.update_fields(radio_connected=False)
        if not self._stop_event.is_set():
            self._need_reconnect.set()

    def _reconnect_loop(self) -> None:
        first_attempt = True
        while not self._stop_event.is_set():
            self._need_reconnect.wait(timeout=0.5)
            if self._stop_event.is_set():
                break
            if not self._need_reconnect.is_set():
                continue
            if not first_attempt:
                if self._stop_event.wait(timeout=1.5):
                    break
            first_attempt = False
            if self._connected or self.cf.link is not None:
                continue
            self._need_reconnect.clear()
            print(f"[radio] Connecting to {self.uri} ...", flush=True)
            try:
                self.cf.open_link(self.uri)
            except Exception as exc:
                print(f"[radio] Open link error ({exc}); retrying ...", flush=True)
                self._need_reconnect.set()

    def is_connected(self) -> bool:
        return self._connected and self.cf.link is not None

    def send_pose(self, data: bytes) -> None:
        if self._connected and self.cf.link is not None:
            try:
                self.cf.appchannel.send_packet(data)
            except Exception:
                pass

    def set_fly(self, enable: bool) -> None:
        if not self._connected or self.cf.link is None:
            raise RuntimeError("Radio not connected")
        if not enable:
            try:
                self.cf.param.set_value("frontnet.enable_control", "0")
            except Exception:
                pass
        self.cf.param.set_value("kfWorld.fly", "1" if enable else "0")

    def set_tracking(self, enable: bool) -> None:
        if not self._connected or self.cf.link is None:
            raise RuntimeError("Radio not connected")
        self.cf.param.set_value("frontnet.enable_control", "1" if enable else "0")

    def estop(self) -> None:
        if self.cf.link is None:
            raise RuntimeError("Radio not connected")
        for pname, pval in (("kfWorld.fly", "0"), ("frontnet.enable_control", "0"), ("kfWorld.estop", "1")):
            try:
                self.cf.param.set_value(pname, pval)
            except Exception:
                pass
        try:
            self.cf.commander.send_stop_setpoint()
        except Exception:
            pass

    def close(self) -> None:
        self._stop_event.set()
        self._need_reconnect.set()
        with self._lock:
            logs = list(self._active_logs)
            self._active_logs = []
        if self._connected and self.cf.link is not None:
            for pname in ("frontnet.enable_control", "kfWorld.fly"):
                try:
                    self.cf.param.set_value(pname, "0")
                except Exception:
                    pass
            for lc in logs:
                try:
                    lc.stop()
                except Exception:
                    pass
        try:
            self.cf.close_link()
        except Exception:
            pass
        self.hub.update_fields(radio_connected=False)


def main(argv: list[str]) -> int:
    args = parse_args(argv)

    import cflib.crtp

    cflib.crtp.init_drivers()

    log_path = Path(args.log if args.log is not None else default_log_path())
    log_path.parent.mkdir(parents=True, exist_ok=True)

    hub = DashboardHub(uri=args.uri, wifi_host=args.host, wifi_port=args.port)
    http_server = start_dashboard_server(hub, args.ui_port)
    print(f"[ui]    Dashboard open at http://127.0.0.1:{args.ui_port}", flush=True)
    print(f"[log]   CSV target {log_path} (waiting for radio connection to start recording)", flush=True)

    radio = CrazyradioBridge(uri=args.uri, hub=hub)
    radio.start()

    recorded_packets = 0
    processor = WorldKfProcessor(
        send_pose=radio.send_pose,
        csv_path=log_path,
        hub=hub,
        use_stamped_pose=lambda: radio.supports_stamped_pose,
        can_log=radio.is_connected,
    )

    try:
        for payload in iter_cpx_app_payloads(
            args.host,
            args.port,
            on_status=lambda up: hub.update_fields(wifi_connected=up),
        ):
            odom = processor.handle_payload(payload)
            if odom is not None:
                recorded_packets = processor.logged_count
                tel = hub.read_stm32_telemetry()
                timing_str = ""
                if processor.last_gap_cnn_ms > 0.0 or tel["stm32_rtt_ms"] > 0:
                    timing_str = (
                        f" cnn={processor.last_gap_cnn_ms:.1f}ms"
                        f" kf={processor.last_kf_ms:.3f}ms"
                        f" rtt={tel['stm32_rtt_ms']}ms"
                        f" cap->cmd={tel['cap_to_cmd_ms']:.1f}ms"
                    )
                print(
                    f"[#{processor.rx_count:05d}] "
                    f"filt=({odom.pose.position.x:+.3f}, {odom.pose.position.y:+.3f}, "
                    f"{odom.pose.position.z:+.3f}, {odom.pose.attitude.yaw:+.3f}) "
                    f"vel=({odom.twist.linear.x:+.3f}, {odom.twist.linear.y:+.3f})"
                    f"{timing_str}",
                    flush=True,
                )
    except KeyboardInterrupt:
        print(
            f"\n[server] Stopping after {processor.rx_count} packets "
            f"({processor.logged_count} logged to CSV, "
            f"skipped {processor.skipped_zero_ts} zero-timestamp packets).",
            flush=True,
        )
    finally:
        processor.close_csv()
        radio.close()
        hub.update_fields(radio_connected=False, wifi_connected=False)
        http_server.shutdown()

    if recorded_packets > 0:
        write_reports(log_path, print_summary=True)
    else:
        print(f"[report] No packets recorded in {log_path}; skipping statistical report.", flush=True)

    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
