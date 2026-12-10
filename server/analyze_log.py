#!/usr/bin/env python3
"""
End-to-end statistical analyzer and offline visual report generator for
FrontNet World-Frame Kalman Filter server logs.

Pure Python standard library (zero external dependencies; works offline in .venv).
Supports both the full 38-column logs (with STM32 Crazyradio round-trip echo &
controller telemetry) and earlier 22-column verification logs.

Usage:
    .venv/bin/python server/analyze_log.py server/kf_world_log.csv
"""

from __future__ import annotations

import argparse
import csv
import html
import json
import math
from pathlib import Path
import statistics
import sys
from typing import Any, Optional, Sequence


LATENCY_COLUMNS = (
    "gap_cnn_ms",
    "pose_age_ms",
    "uart_wire_ms",
    "kf_ms",
    "stm32_rtt_ms",
    "stm32_cmd_ms",
    "stm32_echo_ts_ms",
)
HIMAX_CAPTURE_MS = 16.71  # 10.00 ms exposure + 6.71 ms active readout


def normalize_angle(alpha: float) -> float:
    alpha = math.fmod(alpha, 2.0 * math.pi)
    if alpha > math.pi:
        alpha -= 2.0 * math.pi
    elif alpha < -math.pi:
        alpha += 2.0 * math.pi
    return alpha


def percentile(sorted_vals: Sequence[float], p: float) -> float:
    if not sorted_vals:
        return 0.0
    if len(sorted_vals) == 1:
        return sorted_vals[0]
    k = (len(sorted_vals) - 1) * (p / 100.0)
    f = math.floor(k)
    c = math.ceil(k)
    if f == c:
        return sorted_vals[int(k)]
    return sorted_vals[f] * (c - k) + sorted_vals[c] * (k - f)


def diff_series(vals: Sequence[float], is_angle: bool = False) -> list[float]:
    if len(vals) < 2:
        return []
    if is_angle:
        return [normalize_angle(vals[i] - vals[i - 1]) for i in range(1, len(vals))]
    return [vals[i] - vals[i - 1] for i in range(1, len(vals))]


def series_stats(vals: Sequence[float], is_angle: bool = False) -> dict[str, float]:
    n = len(vals)
    if n == 0:
        return {
            "count": 0, "mean": 0.0, "std": 0.0, "min": 0.0, "max": 0.0,
            "span": 0.0, "jitter_rms": 0.0, "allan_white_std": 0.0, "total_variation": 0.0,
        }

    if is_angle:
        # Circular mean & circular spread
        sin_m = sum(math.sin(a) for a in vals) / n
        cos_m = sum(math.cos(a) for a in vals) / n
        mean_v = math.atan2(sin_m, cos_m)
        res = [normalize_angle(a - mean_v) for a in vals]
        std_v = math.sqrt(sum(r * r for r in res) / (n - 1)) if n > 1 else 0.0
        min_v = min(vals)
        max_v = max(vals)
        span_v = max(res) - min(res)
    else:
        mean_v = statistics.mean(vals)
        std_v = statistics.stdev(vals) if n > 1 else 0.0
        min_v = min(vals)
        max_v = max(vals)
        span_v = max_v - min_v

    diffs = diff_series(vals, is_angle=is_angle)
    if diffs:
        jitter_rms = math.sqrt(sum(d * d for d in diffs) / len(diffs))
        allan_white = jitter_rms / math.sqrt(2.0)
        total_var = sum(abs(d) for d in diffs)
    else:
        jitter_rms = 0.0
        allan_white = 0.0
        total_var = 0.0

    return {
        "count": n,
        "mean": mean_v,
        "std": std_v,
        "min": min_v,
        "max": max_v,
        "span": span_v,
        "jitter_rms": jitter_rms,
        "allan_white_std": allan_white,
        "total_variation": total_var,
    }


def timing_stats(vals: Sequence[float]) -> dict[str, float]:
    if not vals:
        return {"count": 0, "mean": 0.0, "std": 0.0, "min": 0.0, "p50": 0.0, "p95": 0.0, "p99": 0.0, "max": 0.0}
    s = sorted(vals)
    return {
        "count": len(s),
        "mean": statistics.mean(s),
        "std": statistics.stdev(s) if len(s) > 1 else 0.0,
        "min": s[0],
        "p50": percentile(s, 50.0),
        "p95": percentile(s, 95.0),
        "p99": percentile(s, 99.0),
        "max": s[-1],
    }


def residual_stats(raw_vals: Sequence[float], filt_vals: Sequence[float], is_angle: bool = False) -> dict[str, float]:
    n = min(len(raw_vals), len(filt_vals))
    if n == 0:
        return {"mean_bias": 0.0, "std": 0.0, "mae": 0.0, "rmse": 0.0, "max_abs": 0.0}
    if is_angle:
        errs = [normalize_angle(raw_vals[i] - filt_vals[i]) for i in range(n)]
    else:
        errs = [raw_vals[i] - filt_vals[i] for i in range(n)]
    mean_b = statistics.mean(errs)
    std_e = statistics.stdev(errs) if n > 1 else 0.0
    mae = sum(abs(e) for e in errs) / n
    rmse = math.sqrt(sum(e * e for e in errs) / n)
    max_abs = max(abs(e) for e in errs)
    return {"mean_bias": mean_b, "std": std_e, "mae": mae, "rmse": rmse, "max_abs": max_abs}


def _col_floats(rows: list[dict[str, str]], name: str) -> list[float]:
    return [float(r[name]) for r in rows]


def _col_ints(rows: list[dict[str, str]], name: str) -> list[int]:
    return [int(float(r[name])) for r in rows]


def _extract_latency_samples(
    rows: list[dict[str, str]],
    t_rel: Sequence[float],
) -> tuple[list[float], list[float], list[float], list[dict[str, float]]]:
    """Compute per-stage and matched single-clock end-to-end latencies from 47-col CSV rows."""
    gap_cnn_all: list[float] = []
    pose_age_all: list[float] = []
    kf_all: list[float] = []
    matched: list[dict[str, float]] = []

    latest_row_by_ts: dict[int, dict[str, str]] = {}
    prev_echo_ts = 0

    for i, r in enumerate(rows):
        cnn = float(r["gap_cnn_ms"])
        age = float(r["pose_age_ms"])
        if cnn > 0.0:
            gap_cnn_all.append(cnn)
            pose_age_all.append(age)
        kf_all.append(float(r["kf_ms"]))

        ts_i = int(float(r["stm32_ts_ms"]))
        if ts_i > 0:
            latest_row_by_ts[ts_i] = r

        echo_ts = int(float(r["stm32_echo_ts_ms"]))
        rtt_ms = float(r["stm32_rtt_ms"])
        if echo_ts > 0 and echo_ts != prev_echo_ts:
            prev_echo_ts = echo_ts
            src = latest_row_by_ts.get(echo_ts)
            if src is not None:
                src_cnn = float(src["gap_cnn_ms"])
                src_kf = float(src["kf_ms"])
                cmd_ms = float(r["stm32_cmd_ms"])
                cap_to_cmd = rtt_ms - float(src["uart_wire_ms"]) - float(src["pose_age_ms"])
                wireless_sched = cap_to_cmd - src_cnn - src_kf - cmd_ms
                matched.append(
                    {
                        "t": t_rel[i],
                        "stm32_rtt_ms": rtt_ms,
                        "stm32_cmd_ms": cmd_ms,
                        "cap_to_cmd_ms": cap_to_cmd,
                        "wireless_and_sched_ms": wireless_sched,
                        "exposure_to_cmd_ms": HIMAX_CAPTURE_MS + cap_to_cmd,
                        "src_cnn_ms": src_cnn,
                    }
                )

    return gap_cnn_all, pose_age_all, kf_all, matched


def analyze_csv(csv_path: Path) -> tuple[dict[str, Any], list[dict[str, str]]]:
    with csv_path.open("r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        rows = list(reader)
        fieldnames = set(reader.fieldnames or [])

    n = len(rows)
    if n == 0:
        raise ValueError(f"Log file has 0 data rows: {csv_path}")

    host_t = _col_floats(rows, "host_time_s")
    t_rel = [t - host_t[0] for t in host_t]
    duration_s = t_rel[-1] if n > 1 else 0.0
    avg_fps = ((n - 1) / duration_s) if duration_s > 0.0 else 0.0

    host_dt_ms = [(host_t[i] - host_t[i - 1]) * 1000.0 for i in range(1, n)]
    fps_inst = [1000.0 / dt for dt in host_dt_ms if dt > 0.0]
    delayed_frames = sum(1 for dt in host_dt_ms if dt > 50.0)

    stm32_ts = _col_ints(rows, "stm32_ts_ms")
    stm32_dt_ms = [((stm32_ts[i] - stm32_ts[i - 1]) & 0xFFFFFFFF) for i in range(1, n)]
    # Treat deltas > 60s as backward/wrap anomalies
    backward_ts = sum(1 for dt in stm32_dt_ms if dt > 60000)
    duplicate_ts = sum(1 for dt in stm32_dt_ms if dt == 0)
    valid_stm32_dts = [float(dt) for dt in stm32_dt_ms if dt <= 60000]

    # Drone world state stats
    drone_stats = {
        "x": series_stats(_col_floats(rows, "drone_x")),
        "y": series_stats(_col_floats(rows, "drone_y")),
        "z": series_stats(_col_floats(rows, "drone_z")),
        "yaw_rad": series_stats(_col_floats(rows, "drone_yaw"), is_angle=True),
    }

    # Per-axis unfiltered body vs unfiltered world vs KF filtered world
    axes_spec = (
        ("x", "inf_x", "raw_world_x", "filt_x", "filt_vx", False),
        ("y", "inf_y", "raw_world_y", "filt_y", "filt_vy", False),
        ("z", "inf_z", "raw_world_z", "filt_z", "filt_vz", False),
        ("phi", "inf_phi", "raw_world_yaw", "filt_phi", "filt_vphi", True),
    )
    axes_report: dict[str, Any] = {}
    for axis, inf_col, raw_w_col, filt_col, vel_col, is_ang in axes_spec:
        inf_v = _col_floats(rows, inf_col)
        raw_w_v = _col_floats(rows, raw_w_col)
        filt_v = _col_floats(rows, filt_col)
        vel_v = _col_floats(rows, vel_col)

        s_inf = series_stats(inf_v, is_angle=is_ang)
        s_raw_w = series_stats(raw_w_v, is_angle=is_ang)
        s_filt = series_stats(filt_v, is_angle=is_ang)
        s_vel = series_stats(vel_v, is_angle=False)
        res = residual_stats(raw_w_v, filt_v, is_angle=is_ang)

        jitter_red_pct = (
            100.0 * (1.0 - s_filt["jitter_rms"] / s_raw_w["jitter_rms"])
            if s_raw_w["jitter_rms"] > 1e-9 else 0.0
        )
        tv_red_pct = (
            100.0 * (1.0 - s_filt["total_variation"] / s_raw_w["total_variation"])
            if s_raw_w["total_variation"] > 1e-9 else 0.0
        )
        axes_report[axis] = {
            "body_inference": s_inf,
            "unfiltered_world": s_raw_w,
            "filtered_world": s_filt,
            "filtered_velocity": s_vel,
            "residual_raw_minus_filt": res,
            "jitter_reduction_pct": jitter_red_pct,
            "total_variation_reduction_pct": tv_red_pct,
        }

    # Optional STM32 Crazyradio round-trip verification columns
    stm32_report: Optional[dict[str, Any]] = None
    if {"stm32_tx_cnt", "stm32_rx_cnt"}.issubset(fieldnames):
        tx_cnts = _col_ints(rows, "stm32_tx_cnt")
        rx_cnts = _col_ints(rows, "stm32_rx_cnt")

        # Measure TX rate and RX delivery between the first and last observed
        # 5 Hz Crazyradio log updates so trailing <200ms ticks don't bias rates.
        tx_change_idx = [i for i in range(n) if tx_cnts[i] > 0 and (i == 0 or tx_cnts[i] != tx_cnts[i - 1])]
        if len(tx_change_idx) >= 2:
            i0, i1 = tx_change_idx[0], tx_change_idx[-1]
            tx_delta = tx_cnts[i1] - tx_cnts[i0]
            tx_dt_s = host_t[i1] - host_t[i0]
            tx_rate_hz = (tx_delta / tx_dt_s) if tx_dt_s > 0.0 else 0.0
            tx_start, tx_end = tx_cnts[i0], tx_cnts[i1]
        else:
            nonzero_tx = [c for c in tx_cnts if c > 0]
            tx_start = nonzero_tx[0] if nonzero_tx else 0
            tx_end = nonzero_tx[-1] if nonzero_tx else 0
            tx_delta = tx_end - tx_start
            tx_rate_hz = (tx_delta / duration_s) if duration_s > 0.0 else 0.0

        rx_change_idx = [i for i in range(n) if rx_cnts[i] > 0 and (i == 0 or rx_cnts[i] != rx_cnts[i - 1])]
        if len(rx_change_idx) >= 2:
            j0, j1 = rx_change_idx[0], rx_change_idx[-1]
            rx_delta = rx_cnts[j1] - rx_cnts[j0]
            rx_window_sent = max(1, j1 - j0)
            delivery_pct = min(100.0, 100.0 * rx_delta / rx_window_sent)
            rx_start, rx_end = rx_cnts[j0], rx_cnts[j1]
        else:
            nonzero_rx = [c for c in rx_cnts if c > 0]
            rx_start = nonzero_rx[0] if nonzero_rx else 0
            rx_end = nonzero_rx[-1] if nonzero_rx else 0
            rx_delta = rx_end - rx_start
            rx_window_sent = n
            delivery_pct = (100.0 * rx_delta / n) if n > 0 else 0.0

        fresh_vals = _col_ints(rows, "stm32_fresh") if "stm32_fresh" in fieldnames else []
        fresh_pct = (100.0 * sum(1 for v in fresh_vals if v == 1) / len(fresh_vals)) if fresh_vals else 0.0

        vbat_vals = [v for v in _col_floats(rows, "vbat") if v > 0.0] if "vbat" in fieldnames else []
        vbat_summary = {
            "min": min(vbat_vals) if vbat_vals else 0.0,
            "mean": statistics.mean(vbat_vals) if vbat_vals else 0.0,
            "max": max(vbat_vals) if vbat_vals else 0.0,
        }

        # STM32 controller clamp verification
        cmd_summary = {}
        if {"stm32_cmd_vx", "stm32_cmd_vy", "stm32_cmd_yaw"}.issubset(fieldnames):
            cvx = _col_floats(rows, "stm32_cmd_vx")
            cvy = _col_floats(rows, "stm32_cmd_vy")
            cyaw = _col_floats(rows, "stm32_cmd_yaw")
            speeds = [math.hypot(x, y) for x, y in zip(cvx, cvy)]
            cmd_summary = {
                "max_horiz_speed_mps": max(speeds) if speeds else 0.0,
                "max_abs_vx_mps": max(abs(x) for x in cvx) if cvx else 0.0,
                "max_abs_vy_mps": max(abs(y) for y in cvy) if cvy else 0.0,
                "max_abs_yaw_dps": max(abs(w) for w in cyaw) if cyaw else 0.0,
                "within_clamps": (
                    (max(speeds) <= 0.255 if speeds else True)
                    and (max(abs(w) for w in cyaw) <= 25.5 if cyaw else True)
                ),
            }

        # Round-trip float echo verification: compare each STM32 echoed pose
        # against the nearest prior server-transmitted filtered pose (accounting for 200ms log period)
        echo_summary = None
        if {"stm32_filt_x", "stm32_filt_y", "stm32_filt_z", "stm32_filt_phi"}.issubset(fieldnames):
            sf_x = _col_floats(rows, "filt_x")
            sf_y = _col_floats(rows, "filt_y")
            sf_z = _col_floats(rows, "filt_z")
            sf_p = _col_floats(rows, "filt_phi")
            ef_x = _col_floats(rows, "stm32_filt_x")
            ef_y = _col_floats(rows, "stm32_filt_y")
            ef_z = _col_floats(rows, "stm32_filt_z")
            ef_p = _col_floats(rows, "stm32_filt_phi")

            matched_errs: list[float] = []
            prev_echo = None
            for i in range(n):
                cur_echo = (ef_x[i], ef_y[i], ef_z[i], ef_p[i])
                if rx_cnts[i] == 0 or cur_echo == prev_echo:
                    continue
                prev_echo = cur_echo
                # Search up to 15 preceding server packets (~0.5 s window) for the echoed value
                lo = max(0, i - 15)
                best = min(
                    max(
                        abs(cur_echo[0] - sf_x[j]),
                        abs(cur_echo[1] - sf_y[j]),
                        abs(cur_echo[2] - sf_z[j]),
                        abs(normalize_angle(cur_echo[3] - sf_p[j])),
                    )
                    for j in range(lo, i + 1)
                )
                matched_errs.append(best)

            echo_summary = {
                "unique_echo_updates": len(matched_errs),
                "max_abs_err": max(matched_errs) if matched_errs else None,
                "median_abs_err": statistics.median(matched_errs) if matched_errs else None,
                "exact_match_pct": (
                    100.0 * sum(1 for e in matched_errs if e < 1e-3) / len(matched_errs)
                    if matched_errs else 0.0
                ),
            }

        stm32_report = {
            "tx_cnt_start": tx_start,
            "tx_cnt_end": tx_end,
            "tx_cnt_delta": tx_delta,
            "tx_rate_hz": tx_rate_hz,
            "rx_cnt_start": rx_start,
            "rx_cnt_end": rx_end,
            "rx_cnt_delta": rx_delta,
            "rx_window_sent": rx_window_sent,
            "delivery_pct": delivery_pct,
            "fresh_pct": fresh_pct,
            "vbat": vbat_summary,
            "controller_commands": cmd_summary,
            "echo_verification": echo_summary,
        }

    latency_report: Optional[dict[str, Any]] = None
    if set(LATENCY_COLUMNS).issubset(fieldnames):
        gap_cnn_all, pose_age_all, kf_all, matched = _extract_latency_samples(rows, t_rel)
        latency_report = {
            "himax_capture_ms": HIMAX_CAPTURE_MS,
            "matched_rtt_samples": len(matched),
            "gap_cnn_ms": timing_stats(gap_cnn_all),
            "pose_age_ms": timing_stats(pose_age_all),
            "kf_ms": timing_stats(kf_all),
            "stm32_cmd_ms": timing_stats([m["stm32_cmd_ms"] for m in matched]),
            "stm32_rtt_ms": timing_stats([m["stm32_rtt_ms"] for m in matched]),
            "cap_to_cmd_ms": timing_stats([m["cap_to_cmd_ms"] for m in matched]),
            "wireless_and_sched_ms": timing_stats([m["wireless_and_sched_ms"] for m in matched]),
            "exposure_to_cmd_ms": timing_stats([m["exposure_to_cmd_ms"] for m in matched]),
        }

    # Automated PASS/WARN end-to-end verification checklist
    checks: list[dict[str, str]] = []

    def add_check(name: str, passed: bool, detail: str, warn_only: bool = False) -> None:
        status = "PASS" if passed else ("WARN" if warn_only else "FAIL")
        checks.append({"name": name, "status": status, "detail": detail})

    add_check(
        "Wi-Fi & GAP8 Throughput (~30 Hz)",
        avg_fps >= 25.0,
        f"{avg_fps:.2f} Hz ({n} packets over {duration_s:.2f} s; {delayed_frames} frames >50 ms)",
    )
    add_check(
        "STM32 !STA Timestamp Continuity",
        backward_ts == 0 and (len(valid_stm32_dts) == 0 or percentile(sorted(valid_stm32_dts), 95.0) <= 60.0),
        f"median dt={timing_stats(valid_stm32_dts)['p50']:.1f} ms, p95={timing_stats(valid_stm32_dts)['p95']:.1f} ms, backward={backward_ts}, dup={duplicate_ts}",
    )
    xy_jitter_avg = 0.5 * (axes_report["x"]["jitter_reduction_pct"] + axes_report["y"]["jitter_reduction_pct"])
    add_check(
        "Kalman Filter XY Jitter Reduction",
        xy_jitter_avg > 0.0,
        f"X: {axes_report['x']['jitter_reduction_pct']:+.1f}%, Y: {axes_report['y']['jitter_reduction_pct']:+.1f}%, Z: {axes_report['z']['jitter_reduction_pct']:+.1f}%, Phi: {axes_report['phi']['jitter_reduction_pct']:+.1f}%",
    )
    odometry_moved = (drone_stats["x"]["span"] > 0.01) or (drone_stats["y"]["span"] > 0.01)
    add_check(
        "Drone World XY Odometry Active (Flow Deck)",
        odometry_moved,
        f"X span={drone_stats['x']['span']:.3f} m, Y span={drone_stats['y']['span']:.3f} m, Z span={drone_stats['z']['span']:.3f} m, Yaw span={math.degrees(drone_stats['yaw_rad']['span']):.1f} deg",
        warn_only=True,
    )
    if stm32_report is not None:
        add_check(
            "STM32 -> GAP8 UART1 TX Rate (~50 Hz)",
            45.0 <= stm32_report["tx_rate_hz"] <= 55.0,
            f"{stm32_report['tx_rate_hz']:.2f} Hz (delta={stm32_report['tx_cnt_delta']} packets)",
        )
        add_check(
            "Server -> Crazyradio -> STM32 Delivery",
            stm32_report["delivery_pct"] >= 95.0,
            f"{stm32_report['delivery_pct']:.1f}% (STM32 rx_delta={stm32_report['rx_cnt_delta']} / window_sent={stm32_report['rx_window_sent']})",
        )
        echo = stm32_report.get("echo_verification")
        if echo and echo["unique_echo_updates"] > 0:
            add_check(
                "STM32 Filtered Pose Float32 Echo Match",
                echo["exact_match_pct"] >= 95.0,
                f"{echo['exact_match_pct']:.1f}% within 1 mm/mrad ({echo['unique_echo_updates']} echo samples, max_err={echo['max_abs_err']:.5f})",
            )
        cmd = stm32_report.get("controller_commands")
        if cmd:
            add_check(
                "STM32 Controller Speed/Yaw Clamps",
                bool(cmd["within_clamps"]),
                f"max speed={cmd['max_horiz_speed_mps']:.3f} m/s (<=0.25), max |yaw|={cmd['max_abs_yaw_dps']:.1f} deg/s (<=25.0)",
            )
    if latency_report is not None and latency_report["matched_rtt_samples"] > 0:
        c2c = latency_report["cap_to_cmd_ms"]
        e2c = latency_report["exposure_to_cmd_ms"]
        add_check(
            "End-to-End Capture -> STM32 Command Latency",
            c2c["p95"] <= 100.0,
            f"cap->cmd p50={c2c['p50']:.1f} ms (p95={c2c['p95']:.1f}, max={c2c['max']:.1f}) | "
            f"exposure->cmd p50={e2c['p50']:.1f} ms (p95={e2c['p95']:.1f})",
        )

    report = {
        "source_csv": str(csv_path),
        "samples": n,
        "duration_s": duration_s,
        "throughput": {
            "avg_fps_hz": avg_fps,
            "host_dt_ms": timing_stats(host_dt_ms),
            "fps_inst": timing_stats(fps_inst),
            "delayed_frames_gt_50ms": delayed_frames,
            "stm32_dt_ms": timing_stats(valid_stm32_dts),
            "stm32_backward_ts": backward_ts,
            "stm32_duplicate_ts": duplicate_ts,
        },
        "drone_world_state": drone_stats,
        "axes": axes_report,
        "stm32_roundtrip": stm32_report,
        "latency": latency_report,
        "checks": checks,
    }
    return report, rows


LATENCY_STAGE_LABELS = (
    ("gap_cnn_ms", "GAP8 CNN (cap->CPX)"),
    ("pose_age_ms", "Pose age in GAP8 RAM"),
    ("kf_ms", "Server World+KF+Pack"),
    ("stm32_cmd_ms", "STM32 Vel/Yaw Math"),
    ("stm32_rtt_ms", "STM32 Round-Trip (TX->Cmd)"),
    ("wireless_and_sched_ms", "SPI+WiFi+Radio+20msLoop"),
    ("cap_to_cmd_ms", "E2E Capture -> Cmd"),
    ("exposure_to_cmd_ms", "E2E Exposure -> Cmd"),
)


def format_terminal_report(report: dict[str, Any]) -> str:
    tp = report["throughput"]
    hdt = tp["host_dt_ms"]
    sdt = tp["stm32_dt_ms"]
    lines = [
        "=" * 78,
        f"END-TO-END KALMAN FILTER STATISTICAL REPORT  |  {report['source_csv']}",
        "=" * 78,
        f"Samples: {report['samples']}   Duration: {report['duration_s']:.2f} s   Avg FPS: {tp['avg_fps_hz']:.2f} Hz",
        f"Host dt [ms] : mean={hdt['mean']:.2f}  std={hdt['std']:.2f}  min={hdt['min']:.2f}  p50={hdt['p50']:.2f}  p95={hdt['p95']:.2f}  max={hdt['max']:.2f}  (>50ms: {tp['delayed_frames_gt_50ms']})",
        f"STM32 dt [ms]: mean={sdt['mean']:.2f}  std={sdt['std']:.2f}  min={sdt['min']:.1f}  p50={sdt['p50']:.1f}  p95={sdt['p95']:.1f}  max={sdt['max']:.1f}  (dup={tp['stm32_duplicate_ts']}, back={tp['stm32_backward_ts']})",
        "",
        "--- Unfiltered World vs Kalman-Filtered World (Per Axis) ---",
        f"{'Axis':<5} {'RawStd':>8} {'FltStd':>8} {'RawJit':>8} {'FltJit':>8} {'JitRed%':>8} {'TVRed%':>8} {'RMSE':>8} {'AllanSig':>9}",
    ]
    for axis in ("x", "y", "z", "phi"):
        a = report["axes"][axis]
        rw = a["unfiltered_world"]
        fw = a["filtered_world"]
        res = a["residual_raw_minus_filt"]
        lines.append(
            f"{axis:<5} {rw['std']:8.4f} {fw['std']:8.4f} {rw['jitter_rms']:8.4f} {fw['jitter_rms']:8.4f} "
            f"{a['jitter_reduction_pct']:+7.1f}% {a['total_variation_reduction_pct']:+7.1f}% "
            f"{res['rmse']:8.4f} {rw['allan_white_std']:9.4f}"
        )

    ds = report["drone_world_state"]
    lines += [
        "",
        "--- Drone World State (STM32 !STA -> GAP8 -> Server) ---",
        f"  X [m]   : mean={ds['x']['mean']:+.4f}  std={ds['x']['std']:.4f}  range=[{ds['x']['min']:+.4f}, {ds['x']['max']:+.4f}]",
        f"  Y [m]   : mean={ds['y']['mean']:+.4f}  std={ds['y']['std']:.4f}  range=[{ds['y']['min']:+.4f}, {ds['y']['max']:+.4f}]",
        f"  Z [m]   : mean={ds['z']['mean']:+.4f}  std={ds['z']['std']:.4f}  range=[{ds['z']['min']:+.4f}, {ds['z']['max']:+.4f}]",
        f"  Yaw [dg]: mean={math.degrees(ds['yaw_rad']['mean']):+.2f}  std={math.degrees(ds['yaw_rad']['std']):.2f}  span={math.degrees(ds['yaw_rad']['span']):.2f}",
    ]

    sr = report.get("stm32_roundtrip")
    if sr is not None:
        lines += [
            "",
            "--- STM32 Crazyradio Round-Trip Verification ---",
            f"  STM32 !STA TX : {sr['tx_cnt_start']} -> {sr['tx_cnt_end']} (delta={sr['tx_cnt_delta']}, rate={sr['tx_rate_hz']:.2f} Hz)",
            f"  STM32 16B RX  : {sr['rx_cnt_start']} -> {sr['rx_cnt_end']} (delta={sr['rx_cnt_delta']}, delivery={sr['delivery_pct']:.1f}%)",
            f"  Pose Fresh    : {sr['fresh_pct']:.1f}%   |   Battery: min={sr['vbat']['min']:.2f}V  mean={sr['vbat']['mean']:.2f}V  max={sr['vbat']['max']:.2f}V",
        ]
        cmd = sr.get("controller_commands")
        if cmd:
            lines.append(
                f"  STM32 Clamps  : max speed={cmd['max_horiz_speed_mps']:.3f} m/s  "
                f"max |vx|={cmd['max_abs_vx_mps']:.3f}  max |vy|={cmd['max_abs_vy_mps']:.3f}  "
                f"max |yaw|={cmd['max_abs_yaw_dps']:.1f} deg/s"
            )
        echo = sr.get("echo_verification")
        if echo:
            lines.append(
                f"  Float32 Echo  : {echo['unique_echo_updates']} updates, "
                f"exact(<1e-3)={echo['exact_match_pct']:.1f}%, "
                f"median_err={echo['median_abs_err'] if echo['median_abs_err'] is not None else -1:.5f}, "
                f"max_err={echo['max_abs_err'] if echo['max_abs_err'] is not None else -1:.5f}"
            )

    lat = report.get("latency")
    if lat is not None:
        lines += [
            "",
            f"--- End-to-End Latency Breakdown [ms] (0 clock-skew, matched_rtt={lat['matched_rtt_samples']}, himax={lat['himax_capture_ms']:.2f} ms) ---",
            f"{'Stage':<28} {'N':>5} {'Min':>7} {'p50':>7} {'Mean':>7} {'p95':>7} {'Max':>7}",
        ]
        for key, label in LATENCY_STAGE_LABELS:
            st = lat[key]
            lines.append(
                f"{label:<28} {st['count']:5d} {st['min']:7.2f} {st['p50']:7.2f} {st['mean']:7.2f} {st['p95']:7.2f} {st['max']:7.2f}"
            )

    lines += ["", "--- End-to-End Verification Checklist ---"]
    for c in report["checks"]:
        lines.append(f"  [{c['status']:<4}] {c['name']}: {c['detail']}")
    lines.append("=" * 78)
    return "\n".join(lines)


def _svg_line_plot(
    title: str,
    x_vals: Sequence[float],
    series: list[tuple[str, Sequence[float], str]],
    y_label: str,
    width: int = 560,
    height: int = 220,
) -> str:
    pad_l, pad_r, pad_t, pad_b = 54, 16, 28, 30
    pw = width - pad_l - pad_r
    ph = height - pad_t - pad_b

    all_y = [y for _, ys, _ in series for y in ys]
    if not x_vals or not all_y:
        return f"<svg width='{width}' height='{height}'></svg>"

    xmin, xmax = min(x_vals), max(x_vals)
    if xmax - xmin < 1e-9:
        xmax = xmin + 1.0
    ymin, ymax = min(all_y), max(all_y)
    if ymax - ymin < 1e-6:
        ymin -= 0.5
        ymax += 0.5
    else:
        margin = 0.08 * (ymax - ymin)
        ymin -= margin
        ymax += margin

    def sx(x: float) -> float:
        return pad_l + (x - xmin) / (xmax - xmin) * pw

    def sy(y: float) -> float:
        return pad_t + ph - (y - ymin) / (ymax - ymin) * ph

    # Downsample slightly only for huge logs (>2000 pts) to keep SVG snappy
    step = max(1, len(x_vals) // 1500)

    parts = [
        f"<svg viewBox='0 0 {width} {height}' width='{width}' height='{height}' xmlns='http://www.w3.org/2000/svg'>",
        f"<rect x='0' y='0' width='{width}' height='{height}' rx='8' fill='#0d1117' stroke='#30363d'/>",
        f"<text x='{pad_l}' y='18' fill='#e6edf3' font-size='12' font-family='monospace' font-weight='700'>{html.escape(title)}</text>",
    ]

    # Grid lines (4 horizontal)
    for k in range(5):
        yv = ymin + (ymax - ymin) * k / 4.0
        py = sy(yv)
        parts.append(f"<line x1='{pad_l}' y1='{py:.1f}' x2='{width - pad_r}' y2='{py:.1f}' stroke='#21262d'/>")
        parts.append(f"<text x='{pad_l - 6}' y='{py + 3:.1f}' fill='#8b949e' font-size='10' font-family='monospace' text-anchor='end'>{yv:.2f}</text>")

    # X axis min/mid/max labels
    for k in (0, 1, 2):
        xv = xmin + (xmax - xmin) * k / 2.0
        px = sx(xv)
        parts.append(f"<text x='{px:.1f}' y='{height - 10}' fill='#8b949e' font-size='10' font-family='monospace' text-anchor='middle'>{xv:.1f}s</text>")

    # Y label
    parts.append(f"<text x='{width - pad_r}' y='18' fill='#8b949e' font-size='10' font-family='monospace' text-anchor='end'>{html.escape(y_label)}</text>")

    # Series polylines
    for label, ys, color in series:
        pts = " ".join(f"{sx(x_vals[i]):.1f},{sy(ys[i]):.1f}" for i in range(0, min(len(x_vals), len(ys)), step))
        parts.append(f"<polyline fill='none' stroke='{color}' stroke-width='1.6' points='{pts}'/>")

    # Inline legend
    lx = pad_l + 6
    for label, _, color in series:
        parts.append(f"<rect x='{lx}' y='{pad_t + 4}' width='10' height='3' fill='{color}'/>")
        parts.append(f"<text x='{lx + 14}' y='{pad_t + 9}' fill='#c9d1d9' font-size='10' font-family='monospace'>{html.escape(label)}</text>")
        lx += 14 + len(label) * 6.5 + 12

    parts.append("</svg>")
    return "\n".join(parts)


def _svg_xy_trajectory(
    rows: list[dict[str, str]],
    width: int = 560,
    height: int = 300,
) -> str:
    dx = _col_floats(rows, "drone_x")
    dy = _col_floats(rows, "drone_y")
    rx = _col_floats(rows, "raw_world_x")
    ry = _col_floats(rows, "raw_world_y")
    fx = _col_floats(rows, "filt_x")
    fy = _col_floats(rows, "filt_y")

    all_x = dx + rx + fx
    all_y = dy + ry + fy
    xmin, xmax = min(all_x), max(all_x)
    ymin, ymax = min(all_y), max(all_y)
    pad = 0.25
    xmin -= pad; xmax += pad; ymin -= pad; ymax += pad

    pad_l, pad_r, pad_t, pad_b = 54, 20, 30, 30
    pw, ph = width - pad_l - pad_r, height - pad_t - pad_b
    span = max(xmax - xmin, ymax - ymin, 0.5)
    scale = min(pw / span, ph / span)
    cx = 0.5 * (xmin + xmax)
    cy = 0.5 * (ymin + ymax)

    # Top-down world frame: +X up, +Y left
    def to_px(wx: float, wy: float) -> tuple[float, float]:
        px = pad_l + pw / 2.0 - (wy - cy) * scale
        py = pad_t + ph / 2.0 - (wx - cx) * scale
        return px, py

    step = max(1, len(rows) // 1200)
    raw_pts = " ".join(f"{to_px(rx[i], ry[i])[0]:.1f},{to_px(rx[i], ry[i])[1]:.1f}" for i in range(0, len(rows), step))
    flt_pts = " ".join(f"{to_px(fx[i], fy[i])[0]:.1f},{to_px(fx[i], fy[i])[1]:.1f}" for i in range(0, len(rows), step))
    drn_pts = " ".join(f"{to_px(dx[i], dy[i])[0]:.1f},{to_px(dx[i], dy[i])[1]:.1f}" for i in range(0, len(rows), step))

    parts = [
        f"<svg viewBox='0 0 {width} {height}' width='{width}' height='{height}' xmlns='http://www.w3.org/2000/svg'>",
        f"<rect x='0' y='0' width='{width}' height='{height}' rx='8' fill='#0d1117' stroke='#30363d'/>",
        f"<text x='{pad_l}' y='18' fill='#e6edf3' font-size='12' font-family='monospace' font-weight='700'>Top-Down World Trajectory (+X Up, +Y Left)</text>",
        f"<polyline fill='none' stroke='rgba(210,153,34,0.55)' stroke-width='1.3' points='{raw_pts}'/>",
        f"<polyline fill='none' stroke='#3fb950' stroke-width='2.0' points='{flt_pts}'/>",
        f"<polyline fill='none' stroke='#58a6ff' stroke-width='2.2' points='{drn_pts}'/>",
        f"<circle cx='{to_px(dx[-1], dy[-1])[0]:.1f}' cy='{to_px(dx[-1], dy[-1])[1]:.1f}' r='5' fill='#58a6ff'/>",
        f"<circle cx='{to_px(fx[-1], fy[-1])[0]:.1f}' cy='{to_px(fx[-1], fy[-1])[1]:.1f}' r='5' fill='#3fb950'/>",
        f"<text x='{pad_l}' y='{height - 10}' fill='#58a6ff' font-size='10' font-family='monospace'>Blue: Drone</text>",
        f"<text x='{pad_l + 95}' y='{height - 10}' fill='#d29922' font-size='10' font-family='monospace'>Amber: Raw World</text>",
        f"<text x='{pad_l + 225}' y='{height - 10}' fill='#3fb950' font-size='10' font-family='monospace'>Green: KF Filtered</text>",
        "</svg>",
    ]
    return "\n".join(parts)


def generate_html_report(report: dict[str, Any], rows: list[dict[str, str]]) -> str:
    host_t = _col_floats(rows, "host_time_s")
    t_rel = [t - host_t[0] for t in host_t]
    dt_t = t_rel[1:]
    host_dt_ms = [(host_t[i] - host_t[i - 1]) * 1000.0 for i in range(1, len(rows))]

    svg_x = _svg_line_plot(
        "World X: Unfiltered vs KF Filtered",
        t_rel,
        [("Raw World X", _col_floats(rows, "raw_world_x"), "#d29922"), ("KF Filt X", _col_floats(rows, "filt_x"), "#3fb950")],
        "meters",
    )
    svg_y = _svg_line_plot(
        "World Y: Unfiltered vs KF Filtered",
        t_rel,
        [("Raw World Y", _col_floats(rows, "raw_world_y"), "#d29922"), ("KF Filt Y", _col_floats(rows, "filt_y"), "#3fb950")],
        "meters",
    )
    svg_phi = _svg_line_plot(
        "World Heading Phi: Unfiltered vs KF Filtered",
        t_rel,
        [("Raw World Yaw", _col_floats(rows, "raw_world_yaw"), "#d29922"), ("KF Filt Phi", _col_floats(rows, "filt_phi"), "#bc8cff")],
        "rad",
    )
    svg_dt = _svg_line_plot(
        "Inter-Packet Arrival Period (Target ~33.3 ms @ 30 Hz)",
        dt_t,
        [("Host dt [ms]", host_dt_ms, "#58a6ff")],
        "ms",
    )
    svg_xy = _svg_xy_trajectory(rows)

    latency_section_html = ""
    lat = report.get("latency")
    if lat is not None:
        lat_rows_html = []
        for key, label in LATENCY_STAGE_LABELS:
            st = lat[key]
            lat_rows_html.append(
                f"<tr><td><b>{html.escape(label)}</b></td><td>{st['count']}</td>"
                f"<td>{st['min']:.2f}</td><td>{st['p50']:.2f}</td><td>{st['mean']:.2f}</td>"
                f"<td>{st['p95']:.2f}</td><td>{st['max']:.2f}</td></tr>"
            )
        latency_section_html = (
            f"<h2>End-to-End Latency Breakdown [ms] (0 clock-skew, matched_rtt={lat['matched_rtt_samples']}, Himax={lat['himax_capture_ms']:.2f} ms)</h2>"
            "<table><thead><tr><th>Stage</th><th>Samples</th><th>Min</th><th>p50</th><th>Mean</th><th>p95</th><th>Max</th></tr></thead>"
            f"<tbody>{''.join(lat_rows_html)}</tbody></table>"
        )
        _, _, _, matched = _extract_latency_samples(rows, t_rel)
        if matched:
            mt = [m["t"] for m in matched]
            svg_lat = _svg_line_plot(
                "End-to-End Latency (Capture / Exposure -> STM32 Cmd)",
                mt,
                [
                    ("Exposure->Cmd [ms]", [m["exposure_to_cmd_ms"] for m in matched], "#d29922"),
                    ("Capture->Cmd [ms]", [m["cap_to_cmd_ms"] for m in matched], "#3fb950"),
                    ("GAP8 CNN [ms]", [m["src_cnn_ms"] for m in matched], "#58a6ff"),
                ],
                "ms",
            )
        else:
            svg_lat = ""
    else:
        svg_lat = ""

    checks_html = "".join(
        f"<tr><td><span class='pill {c['status'].lower()}'>{c['status']}</span></td>"
        f"<td>{html.escape(c['name'])}</td><td>{html.escape(c['detail'])}</td></tr>"
        for c in report["checks"]
    )

    axes_rows_html = []
    for axis in ("x", "y", "z", "phi"):
        a = report["axes"][axis]
        rw = a["unfiltered_world"]
        fw = a["filtered_world"]
        res = a["residual_raw_minus_filt"]
        axes_rows_html.append(
            f"<tr><td><b>{axis}</b></td>"
            f"<td>{rw['mean']:+.4f}</td><td>{rw['std']:.4f}</td><td>{fw['std']:.4f}</td>"
            f"<td>{rw['jitter_rms']:.4f}</td><td>{fw['jitter_rms']:.4f}</td>"
            f"<td><b>{a['jitter_reduction_pct']:+.1f}%</b></td>"
            f"<td><b>{a['total_variation_reduction_pct']:+.1f}%</b></td>"
            f"<td>{res['rmse']:.4f}</td><td>{rw['allan_white_std']:.4f}</td></tr>"
        )

    tp = report["throughput"]
    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<title>FrontNet World-Frame KF Verification Report</title>
<style>
  body {{ margin: 0; padding: 20px; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, monospace; background: #0d1117; color: #e6edf3; }}
  h1 {{ font-size: 20px; margin: 0 0 8px 0; }}
  h2 {{ font-size: 14px; color: #8b949e; text-transform: uppercase; letter-spacing: 0.8px; margin: 20px 0 8px 0; }}
  .sub {{ color: #8b949e; font-size: 13px; margin-bottom: 16px; }}
  .plots {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(520px, 1fr)); gap: 14px; }}
  svg {{ width: 100%; height: auto; }}
  table {{ width: 100%; border-collapse: collapse; background: #161b22; border: 1px solid #30363d; font-size: 13px; }}
  th, td {{ padding: 8px 10px; border-bottom: 1px solid #21262d; text-align: left; font-variant-numeric: tabular-nums; }}
  th {{ color: #8b949e; background: #1c2128; }}
  .pill {{ display: inline-block; padding: 2px 8px; border-radius: 999px; font-size: 11px; font-weight: 700; }}
  .pill.pass {{ background: rgba(46,160,67,0.2); color: #3fb950; border: 1px solid #2ea043; }}
  .pill.warn {{ background: rgba(210,153,34,0.2); color: #e3b341; border: 1px solid #d29922; }}
  .pill.fail {{ background: rgba(248,81,73,0.2); color: #ff7b72; border: 1px solid #f85149; }}
</style>
</head>
<body>
  <h1>FrontNet World-Frame Kalman Filter — End-to-End Statistical Report</h1>
  <div class="sub">Source: {html.escape(report['source_csv'])} &nbsp;|&nbsp; Samples: {report['samples']} &nbsp;|&nbsp; Duration: {report['duration_s']:.2f} s &nbsp;|&nbsp; Avg FPS: {tp['avg_fps_hz']:.2f} Hz</div>

  <h2>End-to-End Verification Checklist</h2>
  <table>
    <thead><tr><th>Status</th><th>Check</th><th>Observed Result</th></tr></thead>
    <tbody>{checks_html}</tbody>
  </table>

  <h2>Unfiltered World vs Kalman-Filtered World Statistics</h2>
  <table>
    <thead><tr><th>Axis</th><th>Raw Mean</th><th>Raw Std</th><th>Filt Std</th><th>Raw Jitter RMS</th><th>Filt Jitter RMS</th><th>Jitter Reduction</th><th>TV Reduction</th><th>RMSE (Raw-Filt)</th><th>Allan White &sigma;</th></tr></thead>
    <tbody>{''.join(axes_rows_html)}</tbody>
  </table>

  {latency_section_html}

  <h2>Time-Series &amp; Trajectory Verification Plots</h2>
  <div class="plots">
    {svg_x}
    {svg_y}
    {svg_phi}
    {svg_dt}
    {svg_lat}
    {svg_xy}
  </div>
</body>
</html>
"""


def write_reports(csv_path: Path, print_summary: bool = True) -> dict[str, Any]:
    report, rows = analyze_csv(csv_path)
    stats_json_path = csv_path.with_name(csv_path.stem + "_stats.json")
    report_html_path = csv_path.with_name(csv_path.stem + "_report.html")

    stats_json_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    report_html_path.write_text(generate_html_report(report, rows), encoding="utf-8")

    if print_summary:
        print(format_terminal_report(report), flush=True)
        print(f"[report] Saved JSON stats : {stats_json_path}", flush=True)
        print(f"[report] Saved HTML plots : {report_html_path}", flush=True)

    return report


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description="Analyze FrontNet world-frame KF CSV logs")
    parser.add_argument("csv_path", help="Path to recorded CSV log")
    args = parser.parse_args(argv)
    write_reports(Path(args.csv_path), print_summary=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
