#!/usr/bin/env python3
"""
Step 2 — Verify STM32 Flow-deck state rate over Crazyradio & tweak UART1 TX Hz live.

Examples:
  # Check STM32 state at 50 Hz over Crazyradio:
  .venv/bin/python tools/check_stm32_state_hz.py --hz 50 --duration 5

  # Sweep 50 -> 30 -> 20 -> 10 Hz automatically:
  .venv/bin/python tools/check_stm32_state_hz.py --sweep

  # Tweak STM32 UART1 TX period live (e.g. 33 ms = 30 Hz, or polling mode):
  .venv/bin/python tools/check_stm32_state_hz.py --set-tx-ms 33 --use-dma 0
"""

from __future__ import annotations

import argparse
from pathlib import Path
import statistics
import sys
import time


DEFAULT_URI = "radio://0/80/2M/E7E7E7E7E7"


def run_window(cf, hz: int, duration_s: float, tx_var: str | None) -> dict:
    from cflib.crazyflie.log import LogConfig

    period_ms = max(10, round(1000.0 / hz))
    lc = LogConfig(name=f"st_{hz}", period_in_ms=period_ms)
    for v in ("stateEstimate.x", "stateEstimate.y", "stateEstimate.z", "stateEstimate.yaw"):
        lc.add_variable(v)
    if tx_var is not None:
        lc.add_variable(tx_var)

    samples: list[tuple[float, int, dict]] = []

    def on_data(ts_ms, data, _conf):
        samples.append((time.monotonic(), int(ts_ms), dict(data)))

    lc.data_received_cb.add_callback(on_data)
    cf.log.add_config(lc)
    lc.start()
    try:
        time.sleep(duration_s)
    finally:
        lc.stop()
        try:
            lc.delete()
        except Exception:
            pass

    n = len(samples)
    if n < 2:
        print(f"[{hz:2d} Hz target] ERROR: received only {n} samples in {duration_s:.1f}s")
        return {"ok": False, "samples": n}

    host_dt_ms = [(samples[i][0] - samples[i - 1][0]) * 1000.0 for i in range(1, n)]
    stm_dt_ms = [(samples[i][1] - samples[i - 1][1]) & 0xFFFFFFFF for i in range(1, n)]
    span_s = samples[-1][0] - samples[0][0]
    meas_hz = (n - 1) / span_s if span_s > 0 else 0.0

    last = samples[-1][2]
    tx_rate_str = "n/a"
    if tx_var is not None and tx_var in samples[0][2]:
        tx_delta = int(samples[-1][2][tx_var]) - int(samples[0][2][tx_var])
        tx_hz = tx_delta / span_s if span_s > 0 else 0.0
        tx_rate_str = f"{tx_hz:.1f} Hz (delta={tx_delta})"

    print(
        f"[target {hz:2d} Hz / {period_ms:3d} ms] "
        f"radio={meas_hz:5.1f} Hz ({n} pkts) | "
        f"stm_dt median={statistics.median(stm_dt_ms):4.1f} ms max={max(stm_dt_ms):4.0f} ms | "
        f"uart_tx={tx_rate_str} | "
        f"pose=({last['stateEstimate.x']:+.3f}, {last['stateEstimate.y']:+.3f}, "
        f"{last['stateEstimate.z']:+.3f} m, yaw={last['stateEstimate.yaw']:+.1f} deg)",
        flush=True,
    )
    return {"ok": True, "measured_hz": meas_hz, "samples": n}


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description="Verify STM32 state rate over Crazyradio & tweak UART TX Hz")
    parser.add_argument("--uri", default=DEFAULT_URI, help=f"Crazyradio URI (default: {DEFAULT_URI})")
    parser.add_argument("--hz", type=int, default=50, help="Radio log sampling rate [Hz] (default: 50)")
    parser.add_argument("--duration", type=float, default=4.0, help="Measurement window [s] (default: 4.0)")
    parser.add_argument("--sweep", action="store_true", help="Sweep 50 -> 30 -> 20 -> 10 Hz automatically")
    parser.add_argument("--set-tx-ms", type=int, default=None, help="Set STM32 UART TX period [ms] (e.g. 20, 33, 50, 100)")
    parser.add_argument("--use-dma", type=int, choices=(0, 1), default=None, help="Set STM32 UART1 useDma (1=DMA, 0=polling)")
    parser.add_argument("--reset-ekf", action="store_true", help="Reset Kalman estimator before measuring")
    args = parser.parse_args(argv)

    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

    cflib.crtp.init_drivers()
    cache_dir = Path("/tmp/cflib_cache")
    cache_dir.mkdir(parents=True, exist_ok=True)

    print(f"[radio] Connecting to {args.uri} ...", flush=True)
    with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache=str(cache_dir))) as scf:
        cf = scf.cf
        for p in ("system.selftestPassed", "deck.bcAI", "deck.bcFlow2", "deck.bcZRanger2", "stabilizer.estimator"):
            try:
                print(f"  {p:24s} = {cf.param.get_value(p)}")
            except Exception:
                pass

        if args.reset_ekf:
            cf.param.set_value("kalman.resetEstimation", "1")
            time.sleep(0.2)
            cf.param.set_value("kalman.resetEstimation", "0")
            print("[ekf]   Reset kalman.resetEstimation", flush=True)
            time.sleep(0.5)

        ptoc = cf.param.toc.toc
        ltoc = cf.log.toc.toc

        if args.set_tx_ms is not None:
            if "stateTx" in ptoc and "periodMs" in ptoc["stateTx"]:
                cf.param.set_value("stateTx.periodMs", str(args.set_tx_ms))
                print(f"[param] Set stateTx.periodMs = {args.set_tx_ms} ms ({1000.0/args.set_tx_ms:.1f} Hz)", flush=True)
            elif "kfWorld" in ptoc and "txPeriodMs" in ptoc["kfWorld"]:
                cf.param.set_value("kfWorld.txPeriodMs", str(args.set_tx_ms))
                print(f"[param] Set kfWorld.txPeriodMs = {args.set_tx_ms} ms ({1000.0/args.set_tx_ms:.1f} Hz)", flush=True)
            else:
                print("[param] No periodMs/txPeriodMs param on current STM32 firmware", flush=True)

        if args.use_dma is not None:
            if "stateTx" in ptoc and "useDma" in ptoc["stateTx"]:
                cf.param.set_value("stateTx.useDma", str(args.use_dma))
                print(f"[param] Set stateTx.useDma = {args.use_dma}", flush=True)
            elif "kfWorld" in ptoc and "useDma" in ptoc["kfWorld"]:
                cf.param.set_value("kfWorld.useDma", str(args.use_dma))
                print(f"[param] Set kfWorld.useDma = {args.use_dma}", flush=True)

        tx_var = None
        if "stateTx" in ltoc and "txCnt" in ltoc["stateTx"]:
            tx_var = "stateTx.txCnt"
        elif "kfWorld" in ltoc and "txCnt" in ltoc["kfWorld"]:
            tx_var = "kfWorld.txCnt"

        rates = (50, 30, 20, 10) if args.sweep else (args.hz,)
        for hz in rates:
            if args.sweep and args.set_tx_ms is None:
                p_ms = round(1000.0 / hz)
                if "stateTx" in ptoc and "periodMs" in ptoc["stateTx"]:
                    cf.param.set_value("stateTx.periodMs", str(p_ms))
                elif "kfWorld" in ptoc and "txPeriodMs" in ptoc["kfWorld"]:
                    cf.param.set_value("kfWorld.txPeriodMs", str(p_ms))
                time.sleep(0.15)
            run_window(cf, hz=hz, duration_s=args.duration, tx_var=tx_var)

    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
