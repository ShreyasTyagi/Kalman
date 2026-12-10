# Attempt 005_gap8_onboard_kf

- **Number**: `005`
- **Side**: `both`
- **Status**: `active`
- **Previous Attempt**: `004_minimal_reversed_uart_state`
- **Created**: `2026-12-08T15:34:43+05:30`
- **Base Commit**: `04d25fa`

## Goal
Run 1:1 server Kalman filter + world-frame transform onboard GAP8 (no server/Wi-Fi inference), send filtered pose + timing over UART1 to STM32, and measure full-cycle latency and FPS from frame capture through Frontnet, KF, and STM32 velocity command calculation.

## How This Differs From Previous Version
Moves world-frame transform and 1:1 Frontnet KF from laptop server onto GAP8; GAP8 sends filtered pose + GAP8 timing over UART1 to STM32; STM32 computes velocity commands and logs per-stage, full-cycle latency, and FPS.

## What Worked
- [2026-12-10T15:39:14+05:30] Implemented GAP8 onboard 1:1 Frontnet KF (pulp-frontnet-kf) and STM32 companion timing app (app_gap8_kf), reversed 24B UART state/minimal apps (app_state_tx_min, app_kalman_min, pulp-state-wifi-min) plus rate/Wi-Fi diagnostics (check_stm32_state_hz.py, state_wifi_check.py), UART1 idle-HIGH init in aideck.c and aligned sliding buffer in uart_protocol.c/.h, world-KF flight FSM + RTT/cmd latency logging (app_kalman_world, pulp-frontnet-world 56B CPX), local dashboard & offline analyzer (kalman_server.py, dashboard.html, analyze_log.py), and recorded 30.0 Hz server bench/motors-on logs and timing_summary.xlsx (bench cap->cmd 32.99 ms / RTT 43.00 ms; motors-on cap->cmd 32.23 ms / RTT 44.28 ms)

## What Didn't Work / Issues Hit
_Nothing logged yet._
