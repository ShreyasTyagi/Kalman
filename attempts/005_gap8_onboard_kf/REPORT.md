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
_Nothing logged yet._

## What Didn't Work / Issues Hit
_Nothing logged yet._
