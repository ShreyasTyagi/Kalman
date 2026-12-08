# Attempt 004_minimal_reversed_uart_state

- **Number**: `004`
- **Side**: `both`
- **Status**: `archived`
- **Previous Attempt**: `003_world_frame_kf_pipeline`
- **Created**: `2026-12-04T22:50:42+05:30`
- **Ended**: `2026-12-08T15:34:43+05:30`
- **Base Commit**: `15f99d0`
- **End Commit**: `04d25fa`

## Goal
Ultra-minimal STM32 + GAP8 reversed 24B Frontnet UART packet (ts, x, y, z, yaw) with live tunable TX frequency, radio state-rate verifier, and state-only Wi-Fi echo mode to isolate Flow-deck/STM32 saturation while keeping Drone->Laptop on Wi-Fi and Laptop->Drone on Crazyradio.

## How This Differs From Previous Version
Replaces 40B !STA + 13-var critical section + 1KB CRC32 table with reversed 24B original Frontnet binary frame (4B header + ts + float x,y,z,yaw), adds stripped STM32 state-only app (app_state_tx_min) with live txPeriodMs param and UART1 TX-only mode, adds GAP8 state-only/inference 24B receiver (pulp-state-wifi-min), and adds radio state-frequency check script.

## What Worked
_Nothing logged yet._

## What Didn't Work / Issues Hit
_Nothing logged yet._
