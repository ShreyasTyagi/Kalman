# Attempt 003_world_frame_kf_pipeline

- **Number**: `003`
- **Side**: `both`
- **Status**: `active`
- **Previous Attempt**: `002_server_kalman_filter`
- **Created**: `2026-12-03T10:17:01+05:30`
- **Base Commit**: `ca37c3c`

## Goal
World-frame Frontnet KF pipeline: STM32 50 Hz !STA over UART1 -> GAP8 packages state+inference over Wi-Fi -> Server world-frame transform + Frontnet KF -> Crazyradio 16 B filtered pose back to STM32.

## How This Differs From Previous Version
Shifted from relative body-frame KF (002) to full world-frame Frontnet pipeline: STM32 sends 50 Hz !STA over UART1, GAP8 packages latest_state+inference over Wi-Fi, server computes exact Frontnet world-frame transform + default KF, and returns 16 B filtered pose (x, y, z, phi) over Crazyradio AppChannel.

## What Worked
_Nothing logged yet._

## What Didn't Work / Issues Hit
_Nothing logged yet._
