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
- [2026-12-03T10:36:17+05:30] Built and compile-verified STM32 app_kalman_world (50Hz !STA UART1 TX + 16B Crazyradio AppChannel RX + kfWorld logs), GAP8 pulp-frontnet-world (onboard Frontnet + 48B CPX_F_APP Wi-Fi TX, L2 15.17%), and server/kalman_server.py (exact Frontnet world transform + default KF + 16B Crazyradio TX + CSV log; passed end-to-end TCP/KF/quat verification).

## What Didn't Work / Issues Hit
- [2026-12-03T10:36:17+05:30] Crazyflie Kbuild rejects spaces in workspace directory name ('kalman 2'); STM32 build requires a space-free path.
