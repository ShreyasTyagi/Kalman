# Experiments & Attempt Ledger

Chronological record of all from-scratch builds and iterations across the **AI-deck** and **Server** sides.
Managed via `./ws` (`tools/ws.py`).

## Summary Table

| ID | Side | Status | Based On | Summary / Goal | Worked | Didn't Work |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| [`000_nanocockpit_baseline`](attempts/000_nanocockpit_baseline/REPORT.md) | `both` | `archived` | `—` | Upstream IDSIA NanoCockpit framework: onboard GAP8 INT8 PULP-Frontnet + 100 Hz STM32 odometry-frame 4-axis Kalman Filter + velocity feedforward + CPX Wi-Fi streamer. | Full multi-chip architecture (GAP8 stackless coroutines + DORY INT8 PULP-Frontnet + STM32 100 Hz odometry-frame KF + NINA ESP32 CPX SPI-to-Wi-Fi bridge).; 100 Hz STM32->GAP8 state forwarding (!STA/!RNG) with timestamped historical state lookup for ~33 ms pipeline delay compensation. | CPX Wi-Fi streamer left enabled by default in config.h collapses GAP8 inference rate to ~0.85 fps.; High maxHorizontalSpeed (4.8 m/s), velocity feedforward (k_lin = 1.0), and coupling target pose to noisy subject phi can cause aggressive setpoints without mocap/tuned KF. |
| [`001_shreyas_recreation_ema`](attempts/001_shreyas_recreation_ema/REPORT.md) | `both` | `archived` | `000_nanocockpit_baseline` | Self-contained vendored recreation of autonomous person-following on Crazyflie 2.1 with 50 Hz body-frame EMA + hard clamps, Makefile-gated GAP8 streamer, and 5-position empirical evaluation. | 30 fps onboard inference achieved with STREAM=0 (vs ~0.85 fps with STREAM=1).; Clamp-limited body-frame control (velMax=0.25 m/s, yawMax=25 deg/s, bearFloor=0.80 m) prevented stabilizer saturation. | Variance-based person detector failed under real lighting/camera noise (negative result validated with synced webcam + radio log).; consolePutchar flood in aideck.c starved the stabilizer loop and flipped the drone on takeoff. |
| [`002_server_kalman_filter`](attempts/002_server_kalman_filter/REPORT.md) | `server` | `archived` | `001_shreyas_recreation_ema` | Recreate exact Frontnet 4-axis decoupled constant-velocity Kalman filter in Python (server/frontnet_kf.py) using float seconds timestamps and pure stdlib. | [2026-11-23T15:19:27+05:30] Verified 1:1 math parity on step-0 init, 30 Hz constant-velocity convergence, +/-pi angle wrapping, and bypass_filter mode; [2026-11-25T19:05:12+05:30] Derived r_xx from Allan first-difference white-noise variance of GAP8 logs and scaled q_vv/p_vv for 30 Hz bounded relative motion; halved command jitter and velocity noise while preserving <6cm ramp lag | — |
| [`003_world_frame_kf_pipeline`](attempts/003_world_frame_kf_pipeline/REPORT.md) | `both` | `archived` | `002_server_kalman_filter` | World-frame Frontnet KF pipeline: STM32 50 Hz !STA over UART1 -> GAP8 packages state+inference over Wi-Fi -> Server world-frame transform + Frontnet KF -> Crazyradio 16 B filtered pose back to STM32. | [2026-12-03T10:36:17+05:30] Built and compile-verified STM32 app_kalman_world (50Hz !STA UART1 TX + 16B Crazyradio AppChannel RX + kfWorld logs), GAP8 pulp-frontnet-world (onboard Frontnet + 48B CPX_F_APP Wi-Fi TX, L2 15.17%), and server/kalman_server.py (exact Frontnet world transform + default KF + 16B Crazyradio TX + CSV log; passed end-to-end TCP/KF/quat verification).; [2026-12-04T22:50:42+05:30] Bench Run #1 (Drone #1 + AI-deck #1, no Flow deck) achieved 30.01 Hz end-to-end (381/381 packets, 0 skipped, 100% Crazyradio return delivery, +68-80% KF jitter reduction); Drone #2 + AI-deck #2 + Flow deck v2 verified 30 Hz GAP8 Frontnet Wi-Fi inferences and 50 Hz STM32 loop. | [2026-12-03T10:36:17+05:30] Crazyflie Kbuild rejects spaces in workspace directory name ('kalman 2'); STM32 build requires a space-free path.; [2026-12-04T22:50:42+05:30] With Flow deck v2 attached on Drone #2 + AI-deck #2, GAP8 received 0 !STA packets over UART1 (stm32_ts_ms == 0 on all 2,752 Wi-Fi packets while STM32 txCnt incremented to 8,078). |
| [`004_minimal_reversed_uart_state`](attempts/004_minimal_reversed_uart_state/REPORT.md) | `both` | `archived` | `003_world_frame_kf_pipeline` | Ultra-minimal STM32 + GAP8 reversed 24B Frontnet UART packet (ts, x, y, z, yaw) with live tunable TX frequency, radio state-rate verifier, and state-only Wi-Fi echo mode to isolate Flow-deck/STM32 saturation while keeping Drone->Laptop on Wi-Fi and Laptop->Drone on Crazyradio. | — | — |
| [`005_gap8_onboard_kf`](attempts/005_gap8_onboard_kf/REPORT.md) | `both` | `active` | `004_minimal_reversed_uart_state` | Run 1:1 server Kalman filter + world-frame transform onboard GAP8 (no server/Wi-Fi inference), send filtered pose + timing over UART1 to STM32, and measure full-cycle latency and FPS from frame capture through Frontnet, KF, and STM32 velocity command calculation. | [2026-12-10T15:39:14+05:30] Implemented GAP8 onboard 1:1 Frontnet KF (pulp-frontnet-kf) and STM32 companion timing app (app_gap8_kf), reversed 24B UART state/minimal apps (app_state_tx_min, app_kalman_min, pulp-state-wifi-min) plus rate/Wi-Fi diagnostics (check_stm32_state_hz.py, state_wifi_check.py), UART1 idle-HIGH init in aideck.c and aligned sliding buffer in uart_protocol.c/.h, world-KF flight FSM + RTT/cmd latency logging (app_kalman_world, pulp-frontnet-world 56B CPX), local dashboard & offline analyzer (kalman_server.py, dashboard.html, analyze_log.py), and recorded 30.0 Hz server bench/motors-on logs and timing_summary.xlsx (bench cap->cmd 32.99 ms / RTT 43.00 ms; motors-on cap->cmd 32.23 ms / RTT 44.28 ms) | — |

## Detailed Attempt Log

### `000_nanocockpit_baseline` (`both` · `archived`)
- **Goal**: Upstream IDSIA NanoCockpit framework: onboard GAP8 INT8 PULP-Frontnet + 100 Hz STM32 odometry-frame 4-axis Kalman Filter + velocity feedforward + CPX Wi-Fi streamer.
- **Diff vs. Previous (`none`)**: Initial upstream reference baseline (idsia-robotics/nanocockpit @ 741f12b).
- **What Worked**:
  - Full multi-chip architecture (GAP8 stackless coroutines + DORY INT8 PULP-Frontnet + STM32 100 Hz odometry-frame KF + NINA ESP32 CPX SPI-to-Wi-Fi bridge).
  - 100 Hz STM32->GAP8 state forwarding (!STA/!RNG) with timestamped historical state lookup for ~33 ms pipeline delay compensation.
  - Ground-altitude reference mode (GROUND_ALTITUDE_REF = 1.4 m) avoids using noisy z prediction for altitude control.
- **What Didn't Work**:
  - CPX Wi-Fi streamer left enabled by default in config.h collapses GAP8 inference rate to ~0.85 fps.
  - High maxHorizontalSpeed (4.8 m/s), velocity feedforward (k_lin = 1.0), and coupling target pose to noisy subject phi can cause aggressive setpoints without mocap/tuned KF.
  - aideck.c forwards non-header UART1 bytes via consolePutchar(), risking stabilizer starvation when GAP8 prints verbose output.
- **Report & Patch**: [`attempts/000_nanocockpit_baseline/REPORT.md`](attempts/000_nanocockpit_baseline/REPORT.md)

### `001_shreyas_recreation_ema` (`both` · `archived`)
- **Goal**: Self-contained vendored recreation of autonomous person-following on Crazyflie 2.1 with 50 Hz body-frame EMA + hard clamps, Makefile-gated GAP8 streamer, and 5-position empirical evaluation.
- **Diff vs. Previous (`000_nanocockpit_baseline`)**: Replaced NanoCockpit odom-frame KF + feedforward with 50 Hz body-frame EMA (alpha=0.30) + hard velocity/yaw clamps (0.25 m/s, 25 deg/s), pinned altitude to hoverZ=0.80 m, moved STREAM=0|1 into GAP8 Makefile, and added 5-position ground-truth vs FP32 evaluation (eval/).
  - STM32 app: replaced src/stm32/app/ (odom KF + feedforward) with src/stm32/examples/app_trackmin/src/tracking_min3d.c (body-frame EMA + hard clamps + 5-state FSM).
  - GAP8 build: parameterized STREAM=0|1 in src/gap/examples/pulp-frontnet/Makefile and added tools/flash_gap8.sh.
  - Vendoring & evaluation: vendored crazyflie-firmware (9ea01cd), pruned CMSIS_5, pinned Python 3.11 requirements.txt, and added eval/ suite.
- **What Worked**:
  - 30 fps onboard inference achieved with STREAM=0 (vs ~0.85 fps with STREAM=1).
  - Clamp-limited body-frame control (velMax=0.25 m/s, yawMax=25 deg/s, bearFloor=0.80 m) prevented stabilizer saturation.
  - Fixed-altitude hover (hoverZ=0.80 m) avoided ceiling climb caused by inf_z constant offset.
  - Python 3.11 host environment freeze (requirements.txt) resolved 2021 cfclient build issues.
  - Quantitative 5-position evaluation verified onboard GAP8 INT8 MAE_x=0.179 m, MAE_y=0.126 m (vs FP32 MAE_x=0.531 m, MAE_y=0.167 m) using top-96-row crop.
- **What Didn't Work**:
  - Variance-based person detector failed under real lighting/camera noise (negative result validated with synced webcam + radio log).
  - consolePutchar flood in aideck.c starved the stabilizer loop and flipped the drone on takeoff.
  - inf_z stayed constant around +0.33 m (0.32-0.37 m) across all tested positions and could not drive altitude control.
  - make clean left stale .o/.d files behind, silently linking previous binaries.
  - Stock aideck.c is currently vendored without UART1 inference_stamped_callback invocation, so track.fresh stays 0 on this snapshot.
- **Report & Patch**: [`attempts/001_shreyas_recreation_ema/REPORT.md`](attempts/001_shreyas_recreation_ema/REPORT.md)

### `002_server_kalman_filter` (`server` · `archived`)
- **Goal**: Recreate exact Frontnet 4-axis decoupled constant-velocity Kalman filter in Python (server/frontnet_kf.py) using float seconds timestamps and pure stdlib.
- **Diff vs. Previous (`001_shreyas_recreation_ema`)**: First server-side attempt: porting NanoCockpit frontnet_kf.h/.c verbatim to Python in server/frontnet_kf.py (float seconds timestamps, pure stdlib float).
- **What Worked**:
  - [2026-11-23T15:19:27+05:30] Verified 1:1 math parity on step-0 init, 30 Hz constant-velocity convergence, +/-pi angle wrapping, and bypass_filter mode
  - [2026-11-25T19:05:12+05:30] Derived r_xx from Allan first-difference white-noise variance of GAP8 logs and scaled q_vv/p_vv for 30 Hz bounded relative motion; halved command jitter and velocity noise while preserving <6cm ramp lag
  - [2026-11-25T19:51:04+05:30] Built 8-slide widescreen PowerPoint deck covering KF visual measurement theory, FrontNet decoupled formulation, Python server implementation, 30 Hz Allan-variance tuning, and hardware/closed-loop evaluation
- **What Didn't Work**:
  - _None recorded yet._
- **Report & Patch**: [`attempts/002_server_kalman_filter/REPORT.md`](attempts/002_server_kalman_filter/REPORT.md)

### `003_world_frame_kf_pipeline` (`both` · `archived`)
- **Goal**: World-frame Frontnet KF pipeline: STM32 50 Hz !STA over UART1 -> GAP8 packages state+inference over Wi-Fi -> Server world-frame transform + Frontnet KF -> Crazyradio 16 B filtered pose back to STM32.
- **Diff vs. Previous (`002_server_kalman_filter`)**: Shifted from relative body-frame KF (002) to full world-frame Frontnet pipeline: STM32 sends 50 Hz !STA over UART1, GAP8 packages latest_state+inference over Wi-Fi, server computes exact Frontnet world-frame transform + default KF, and returns 16 B filtered pose (x, y, z, phi) over Crazyradio AppChannel.
- **What Worked**:
  - [2026-12-03T10:36:17+05:30] Built and compile-verified STM32 app_kalman_world (50Hz !STA UART1 TX + 16B Crazyradio AppChannel RX + kfWorld logs), GAP8 pulp-frontnet-world (onboard Frontnet + 48B CPX_F_APP Wi-Fi TX, L2 15.17%), and server/kalman_server.py (exact Frontnet world transform + default KF + 16B Crazyradio TX + CSV log; passed end-to-end TCP/KF/quat verification).
  - [2026-12-04T22:50:42+05:30] Bench Run #1 (Drone #1 + AI-deck #1, no Flow deck) achieved 30.01 Hz end-to-end (381/381 packets, 0 skipped, 100% Crazyradio return delivery, +68-80% KF jitter reduction); Drone #2 + AI-deck #2 + Flow deck v2 verified 30 Hz GAP8 Frontnet Wi-Fi inferences and 50 Hz STM32 loop.
- **What Didn't Work**:
  - [2026-12-03T10:36:17+05:30] Crazyflie Kbuild rejects spaces in workspace directory name ('kalman 2'); STM32 build requires a space-free path.
  - [2026-12-04T22:50:42+05:30] With Flow deck v2 attached on Drone #2 + AI-deck #2, GAP8 received 0 !STA packets over UART1 (stm32_ts_ms == 0 on all 2,752 Wi-Fi packets while STM32 txCnt incremented to 8,078).
- **Report & Patch**: [`attempts/003_world_frame_kf_pipeline/REPORT.md`](attempts/003_world_frame_kf_pipeline/REPORT.md)

### `004_minimal_reversed_uart_state` (`both` · `archived`)
- **Goal**: Ultra-minimal STM32 + GAP8 reversed 24B Frontnet UART packet (ts, x, y, z, yaw) with live tunable TX frequency, radio state-rate verifier, and state-only Wi-Fi echo mode to isolate Flow-deck/STM32 saturation while keeping Drone->Laptop on Wi-Fi and Laptop->Drone on Crazyradio.
- **Diff vs. Previous (`003_world_frame_kf_pipeline`)**: Replaces 40B !STA + 13-var critical section + 1KB CRC32 table with reversed 24B original Frontnet binary frame (4B header + ts + float x,y,z,yaw), adds stripped STM32 state-only app (app_state_tx_min) with live txPeriodMs param and UART1 TX-only mode, adds GAP8 state-only/inference 24B receiver (pulp-state-wifi-min), and adds radio state-frequency check script.
- **What Worked**:
  - _None recorded yet._
- **What Didn't Work**:
  - _None recorded yet._
- **Report & Patch**: [`attempts/004_minimal_reversed_uart_state/REPORT.md`](attempts/004_minimal_reversed_uart_state/REPORT.md)

### `005_gap8_onboard_kf` (`both` · `active`)
- **Goal**: Run 1:1 server Kalman filter + world-frame transform onboard GAP8 (no server/Wi-Fi inference), send filtered pose + timing over UART1 to STM32, and measure full-cycle latency and FPS from frame capture through Frontnet, KF, and STM32 velocity command calculation.
- **Diff vs. Previous (`004_minimal_reversed_uart_state`)**: Moves world-frame transform and 1:1 Frontnet KF from laptop server onto GAP8; GAP8 sends filtered pose + GAP8 timing over UART1 to STM32; STM32 computes velocity commands and logs per-stage, full-cycle latency, and FPS.
- **What Worked**:
  - [2026-12-10T15:39:14+05:30] Implemented GAP8 onboard 1:1 Frontnet KF (pulp-frontnet-kf) and STM32 companion timing app (app_gap8_kf), reversed 24B UART state/minimal apps (app_state_tx_min, app_kalman_min, pulp-state-wifi-min) plus rate/Wi-Fi diagnostics (check_stm32_state_hz.py, state_wifi_check.py), UART1 idle-HIGH init in aideck.c and aligned sliding buffer in uart_protocol.c/.h, world-KF flight FSM + RTT/cmd latency logging (app_kalman_world, pulp-frontnet-world 56B CPX), local dashboard & offline analyzer (kalman_server.py, dashboard.html, analyze_log.py), and recorded 30.0 Hz server bench/motors-on logs and timing_summary.xlsx (bench cap->cmd 32.99 ms / RTT 43.00 ms; motors-on cap->cmd 32.23 ms / RTT 44.28 ms)
- **What Didn't Work**:
  - _None recorded yet._
- **Report & Patch**: [`attempts/005_gap8_onboard_kf/REPORT.md`](attempts/005_gap8_onboard_kf/REPORT.md)
