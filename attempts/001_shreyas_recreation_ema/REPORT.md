# Attempt 001_shreyas_recreation_ema

- **Number**: `001`
- **Side**: `both`
- **Status**: `active`
- **Previous Attempt**: `000_nanocockpit_baseline`
- **Base Commit**: `87b273c` (`attempt/001-shreyas-recreation-ema`)

## Goal
Self-contained vendored recreation of autonomous person-following on Crazyflie 2.1 with 50 Hz body-frame EMA + hard clamps, Makefile-gated GAP8 streamer, and 5-position empirical evaluation.

## How This Differs From Previous Version
Replaced NanoCockpit odom-frame KF + feedforward with 50 Hz body-frame EMA (`alpha=0.30`) + hard velocity/yaw clamps (`0.25 m/s`, `25 deg/s`), pinned altitude to `hoverZ=0.80 m`, moved `STREAM=0|1` into GAP8 `Makefile`, and added 5-position ground-truth vs FP32 evaluation (`eval/`).

- STM32 app: replaced `src/stm32/app/` (odom KF + feedforward) with `src/stm32/examples/app_trackmin/src/tracking_min3d.c` (body-frame EMA + hard clamps + 5-state FSM).
- GAP8 build: parameterized `STREAM=0|1` in `src/gap/examples/pulp-frontnet/Makefile` and added `tools/flash_gap8.sh`.
- Vendoring & evaluation: vendored `crazyflie-firmware` (`9ea01cd`), pruned `CMSIS_5`, pinned Python 3.11 `requirements.txt`, and added `eval/` suite.

## What Worked
- 30 fps onboard inference achieved with `STREAM=0` (vs ~0.85 fps with `STREAM=1`).
- Clamp-limited body-frame control (`velMax=0.25 m/s`, `yawMax=25 deg/s`, `bearFloor=0.80 m`) prevented stabilizer saturation.
- Fixed-altitude hover (`hoverZ=0.80 m`) avoided ceiling climb caused by `inf_z` constant offset.
- Python 3.11 host environment freeze (`requirements.txt`) resolved 2021 `cfclient` build issues.
- Quantitative 5-position evaluation verified onboard GAP8 INT8 `MAE_x=0.179 m`, `MAE_y=0.126 m` (vs FP32 `MAE_x=0.531 m`, `MAE_y=0.167 m`) using top-96-row crop.

## What Didn't Work / Issues Hit
- Variance-based person detector failed under real lighting/camera noise (negative result validated with synced webcam + radio log).
- `consolePutchar` flood in `aideck.c` starved the stabilizer loop and flipped the drone on takeoff.
- `inf_z` stayed constant around `+0.33 m` (`0.32–0.37 m`) across all tested positions and could not drive altitude control.
- `make clean` left stale `.o`/`.d` files behind, silently linking previous binaries.
- Stock `aideck.c` is currently vendored without UART1 `inference_stamped_callback` invocation, so `track.fresh` stays `0` on this snapshot.

## Notes
- Imported from `https://github.com/ShreyasTyagi/Person-Tracking-On-Crazyflie` (commit `87b273c`, tagged `attempt/001-shreyas-recreation-ema`).
- Next project direction (user-led): run Kalman filter server on laptop and share inference over Wi-Fi.
