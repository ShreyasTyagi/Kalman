# Attempt 002_server_kalman_filter

- **Number**: `002`
- **Side**: `server`
- **Status**: `archived`
- **Previous Attempt**: `001_shreyas_recreation_ema`
- **Created**: `2026-11-23T15:18:01+05:30`
- **Ended**: `2026-12-03T10:17:01+05:30`
- **Base Commit**: `ac1915a`
- **End Commit**: `ca37c3c`

## Goal
Recreate exact Frontnet 4-axis decoupled constant-velocity Kalman filter in Python (server/frontnet_kf.py) using float seconds timestamps and pure stdlib.

## How This Differs From Previous Version
First server-side attempt: porting NanoCockpit frontnet_kf.h/.c verbatim to Python in server/frontnet_kf.py (float seconds timestamps, pure stdlib float).

## What Worked
- [2026-11-23T15:19:27+05:30] Verified 1:1 math parity on step-0 init, 30 Hz constant-velocity convergence, +/-pi angle wrapping, and bypass_filter mode
- [2026-11-25T19:05:12+05:30] Derived r_xx from Allan first-difference white-noise variance of GAP8 logs and scaled q_vv/p_vv for 30 Hz bounded relative motion; halved command jitter and velocity noise while preserving <6cm ramp lag
- [2026-11-25T19:51:04+05:30] Built 8-slide widescreen PowerPoint deck covering KF visual measurement theory, FrontNet decoupled formulation, Python server implementation, 30 Hz Allan-variance tuning, and hardware/closed-loop evaluation

## What Didn't Work / Issues Hit
_Nothing logged yet._
