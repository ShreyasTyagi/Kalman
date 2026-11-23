# Attempt 000_nanocockpit_baseline

- **Number**: `000`
- **Side**: `both`
- **Status**: `archived`
- **Previous Attempt**: `none`
- **Upstream Pin**: `idsia-robotics/nanocockpit` (`741f12b`)

## Goal
Upstream IDSIA NanoCockpit framework: onboard GAP8 INT8 PULP-Frontnet + 100 Hz STM32 odometry-frame 4-axis Kalman Filter + velocity feedforward + CPX Wi-Fi streamer.

## How This Differs From Previous Version
Initial upstream reference baseline (`idsia-robotics/nanocockpit` @ `741f12b`).

## What Worked
- Full multi-chip architecture (GAP8 stackless coroutines + DORY INT8 PULP-Frontnet + STM32 100 Hz odometry-frame KF + NINA ESP32 CPX SPI-to-Wi-Fi bridge).
- 100 Hz STM32->GAP8 state forwarding (`!STA`/`!RNG`) with timestamped historical state lookup for ~33 ms pipeline delay compensation.
- Ground-altitude reference mode (`GROUND_ALTITUDE_REF = 1.4 m`) avoids using noisy `z` prediction for altitude control.

## What Didn't Work / Issues Hit
- CPX Wi-Fi streamer left enabled by default in `config.h` collapses GAP8 inference rate to ~0.85 fps.
- High `maxHorizontalSpeed` (`4.8 m/s`), velocity feedforward (`k_lin = 1.0`), and coupling target pose to noisy subject `phi` can cause aggressive setpoints without mocap/tuned KF.
- `aideck.c` forwards non-header UART1 bytes via `consolePutchar()`, risking stabilizer starvation when GAP8 prints verbose output.
