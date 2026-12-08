# Active Workspace State

- **Updated**: `2026-12-08T15:34:43+05:30`
- **Workspace Root**: `/home/shreyastyagi/Desktop/kalman 2`
- **Git Branch / HEAD**: `main` @ `04d25fa`
- **Canonical Python Virtualenv**: present (`.venv`)
- **All Detected Virtualenvs**: .venv

## Current Attempt
- **Attempt ID**: `005_gap8_onboard_kf`
- **Side**: `both`
- **Status**: `active`
- **Previous Attempt**: `004_minimal_reversed_uart_state`
- **Goal**: Run 1:1 server Kalman filter + world-frame transform onboard GAP8 (no server/Wi-Fi inference), send filtered pose + timing over UART1 to STM32, and measure full-cycle latency and FPS from frame capture through Frontnet, KF, and STM32 velocity command calculation.
- **Report**: [`attempts/005_gap8_onboard_kf/REPORT.md`](attempts/005_gap8_onboard_kf/REPORT.md)

## Upcoming Project Direction (User-Led)
- **Goal**: Run the Kalman filter server on the laptop and share inference over Wi-Fi.
- **Authority Rule**: Shreyas Tyagi is the sole lead. Wait for explicit instructions before adding or modifying any code.

## Configured Git Remotes
- `github`: `git@github.com:ShreyasTyagi/Kalman.git`
