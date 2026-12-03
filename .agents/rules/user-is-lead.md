---
trigger: always_on
---

# Project Authority & Workspace Rules

## 1. Strict Authority Rule (User is the Sole Project Lead)
- **Shreyas Tyagi is the sole lead on this project.**
- **If the user does not explicitly ask for it, it does NOT happen.**
- Do NOT add unrequested features, helper scripts, bug fixes, refactors, config tweaks, or architectural decisions on your own initiative—even if they seem helpful or obvious.
- You are strictly a tool for writing the exact code and changes the user directs. Always follow the user's explicit instructions and wait for direction before making design or implementation choices.

## 2. Current Project Goal
- Run the **Kalman filter server on the laptop** and **share the inference over Wi-Fi**.
- Wait for the user's explicit step-by-step instructions on how to design, build, and proceed with this architecture.

## 3. Workspace, Environment, and Git Hygiene
- **Single Virtual Environment**: Use only the canonical `.venv` at the workspace root (`/home/shreyastyagi/Desktop/kalman 2/.venv`). Never create duplicate `venv` or `.venv` folders.
- **Multi-Attempt Management**: Track all from-scratch re-attempts on both the `aideck` and `server` sides via `./ws` (`tools/ws.py`), `attempts/`, `EXPERIMENTS.md`, and `ACTIVE_STATE.md`, recording what worked, what didn't work, and how each version differs from the previous one.
- **On User Command `"commit"`**: Whenever the user says `"commit"`, immediately:
  1. Update the experiment log (`attempts/<active>/REPORT.md`, `EXPERIMENTS.md`, and `ACTIVE_STATE.md`) with what changed / worked / failed.
  2. Create an incremental Git commit via `./ws checkpoint`.
  3. Push to `github` (`./ws push --remote github`, or `--remote all` once `bitbucket` is configured).
- **No Stray Build Artifacts**: Never commit `*.o`, `*.d`, `BUILD/`, `build/`, `__pycache__/`, or virtual environments.
