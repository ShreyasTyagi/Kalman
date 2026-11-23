#!/usr/bin/env python3
"""
Workspace & multi-attempt manager for Person-Tracking-On-Crazyflie / Kalman server.

Standard-library only. Keeps track of attempts across AI-deck and Server sides,
enforces single-venv and clean-build hygiene, logs worked/failed/diff history,
and streamlines incremental commits to dual remotes (github & bitbucket).
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parent.parent
ATTEMPTS_DIR = ROOT / "attempts"
EXPERIMENTS_FILE = ROOT / "EXPERIMENTS.md"
ACTIVE_STATE_FILE = ROOT / "ACTIVE_STATE.md"

FORBIDDEN_STAGE_PATTERNS = (
    re.compile(r"(^|/)BUILD(/|$)"),
    re.compile(r"(^|/)build(/|$)"),
    re.compile(r"\.o$"),
    re.compile(r"\.d$"),
    re.compile(r"(^|/)__pycache__(/|$)"),
    re.compile(r"(^|/)(venv|\.venv|env)(/|$)"),
)

MAX_COMMIT_BYTES = 50 * 1024 * 1024


def now_iso() -> str:
    return dt.datetime.now().astimezone().isoformat(timespec="seconds")


def run_git(args: list[str], check: bool = True, capture: bool = True) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        ["git", *args],
        cwd=ROOT,
        text=True,
        capture_output=capture,
        check=check,
    )


def git_out(args: list[str], default: str = "") -> str:
    res = run_git(args, check=False)
    if res.returncode != 0:
        return default
    return res.stdout.strip()


def slugify(name: str) -> str:
    s = re.sub(r"[^a-zA-Z0-9]+", "_", name.strip().lower()).strip("_")
    if not s:
        raise SystemExit("error: attempt name must contain alphanumeric characters")
    return s


def tag_for_attempt(attempt_id: str) -> str:
    return "attempt/" + attempt_id.replace("_", "-")


def load_manifests() -> list[tuple[Path, dict[str, Any]]]:
    if not ATTEMPTS_DIR.exists():
        return []
    items: list[tuple[Path, dict[str, Any]]] = []
    for child in sorted(ATTEMPTS_DIR.iterdir()):
        manifest_path = child / "manifest.json"
        if child.is_dir() and manifest_path.exists():
            data = json.loads(manifest_path.read_text(encoding="utf-8"))
            items.append((child, data))
    items.sort(key=lambda pair: int(pair[1].get("number", 0)))
    return items


def get_active_attempt() -> tuple[Path, dict[str, Any]] | None:
    manifests = load_manifests()
    for path, data in manifests:
        if data.get("status") == "active":
            return path, data
    return manifests[-1] if manifests else None


def save_manifest(attempt_dir: Path, data: dict[str, Any]) -> None:
    (attempt_dir / "manifest.json").write_text(
        json.dumps(data, indent=2) + "\n",
        encoding="utf-8",
    )


def scan_venvs() -> list[Path]:
    found: list[Path] = []
    for dirpath, dirnames, filenames in os.walk(ROOT):
        p = Path(dirpath)
        if ".git" in dirnames:
            dirnames.remove(".git")
        if "pyvenv.cfg" in filenames:
            found.append(p)
            dirnames[:] = []
            continue
        # Prune deep SDK/firmware trees
        if p == ROOT / "src":
            dirnames[:] = [d for d in dirnames if d not in ("stm32", "gap", "nina")]
    return sorted(found)


def scan_build_artifacts() -> dict[str, int]:
    counts = {"o_files": 0, "d_files": 0, "build_dirs": 0}
    src_dir = ROOT / "src"
    if not src_dir.exists():
        return counts
    for dirpath, dirnames, filenames in os.walk(src_dir):
        if "BUILD" in dirnames:
            counts["build_dirs"] += 1
        if "build" in dirnames:
            counts["build_dirs"] += 1
        for fn in filenames:
            if fn.endswith(".o"):
                counts["o_files"] += 1
            elif fn.endswith(".d"):
                counts["d_files"] += 1
    return counts


def clean_build_artifacts() -> dict[str, int]:
    removed = {"o_files": 0, "d_files": 0, "build_dirs": 0}
    src_dir = ROOT / "src"
    if not src_dir.exists():
        return removed
    for dirpath, dirnames, filenames in os.walk(src_dir, topdown=True):
        for bname in ("BUILD", "build"):
            if bname in dirnames:
                bpath = Path(dirpath) / bname
                shutil.rmtree(bpath)
                removed["build_dirs"] += 1
                dirnames.remove(bname)
        for fn in filenames:
            if fn.endswith(".o"):
                (Path(dirpath) / fn).unlink()
                removed["o_files"] += 1
            elif fn.endswith(".d"):
                (Path(dirpath) / fn).unlink()
                removed["d_files"] += 1
    return removed


def find_built_binaries() -> list[Path]:
    bins: list[Path] = []
    src_dir = ROOT / "src"
    if not src_dir.exists():
        return bins
    for p in src_dir.rglob("cf2.bin"):
        bins.append(p)
    return sorted(bins)


def render_report(data: dict[str, Any]) -> str:
    worked = data.get("worked", [])
    failed = data.get("failed", [])
    diffs = data.get("diff_notes", [])
    notes = data.get("notes", [])

    lines = [
        f"# Attempt {data['id']}",
        "",
        f"- **Number**: `{data['number']:03d}`",
        f"- **Side**: `{data.get('side', 'both')}`",
        f"- **Status**: `{data.get('status', 'active')}`",
        f"- **Previous Attempt**: `{data.get('prev_attempt') or 'none'}`",
        f"- **Created**: `{data.get('created_at', '')}`",
    ]
    if data.get("ended_at"):
        lines.append(f"- **Ended**: `{data['ended_at']}`")
    if data.get("base_commit"):
        lines.append(f"- **Base Commit**: `{data['base_commit']}`")
    if data.get("end_commit"):
        lines.append(f"- **End Commit**: `{data['end_commit']}`")
    lines += [
        "",
        "## Goal",
        data.get("goal") or "_Not specified._",
        "",
        "## How This Differs From Previous Version",
    ]
    if data.get("diff_summary"):
        lines.append(data["diff_summary"])
    if diffs:
        for item in diffs:
            lines.append(f"- {item}")
    if not data.get("diff_summary") and not diffs:
        lines.append("_No differences logged yet._")

    lines += ["", "## What Worked"]
    if worked:
        lines.extend(f"- {item}" for item in worked)
    else:
        lines.append("_Nothing logged yet._")

    lines += ["", "## What Didn't Work / Issues Hit"]
    if failed:
        lines.extend(f"- {item}" for item in failed)
    else:
        lines.append("_Nothing logged yet._")

    if notes:
        lines += ["", "## Notes"]
        lines.extend(f"- {item}" for item in notes)

    lines.append("")
    return "\n".join(lines)


def write_report(attempt_dir: Path, data: dict[str, Any]) -> None:
    (attempt_dir / "REPORT.md").write_text(render_report(data), encoding="utf-8")


def sync_ledgers() -> None:
    manifests = load_manifests()
    active = get_active_attempt()

    # 1. Regenerate EXPERIMENTS.md
    exp_lines = [
        "# Experiments & Attempt Ledger",
        "",
        "Chronological record of all from-scratch builds and iterations across the **AI-deck** and **Server** sides.",
        "Managed via `./ws` (`tools/ws.py`).",
        "",
        "## Summary Table",
        "",
        "| ID | Side | Status | Based On | Summary / Goal | Worked | Didn't Work |",
        "| :--- | :--- | :--- | :--- | :--- | :--- | :--- |",
    ]
    for _, d in manifests:
        aid = d["id"]
        side = d.get("side", "both")
        status = d.get("status", "active")
        prev = d.get("prev_attempt") or "—"
        goal = (d.get("goal") or "—").replace("|", "\\|").replace("\n", " ")
        worked_summary = "; ".join(d.get("worked", [])[:2]).replace("|", "\\|") or "—"
        failed_summary = "; ".join(d.get("failed", [])[:2]).replace("|", "\\|") or "—"
        exp_lines.append(
            f"| [`{aid}`](attempts/{aid}/REPORT.md) | `{side}` | `{status}` | `{prev}` | {goal} | {worked_summary} | {failed_summary} |"
        )

    exp_lines += ["", "## Detailed Attempt Log", ""]
    for _, d in manifests:
        aid = d["id"]
        exp_lines += [
            f"### `{aid}` (`{d.get('side', 'both')}` · `{d.get('status', 'active')}`)",
            f"- **Goal**: {d.get('goal') or '—'}",
            f"- **Diff vs. Previous (`{d.get('prev_attempt') or 'none'}`)**: {d.get('diff_summary') or '—'}",
        ]
        for dn in d.get("diff_notes", []):
            exp_lines.append(f"  - {dn}")
        exp_lines.append("- **What Worked**:")
        if d.get("worked"):
            for w in d["worked"]:
                exp_lines.append(f"  - {w}")
        else:
            exp_lines.append("  - _None recorded yet._")
        exp_lines.append("- **What Didn't Work**:")
        if d.get("failed"):
            for f in d["failed"]:
                exp_lines.append(f"  - {f}")
        else:
            exp_lines.append("  - _None recorded yet._")
        exp_lines += [f"- **Report & Patch**: [`attempts/{aid}/REPORT.md`](attempts/{aid}/REPORT.md)", ""]

    EXPERIMENTS_FILE.write_text("\n".join(exp_lines), encoding="utf-8")

    # 2. Regenerate ACTIVE_STATE.md
    branch = git_out(["branch", "--show-current"], default="HEAD")
    head = git_out(["rev-parse", "--short", "HEAD"], default="unborn")
    venvs = scan_venvs()
    canonical_venv = ROOT / ".venv"
    venv_state = "present (`.venv`)" if canonical_venv in venvs else "not yet created (create at `.venv`)"
    remotes = list_git_remotes()
    remote_lines = [
        f"- `{name}`: `{url}`" for name, url in remotes.items()
    ] or ["- _No remotes configured._"]

    act_lines = [
        "# Active Workspace State",
        "",
        f"- **Updated**: `{now_iso()}`",
        f"- **Workspace Root**: `{ROOT}`",
        f"- **Git Branch / HEAD**: `{branch}` @ `{head}`",
        f"- **Canonical Python Virtualenv**: {venv_state}",
        f"- **All Detected Virtualenvs**: {', '.join(str(v.relative_to(ROOT)) for v in venvs) if venvs else 'none'}",
        "",
        "## Current Attempt",
    ]
    if active:
        _, ad = active
        act_lines += [
            f"- **Attempt ID**: `{ad['id']}`",
            f"- **Side**: `{ad.get('side', 'both')}`",
            f"- **Status**: `{ad.get('status', 'active')}`",
            f"- **Previous Attempt**: `{ad.get('prev_attempt') or 'none'}`",
            f"- **Goal**: {ad.get('goal') or '—'}",
            f"- **Report**: [`attempts/{ad['id']}/REPORT.md`](attempts/{ad['id']}/REPORT.md)",
        ]
    else:
        act_lines.append("- _No attempts initialized yet._")

    act_lines += [
        "",
        "## Upcoming Project Direction (User-Led)",
        "- **Goal**: Run the Kalman filter server on the laptop and share inference over Wi-Fi.",
        "- **Authority Rule**: Shreyas Tyagi is the sole lead. Wait for explicit instructions before adding or modifying any code.",
        "",
        "## Configured Git Remotes",
        *remote_lines,
        "",
    ]
    ACTIVE_STATE_FILE.write_text("\n".join(act_lines), encoding="utf-8")


def list_git_remotes() -> dict[str, str]:
    res = run_git(["remote"], check=False)
    if res.returncode != 0:
        return {}
    remotes: dict[str, str] = {}
    for name in [line.strip() for line in res.stdout.splitlines() if line.strip()]:
        url = git_out(["remote", "get-url", name])
        if url:
            remotes[name] = url
    return remotes


def check_staged_hygiene() -> list[str]:
    staged = git_out(["diff", "--cached", "--name-only"])
    violations: list[str] = []
    for path_str in staged.splitlines():
        path_str = path_str.strip()
        if not path_str:
            continue
        for pat in FORBIDDEN_STAGE_PATTERNS:
            if pat.search(path_str):
                violations.append(f"forbidden path: {path_str}")
                break
        p = ROOT / path_str
        if p.exists() and p.is_file() and p.stat().st_size > MAX_COMMIT_BYTES:
            violations.append(f"file >50MB: {path_str}")
    return violations


def cmd_status(_args: argparse.Namespace) -> int:
    top = git_out(["rev-parse", "--show-toplevel"])
    branch = git_out(["branch", "--show-current"], default="HEAD")
    head = git_out(["rev-parse", "--short", "HEAD"], default="unborn")
    porcelain = [ln for ln in git_out(["status", "--porcelain"]).splitlines() if ln.strip()]

    active = get_active_attempt()
    venvs = scan_venvs()
    artifacts = scan_build_artifacts()
    remotes = list_git_remotes()

    print("=== Workspace Status ===")
    print(f"Root          : {ROOT}")
    print(f"Git Toplevel  : {top}")
    print(f"Git Branch    : {branch} @ {head}")
    print(f"Working Tree  : {'clean' if not porcelain else f'{len(porcelain)} modified/untracked path(s)'}")

    print("\n=== Active Attempt ===")
    if active:
        _, ad = active
        print(f"ID            : {ad['id']}")
        print(f"Side          : {ad.get('side', 'both')}")
        print(f"Status        : {ad.get('status', 'active')}")
        print(f"Based On      : {ad.get('prev_attempt') or 'none'}")
        print(f"Goal          : {ad.get('goal') or '(not set)'}")
    else:
        print("None initialized.")

    print("\n=== Environment & Build Hygiene ===")
    canonical = ROOT / ".venv"
    if not venvs:
        print("Virtualenv    : none created yet (canonical path: .venv)")
    else:
        rels = [str(v.relative_to(ROOT)) for v in venvs]
        print(f"Virtualenvs   : {', '.join(rels)}")
        extra = [v for v in venvs if v != canonical]
        if extra:
            print("WARNING       : Non-canonical virtualenvs detected! Keep only .venv at workspace root.")
    print(
        f"Build Output  : {artifacts['o_files']} .o, {artifacts['d_files']} .d, "
        f"{artifacts['build_dirs']} build/BUILD dir(s)"
    )

    print("\n=== Dual-Remote Sync ===")
    for rname in ("github", "bitbucket"):
        if rname not in remotes:
            print(f"{rname:<13}: NOT CONFIGURED (set with `./ws remotes --{rname} <url>`)")
            continue
        url = remotes[rname]
        tracking = git_out(["rev-parse", "--abbrev-ref", f"{rname}/{branch}"])
        if tracking:
            counts = git_out(["rev-list", "--left-right", "--count", f"{rname}/{branch}...HEAD"])
            behind, ahead = (counts.split() + ["0", "0"])[:2]
            sync_info = f"ahead {ahead}, behind {behind} vs {rname}/{branch}"
        else:
            sync_info = "no tracking ref fetched yet"
        print(f"{rname:<13}: {url} ({sync_info})")
    return 0


def cmd_new_attempt(args: argparse.Namespace) -> int:
    active = get_active_attempt()
    manifests = load_manifests()
    next_num = (int(manifests[-1][1]["number"]) + 1) if manifests else 0

    slug = slugify(args.name)
    new_id = f"{next_num:03d}_{slug}"
    new_dir = ATTEMPTS_DIR / new_id
    if new_dir.exists():
        raise SystemExit(f"error: attempt directory already exists: {new_dir}")

    now = now_iso()
    head = git_out(["rev-parse", "--short", "HEAD"], default="unborn")
    prev_id = None

    # Archive outgoing attempt if active
    if active:
        prev_dir, prev_data = active
        prev_id = prev_data["id"]
        if args.prev_worked:
            prev_data.setdefault("worked", []).append(f"[{now}] {args.prev_worked}")
        if args.prev_failed:
            prev_data.setdefault("failed", []).append(f"[{now}] {args.prev_failed}")
        prev_data["status"] = "archived"
        prev_data["ended_at"] = now
        prev_data["end_commit"] = head

        base_commit = prev_data.get("base_commit")
        if base_commit:
            diff_res = run_git(
                ["diff", base_commit, "--", ".", ":(exclude)attempts", ":(exclude)EXPERIMENTS.md", ":(exclude)ACTIVE_STATE.md"],
                check=False,
            )
            (prev_dir / "diff_from_prev.patch").write_text(diff_res.stdout or "", encoding="utf-8")

        built_bins = find_built_binaries()
        if built_bins:
            bin_dir = prev_dir / "binaries"
            bin_dir.mkdir(parents=True, exist_ok=True)
            for b in built_bins:
                shutil.copy2(b, bin_dir / b.name)

        save_manifest(prev_dir, prev_data)
        write_report(prev_dir, prev_data)

    if args.clean_build:
        removed = clean_build_artifacts()
        print(
            f"Cleaned build artifacts: {removed['o_files']} .o, "
            f"{removed['d_files']} .d, {removed['build_dirs']} build/BUILD dir(s)"
        )

    new_dir.mkdir(parents=True, exist_ok=True)
    new_data: dict[str, Any] = {
        "number": next_num,
        "id": new_id,
        "side": args.side,
        "status": "active",
        "prev_attempt": prev_id,
        "created_at": now,
        "base_commit": head,
        "goal": args.goal or "",
        "diff_summary": args.diff_from_prev or "",
        "diff_notes": [],
        "worked": [],
        "failed": [],
        "notes": [],
    }
    save_manifest(new_dir, new_data)
    write_report(new_dir, new_data)
    (new_dir / "diff_from_prev.patch").write_text("", encoding="utf-8")

    sync_ledgers()

    paths_to_stage = [str(new_dir.relative_to(ROOT)), "EXPERIMENTS.md", "ACTIVE_STATE.md"]
    if active:
        paths_to_stage.append(str(active[0].relative_to(ROOT)))
    run_git(["add", *paths_to_stage])
    commit_msg = f"chore(attempt-{next_num:03d}): start {new_id} ({args.side})"
    run_git(["commit", "-m", commit_msg])
    run_git(["tag", "-f", tag_for_attempt(new_id)])

    print(f"Started attempt {new_id} (tag: {tag_for_attempt(new_id)})")
    return 0


def cmd_log(args: argparse.Namespace) -> int:
    active = get_active_attempt()
    if not active:
        raise SystemExit("error: no active attempt found")
    attempt_dir, data = active
    now = now_iso()

    changed = False
    if args.worked:
        data.setdefault("worked", []).append(f"[{now}] {args.worked}")
        changed = True
    if args.failed:
        data.setdefault("failed", []).append(f"[{now}] {args.failed}")
        changed = True
    if args.diff_note:
        data.setdefault("diff_notes", []).append(f"[{now}] {args.diff_note}")
        changed = True
    if args.note:
        data.setdefault("notes", []).append(f"[{now}] {args.note}")
        changed = True

    if not changed:
        raise SystemExit("error: pass at least one of --worked, --failed, --diff-note, or --note")

    save_manifest(attempt_dir, data)
    write_report(attempt_dir, data)
    sync_ledgers()

    run_git(["add", str(attempt_dir.relative_to(ROOT)), "EXPERIMENTS.md", "ACTIVE_STATE.md"])
    run_git(["commit", "-m", f"docs(attempt-{data['number']:03d}): log experiment findings"])
    print(f"Logged findings to {data['id']} and committed.")
    return 0


def cmd_checkpoint(args: argparse.Namespace) -> int:
    active = get_active_attempt()
    if not active:
        raise SystemExit("error: no active attempt found")
    attempt_dir, data = active
    now = now_iso()

    if args.worked:
        data.setdefault("worked", []).append(f"[{now}] {args.worked}")
    if args.failed:
        data.setdefault("failed", []).append(f"[{now}] {args.failed}")
    if args.worked or args.failed:
        save_manifest(attempt_dir, data)
        write_report(attempt_dir, data)

    sync_ledgers()
    run_git(["add", "-A"])

    violations = check_staged_hygiene()
    if violations:
        run_git(["reset"], check=False)
        raise SystemExit("error: aborted checkpoint due to hygiene violations:\n  - " + "\n  - ".join(violations))

    staged = git_out(["diff", "--cached", "--name-only"])
    if not staged:
        print("Nothing to commit; working tree clean.")
        return 0

    trailers = [
        f"Attempt: {data['id']}",
        f"Side: {data.get('side', 'both')}",
    ]
    if args.worked:
        trailers.append(f"Worked: {args.worked}")
    if args.failed:
        trailers.append(f"Failed: {args.failed}")

    full_msg = args.message.strip() + "\n\n" + "\n".join(trailers)
    run_git(["commit", "-m", full_msg])
    print(f"Created incremental checkpoint on attempt {data['id']}.")
    return 0


def cmd_remotes(args: argparse.Namespace) -> int:
    changed = False
    for rname, url in (("github", args.github), ("bitbucket", args.bitbucket)):
        if url:
            existing = list_git_remotes()
            if rname in existing:
                run_git(["remote", "set-url", rname, url])
            else:
                run_git(["remote", "add", rname, url])
            changed = True
            print(f"Configured remote '{rname}' -> {url}")

    if changed:
        sync_ledgers()

    remotes = list_git_remotes()
    if not remotes:
        print("No local git remotes configured.")
    else:
        for name, url in remotes.items():
            print(f"{name}\t{url}")
    if "bitbucket" not in remotes:
        print("Note: 'bitbucket' remote is not configured yet. Run `./ws remotes --bitbucket <url>` when ready.")
    return 0


def cmd_push(args: argparse.Namespace) -> int:
    remotes = list_git_remotes()
    targets = ["github", "bitbucket"] if args.remote == "all" else [args.remote]
    branch = git_out(["branch", "--show-current"], default="main")

    exit_code = 0
    for rname in targets:
        if rname not in remotes:
            print(f"[{rname}] skipped: remote not configured (`./ws remotes --{rname} <url>`).")
            if args.remote != "all":
                exit_code = 1
            continue
        print(f"[{rname}] pushing {branch} and attempt tags to {remotes[rname]} ...")
        res = run_git(["push", rname, branch, "--tags"], check=False, capture=False)
        if res.returncode != 0:
            print(f"[{rname}] push failed (exit {res.returncode}).")
            exit_code = res.returncode
    return exit_code


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="ws", description="Managed multi-attempt Crazyflie workspace CLI")
    sub = p.add_subparsers(dest="command", required=True)

    sp_status = sub.add_parser("status", help="Show active attempt, env/build hygiene, and remote sync status")
    sp_status.set_defaults(func=cmd_status)

    sp_new = sub.add_parser("new-attempt", help="Archive current attempt and start a new attempt cleanly")
    sp_new.add_argument("--side", choices=["aideck", "server", "both"], required=True)
    sp_new.add_argument("--name", required=True, help="Short slug for the new attempt")
    sp_new.add_argument("--goal", default="", help="Goal for this attempt")
    sp_new.add_argument("--diff-from-prev", default="", help="How this attempt differs from the previous one")
    sp_new.add_argument("--prev-worked", default="", help="Summary of what worked in the previous attempt")
    sp_new.add_argument("--prev-failed", default="", help="Summary of what failed in the previous attempt")
    sp_new.add_argument("--clean-build", action="store_true", help="Remove stale .o/.d/BUILD artifacts")
    sp_new.set_defaults(func=cmd_new_attempt)

    sp_log = sub.add_parser("log", help="Append worked/failed/diff notes to the active attempt and commit")
    sp_log.add_argument("--worked", default="", help="What worked")
    sp_log.add_argument("--failed", default="", help="What didn't work")
    sp_log.add_argument("--diff-note", default="", help="Difference vs previous version")
    sp_log.add_argument("--note", default="", help="General note")
    sp_log.set_defaults(func=cmd_log)

    sp_cp = sub.add_parser("checkpoint", help="Create an incremental hygiene-checked git commit")
    sp_cp.add_argument("message", help="Commit message")
    sp_cp.add_argument("--worked", default="", help="Optional worked finding to log")
    sp_cp.add_argument("--failed", default="", help="Optional failed finding to log")
    sp_cp.set_defaults(func=cmd_checkpoint)

    sp_rem = sub.add_parser("remotes", help="Show or configure github and bitbucket remotes")
    sp_rem.add_argument("--github", default="", help="Personal GitHub remote URL")
    sp_rem.add_argument("--bitbucket", default="", help="Lab Bitbucket remote URL")
    sp_rem.set_defaults(func=cmd_remotes)

    sp_push = sub.add_parser("push", help="Push branch and attempt tags to github/bitbucket")
    sp_push.add_argument("--remote", choices=["all", "github", "bitbucket"], default="all")
    sp_push.set_defaults(func=cmd_push)

    return p


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    return int(args.func(args))


if __name__ == "__main__":
    sys.exit(main())
