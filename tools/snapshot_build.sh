#!/usr/bin/env bash
set -euo pipefail

LABEL="${1:?Usage: snapshot_build.sh <short-label>}"
TS="$(date +%Y%m%d_%H%M%S)"
REPO=~/nc-repro/repo
OUT=~/nc-repro/backup/builds/"${TS}_${LABEL}"

mkdir -p "$OUT"

if [ -f "$REPO/src/stm32/app/cf2.bin" ]; then
  cp "$REPO/src/stm32/app/cf2.bin" "$OUT/cf2.bin"
else
  echo "WARNING: cf2.bin not found at $REPO/src/stm32/app/cf2.bin -- rebuild before snapshotting." >&2
fi

git -C "$REPO" log --oneline -1  > "$OUT/commit.txt"
git -C "$REPO" diff              > "$OUT/patch.diff"
git -C "$REPO" status --porcelain > "$OUT/status.txt"

echo "Snapshot saved to: $OUT"
echo "  cf2.bin    : $( [ -f "$OUT/cf2.bin" ] && echo present || echo MISSING )"
echo "  commit     : $(cat "$OUT/commit.txt")"
echo "  patch.diff : $(wc -l < "$OUT/patch.diff") lines"
echo
echo "To reflash this exact build later:"
echo "  python ~/nc-repro/backup/tools/flash_stm32.py $OUT/cf2.bin"
