#!/usr/bin/env bash
#
# flash_gap8.sh - build and flash the AI-deck in one of two modes.
#
# Run this INSIDE the GAP SDK 3.8.1 container, from src/gap/examples/pulp-frontnet
# in the bootstrapped tree.
#
#   ./flash_gap8.sh flight    inference only,  ~30 fps    (no Wi-Fi frames)
#   ./flash_gap8.sh capture   Wi-Fi streaming, ~0.85 fps  (for dataset capture)
#
# The two modes differ by exactly one compile-time define. There is no second
# source tree -- see src/gap/examples/pulp-frontnet/config.h.
#
set -euo pipefail

MODE="${1:-}"

case "$MODE" in
  flight)  STREAM=0 ;;
  capture) STREAM=1 ;;
  *)
    echo "usage: $0 {flight|capture}" >&2
    echo >&2
    echo "  flight   STREAM=0  inference ~30 fps,   streamer off" >&2
    echo "  capture  STREAM=1  inference ~0.85 fps, streamer on"  >&2
    exit 2
    ;;
esac

[ -f Makefile ] || { echo "run this from the pulp-frontnet app dir" >&2; exit 1; }

echo "==> mode=$MODE  (STREAM=$STREAM)"
make clean
make STREAM="$STREAM" all flash

echo
echo "==> flashed: $MODE"
[ "$STREAM" = 1 ] && echo "    expect ~0.85 fps inference; frames stream over Wi-Fi"
[ "$STREAM" = 0 ] && echo "    expect ~30 fps inference; NO frames over Wi-Fi (this is correct)"
