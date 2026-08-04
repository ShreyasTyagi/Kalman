#!/usr/bin/env bash
#
# setup.sh - create the host virtualenv from sources vendored in this repo.
#
# Nothing is fetched from another repository. cfclient and the CPX streamer
# are installed editable from src/client/.
#
#   ./tools/setup.sh [python]      # default: python3.11
#
set -euo pipefail

PY="${1:-python3.11}"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VENV="$REPO/venv"

command -v "$PY" >/dev/null || {
  echo "error: $PY not found." >&2
  echo "The 2021-era cfclient stack (PyQt5, pyqtgraph, asyncqt) does not build" >&2
  echo "on Python 3.12+. Install 3.11, or pass a different interpreter." >&2
  exit 1
}

echo "==> python : $($PY --version)"
echo "==> venv   : $VENV"

"$PY" -m venv "$VENV"
# shellcheck disable=SC1091
source "$VENV/bin/activate"

pip install --quiet --upgrade pip wheel
echo "==> installing pinned dependencies"
pip install -r "$REPO/requirements.txt"

echo "==> installing vendored clients (editable)"
pip install -e "$REPO/src/client/crazyflie-clients-python"
pip install -e "$REPO/src/client/aideck_cpx_streamer"

cat <<EOF

Done. Activate with:

  source $VENV/bin/activate

Next: flash the NRF51 with the 2021.06 release from cfclient, ONCE per
Crazyflie, before loading the STM32 build. See docs/SETUP.md.

Note: the evaluation scripts additionally need torch, pandas, matplotlib and
pillow, which are NOT in requirements.txt. See docs/SETUP.md.
EOF
