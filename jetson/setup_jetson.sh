#!/bin/bash
# jetson/setup_jetson.sh: user-level install on the Jetson (no sudo). Run from anywhere:
#   bash dream_sample/jetson/setup_jetson.sh
# Creates dream_sample/.venv with the JetPack system Python (3.8 on JetPack 5, 3.10 on JetPack 6), installs
# requirements.txt (all have aarch64 wheels), copies AgileX's CAN scripts to jetson/can_scripts/, runs stages 1-3.
set -euo pipefail
cd "$(dirname "$0")/.."
T0=$(date +%s)
step() { echo "$(date +%T) [$(( $(date +%s) - T0 ))s] $*"; }
step "machine: $(uname -m) | $(head -1 /etc/nv_tegra_release 2>/dev/null || echo 'not a Jetson') | python3 $(python3 -V 2>&1)"
if ! command -v uv >/dev/null && [ ! -x "$HOME/.local/bin/uv" ]; then
  step "installing uv to ~/.local/bin (no sudo)"
  curl -LsSf https://astral.sh/uv/install.sh | sh
fi
UV=$(command -v uv || echo "$HOME/.local/bin/uv")
rm -rf .venv   # a venv copied from another machine (x86 laptop) does not work here
step "venv with system python3"
"$UV" venv -q --python "$(command -v python3)" .venv
step "pip install -r requirements.txt (progress below)"
"$UV" pip install --python .venv/bin/python -r requirements.txt
SCR=$(.venv/bin/python -c "import pyAgxArm, os; print(os.path.join(os.path.dirname(pyAgxArm.__file__), 'scripts', 'linux'))")
mkdir -p jetson/can_scripts && cp "$SCR"/*.sh jetson/can_scripts/
step "AgileX CAN scripts copied to jetson/can_scripts/ (from $SCR)"
step "running verification stages 1-3"
.venv/bin/python jetson/verify_jetson.py
