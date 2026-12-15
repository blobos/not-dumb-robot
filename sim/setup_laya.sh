#!/usr/bin/env bash
# Install Laya (the decision model) on this host and check it can decide.
#
#   ./sim/setup_laya.sh              # venv + laya + English checkpoint + check
#   ./sim/setup_laya.sh --cpu         # force a CPU-only torch build
#   ./sim/setup_laya.sh --no-model    # skip the ~1.6 GB checkpoint download
#
# Why a venv and not the container: Laya runs on the PC, beside the LLM, and
# only ever sees the state JSON the robot writes (see Docs/Proposal.md -
# "Decision model ... ~ PC"). The ROS container has no Python packaging at all,
# so installing there would mean inventing one. This keeps the robot image
# untouched.
#
# Why uv: it is already on this host, it handles the CUDA torch wheel and the
# hundreds of megabytes of nvidia-* dependencies in one command, and
# --torch-backend picks the build that matches the machine instead of guessing.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
VENV="$ROOT/.venv"
BACKEND=auto
WANT_MODEL=1

for arg in "$@"; do
  case "$arg" in
    --cpu) BACKEND=cpu ;;
    --no-model) WANT_MODEL=0 ;;
    -h|--help) sed -n '2,16p' "${BASH_SOURCE[0]}"; exit 0 ;;
    *) echo "unknown argument: $arg" >&2; exit 2 ;;
  esac
done

command -v uv >/dev/null 2>&1 || {
  echo "error: uv is not installed. See https://docs.astral.sh/uv/" >&2
  exit 1
}

if [ ! -d "$VENV" ]; then
  echo "creating $VENV"
  uv venv "$VENV" --python 3.12
fi

echo "installing laya (torch backend: $BACKEND)"
uv pip install --python "$VENV/bin/python" --torch-backend="$BACKEND" laya

# cv2 is only needed to build a state from a frame on this host. The robot
# writes state_*.json itself, so this is for testing the pipeline without the
# sim running. Headless: there is no display on the PC lane.
uv pip install --python "$VENV/bin/python" opencv-python-headless >/dev/null

"$VENV/bin/python" -I -c 'import laya; print("laya", laya.__version__)'

if [ "$WANT_MODEL" = 1 ]; then
  echo "downloading the English checkpoint (first run only, ~1.6 GB)"
  "$VENV/bin/python" - <<'PY'
import laya
agent = laya.load("convaiinnovations/laya")
print("checkpoint ready")
PY
fi

echo "checking the decision pipeline"
"$VENV/bin/python" "$HERE/nav/decide.py" --questions >/dev/null
if [ "$WANT_MODEL" = 1 ]; then
  "$VENV/bin/python" "$HERE/nav/decide.py" \
    "go to the kitchen and tell me what is there" --room base 2>/dev/null \
    | sed 's/^/  /'
fi

echo
echo "done. Try:"
echo "  $VENV/bin/python sim/nav/decide.py \"What's cooking?\" --state sim/captures/state_kitchen.json"