#!/usr/bin/env bash
# Ask the robot something in plain English; it drives, scans, and answers.
#
#   ./sim/ask.sh "what's on the table"   # one utterance, one sentence back
#   ./sim/ask.sh                        # REPL prompt
#   ./sim/ask.sh --voice                 # speak it (needs a mic; confirm first)
#   ./sim/ask.sh --wav clip.wav [--yes]  # transcribe a recording, confirm, run
#   ./sim/ask.sh --speak "what's there"  # also speak the reply (ROBOT_TTS=1 too)
#
# Audio (sim/nav/stt.py + tts.py): the transcript is always shown and
# confirmed before anything executes; empty/garbage is re-asked, never
# run. --wav is the mic-free path (this PC has no verified mic - see
# sim/README.md "Speech in/out"). TTS fails soft to the printed reply.
#
# Run ./sim/run.sh first (terminal 1) - without the sim up this fails with
# instructions instead of hanging. Laya lives on this host, beside the LLM
# (Docs/Proposal.md), so unlike drive.sh this script never sources the ROS
# workspace itself: the robot leg runs inside the container (execute.py +
# room_nav.py), and only the resolved-token/state-JSON bridge crosses.
set -euo pipefail

CONTAINER="${CONTAINER:-jetrover_humble_dev}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Preflight: fail fast and helpfully if the sim is not running, rather than
# hanging inside a scan that will never start. Same split as drive.sh: the
# container is checked from the host, ROS is only ever sourced in there.
if ! docker ps --format '{{.Names}}' 2>/dev/null | grep -qx "$CONTAINER"; then
  echo "error: container '$CONTAINER' is not running." >&2
  echo "       Start the sim first:  ./sim/run.sh" >&2
  echo "       (leave it running in terminal 1, then re-run this command)" >&2
  exit 1
fi
if ! timeout 20 docker exec "$CONTAINER" bash -lc \
      'source /opt/ros/humble/setup.bash && source /root/ros2_ws/install/setup.bash && timeout 15 ros2 topic list' \
      2>/dev/null | grep -qx '/depth_cam/depth_cam'; then
  echo "error: the sim is not publishing /depth_cam/depth_cam yet." >&2
  echo "       Start the sim first:  ./sim/run.sh" >&2
  echo "       (wait ~1 minute for Gazebo and the robot to come up)" >&2
  exit 1
fi

# Laya's venv (created by ./sim/setup_laya.sh) if present, else host python3.
ROOT="$(cd "$HERE/.." && pwd)"
PYTHON="$ROOT/.venv/bin/python"
if [ ! -x "$PYTHON" ]; then PYTHON=python3; fi

exec "$PYTHON" "$HERE/nav/loop.py" "$@"
