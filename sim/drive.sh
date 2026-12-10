#!/usr/bin/env bash
# Drive the robot. Run this in a second terminal while ./sim/run.sh is running.
#
#   ./sim/drive.sh          # keyboard: i/, forward/back, j/l turn, J/L strafe,
#                           #           k stop, q/z speed up/down
#   ./sim/drive.sh nav      # menu: 1 base, 2 kitchen, 3 living room, s scan, q
#   ./sim/drive.sh nav 2    # straight to the kitchen (extra args go to room_nav)
#   ./sim/drive.sh snap     # grab one frame where the robot is and classify it
#   ./sim/drive.sh snap --expect cup plate
set -euo pipefail

CONTAINER="${CONTAINER:-jetrover_humble_dev}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE="${1:-keys}"
shift || true

case "$MODE" in
  keys|"")
    # teleop_twist_keyboard reads raw keystrokes with termios, so it needs a
    # real terminal on both ends; -i would only produce a traceback.
    if [ ! -t 0 ] || [ ! -t 1 ]; then
      echo "error: keyboard driving needs an interactive terminal." >&2
      echo "       Run ./sim/drive.sh directly in a terminal window." >&2
      echo "       For hands-off driving try: ./sim/drive.sh nav" >&2
      exit 1
    fi
    echo "Keyboard driving:"
    echo "  i / ,      forward / back        u o m .   diagonals"
    echo "  j / l      turn left / right     J / L     strafe left / right"
    echo "  k          stop                  q / z     speed up / down"
    echo "  Ctrl-C     quit"
    exec docker exec -it "$CONTAINER" bash -lc "
      source /opt/ros/humble/setup.bash
      source /root/ros2_ws/install/setup.bash
      ros2 run teleop_twist_keyboard teleop_twist_keyboard \
        --ros-args -r cmd_vel:=/controller/cmd_vel
    "
    ;;
  nav|snap)
    # -i but not -t: both only read lines, and this keeps them usable when
    # stdin is not a terminal. Args go through as positionals rather than
    # being spliced into the command string, so quoting survives.
    script=room_nav.py
    if [ "$MODE" = snap ]; then script=snap.py; fi
    env_args=()
    if [ -n "${CAPTURE_DIR:-}" ]; then env_args=(-e "CAPTURE_DIR=$CAPTURE_DIR"); fi
    # --labels takes a host path, but the script runs in the container; stage
    # the file there and pass the container path instead.
    fixed=()
    while [ $# -gt 0 ]; do
      if [ "$1" = "--labels" ] && [ -f "${2:-}" ]; then
        docker cp "$2" "$CONTAINER:/tmp/labels.json" >/dev/null
        fixed+=(--labels /tmp/labels.json)
        shift 2
        continue
      fi
      fixed+=("$1")
      shift
    done
    set -- "${fixed[@]}"
    rc=0
    docker exec "$CONTAINER" bash -lc \
      'mkdir -p /root/ros2_ws/src/robot_gazebo/captures && \
       touch /tmp/captures_marker' >/dev/null 2>&1 || true
    docker exec -i "${env_args[@]}" "$CONTAINER" bash -lc '
      source /opt/ros/humble/setup.bash
      source /root/ros2_ws/install/setup.bash
      cd /root/ros2_ws/src/robot_gazebo/nav
      exec python3 "$@"
    ' _ "$script" "$@" || rc=$?
    # The container's package dir is a different checkout from this one, so
    # frames written inside it would be invisible here. Copy back only the
    # files this run touched - comparing against a marker made just before it
    # started - so stale frames and the nav_scan_* fixtures never come along.
    if [ -z "${CAPTURE_DIR:-}" ] && [ -d "$HERE/captures" ]; then
      while IFS= read -r name; do
        [ -n "$name" ] || continue
        docker cp "$CONTAINER:/root/ros2_ws/src/robot_gazebo/captures/$name" \
          "$HERE/captures/$name" >/dev/null 2>&1 || true
      done < <(docker exec "$CONTAINER" find \
                 /root/ros2_ws/src/robot_gazebo/captures -maxdepth 1 \
                 -type f -name '*.png' -newer /tmp/captures_marker \
                 -printf '%f\n' 2>/dev/null || true)
    fi
    exit "$rc"
    ;;
  *)
    echo "usage: $0 [keys|nav|snap]" >&2
    exit 2
    ;;
esac
