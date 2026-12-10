#!/usr/bin/env bash
# Drive the robot. Run this in a second terminal while ./sim/run.sh is running.
#
#   ./sim/drive.sh          # keyboard: i/, forward/back, j/l turn, J/L strafe,
#                           #           k stop, q/z speed up/down
#   ./sim/drive.sh nav      # menu: 1 base, 2 kitchen, 3 living room, s scan, q
#   ./sim/drive.sh nav 2    # straight to the kitchen (extra args go to room_nav)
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
  nav)
    # -i but not -t: the menu only reads lines, and this keeps it usable when
    # stdin is not a terminal.
    env_args=()
    if [ -n "${CAPTURE_DIR:-}" ]; then env_args=(-e "CAPTURE_DIR=$CAPTURE_DIR"); fi
    exec docker exec -i "${env_args[@]}" "$CONTAINER" bash -lc "
      source /opt/ros/humble/setup.bash
      source /root/ros2_ws/install/setup.bash
      cd /root/ros2_ws/src/robot_gazebo/nav
      python3 room_nav.py $*
    "
    ;;
  *)
    echo "usage: $0 [keys|nav]" >&2
    exit 2
    ;;
esac
