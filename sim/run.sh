#!/usr/bin/env bash
# Start the 3-area home scene in the Gazebo window.
#
#   ./sim/run.sh              # normal start, Ctrl-C to stop
#   ./sim/run.sh gui:=false   # headless (no window, no GPU/OpenGL needed)
#
# Leave this running in its own terminal; use ./sim/drive.sh in a second one.
set -euo pipefail

CONTAINER="${CONTAINER:-jetrover_humble_dev}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DISPLAY_PORT="${DISPLAY:-:1}"
LAUNCH_ARGS="${*:-gui:=true}"

# One sim at a time. Two launches share one /world/robot_world and one
# /controller_manager, so the second spawn lands in whichever Gazebo answers
# first and its spawner then waits on a service that never appears. An
# orphaned Gazebo from a dead launch is just as fatal, so match that too.
# The brackets keep pgrep from matching this script's own argv.
DUP="$(docker exec "$CONTAINER" pgrep -af '[r]os2 launch robot_gazebo|[i]gn gazebo' || true)"
if [ -n "$DUP" ]; then
  echo "error: a sim is already running in $CONTAINER:" >&2
  echo "$DUP" >&2
  echo "       stop it first: docker exec $CONTAINER pkill -INT -f '[r]os2 launch robot_gazebo'" >&2
  exit 1
fi

"$HERE/install.sh"

# The container's Gazebo GUI talks to this machine's X server, which only
# allows clients on an access list. Without this the GUI dies with
# "qt.qpa.xcb: could not connect to display".
if ! xhost +si:localuser:root >/dev/null 2>&1; then
  echo "warning: could not run xhost; the Gazebo window may fail to open." >&2
  echo "         Try ./sim/run.sh gui:=false if you only need the topics." >&2
fi

# GNOME will not hand focus to a window opened by a background process, so the
# Gazebo window lands *behind* everything and looks like a failed launch. Raise
# it once it exists, and aim the GUI camera at the robot so it stays in view.
if [[ "$LAUNCH_ARGS" != *gui:=false* ]]; then
  python3 "$HERE/raise_window.py" --display "$DISPLAY_PORT" --timeout 120 \
    >/dev/null 2>&1 &
  (
    for _ in $(seq 60); do
      if docker exec "$CONTAINER" ign service -s /gui/follow \
           --reqtype ignition.msgs.StringMsg --reptype ignition.msgs.Boolean \
           --timeout 2000 --req 'data: "robot"' >/dev/null 2>&1; then
        break
      fi
      sleep 2
    done
  ) >/dev/null 2>&1 &
fi

# -t allocates a TTY so Ctrl-C reaches ros2 launch and stops the sim cleanly;
# it also forwards the window size. Without a terminal we still run fine.
TTY_ARGS=()
if [ -t 0 ] && [ -t 1 ]; then TTY_ARGS=(-it); else TTY_ARGS=(-i); fi

exec docker exec "${TTY_ARGS[@]}" "$CONTAINER" bash -lc "
  source /opt/ros/humble/setup.bash
  source /root/ros2_ws/install/setup.bash
  export MACHINE_TYPE=JetRover_Mecanum LIDAR_TYPE=A1 DEPTH_CAMERA_TYPE=Dabai
  export DISPLAY=$DISPLAY_PORT QT_X11_NO_MITSHM=1
  exec ros2 launch robot_gazebo home_3areas.launch.py $LAUNCH_ARGS
"
