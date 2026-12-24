#!/usr/bin/env bash
# Install the 3-area home scene into the running JetRover ROS 2 workspace.
#
#   ./sim/install.sh              # copy world + launch into the container workspace
#
# The container uses colcon --symlink-install, so after this script the scene is
# immediately available as `world_name:=home_3areas`.
set -euo pipefail

CONTAINER="${CONTAINER:-jetrover_humble_dev}"
WS="${WS:-/root/ros2_ws}"
PKG="$WS/src/robot_gazebo"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

docker cp "$HERE/worlds/home_3areas.sdf" "$CONTAINER:$PKG/worlds/home_3areas.sdf"
docker cp "$HERE/launch/home_3areas.launch.py" \
  "$CONTAINER:$PKG/launch/home_3areas.launch.py"
docker exec "$CONTAINER" rm -rf "$PKG/nav"
docker exec "$CONTAINER" mkdir -p "$PKG/nav"
docker cp "$HERE/nav/." "$CONTAINER:$PKG/nav/"

# Proof frames: test_detect.py verifies against them, so ship them alongside
# nav/ (it looks in ../captures relative to itself).
docker exec "$CONTAINER" mkdir -p "$PKG/captures"
docker cp "$HERE/captures/." "$CONTAINER:$PKG/captures/"

# test_state.py checks scene.py against the world file, which sits one level
# up from nav/ in exactly the same relative place.

# colcon --symlink-install proxies each file through build/ then install/
docker exec "$CONTAINER" bash -lc "
  ln -sfn $PKG/worlds/home_3areas.sdf $WS/build/robot_gazebo/worlds/home_3areas.sdf
  ln -sfn $WS/build/robot_gazebo/worlds/home_3areas.sdf \
    $WS/install/robot_gazebo/share/robot_gazebo/worlds/home_3areas.sdf
  ln -sfn $PKG/launch/home_3areas.launch.py \
    $WS/build/robot_gazebo/launch/home_3areas.launch.py
  ln -sfn $WS/build/robot_gazebo/launch/home_3areas.launch.py \
    $WS/install/robot_gazebo/share/robot_gazebo/launch/home_3areas.launch.py
"

echo "installed home_3areas world + launch + nav + captures into $CONTAINER:$PKG"
