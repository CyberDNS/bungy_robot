#!/bin/bash
# On the Pi: fetch, patch and build the source-built hardware drivers (ros_deps.repos).
#   tools/setup_ros_deps.sh
# Workspace: DYNAMIXEL_WS from bungy.env.local (default ~/ros_deps_ws). Checkouts that already
# exist are kept as they are (vcs --skip-existing), so a driver synced from the dev machine
# (deploy) is not overwritten. Patches in patches/<repo>-lyrical.patch are applied once.
set -e
REPO="$(cd "$(dirname "$0")/.." && pwd)"
[ -f "$REPO/bungy.env.local" ] && { set -a; source "$REPO/bungy.env.local"; set +a; }
WS="${DYNAMIXEL_WS:-$HOME/ros_deps_ws}"
source /opt/ros/lyrical/setup.bash

mkdir -p "$WS/src"
echo "== import into $WS/src"
vcs import --skip-existing --input "$REPO/ros_deps.repos" "$WS/src"

for patch in "$REPO"/patches/*-lyrical.patch; do
    [ -e "$patch" ] || continue
    name="$(basename "$patch" -lyrical.patch)"
    dir="$WS/src/$name"
    [ -d "$dir" ] || { echo "skip $name: $dir missing"; continue; }
    if git -C "$dir" apply --reverse --check "$patch" 2>/dev/null; then
        echo "== $name: patch already applied"
    else
        echo "== $name: applying $(basename "$patch")"
        git -C "$dir" apply "$patch"
    fi
done

echo "== build"
cd "$WS"
colcon build --symlink-install
echo "done: source $WS/install/setup.bash (robot_ws/setup.bash does this via DYNAMIXEL_WS)"
