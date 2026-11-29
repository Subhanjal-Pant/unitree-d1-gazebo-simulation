#!/usr/bin/env bash
# Downloads the Unitree Go2 + CHAMP simulation packages used in this workspace.
# Source: https://github.com/anujjain-dev/unitree-go2-ros2 (no license declared, so it is
# not included in this repo). It contains CHAMP (github.com/chvmp/champ) and the Go2
# description from github.com/unitreerobotics/unitree_ros. Used unmodified.
# Usage (from the workspace root):  bash tools/setup_go2.sh
set -euo pipefail
URL="https://github.com/anujjain-dev/unitree-go2-ros2.git"
COMMIT="fdac259518930c8f03e79189c4d0fdd00fc47483"
DEST="src/unitree-go2-ros2"
if [ -e "$DEST" ]; then echo "$DEST already exists, nothing to do."; exit 0; fi
git init -q "$DEST"
git -C "$DEST" remote add origin "$URL"
git -C "$DEST" fetch -q --depth 1 origin "$COMMIT"
git -C "$DEST" checkout -q FETCH_HEAD
rm -rf "$DEST/.git"
echo "Done. Now run: colcon build --symlink-install"
