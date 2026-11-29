#!/usr/bin/env bash
# Set up the AgileX Scout Mini Gazebo model used by this project.
#
# The model is NOT included in this repository: it comes from
#   https://github.com/bascetta74/ugv_gazebo_sim  (ROS 2 port, a fork of
#   https://github.com/agilexrobotics/ugv_gazebo_sim by AgileX Robotics)
# and its robot-description package has no license declared. So this script
# downloads it at a fixed commit and applies the changes this project needs.
#
# Usage (from the workspace root):   bash src/f2c_scout_planner/tools/setup_scout_model.sh src
set -euo pipefail

WS_SRC="${1:-src}"
HERE="$(cd "$(dirname "$0")" && pwd)"
URL="https://github.com/bascetta74/ugv_gazebo_sim.git"
COMMIT="3b9de23ace6aaa5f05159d1bc48da7a0e89a0a77"

if [ -e "$WS_SRC/scout" ]; then
  echo "$WS_SRC/scout already exists. Remove it first if you want to re-create it."
  exit 1
fi

echo "Downloading Scout model ($URL @ ${COMMIT:0:7})..."
TMP="$(mktemp -d)"
git -C "$TMP" init -q ugv
git -C "$TMP/ugv" remote add origin "$URL"
git -C "$TMP/ugv" fetch -q --depth 1 origin "$COMMIT"
git -C "$TMP/ugv" checkout -q FETCH_HEAD
cp -r "$TMP/ugv/scout" "$WS_SRC/scout"
rm -rf "$TMP" "$WS_SRC/scout/scout_control"   # scout_control is ROS 1 and does not build

LAUNCH="$WS_SRC/scout/scout_gazebo_sim/launch/scout_mini_empty_world.launch.py"
SDF="$WS_SRC/scout/scout_gazebo_sim/models/scout_mini/scout_mini.sdf"

echo "Applying project changes..."
# 1. Bug fix: Gazebo could not find the robot meshes when GAZEBO_MODEL_PATH was set.
sed -i "s|install_dir + '/share' + ':' + gazebo_models_path|os.path.join(install_dir, 'share', gazebo_models_path)|" "$LAUNCH"
# 2. Simple collision shapes instead of ~350k-triangle meshes (sim ran at ~0.2x real time).
python3 "$HERE/simplify_scout_collisions.py" "$SDF"
# 3. Wheel friction: less sideways grip (0.3) than rolling grip (1.0), so the
#    skid-steer robot can actually turn (with equal grip it barely rotated).
sed -i 's|<fdir1>0 0 0</fdir1>|<fdir1>0 0 1</fdir1>|; s|<mu>1</mu>|<mu>0.3</mu>|' "$SDF"
# 4. Drive limits: wheels could only speed up by 1 rad/s^2, so steering lagged by seconds.
sed -i 's|<max_wheel_torque>20</max_wheel_torque>|<max_wheel_torque>40</max_wheel_torque>|; s|<max_wheel_acceleration>1.0</max_wheel_acceleration>|<max_wheel_acceleration>10.0</max_wheel_acceleration>|' "$SDF"
# 5. Hide the LiDAR rays in Gazebo (the LiDAR still works).
sed -i 's|<visualize>true</visualize>|<visualize>false</visualize>|' "$SDF"
# 6. Add the side-mounted RGB-D camera.
python3 "$HERE/../launch/side_camera.py" "$SDF"

echo "Checking..."
ok=1
grep -q "os.path.join(install_dir, 'share', gazebo_models_path)" "$LAUNCH" || { echo "  model path fix NOT applied"; ok=0; }
[ "$(grep -c '<mu>0.3</mu>' "$SDF")" = "4" ] || { echo "  friction change NOT applied"; ok=0; }
grep -q '<max_wheel_acceleration>10.0' "$SDF" || { echo "  acceleration change NOT applied"; ok=0; }
grep -q 'side_camera_link' "$SDF" || { echo "  camera NOT added"; ok=0; }
[ "$ok" = "1" ] && echo "Done. Now run: colcon build --symlink-install" || { echo "Some changes failed, see above."; exit 1; }
