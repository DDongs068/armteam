#!/usr/bin/env bash
# Copies the INDEX01 robot model (meshes + IDX_Robot.urdf) into this kit.
#
# The public GitHub repo (github.com/DDongs068/armteam) leaves these files out, because they come from the TA.
# Take them from the full kit zip shared inside the team (INDEX01_right_arm_kit_share_<date>.zip).
#
# Usage (from the kit folder):
#   bash team_code/tools/install_robot_model.sh <full kit zip | unzipped full kit folder>
# Then rebuild the workspace (cd ros2_ws && colcon build) and run python3 team_code/check_env.py.
set -euo pipefail

KIT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
URDF_REL="ros2_ws/src/idx_robot_moveit_config/config/IDX_Robot.urdf"
MESH_REL="ros2_ws/src/idx_robots/meshes"

SRC="${1:-}"
if [ -z "$SRC" ]; then
  echo "usage: bash team_code/tools/install_robot_model.sh <full kit zip | unzipped full kit folder>" >&2
  exit 1
fi

TMP=""
cleanup() { if [ -n "$TMP" ]; then rm -rf "$TMP"; fi; }
trap cleanup EXIT

if [ -f "$SRC" ]; then                       # a zip: unpack it to a temporary folder first
  TMP="$(mktemp -d)"
  unzip -q "$SRC" -d "$TMP"
  SRC="$TMP"
fi
if [ -d "$SRC/INDEX01_right_arm_kit" ]; then  # accept the folder that contains the kit, too
  SRC="$SRC/INDEX01_right_arm_kit"
fi

if [ ! -f "$SRC/$URDF_REL" ] || [ ! -d "$SRC/$MESH_REL" ]; then
  echo "[error] $SRC does not contain the robot model ($URDF_REL and $MESH_REL)." >&2
  echo "        Use the full kit zip shared inside the team, not a copy cloned from GitHub." >&2
  exit 1
fi
if [ "$(cd "$SRC" && pwd)" = "$KIT" ]; then
  echo "[ok] this kit already contains the robot model, nothing to copy."
  exit 0
fi

mkdir -p "$KIT/$MESH_REL"
cp -R "$SRC/$MESH_REL/." "$KIT/$MESH_REL/"
cp "$SRC/$URDF_REL" "$KIT/$URDF_REL"

echo "[ok] robot model copied:"
echo "     $KIT/$URDF_REL"
echo "     $KIT/$MESH_REL ($(find "$KIT/$MESH_REL" -type f | wc -l) files)"
echo "Next: cd ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build, then python3 team_code/check_env.py"
