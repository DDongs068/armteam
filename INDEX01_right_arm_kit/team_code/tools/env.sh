# tools/env.sh — Shared settings for the run scripts (source it; do not run it directly)
#   Option: --preview   run without ROS (evaluate1 = mock, evaluate2 and scenarios = numpy). Do not report the results
#   Option: --reuse     (combined run only) reuse the latest evaluate1 result of each team in results/
#   Env var: LIMIT=20   evaluate1 on the first 20 goals only (quick check)

KIT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
TEAM_CODE="$KIT_DIR/team_code"
RESULTS="$KIT_DIR/results"
STAMP="$(date +%Y%m%d_%H%M%S)"
PREVIEW=0
REUSE=0
QUICK=0
for a in "$@"; do
  case "$a" in
    --preview) PREVIEW=1 ;;
    --reuse) REUSE=1 ;;
    --quick) QUICK=1 ;;
    -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
  esac
done
if [ "$PREVIEW" = 1 ]; then MODE=numpy; EVAL1_FLAG=--mock; SUFFIX=_mock; else MODE=team; EVAL1_FLAG=--real; SUFFIX=""; fi
RUN_DIRS=()

step() { echo; echo "==================== $1 ===================="; }

setup_ros() {
  if [ "$PREVIEW" = 1 ]; then
    echo "[preview] Running without ROS (evaluate1 = mock, evaluate2 and scenarios = numpy). Do not report these results."
    return 0
  fi
  if [ -z "${ROS_DISTRO:-}" ] && [ -f /opt/ros/jazzy/setup.bash ]; then source /opt/ros/jazzy/setup.bash; fi
  if [ -f "$KIT_DIR/ros2_ws/install/setup.bash" ]; then source "$KIT_DIR/ros2_ws/install/setup.bash"; fi
  if ! command -v ros2 >/dev/null 2>&1; then
    echo "[error] ROS 2 not found. Install and build it as in the kit README, or use --preview to run without ROS."
    exit 1
  fi
  if ! timeout 15 ros2 service list 2>/dev/null | grep -q '/compute_ik'; then
    echo "[error] move_group is not running. Start it first in another terminal:"
    echo "        ros2 launch idx_robot_moveit_config demo.launch.py"
    exit 1
  fi
  echo "[ok] ROS 2 ($ROS_DISTRO) and move_group are available"
}

check_env() {
  step "Environment check (check_env.py)"
  if ! python3 "$TEAM_CODE/check_env.py"; then
    if [ "$PREVIEW" = 1 ]; then echo "[warn] The environment check has FAIL items; continuing because this is a preview."; else
      echo "[error] The environment check has FAIL items. Fix them (see the table above) and run again."; exit 1; fi
  fi
}

run_or_die() {  # run_or_die <description> <command...>
  local what="$1"; shift
  if ! "$@"; then echo "[error] $what failed. See the messages above."; exit 1; fi
}

finish() {
  step "Done"
  echo "Result folders (${RESULTS}):"
  for d in "${RUN_DIRS[@]}"; do echo "  - $d"; done
  [ "$PREVIEW" = 1 ] && echo "* These are preview results. For reportable values, start move_group and run again without --preview."
  echo "Tables are in tables.md in each folder (evaluate1: summary.json / comparison.json)."
}
