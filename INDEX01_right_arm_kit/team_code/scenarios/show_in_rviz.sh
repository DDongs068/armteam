#!/usr/bin/env bash
# scenarios/show_in_rviz.sh — Show the table, the shelf and the points A1, A2, B1, B2 in RViz (display only; no measurement)
#   Start RViz first in another terminal:  ros2 launch idx_robot_moveit_config demo.launch.py
#   bash team_code/scenarios/show_in_rviz.sh                        furniture + A1, A2, B1, B2 (Ctrl+C to stop)
#   bash team_code/scenarios/show_in_rviz.sh --tasks                + S3 task paths (T-A1, T-A2, T-B1, T-B2)
#   bash team_code/scenarios/show_in_rviz.sh --furniture-collision  also add the furniture to MoveIt's planning scene
#   bash team_code/scenarios/show_in_rviz.sh --clear                remove the markers and the planning-scene furniture
#   (--furniture-collision: run --clear before any measurement, or check_env.py will FAIL)
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
case " $* " in *" -h "*|*" --help "*) sed -n '2,8p' "$0"; exit 0 ;; esac
source "$HERE/../tools/env.sh"
setup_ros
exec python3 "$HERE/show_in_rviz.py" "$@"
