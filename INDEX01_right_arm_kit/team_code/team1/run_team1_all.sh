#!/usr/bin/env bash
# run_team1_all.sh — Team 1: extract every value with my own solve() in one run (no team or shared code is edited)
#
#   1. Environment check      check_env.py
#   2. evaluate1 (grid)       reachable volume, success by distance, max reach, self-collision -> results/team1_baseline_<time>/
#   3. evaluate2 (stability)  CoM, ZMP margin, tipping and torque-limited payload               -> results/evaluate2_team1_<mode>_<time>/
#   4. Scenarios S1, S2       conditions: arm_only, arm+yaw                                       -> results/scenarios_team1_<mode>_<time>/
#   5. Scenario S3            pick and place, ZMP and torque over time, one plot per task      -> results/s3_team1_<mode>_<time>/
#
# Usage (from any folder):
#   bash team_code/team1/run_team1_all.sh             # real measurement (move_group must be running)
#   LIMIT=20 bash team_code/team1/run_team1_all.sh    # evaluate1 on the first 20 goals only (quick check)
#   bash team_code/team1/run_team1_all.sh --preview   # preview without ROS (do not report)
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../tools/env.sh" "$@"
TEAM=team1
cd "$TEAM_CODE"
setup_ros
check_env

step "evaluate1 (contract grid)"
EV1="${TEAM}_baseline${SUFFIX}_${STAMP}"
run_or_die "evaluate1" python3 tools/run_eval1.py --team $TEAM $EVAL1_FLAG --run-name "$EV1" ${LIMIT:+--limit $LIMIT}
RUN_DIRS+=("$EV1")

step "evaluate2 (stability)"
EV2="evaluate2_${TEAM}_${MODE}_${STAMP}"
run_or_die "evaluate2" python3 evaluate2/evaluate2.py --team $TEAM --mode $MODE --run-name "$EV2"
RUN_DIRS+=("$EV2")

step "Scenarios S1, S2"
SC="scenarios_${TEAM}_${MODE}_${STAMP}"
run_or_die "scenario measurement" python3 scenarios/run_scenarios.py --team $TEAM --mode $MODE --run-name "$SC"
RUN_DIRS+=("$SC")

step "Scenario S3 (pick and place over time)"
S3="s3_${TEAM}_${MODE}_${STAMP}"
run_or_die "S3 measurement" python3 scenarios/run_s3.py --team $TEAM --mode $MODE --run-name "$S3"
RUN_DIRS+=("$S3  (figures/s3_*.png: ZMP and torque over time per task)")

finish
echo "To compare the teams, put both teams' solve() on one PC and run compare/run_compare_all.sh."
