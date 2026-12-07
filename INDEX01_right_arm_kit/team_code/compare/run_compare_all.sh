#!/usr/bin/env bash
# run_compare_all.sh — Combined run: with both teams' solve() on one PC, extract the comparison and reportable values at once
#
#   1. Environment check
#   2. evaluate1 for team1 and team2 (--reuse: reuse the latest result of each team in results/)
#   3. evaluate1 comparison (compare_teams: volume gain, max reach gain, success by distance)
#   4. evaluate2 for both teams (comparison at common goals + max reach per team)
#   5. Scenarios S1, S2 with three conditions (arm_only / arm+yaw / arm+waist; fair comparison Table A)
#   6. Scenario S3 with three conditions (pick and place, ZMP and torque over time, one plot per task)
#
# Usage:
#   bash team_code/compare/run_compare_all.sh            # measure everything again
#   bash team_code/compare/run_compare_all.sh --reuse    # reuse the latest evaluate1 results
#   bash team_code/compare/run_compare_all.sh --preview  # preview without ROS (do not report)
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../tools/env.sh" "$@"
cd "$TEAM_CODE"
setup_ros
check_env

latest_run() {  # latest_run team1 -> name of the newest completed evaluate1 folder in results/
  local pat="$1_baseline${SUFFIX}_"
  ls -1dt "$RESULTS"/"$pat"* 2>/dev/null | grep -v '__failed_' | while read -r d; do
    [ -f "$d/summary.json" ] && { basename "$d"; break; }
  done
}

# plain variables instead of an associative array, so this also runs on macOS bash 3.2
EV1_team1=""; EV1_team2=""
for TEAM in team1 team2; do
  step "evaluate1 $TEAM"
  NAME=""
  if [ "$REUSE" = 1 ]; then NAME="$(latest_run $TEAM)"; [ -n "$NAME" ] && echo "[reuse] $NAME"; fi
  if [ -z "$NAME" ]; then
    NAME="${TEAM}_baseline${SUFFIX}_${STAMP}"
    run_or_die "evaluate1 $TEAM" python3 tools/run_eval1.py --team $TEAM $EVAL1_FLAG --run-name "$NAME" ${LIMIT:+--limit $LIMIT}
  fi
  eval "EV1_${TEAM}=\"\$NAME\""
  RUN_DIRS+=("$NAME")
done

step "evaluate1 comparison (compare_teams)"
run_or_die "compare_teams" python3 tools/run_compare.py --team1-run "$EV1_team1" --team2-run "$EV1_team2"
RUN_DIRS+=("compare__${EV1_team1}__${EV1_team2}")

step "evaluate2 (both teams)"
EV2="evaluate2_both_${MODE}_${STAMP}"
run_or_die "evaluate2" python3 evaluate2/evaluate2.py --team both --mode $MODE --run-name "$EV2"
RUN_DIRS+=("$EV2")

step "Scenarios S1, S2 (three conditions)"
SC="scenarios_both_${MODE}_${STAMP}"
run_or_die "scenario measurement" python3 scenarios/run_scenarios.py --team both --mode $MODE --run-name "$SC"
RUN_DIRS+=("$SC")

step "Scenario S3 (three conditions, over time)"
S3="s3_both_${MODE}_${STAMP}"
run_or_die "S3 measurement" python3 scenarios/run_s3.py --team both --mode $MODE --run-name "$S3"
RUN_DIRS+=("$S3  (figures/s3_*.png)")

finish
