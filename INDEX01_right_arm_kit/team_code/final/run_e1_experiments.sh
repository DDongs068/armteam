#!/usr/bin/env bash
# run_e1_experiments.sh — evaluate1 experiments only (Notion 2-2), for one team or both, over the 3 seeds:
#   contract grid + self-collision clearance, grid sensitivity (0.05 m), and for team1 the fixed-waist baseline
#   (waist pitch 0/15/30°, waist yaw free). Results: results/e1x_<team>_<time>/ (same layout as run_final_all.sh).
#
# Usage:
#   bash team_code/final/run_e1_experiments.sh --team team1            # team1 runs + fixed-waist baseline
#   bash team_code/final/run_e1_experiments.sh --team team2 --quick    # team2 runs, skip the 0.05 m grid
#   bash team_code/final/run_e1_experiments.sh --team both --preview   # without ROS (do not report)
# With one team, the aggregation checks that team's runs on their own and writes a one-team summary
# ("REPORTABLE (team1 only)"); values that compare the teams need --team both or run_final_all.sh.
# Reported values come from run_final_all.sh on the integrator PC (Dongwoo Kim's laptop).
TEAMS_ARG=both
ARGS=("$@")
for ((k = 0; k < ${#ARGS[@]}; k++)); do
  [ "${ARGS[$k]}" = "--team" ] && TEAMS_ARG="${ARGS[$((k + 1))]}"
done
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../tools/env.sh" "$@"
cd "$TEAM_CODE"
setup_ros
check_env
case "$TEAMS_ARG" in team1) TEAMS="team1" ;; team2) TEAMS="team2" ;; both) TEAMS="team1 team2" ;;
  *) echo "[error] --team must be team1, team2 or both"; exit 1 ;; esac
SEEDS="${FINAL_SEEDS:-$(python3 -c 'import sys; sys.path.insert(0, "."); from final.final_config import SEEDS; print(" ".join(map(str, SEEDS)))')}"
PITCHES="$(python3 -c 'import sys; sys.path.insert(0, "."); from final.final_config import FIXED_PITCH_DEG; print(" ".join(f"{p:g}" for p in FIXED_PITCH_DEG))')"
GRID_FINE="$(python3 -c 'import sys; sys.path.insert(0, "."); from final.final_config import GRID_FINE_M; print(GRID_FINE_M)')"
OUT="e1x_${TEAMS_ARG}_${STAMP}${SUFFIX}"
if [ "$PREVIEW" = 1 ]; then E1MODE=mock; FWMODE=numpy; FWLIMIT="--limit ${PREVIEW_FIXED_LIMIT:-8}"; else E1MODE=real; FWMODE=real; FWLIMIT=""; fi
mkdir -p "$RESULTS/$OUT"
python3 -c "import json,sys; sys.path.insert(0, '.'); from final.final_config import SEEDS as C; json.dump({'preview': $PREVIEW == 1, 'quick': $QUICK == 1, 'limit': int('${LIMIT:-0}') or None, 'seeds': [int(s) for s in '$SEEDS'.split()], 'configured_seeds': list(C), 'teams': '$TEAMS'.split()}, open('$RESULTS/$OUT/run_info.json', 'w'), indent=2)"
for S in $SEEDS; do
  D="$OUT/e1/seed_$S"
  for TEAM in $TEAMS; do
    step "seed $S · evaluate1 $TEAM"
    run_or_die "evaluate1 $TEAM" python3 final/e1_runs.py baseline --team $TEAM --seed $S --mode $E1MODE --out "$D/$TEAM" ${LIMIT:+--limit $LIMIT}
    run_or_die "clearance $TEAM" python3 final/clearance.py "$D/$TEAM" --seed $S
    if [ "$QUICK" != 1 ]; then
      step "seed $S · grid ${GRID_FINE} m $TEAM"
      run_or_die "grid sensitivity $TEAM" python3 final/e1_runs.py baseline --team $TEAM --seed $S --mode $E1MODE --grid "$GRID_FINE" --out "$D/grid005_$TEAM"
    fi
    if [ "$TEAM" = team1 ]; then
      for P in $PITCHES; do
        step "seed $S · fixed waist pitch ${P}°, yaw free"
        run_or_die "fixed-waist $P" python3 final/e1_runs.py fixed-waist --pitch "$P" --seed $S --mode $FWMODE --out "$D/fixed_pitch_$(printf '%02d' "${P%.*}")" $FWLIMIT
      done
    fi
  done
done
step "aggregate"
python3 final/aggregate.py "$OUT" || echo "[warn] see the banner at the top of results/$OUT/FINAL_RESULTS.md (not reportable or comparison refused)"
RUN_DIRS+=("$OUT  (open FINAL_RESULTS.md; sections without data say 'Not run')")
finish
