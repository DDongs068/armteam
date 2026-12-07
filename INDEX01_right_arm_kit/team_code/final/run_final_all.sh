#!/usr/bin/env bash
# =====================================================================================================
#  Run from: Dongwoo Kim's laptop  — integrator PC. All reported values come from this machine.
# =====================================================================================================
# run_final_all.sh — one command for every measurement Notion 2-2 asks for (everything except the report),
# plus the midterm-feedback additions. Uses both teams' solve() as they are; no team or shared code is edited.
#
# For each seed in final/final_config.py (3 seeds):
#   1. evaluate1, contract grid (0.1 m), team1 and team2   + joints.csv        -> e1/seed_<s>/team1, team2
#   2. self-collision clearance of reached postures                            -> .../clearance.json
#   3. grid sensitivity (0.05 m, 15,225 goals), team1 and team2 (skip: --quick) -> e1/seed_<s>/grid005_team*
#   4. fixed-waist baseline: pitch 0/15/30°, yaw free                          -> e1/seed_<s>/fixed_pitch_*
#   5. evaluate2 (stability), both teams, same common goals in every seed      -> evaluate2/seed_<s>
#   6. scenarios S1/S2, three conditions                                       -> scenarios/seed_<s>
#   7. scenario S3 (pick and place over time), three conditions                -> s3/seed_<s>
# Then: tolerance sensitivity (re-judged), comparisons, mean ± std tables, figures -> FINAL_RESULTS.md
#
# Everything is saved in results/final_<time>/ on this laptop.
#
# Usage (move_group running, both teams' solve() in place):
#   bash team_code/final/run_final_all.sh             # full run (about 1.5 h on the integrator laptop)
#   bash team_code/final/run_final_all.sh --quick     # skip the 0.05 m grid runs (about 45 min)
#   bash team_code/final/run_final_all.sh --preview   # without ROS: MockIk / numpy IK (pipeline check, do not report)
# Optional environment variables (checks only): FINAL_SEEDS="20261127" to run one seed, LIMIT=50 for evaluate1.
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../tools/env.sh" "$@"
cd "$TEAM_CODE"
setup_ros
check_env

SEEDS="${FINAL_SEEDS:-$(python3 -c 'import sys; sys.path.insert(0, "."); from final.final_config import SEEDS; print(" ".join(map(str, SEEDS)))')}"
PITCHES="$(python3 -c 'import sys; sys.path.insert(0, "."); from final.final_config import FIXED_PITCH_DEG; print(" ".join(f"{p:g}" for p in FIXED_PITCH_DEG))')"
GRID_FINE="$(python3 -c 'import sys; sys.path.insert(0, "."); from final.final_config import GRID_FINE_M; print(GRID_FINE_M)')"
FINAL="final_${STAMP}${SUFFIX}"
if [ "$PREVIEW" = 1 ]; then E1MODE=mock; FWMODE=numpy; FWLIMIT="--limit ${PREVIEW_FIXED_LIMIT:-8}"; else E1MODE=real; FWMODE=real; FWLIMIT=""; fi
mkdir -p "$RESULTS/$FINAL"
info() {  # info <started|finished>
  python3 - "$RESULTS/$FINAL/run_info.json" "$1" "$PREVIEW" "$QUICK" "${LIMIT:-}" $SEEDS <<'PY'
import json, os, socket, sys, getpass
from datetime import datetime
path, key, preview, quick, limit, seeds = (sys.argv[1], sys.argv[2], sys.argv[3] == "1", sys.argv[4] == "1",
                                           sys.argv[5] or None, sys.argv[6:])
sys.path.insert(0, os.getcwd())
from final.final_config import INTEGRATOR_PC
d = json.load(open(path)) if os.path.exists(path) else {}
d.update(kind="final", integrator_pc=INTEGRATOR_PC, hostname=socket.gethostname(), user=getpass.getuser(),
         preview=preview, quick=quick, limit=int(limit) if limit else None, seeds=[int(s) for s in seeds],
         configured_seeds=None)
from final.final_config import SEEDS as CFG
d["configured_seeds"] = list(CFG)
d[key] = datetime.now().isoformat(timespec="seconds")
json.dump(d, open(path, "w"), indent=2)
PY
}
info started
echo "Run from: $(python3 -c 'import sys; sys.path.insert(0, "."); from final.final_config import INTEGRATOR_PC; print(INTEGRATOR_PC)')  (host: $(hostname))"
echo "Seeds: $SEEDS   ->  results/$FINAL"

GOALS=""
for S in $SEEDS; do
  D="$FINAL/e1/seed_$S"
  for TEAM in team1 team2; do
    step "seed $S · evaluate1 $TEAM"
    run_or_die "evaluate1 $TEAM" python3 final/e1_runs.py baseline --team $TEAM --seed $S --mode $E1MODE --out "$D/$TEAM" ${LIMIT:+--limit $LIMIT}
    run_or_die "clearance $TEAM" python3 final/clearance.py "$D/$TEAM" --seed $S
    if [ "$QUICK" != 1 ]; then
      step "seed $S · grid ${GRID_FINE} m $TEAM"
      run_or_die "grid sensitivity $TEAM" python3 final/e1_runs.py baseline --team $TEAM --seed $S --mode $E1MODE --grid "$GRID_FINE" --out "$D/grid005_$TEAM"
    fi
  done
  for P in $PITCHES; do
    step "seed $S · fixed waist pitch ${P}°, yaw free"
    run_or_die "fixed-waist $P" python3 final/e1_runs.py fixed-waist --pitch "$P" --seed $S --mode $FWMODE --out "$D/fixed_pitch_$(printf '%02d' "${P%.*}")" $FWLIMIT
  done
  step "seed $S · evaluate2"
  run_or_die "evaluate2" python3 evaluate2/evaluate2.py --team both --mode $MODE --seed $S ${GOALS:+--goals $GOALS} --run-name "$FINAL/evaluate2/seed_$S"
  if [ -z "$GOALS" ]; then
    GOALS="$(python3 -c "import json; print(','.join(map(str, json.load(open('$RESULTS/$FINAL/evaluate2/seed_$S/meta.json'))['common_grid_indices'])))")"
  fi
  step "seed $S · scenarios S1, S2"
  run_or_die "scenarios" python3 scenarios/run_scenarios.py --team both --mode $MODE --seed $S --run-name "$FINAL/scenarios/seed_$S"
  step "seed $S · scenario S3"
  run_or_die "S3" python3 scenarios/run_s3.py --team both --mode $MODE --seed $S --run-name "$FINAL/s3/seed_$S"
done

step "aggregate (mean ± std, figures, FINAL_RESULTS.md)"
info finished
if ! python3 final/aggregate.py "$FINAL"; then
  echo "[error] FINAL_RESULTS.md was written but the run is NOT reportable or a comparison was refused."
  echo "        Read the banner at the top of results/$FINAL/FINAL_RESULTS.md."
  exit 1
fi
RUN_DIRS+=("$FINAL  (open FINAL_RESULTS.md)")
finish
