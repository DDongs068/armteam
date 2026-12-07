"""
tools/run_eval1.py — Runs evaluate1 (contract grid, 2,145 goals) without editing run_teamN.py

Overrides the constants at the top of run_teamN.py (USE_MOCK, RUN_NAME, LIMIT) only at run time, then calls main().
The team files are not modified.

Usage (from the team_code folder):
    python3 tools/run_eval1.py --team team1 --real --run-name team1_baseline_20261207
    python3 tools/run_eval1.py --team team2 --mock --run-name team2_baseline_mock_test --limit 50
"""
import argparse
import importlib
import sys
from pathlib import Path

TEAM_CODE = Path(__file__).resolve().parents[1]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--team", choices=["team1", "team2"], required=True)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--real", action="store_true", help="real measurement with MoveIt + team solve()")
    g.add_argument("--mock", action="store_true", help="pipeline check with MockIk (do not report)")
    ap.add_argument("--run-name", required=True)
    ap.add_argument("--limit", type=int, default=None, help="first N goals only (quick check)")
    args = ap.parse_args()

    sys.path.insert(0, str(TEAM_CODE))
    sys.path.insert(0, str(TEAM_CODE / args.team))
    mod = importlib.import_module(f"run_{args.team}")
    mod.USE_MOCK = bool(args.mock)
    mod.RUN_NAME = args.run_name
    mod.OUT_DIR = mod.RESULTS_DIR / args.run_name
    mod.LIMIT = args.limit
    try:
        mod.main()
    except (FileExistsError, RuntimeError, NotImplementedError) as e:
        print(f"[{args.team}] evaluate1 run failed: {e}")
        return 1
    print(f"RUN_DIR={mod.OUT_DIR}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
