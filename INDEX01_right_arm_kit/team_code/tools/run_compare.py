"""
tools/run_compare.py — Compares two result folders without editing compare/compare_teams.py

Usage (from the team_code folder):
    python3 tools/run_compare.py --team1-run team1_baseline_20261207 --team2-run team2_baseline_20261207
"""
import argparse
import sys
from pathlib import Path

TEAM_CODE = Path(__file__).resolve().parents[1]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--team1-run", required=True)
    ap.add_argument("--team2-run", required=True)
    args = ap.parse_args()
    sys.path.insert(0, str(TEAM_CODE))
    sys.path.insert(0, str(TEAM_CODE / "compare"))
    import compare_teams as m
    m.TEAM1_RUN, m.TEAM2_RUN = args.team1_run, args.team2_run
    m.OUT_DIR = m.RESULTS_DIR / f"compare__{args.team1_run}__{args.team2_run}"
    try:
        m.main()
    except (ValueError, RuntimeError, KeyError) as e:
        print("[compare] comparison failed:", e)
        return 1
    print(f"RUN_DIR={m.OUT_DIR}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
