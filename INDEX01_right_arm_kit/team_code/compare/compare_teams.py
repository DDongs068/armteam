"""
compare_teams.py — Combines the Team 1 / Team 2 result folders, computes the three evaluation metrics and saves them (shared, do not edit)

Refuses the comparison if the contract (grid, tolerance, seed, group definitions) differs.
Output: comparison.json (summary), distance_curve.csv (success rate by distance, both teams side by side)

Usage:
    python3 /path/to/INDEX01_team_base/compare/compare_teams.py
    (edit only TEAM1_RUN / TEAM2_RUN at the top of the file)
"""
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # for the shared/ import

from shared.contract import RESULTS_DIR  # noqa: E402
from shared.evaluate import compare_teams  # noqa: E402

# ---------------- Result folders to compare ----------------
TEAM1_RUN: str = "team1_baseline_mock"
TEAM2_RUN: str = "team2_baseline_mock"
OUT_DIR: Path = RESULTS_DIR / f"compare__{TEAM1_RUN}__{TEAM2_RUN}"


def write_outputs(report: dict, out_dir: Path) -> None:
    """Saves comparison.json and distance_curve.csv."""
    out_dir.mkdir(parents=True, exist_ok=True)
    slim = {k: v for k, v in report.items() if k not in ("team1", "team2")}
    slim["team1"] = {k: v for k, v in report["team1"].items() if k != "success_curve"}
    slim["team2"] = {k: v for k, v in report["team2"].items() if k != "success_curve"}
    (out_dir / "comparison.json").write_text(json.dumps(slim, indent=2, allow_nan=False), encoding="utf-8")
    c1 = {b["distance_low_m"]: b for b in report["team1"]["success_curve"]}
    c2 = {b["distance_low_m"]: b for b in report["team2"]["success_curve"]}
    with (out_dir / "distance_curve.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["distance_low_m", "distance_high_m", "n", "team1_rate", "team2_rate"])
        for k in sorted(set(c1) | set(c2)):
            b = c1.get(k) or c2[k]
            w.writerow([b["distance_low_m"], b["distance_high_m"], b["n"],
                        c1.get(k, {}).get("rate", 0.0), c2.get(k, {}).get("rate", 0.0)])


def main() -> None:
    """Compares the two result folders and prints/saves the evaluation metrics."""
    report = compare_teams(RESULTS_DIR / TEAM1_RUN, RESULTS_DIR / TEAM2_RUN)
    s1, s2 = report["team1"], report["team2"]
    print("=" * 60)
    print(f"{'metric':28s}{'team1 (arm_only)':>16s}{'team2 (arm_torso)':>18s}")
    print(f"{'reached / goals':28s}{s1['n_reached']:>10d}/{s1['n_goals']:<5d}{s2['n_reached']:>12d}/{s2['n_goals']:<5d}")
    print(f"{'reachable volume (m^3)':28s}{s1['reachable_volume_m3']:>16.3f}{s2['reachable_volume_m3']:>18.3f}")
    fmt = lambda v: f"{v:.3f}" if v is not None else "-"
    print(f"{'max reach (m)':28s}{fmt(s1['max_reach_m']):>16s}{fmt(s2['max_reach_m']):>18s}")
    print(f"{'self-collisions (reached)':28s}{s1['self_collision_count']:>16d}{s2['self_collision_count']:>18d}")
    print("-" * 60)
    print("VOLUME GAIN (team2 / team1):", fmt(report["volume_gain"]))
    print("MAX REACH GAIN (m):         ", fmt(report["max_reach_gain_m"]))
    for wmsg in report["warnings"]:
        print("[warn]", wmsg)
    write_outputs(report, OUT_DIR)
    print("saved ->", OUT_DIR)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, RuntimeError, KeyError) as e:
        print("[compare] comparison failed:", e)
        sys.exit(1)
