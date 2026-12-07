"""
evaluate.py — Summary metrics and comparison of the two teams' results (do not edit)

Evaluation metrics (presentation, chapter 04):
    volume gain       V_team2 / V_team1,   V = N_reached · Δ³
    success by distance  success rate per 0.1 m bin of distance from the base origin
    max reach         farthest reached goal from the base origin
Validity condition: 0 self-collisions among the goals counted as reached (check_reportable)

Functions:
    summarize(rows, step) -> dict              : summary of one team's results
    check_reportable(summary)                  : ValueError if there is a self-collision
    load_team_result(folder) -> (meta, rows)   : reads a runner result folder
    compare_teams(team1_dir, team2_dir) -> dict: compares the two teams after checking contract, shared code, model files and goals (index and coordinates)

Usage:
    report = compare_teams(RESULTS_DIR / "team1_baseline", RESULTS_DIR / "team2_baseline")
"""
import csv
import json
import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from .workspace import success_curve

Row = Dict[str, object]


def summarize(rows: List[Row], grid_step_m: float) -> Dict[str, object]:
    """Summarises one team's result rows.

    Args:
        rows: runner result rows (x, y, z, reached, self_collision, max_torque_ratio)
        grid_step_m: grid step (for the volume)
    Returns:
        dict: n_goals, n_reached, success_rate, reachable_volume_m3, max_reach_m,
              self_collision_count, mean_max_torque_ratio, success_curve
    """
    good = [r for r in rows if int(r["reached"])]
    ratios = [float(r["max_torque_ratio"]) for r in good]
    return {
        "n_goals": len(rows),
        "n_reached": len(good),
        "success_rate": len(good) / len(rows) if rows else None,
        "reachable_volume_m3": len(good) * grid_step_m ** 3,
        "max_reach_m": max((math.dist((float(r["x"]), float(r["y"]), float(r["z"])), (0, 0, 0)) for r in good),
                           default=None),
        "self_collision_count": sum(int(r["self_collision"]) for r in good),
        "mean_max_torque_ratio": sum(ratios) / len(ratios) if ratios else None,
        "success_curve": success_curve(rows),
    }


def check_reportable(summary: Dict[str, object]) -> None:
    """If any goal counted as reached has a self-collision, the results cannot be reported."""
    if summary["self_collision_count"]:
        raise ValueError(f"{summary['self_collision_count']} self-collisions: check the regenerated ACM and the collision check settings, then run again.")


def load_team_result(folder: Path) -> Tuple[Dict[str, object], List[Row]]:
    """Reads a result folder written by the runner (meta.json, results.csv)."""
    try:
        meta = json.loads((folder / "meta.json").read_text(encoding="utf-8"))
        with (folder / "results.csv").open(newline="", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
    except (OSError, json.JSONDecodeError) as e:
        raise RuntimeError(f"cannot read the result folder: {folder}: {e}") from e
    return meta, rows


def _model_mismatch(h1: Optional[Dict[str, Optional[str]]], h2: Optional[Dict[str, Optional[str]]]) -> List[str]:
    """Compares the model_hashes in the two teams' meta and returns the names of files that differ or were not recorded."""
    if not h1 or not h2:
        return ["model_hashes not recorded (result from an older runner)"]
    names = sorted(set(h1) | set(h2))
    return [n for n in names if h1.get(n) is None or h1.get(n) != h2.get(n)]


def _goal_keys(rows: List[Row]) -> List[Tuple[int, float, float, float]]:
    """List of goals as (index, x, y, z). Coordinates are rounded to 1e-9 m for the comparison."""
    try:
        return [(int(r["index"]), round(float(r["x"]), 9), round(float(r["y"]), 9), round(float(r["z"]), 9)) for r in rows]
    except (KeyError, ValueError) as e:
        raise ValueError(f"cannot read index/x/y/z from results.csv: {e}") from e


def _ratio(a: Optional[float], b: Optional[float]) -> Optional[float]:
    return a / b if a is not None and b else None


def compare_teams(team1_dir: Path, team2_dir: Path) -> Dict[str, object]:
    """Compares the two teams' results. Refuses the comparison (ValueError) if any of the following differs:

    contract (grid, tolerance, seed, group definitions), shared_code_hash, goal indices and coordinates, results.csv row count (n_goals in meta),
    and, between real runs, the model file hashes.

    Args:
        team1_dir: Team 1 (arm_only) result folder
        team2_dir: Team 2 (arm_torso) result folder
    Returns:
        dict: team1/team2 summaries + volume_gain, max_reach_gain_m, list of warnings
    """
    m1, rows1 = load_team_result(team1_dir)
    m2, rows2 = load_team_result(team2_dir)
    if m1["team"] != "team1" or m2["team"] != "team2":
        raise ValueError(f"check the folder order: got {m1['team']} / {m2['team']}")
    if m1["contract_hash"] != m2["contract_hash"]:
        raise ValueError("the two teams' contract_hash values differ. Run again with the same shared/contract.py.")
    if m1["grid_step_m"] != m2["grid_step_m"] or m1["tolerance_m"] != m2["tolerance_m"]:
        raise ValueError(f"grid/tolerance mismatch: {m1['grid_step_m']},{m1['tolerance_m']} vs {m2['grid_step_m']},{m2['tolerance_m']}")
    goals1, goals2 = _goal_keys(rows1), _goal_keys(rows2)
    if goals1 != goals2:
        diff = next(((a, b) for a, b in zip(goals1, goals2) if a != b), None)
        raise ValueError(f"the goal sets differ (index and coordinates must both match): team1 {len(goals1)} goals, team2 {len(goals2)} goals"
                         + (f", first difference team1 {diff[0]} vs team2 {diff[1]}" if diff else ""))
    if m1.get("n_goals") != len(rows1) or m2.get("n_goals") != len(rows2):
        raise ValueError(f"results.csv row count differs from n_goals in meta.json (run stopped midway?): "
                         f"team1 {len(rows1)}/{m1.get('n_goals')}, team2 {len(rows2)}/{m2.get('n_goals')}")
    if not m1.get("shared_code_hash") or m1.get("shared_code_hash") != m2.get("shared_code_hash"):
        raise ValueError("the two teams' shared_code_hash values differ or are missing — run again with the same shared/ code.")
    warnings: List[str] = []
    if m1.get("is_mock") or m2.get("is_mock"):
        warnings.append("includes MOCK results — for pipeline checks only, do not report")
    # Model files (URDF / SRDF+ACM / kinematics.yaml): between real runs, a mismatch refuses the comparison
    mismatch = _model_mismatch(m1.get("model_hashes"), m2.get("model_hashes"))
    if mismatch:
        msg = f"the two teams' robot model / MoveIt config files differ: {mismatch}"
        if m1.get("is_mock") or m2.get("is_mock"):
            warnings.append(msg)
        else:
            raise ValueError(msg + " — run again with the same URDF/SRDF/kinematics.yaml.")
    s1, s2 = summarize(rows1, m1["grid_step_m"]), summarize(rows2, m2["grid_step_m"])
    for name, s in (("team1", s1), ("team2", s2)):
        try:
            check_reportable(s)
        except ValueError as e:
            warnings.append(f"{name}: {e}")
    return {
        "team1": s1, "team2": s2,
        "is_mock": bool(m1.get("is_mock") or m2.get("is_mock")),
        "n_goals": len(rows1),
        "volume_gain": _ratio(s2["reachable_volume_m3"], s1["reachable_volume_m3"]),
        "max_reach_gain_m": (s2["max_reach_m"] - s1["max_reach_m"])
        if s1["max_reach_m"] is not None and s2["max_reach_m"] is not None else None,
        "warnings": warnings,
    }


if __name__ == "__main__":
    # Smoke test: summary and rule on fake rows
    demo = [{"x": 0.5, "y": 0.0, "z": 1.0, "reached": 1, "self_collision": 0, "max_torque_ratio": 0.3},
            {"x": 1.1, "y": 0.0, "z": 1.0, "reached": 0, "self_collision": 0, "max_torque_ratio": "inf"}]
    s = summarize(demo, 0.1)
    print({k: v for k, v in s.items() if k != "success_curve"})
    check_reportable(s)
    print("check_reportable OK")
