"""
runner.py — Solves the whole goal grid with one team's IK solver and saves the results (do not edit)

Both teams run through this one function, so the goal order, the reach rule and the file format are always the same.

Saved files (out_dir):
    meta.json    : team, solver name, is_mock, contract and its hash, shared code hash, model file hashes, run time
    results.csv  : one row per goal (index, x, y, z, position_error_m, self_collision, max_torque_ratio, solve_time_s, reached)
    summary.json : output of evaluate.summarize()

Checks before the run (a real run stops on failure; a mock run only warns):
    - URDF / SRDF / kinematics.yaml exist in ROBOT_CONFIG_DIR
    - the SRDF defines this team's group as in the contract (base_link, tip_link=right_hand_base)

Functions:
    set_seed(seed)                                   : fixes the python / numpy seed
    shared_code_hash() -> str                        : hash of shared/*.py (detects edits to the shared code)
    model_hashes() -> dict                           : hashes of URDF / SRDF / kinematics.yaml (same setup on both teams' PCs)
    srdf_group_problems(team) -> list[str]           : checks the SRDF group definition
    run_experiment(solver, team, out_dir, ...) -> dict

Usage:
    summary = run_experiment(MyIk(), "team1", RESULTS_DIR / "team1_baseline")
"""
import csv
import hashlib
import json
import math
import random
import time
import xml.etree.ElementTree as ET
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

from .contract import (GRID_STEP_M, MODEL_FILES, ROBOT_CONFIG_DIR, SEED, SRDF_NAME, TEAM_GROUPS, TIP_LINK,
                       TOLERANCE_M, contract_dict, contract_hash, validate_contract)
from .evaluate import check_reportable, summarize
from .interfaces import IkResult, IkSolver
from .workspace import is_reached, make_goal_grid

SHARED_DIR: Path = Path(__file__).resolve().parent
PROGRESS_EVERY: int = 100
COLUMNS = ["index", "team", "group", "x", "y", "z", "position_error_m", "self_collision",
           "max_torque_ratio", "solve_time_s", "reached"]


def set_seed(seed: int = SEED) -> None:
    """Fixes the python random / numpy seed. (MoveIt KDL's internal randomness cannot be controlled -> checked with repeated runs)"""
    random.seed(seed)
    np.random.seed(seed)


def shared_code_hash() -> str:
    """SHA-256 of all shared/*.py. If the two teams' values differ, the shared code was edited."""
    h = hashlib.sha256()
    for p in sorted(SHARED_DIR.glob("*.py")):
        h.update(p.name.encode())
        h.update(p.read_bytes())
    return h.hexdigest()


def model_hashes(config_dir: Path = ROBOT_CONFIG_DIR) -> Dict[str, Optional[str]]:
    """SHA-256 of URDF / SRDF / kinematics.yaml. None if a file is missing.

    If this value is the same on two PCs, both used the same robot model, ACM and KDL settings.
    """
    out: Dict[str, Optional[str]] = {}
    for name in MODEL_FILES:
        p = config_dir / name
        try:
            out[name] = hashlib.sha256(p.read_bytes()).hexdigest()
        except OSError:
            out[name] = None
    return out


def srdf_group_problems(team: str, config_dir: Path = ROBOT_CONFIG_DIR) -> List[str]:
    """Checks that the SRDF defines this team's group as in the contract (same base_link, tip_link).

    Returns:
        list[str]: list of problems (empty if everything is fine)
    """
    spec = TEAM_GROUPS[team]
    path = config_dir / SRDF_NAME
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError) as e:
        return [f"cannot read the SRDF: {path}: {e}"]
    groups = {g.get("name"): g for g in root.findall("group")}
    g = groups.get(spec["group"])
    if g is None:
        return [f"group '{spec['group']}' is missing from the SRDF (groups found: {sorted(groups)})"]
    chains = [dict(c.attrib) for c in g.findall("chain")]
    expected = {"base_link": spec["base_link"], "tip_link": TIP_LINK}
    if chains != [expected]:
        return [f"group '{spec['group']}' chain mismatch: expected {expected}, got {chains}"]
    return []


def _row(goal, r: IkResult, team: str, ok: bool) -> Dict[str, object]:
    return {"index": goal.index, "team": team, "group": TEAM_GROUPS[team]["group"],
            "x": goal.position[0], "y": goal.position[1], "z": goal.position[2],
            "position_error_m": r.position_error_m, "self_collision": int(r.self_collision),
            "max_torque_ratio": r.max_torque_ratio, "solve_time_s": round(r.solve_time_s, 6), "reached": int(ok)}


def run_experiment(solver: IkSolver, team: str, out_dir: Path, grid_step_m: float = GRID_STEP_M,
                   tolerance_m: float = TOLERANCE_M, limit: Optional[int] = None) -> Dict[str, object]:
    """Solves the whole goal grid with the solver and saves the results in out_dir.

    Args:
        solver: the team's IkSolver (or MockIk)
        team: "team1" or "team2"
        out_dir: new result folder (an existing folder is never overwritten: error)
        grid_step_m: grid step. Contract default 0.1 (0.05 only for the grid sensitivity experiment)
        tolerance_m: tolerance. Contract default 0.01 (changed only for the tolerance sensitivity experiment)
        limit: solve only the first N goals, for debugging (None = all)
    Returns:
        dict: output of summarize()
    """
    validate_contract()
    if team not in TEAM_GROUPS:
        raise ValueError(f"unknown team {team!r}")
    if out_dir.exists():
        raise FileExistsError(f"result folder already exists (previous results are protected): {out_dir}")
    # Model files and SRDF groups: a real run stops on a problem, a mock run only warns
    hashes = model_hashes()
    problems = [f"model file missing: {ROBOT_CONFIG_DIR / n}" for n, h in hashes.items() if h is None]
    problems += srdf_group_problems(team)
    for msg in problems:
        if solver.is_mock:
            print(f"[{team}] [warn] {msg} (mock run, continuing)", flush=True)
        else:
            raise RuntimeError(f"[{team}] {msg} — check contract.ROBOT_CONFIG_DIR and the SRDF groups / ACM")
    set_seed()
    goals = make_goal_grid(grid_step_m)[:limit] if limit else make_goal_grid(grid_step_m)
    print(f"[{team}] solver={solver.name} mock={solver.is_mock} goals={len(goals)} "
          f"step={grid_step_m} tol={tolerance_m} seed={SEED}", flush=True)
    out_dir.mkdir(parents=True)
    meta = {"team": team, "group": TEAM_GROUPS[team]["group"], "solver": solver.name, "is_mock": solver.is_mock,
            "grid_step_m": grid_step_m, "tolerance_m": tolerance_m, "n_goals": len(goals),
            "contract": contract_dict(), "contract_hash": contract_hash(),
            "shared_code_hash": shared_code_hash(), "model_hashes": hashes,
            "started": datetime.now().isoformat(timespec="seconds")}
    (out_dir / "meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    rows = []
    t0 = time.perf_counter()
    try:
        with (out_dir / "results.csv").open("w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=COLUMNS)
            w.writeheader()
            for i, g in enumerate(goals, 1):
                try:
                    r = solver.solve(g)
                except RuntimeError as e:
                    # service errors etc. stop the experiment and show the cause (never counted silently as a failure)
                    raise RuntimeError(f"[{team}] goal {g.index} at {g.position} failed: {e}") from e
                if not isinstance(r, IkResult):
                    raise TypeError(f"solve() must return IkResult, got {type(r).__name__}")
                row = _row(g, r, team, is_reached(r, tolerance_m))
                w.writerow(row)
                rows.append(row)
                if i % PROGRESS_EVERY == 0 or i == len(goals):
                    f.flush()
                    ok = sum(int(x["reached"]) for x in rows)
                    print(f"[{team}] {i}/{len(goals)}  reached so far: {ok}  ({time.perf_counter() - t0:.1f}s)", flush=True)
    except BaseException:
        # a run that stopped midway is kept under the name '__failed_<time>' -> the same RUN_NAME can be run again right away
        failed = out_dir.with_name(f"{out_dir.name}__failed_{datetime.now():%Y%m%d_%H%M%S_%f}")
        try:
            out_dir.rename(failed)
            print(f"[{team}] run stopped after {len(rows)} goals; partial files kept in {failed}", flush=True)
        except OSError as e:
            print(f"[{team}] [warn] could not rename incomplete folder {out_dir}: {e}", flush=True)
        raise
    summary = summarize(rows, grid_step_m)
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False), encoding="utf-8")
    try:
        check_reportable(summary)
    except ValueError as e:
        print(f"[{team}] [warn] {e}", flush=True)
    if not (out_dir / "results.csv").stat().st_size:
        print(f"[{team}] [warn] results.csv is empty", flush=True)
    print(f"[{team}] saved {len(rows)} rows -> {out_dir}", flush=True)
    return summary


if __name__ == "__main__":
    # Smoke test: mock run of the first 50 goals (temporary folder)
    import tempfile
    from .mock_ik import MockIk
    with tempfile.TemporaryDirectory() as td:
        s = run_experiment(MockIk("team1"), "team1", Path(td) / "smoke", limit=50)
        print("n_reached:", s["n_reached"], "/", s["n_goals"])
        assert math.isfinite(s["reachable_volume_m3"])
