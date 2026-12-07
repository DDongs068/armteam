"""
workspace.py — Goal grid, reach rule, success rate by distance (do not edit)

Functions:
    make_goal_grid() -> list[Goal]          : uniform grid over the contract ranges (2,145 goals)
    is_reached(result) -> bool              : error ≤ tolerance AND no collision AND torque ratio ≤ 1
    success_curve(rows, bin_m) -> list[dict]: success rate per 0.1 m bin of distance from the base origin

Usage:
    from shared.workspace import make_goal_grid, is_reached
    goals = make_goal_grid()
"""
import math
from decimal import Decimal
from itertools import product
from typing import Dict, List, Sequence, Tuple

from .contract import GOAL_YAW, GRID_STEP_M, MAX_TORQUE_RATIO, TOLERANCE_M, X_RANGE, Y_RANGE, Z_RANGE
from .interfaces import Goal, IkResult


def _axis(r: Tuple[float, float], step: float) -> List[float]:
    """Coordinates splitting [low, high] at step intervals (both ends included). Decimal avoids floating-point error."""
    a, b, h = Decimal(str(r[0])), Decimal(str(r[1])), Decimal(str(step))
    n = (b - a) / h
    if h <= 0 or n != int(n):
        raise ValueError(f"range {r} is not divisible by step {step}")
    return [float(a + i * h) for i in range(int(n) + 1)]


def make_goal_grid(step: float = GRID_STEP_M) -> List[Goal]:
    """Builds the uniform grid of goals over the contract ranges. Order and indices are always the same (deterministic).

    Args:
        step: grid step (m). Default 0.1 → 2,145 goals. 0.05 only for the grid sensitivity experiment.
    Returns:
        list[Goal]: index starts at 1
    """
    pts = product(_axis(X_RANGE, step), _axis(Y_RANGE, step), _axis(Z_RANGE, step))
    return [Goal(i, p, GOAL_YAW) for i, p in enumerate(pts, 1)]


def is_reached(r: IkResult, tolerance_m: float = TOLERANCE_M) -> bool:
    """Reach rule (Notion 2-2). Fails if any of the three does not hold.

    reached = position_error_m <= tolerance  and  not self_collision  and  max_torque_ratio <= 1.0
    """
    return (r.position_error_m <= tolerance_m and not r.self_collision
            and r.max_torque_ratio <= MAX_TORQUE_RATIO)


def success_curve(rows: Sequence[Dict[str, object]], bin_m: float = 0.1) -> List[Dict[str, float]]:
    """Splits the distance from the base origin to each goal into bin_m bins and computes the success rate per bin.

    Args:
        rows: result rows saved by the runner (with x, y, z, reached)
        bin_m: bin width (m)
    Returns:
        list[dict]: {distance_low_m, distance_high_m, n, success, rate}
    """
    bins: Dict[int, List[int]] = {}
    for r in rows:
        d = math.dist((float(r["x"]), float(r["y"]), float(r["z"])), (0.0, 0.0, 0.0))
        k = int(d // bin_m)
        n_s = bins.setdefault(k, [0, 0])
        n_s[0] += 1
        n_s[1] += int(r["reached"])
    return [{"distance_low_m": round(k * bin_m, 6), "distance_high_m": round((k + 1) * bin_m, 6),
             "n": n, "success": s, "rate": s / n} for k, (n, s) in sorted(bins.items())]


if __name__ == "__main__":
    # Smoke test: grid size, rule, curve
    goals = make_goal_grid()
    print("goals:", len(goals), "first:", goals[0], "last:", goals[-1])
    assert len(goals) == 2145, f"expected 2145 goals, got {len(goals)}"
    print("finer grid (0.05 m):", len(make_goal_grid(0.05)))
    assert is_reached(IkResult(0.005, False, 0.5)) and not is_reached(IkResult(0.005, True, 0.5))
    assert not is_reached(IkResult()), "default (failed) result must not count as reached"
    demo = [{"x": g.position[0], "y": g.position[1], "z": g.position[2], "reached": int(g.index % 2)} for g in goals]
    print("curve bins:", len(success_curve(demo)), "first bin:", success_curve(demo)[0])
