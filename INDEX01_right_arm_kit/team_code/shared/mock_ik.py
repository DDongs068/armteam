"""
mock_ik.py — Fake solver that checks the pipeline (grid → solve → rule → save → compare) without ROS (do not edit)

⚠️ Never report its results. A simple model that assumes a spherical reach region; the result files record is_mock=True.

Classes:
    MockIk(team) : imitates reach with a radius around the shoulder for team1 and around the waist for team2

Usage:
    solver = MockIk("team1")
    r = solver.solve(goal)
"""
import math
import random
import time
from typing import Tuple

from .contract import SEED, TEAM_GROUPS
from .interfaces import Goal, IkResult, IkSolver

# Rough mechanism dimensions (URDF zero posture, m) — mock only
SHOULDER: Tuple[float, float, float] = (0.0, -0.217, 1.194)
WAIST_PIVOT: Tuple[float, float, float] = (0.0, 0.0, 0.945)
ARM_REACH_M: float = 0.65
WAIST_TO_SHOULDER_M: float = 0.32


class MockIk(IkSolver):
    """Fake solver. Only the reach radius differs by team name."""
    is_mock = True

    def __init__(self, team: str):
        """
        Args:
            team: "team1" or "team2"
        """
        if team not in TEAM_GROUPS:
            raise ValueError(f"unknown team {team!r}, expected one of {list(TEAM_GROUPS)}")
        self.team = team
        self.name = f"mock_{TEAM_GROUPS[team]['group']}"
        self._rng = random.Random(SEED)

    def solve(self, goal: Goal) -> IkResult:
        """Imitates reach with a sphere model. Small error if reached, failure result otherwise."""
        t0 = time.perf_counter()
        d_sh = math.dist(goal.position, SHOULDER)
        if self.team == "team1":
            ok = d_sh <= ARM_REACH_M
        else:
            # with the waist, the shoulder is assumed to move around the waist pivot (except near the floor)
            ok = (math.dist(goal.position, WAIST_PIVOT) <= ARM_REACH_M + WAIST_TO_SHOULDER_M + 0.25
                  and goal.position[2] >= 0.25)
        if not ok:
            return IkResult(solve_time_s=time.perf_counter() - t0)
        err = self._rng.uniform(0.0, 0.008)
        torque = min(0.95, 0.1 + 0.6 * math.hypot(goal.position[0], goal.position[1]))
        return IkResult(err, False, torque, time.perf_counter() - t0)


if __name__ == "__main__":
    # Smoke test: do the two teams' mocks answer differently for the same goal?
    g_near = Goal(1, (0.4, -0.3, 1.1))
    g_far = Goal(2, (1.0, -0.3, 0.8))
    for t in ("team1", "team2"):
        m = MockIk(t)
        print(t, m.name, "near:", m.solve(g_near).position_error_m < 0.01, "far:", m.solve(g_far).position_error_m < 0.01)
