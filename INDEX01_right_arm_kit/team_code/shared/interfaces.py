"""
interfaces.py — Input/output specification of the IK solver each team implements (do not edit)

Classes:
    Goal     : one goal (index, position in the base_stand frame, yaw)
    IkResult : solve result (wrist position error, self-collision, max torque ratio, solve time, joint values)
    IkSolver : abstract class each team inherits to implement solve()

Usage:
    from shared.interfaces import Goal, IkResult, IkSolver
    class MyIk(IkSolver):
        name = "team1_arm_only"
        def solve(self, goal: Goal) -> IkResult: ...
"""
import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Dict, Tuple


@dataclass(frozen=True)
class Goal:
    """One goal. position is in the base_stand frame (x forward, y left, z up), in m."""
    index: int
    position: Tuple[float, float, float]
    yaw: float = 0.0


@dataclass
class IkResult:
    """IK solve result. The default values mean "solve failed" (infinite error and torque).

    Attributes:
        position_error_m : distance between the actual wrist (TIP_LINK) position and the goal (m). inf on failure
        self_collision   : True if the posture found is in self-collision
        max_torque_ratio : max_i |tau_i| / effort_limit_i. inf on failure
        solve_time_s     : time taken to solve (s)
        joints           : joint values found {joint_name: rad}. Empty dict on failure
    """
    position_error_m: float = math.inf
    self_collision: bool = False
    max_torque_ratio: float = math.inf
    solve_time_s: float = 0.0
    joints: Dict[str, float] = field(default_factory=dict)


class IkSolver(ABC):
    """IK solver that each team inherits and implements.

    Rules:
        - solve() is called once per goal. Return a failure as IkResult() instead of raising an exception.
        - The shared workspace.is_reached() judges "reached". Do not judge it in team code.
    """
    name: str = "unnamed"     # solver name written to the result files
    is_mock: bool = False     # True = do not report the results (pipeline check only)

    @abstractmethod
    def solve(self, goal: Goal) -> IkResult:
        """Solves one goal and returns an IkResult.

        Args:
            goal: the goal to solve
        Returns:
            IkResult: IkResult() (default values) on failure
        """
        raise NotImplementedError


if __name__ == "__main__":
    # Smoke test: check that the default result means "failure"
    r = IkResult()
    print("default IkResult:", r)
    assert math.isinf(r.position_error_m) and math.isinf(r.max_torque_ratio)
    try:
        IkSolver()  # type: ignore[abstract]
    except TypeError as e:
        print("IkSolver is abstract (OK):", e)
