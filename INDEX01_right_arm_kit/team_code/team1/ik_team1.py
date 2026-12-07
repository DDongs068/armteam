"""
ik_team1.py — [Team 1 implements] IK solver that locks the waist at 0° and solves only the 7 right-arm joints (arm_only)

Team 1 fills in only TODO 1–5 of Team1ArmOnlyIk.solve().
Do not edit the shared code (shared/). The runner judges "reached" with the shared rule.

Classes:
    Team1ArmOnlyIk(IkSolver) : group="arm_only", waist joints locked at 0 rad

Usage:
    from shared.moveit_client import MoveItClient
    with MoveItClient() as mc:
        solver = Team1ArmOnlyIk(mc)
        result = solver.solve(goal)
"""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # for the shared/ import

from shared.contract import ARM_JOINTS, TEAM_GROUPS, WAIST_JOINTS  # noqa: E402
from shared.dynamics import max_torque_ratio  # noqa: E402
from shared.interfaces import Goal, IkResult, IkSolver  # noqa: E402
from shared.moveit_client import MoveItClient  # noqa: E402

GROUP: str = TEAM_GROUPS["team1"]["group"]      # "arm_only"
WAIST_LOCK_RAD: float = 0.0                       # waist lock angle (0 in the main experiment)


class Team1ArmOnlyIk(IkSolver):
    """IK solver for the waist-locked (LOCKED) condition."""
    name = "team1_arm_only"

    def __init__(self, client: MoveItClient):
        """
        Args:
            client: shared MoveItClient (connected to the services)
        """
        self.mc = client

    def solve(self, goal: Goal) -> IkResult:
        """Solves one goal and returns an IkResult. If there is no solution, return IkResult() (failure).

        Shared functions to use:
            self.mc.compute_ik(GROUP, goal.position, goal.yaw, seed=...) -> dict | None
            self.mc.full_state(q)            -> all joint values (joints not given are 0)
            self.mc.fk_palm(q)               -> wrist (TIP_LINK) position (x, y, z)
            self.mc.in_self_collision(q)     -> bool
            max_torque_ratio(self.mc.model, q) -> float
        """
        t0 = time.perf_counter()

        # TODO 1: build the initial posture (seed)
        #   - start from all joints at 0 rad (common rule for both teams)
        #   - lock the waist joints (WAIST_JOINTS) at WAIST_LOCK_RAD
        #   e.g. seed = {j: WAIST_LOCK_RAD for j in WAIST_JOINTS}

        # TODO 2: IK request
        #   - self.mc.compute_ik(GROUP, goal.position, goal.yaw, seed=seed)
        #   - if the result is None → return IkResult(solve_time_s=time.perf_counter() - t0)

        # TODO 3: take only the arm joints (ARM_JOINTS) from the solution, put the waist back at WAIST_LOCK_RAD, build the full posture q
        #   - RuntimeError if the solution has a waist value different from WAIST_LOCK_RAD (a moving waist breaks the Team 1 condition)

        # TODO 4: three checks
        #   - position error: math.dist(self.mc.fk_palm(q), goal.position)
        #   - self-collision: self.mc.in_self_collision(q)
        #   - torque ratio: max_torque_ratio(self.mc.model, q)

        # TODO 5: return IkResult(position_error_m, self_collision, max_torque_ratio, solve_time_s, joints=q)

        raise NotImplementedError("Team 1: implement TODO 1–5 of solve()")


if __name__ == "__main__":
    # Smoke test: class structure and fixed constants (runs without ROS)
    print("group:", GROUP, "| arm joints:", len(ARM_JOINTS), "| waist locked at", WAIST_LOCK_RAD, "rad")
    assert GROUP == "arm_only" and len(ARM_JOINTS) == 7
