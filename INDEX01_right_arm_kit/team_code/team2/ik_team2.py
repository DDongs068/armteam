"""
ik_team2.py — [Team 2 implements] IK solver that solves the 2 waist joints + 7 right-arm joints together (arm_torso)

Team 2 fills in only TODO 1–5 of Team2ArmTorsoIk.solve().
Do not edit the shared code (shared/). The runner judges "reached" with the shared rule.

Classes:
    Team2ArmTorsoIk(IkSolver) : group="arm_torso", waist joints free (within the URDF limits)

Usage:
    from shared.moveit_client import MoveItClient
    with MoveItClient() as mc:
        solver = Team2ArmTorsoIk(mc)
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

GROUP: str = TEAM_GROUPS["team2"]["group"]      # "arm_torso"
ACTIVE_JOINTS = WAIST_JOINTS + ARM_JOINTS         # 9 joints


class Team2ArmTorsoIk(IkSolver):
    """IK solver for the waist-free (UNLOCKED) condition."""
    name = "team2_arm_torso"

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
            self.mc.model.out_of_bounds(q)   -> joints outside their limits
            self.mc.fk_palm(q)               -> wrist (TIP_LINK) position (x, y, z)
            self.mc.in_self_collision(q)     -> bool
            max_torque_ratio(self.mc.model, q) -> float
        """
        t0 = time.perf_counter()

        # TODO 1: build the initial posture (seed)
        #   - start from all joints at 0 rad (common rule; must match Team 1 to be fair)
        #   e.g. seed = {}

        # TODO 2: IK request
        #   - self.mc.compute_ik(GROUP, goal.position, goal.yaw, seed=seed)
        #   - if the result is None → return IkResult(solve_time_s=time.perf_counter() - t0)

        # TODO 3: take ACTIVE_JOINTS (2 waist + 7 arm) from the solution and build the full posture q
        #   - RuntimeError if a joint is missing
        #   - RuntimeError if self.mc.model.out_of_bounds(q) is not empty (waist limit violated)

        # TODO 4: three checks (exactly as in Team 1)
        #   - position error: math.dist(self.mc.fk_palm(q), goal.position)
        #   - self-collision: self.mc.in_self_collision(q)   ← bending the waist can create new arm-torso collisions
        #   - torque ratio: max_torque_ratio(self.mc.model, q) ← larger, because the waist carries the whole upper body

        # TODO 5: return IkResult(position_error_m, self_collision, max_torque_ratio, solve_time_s, joints=q)

        raise NotImplementedError("Team 2: implement TODO 1–5 of solve()")


if __name__ == "__main__":
    # Smoke test: class structure and joint set (runs without ROS)
    print("group:", GROUP, "| active joints:", len(ACTIVE_JOINTS), ACTIVE_JOINTS[:3], "...")
    assert GROUP == "arm_torso" and len(ACTIVE_JOINTS) == 9
