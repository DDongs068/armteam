"""
run_team2.py — Team 2 experiment run script (edit only the constants at the top of the file)

USE_MOCK=True  : pipeline check without ROS (do not report the results)
USE_MOCK=False : real measurement with Team2ArmTorsoIk through MoveIt 2

Usage:
    python3 /path/to/INDEX01_team_base/team2/run_team2.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # for the shared/ import

from shared.contract import GRID_STEP_M, RESULTS_DIR, TOLERANCE_M  # noqa: E402
from shared.runner import run_experiment  # noqa: E402

# ---------------- Run settings ----------------
TEAM: str = "team2"
USE_MOCK: bool = True                              # False for the real measurement
RUN_NAME: str = "team2_baseline_mock" if USE_MOCK else "team2_baseline"
OUT_DIR: Path = RESULTS_DIR / RUN_NAME
GRID_STEP: float = GRID_STEP_M                     # 0.05 only for the grid sensitivity experiment
TOLERANCE: float = TOLERANCE_M                     # 0.005/0.02/0.05 only for the tolerance sensitivity experiment
LIMIT = None                                       # debug: first N goals only (e.g. 20)


def main() -> None:
    """Builds the solver for the settings and runs run_experiment."""
    if USE_MOCK:
        from shared.mock_ik import MockIk
        run_experiment(MockIk(TEAM), TEAM, OUT_DIR, GRID_STEP, TOLERANCE, LIMIT)
        return
    from shared.moveit_client import MoveItClient
    from ik_team2 import Team2ArmTorsoIk
    with MoveItClient("team2_client") as mc:
        run_experiment(Team2ArmTorsoIk(mc), TEAM, OUT_DIR, GRID_STEP, TOLERANCE, LIMIT)


if __name__ == "__main__":
    try:
        main()
    except (FileExistsError, RuntimeError, NotImplementedError) as e:
        print(f"[team2] run failed: {e}")
        sys.exit(1)
