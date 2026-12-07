"""
contract.py — Experiment contract (constants) that both teams must use identically. Do not edit.

The Notion "2-2" interface contract, fixed as code.
Team 1 / Team 2 only read these values and never change them. If they differ, the compare step refuses the comparison.

Constants:
    ROBOT_CONFIG_DIR, RESULTS_DIR      : paths (computed from the kit folder; edit only these two lines if needed)
    X_RANGE, Y_RANGE, Z_RANGE, GRID_STEP_M, TOLERANCE_M, SEED
    BASE_FRAME, TIP_LINK, ARM_JOINTS, WAIST_JOINTS, TEAM_GROUPS
Functions:
    contract_dict() -> dict : contract content saved with the result files
    contract_hash() -> str  : SHA-256 of the contract content (must match when the two teams' results are compared)
    validate_contract()     : consistency check of the contract itself

Usage:
    from shared.contract import TOLERANCE_M, contract_hash
"""
import hashlib
import json
from pathlib import Path
from typing import Dict, List, Tuple

# ---------------- Paths ----------------
# Computed from the kit folder structure (INDEX01_right_arm_kit/team_code/shared/contract.py).
# If you changed the folder structure or use another config, replace only the two lines below with absolute paths.
KIT_DIR: Path = Path(__file__).resolve().parents[2]
ROBOT_CONFIG_DIR: Path = KIT_DIR / "ros2_ws" / "src" / "idx_robot_moveit_config" / "config"
RESULTS_DIR: Path = KIT_DIR / "results"
URDF_NAME: str = "IDX_Robot.urdf"
SRDF_NAME: str = "IDX_Robot.srdf"
KINEMATICS_NAME: str = "kinematics.yaml"
# Files hashed to check that both teams' PCs use the same model / MoveIt settings
MODEL_FILES: Tuple[str, ...] = (URDF_NAME, SRDF_NAME, KINEMATICS_NAME)

# ---------------- Goal grid (Notion 2-2: must be the same for both conditions) ----------------
X_RANGE: Tuple[float, float] = (0.2, 1.2)    # m, forward from base_stand
Y_RANGE: Tuple[float, float] = (-0.6, 0.6)   # m, +y = robot's left
Z_RANGE: Tuple[float, float] = (0.0, 1.4)    # m, up
GRID_STEP_M: float = 0.1                     # 11 x 13 x 15 = 2,145 goals
GOAL_YAW: float = 0.0                        # position-only IK, yaw is recorded only

# ---------------- Reach rule (Notion 2-2) ----------------
# reached = position_error <= TOLERANCE_M  and  not self_collision  and  max_torque_ratio <= 1.0
TOLERANCE_M: float = 0.01
MAX_TORQUE_RATIO: float = 1.0

# ---------------- Reproducibility ----------------
SEED: int = 20261127

# ---------------- Robot / planning groups (right arm) ----------------
BASE_FRAME: str = "base_stand"
TIP_LINK: str = "right_hand_base"            # right hand base (wrist) = measurement point (same for both teams)
ARM_JOINTS: List[str] = [f"right_arm_J{i}" for i in range(1, 8)]   # shoulder 3 + elbow 1 + wrist 3
WAIST_JOINTS: List[str] = ["waist_J1", "waist_J2"]                 # yaw, pitch
MASSLESS_LINKS: List[str] = ["left_hand_camera_optical", "right_hand_camera_optical"]

# team → SRDF planning group. The only difference between the teams is whether the waist joints are included.
TEAM_GROUPS: Dict[str, Dict[str, object]] = {
    "team1": {"group": "arm_only", "base_link": "torso", "joints": list(ARM_JOINTS), "waist": "locked at 0 rad"},
    "team2": {"group": "arm_torso", "base_link": "lift_stand", "joints": WAIST_JOINTS + ARM_JOINTS, "waist": "free"},
}


def contract_dict() -> Dict[str, object]:
    """Returns the contract content to save with the result folder, as a dict.

    Returns:
        dict: grid, reach rule, seed, robot/group definitions (paths excluded: they differ per PC)
    """
    return {
        "x_range": list(X_RANGE), "y_range": list(Y_RANGE), "z_range": list(Z_RANGE),
        "grid_step_m": GRID_STEP_M, "goal_yaw": GOAL_YAW,
        "tolerance_m": TOLERANCE_M, "max_torque_ratio": MAX_TORQUE_RATIO, "seed": SEED,
        "base_frame": BASE_FRAME, "tip_link": TIP_LINK,
        "arm_joints": ARM_JOINTS, "waist_joints": WAIST_JOINTS, "team_groups": TEAM_GROUPS,
    }


def contract_hash() -> str:
    """SHA-256 of the contract content. If the two teams' values differ, they cannot be compared.

    Returns:
        str: 64-digit hex hash
    """
    blob = json.dumps(contract_dict(), sort_keys=True).encode("utf-8")
    return hashlib.sha256(blob).hexdigest()


def validate_contract() -> None:
    """Checks the internal consistency of the contract. ValueError if something is wrong.

    Checks: team2 joints = 2 waist joints + team1 arm joints (same order), no duplicate joints, valid grid ranges.
    """
    t1 = TEAM_GROUPS["team1"]["joints"]
    t2 = TEAM_GROUPS["team2"]["joints"]
    if t2 != WAIST_JOINTS + t1:
        raise ValueError(f"team2 joints must be waist + team1 arm joints. got team1={t1}, team2={t2}")
    if len(set(t2)) != len(t2):
        raise ValueError(f"duplicate joints in team2 group: {t2}")
    for name, (lo, hi) in (("x", X_RANGE), ("y", Y_RANGE), ("z", Z_RANGE)):
        if not lo < hi:
            raise ValueError(f"{name}_range must be (low < high), got {(lo, hi)}")
    if GRID_STEP_M <= 0 or TOLERANCE_M <= 0:
        raise ValueError(f"grid step / tolerance must be positive: {GRID_STEP_M}, {TOLERANCE_M}")


if __name__ == "__main__":
    # Smoke test: contract check + print the hash
    try:
        validate_contract()
        print("contract OK")
        print("team1:", TEAM_GROUPS["team1"]["group"], len(TEAM_GROUPS["team1"]["joints"]), "joints")
        print("team2:", TEAM_GROUPS["team2"]["group"], len(TEAM_GROUPS["team2"]["joints"]), "joints")
        print("contract hash:", contract_hash())
        print("robot config dir exists:", ROBOT_CONFIG_DIR.exists(), ROBOT_CONFIG_DIR)
    except ValueError as e:
        print("contract INVALID:", e)
        raise
