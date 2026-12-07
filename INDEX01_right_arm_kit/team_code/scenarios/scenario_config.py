"""
scenario_config.py — Fixed settings shared by scenarios S1–S3 (furniture, target points, object, S3 tasks)

One fixed piece of furniture is used everywhere: a table with a shelf board over its back part.
Two layouts use it with different targets only (the furniture never moves):
    layout A: targets ON the shelf board          (A1 near, A2 far)
    layout B: targets on the table UNDER the board (B1 near, B2 far)
All targets lie on the robot's center line (y = 0), straight in front of it. "near" = the arm alone reaches it,
"far" = the waist is needed.

Coordinates are in the base_stand frame (x forward, y left, z up), in m. The measurement point is right_hand_base (wrist).
To change the furniture or the points, edit only this file and regenerate the figures with plot_scenario_layout.py.

Usage:
    from scenarios.scenario_config import POINTS, OBSTACLES, TABLE, SHELF_BOARD, TASKS
"""
from typing import Dict, List, Tuple

# ---------------- Furniture (obstacles, fixed in S2 and S3) ----------------
BASE_FRONT_X: float = 0.30          # front face of base_stand (collision mesh)
TABLE_GAP: float = 0.10             # base front face -> table front edge
TABLE_WIDTH: float = 1.50           # left-right width, symmetric about the robot center (y = 0)
TABLE_DEPTH: float = 0.60           # front-back depth
TABLE_TOP_Z: float = 0.72           # standard desk height; below the base top (0.77) and the waist axis (0.945)
TABLE_FRONT_X: float = BASE_FRONT_X + TABLE_GAP

SHELF_FRONT_X: float = 0.45         # front edge of the shelf board (5 cm behind the table front edge)
SHELF_TOP_Z: float = 1.10           # top of the shelf board
SHELF_THICKNESS: float = 0.02
SIDE_THICKNESS: float = 0.02        # two side panels at the table's left and right ends hold the board; no back panel

_X1, _Y = TABLE_FRONT_X + TABLE_DEPTH, TABLE_WIDTH / 2
TABLE: Dict[str, object] = {"name": "table", "part": "table",            # solid box from the floor (most conservative)
                            "x_range": (TABLE_FRONT_X, _X1), "y_range": (-_Y, _Y), "z_range": (0.0, TABLE_TOP_Z)}
SHELF_BOARD: Dict[str, object] = {"name": "shelf_board", "part": "shelf",
                                  "x_range": (SHELF_FRONT_X, _X1), "y_range": (-_Y, _Y),
                                  "z_range": (SHELF_TOP_Z - SHELF_THICKNESS, SHELF_TOP_Z)}
OBSTACLES: List[Dict[str, object]] = [
    TABLE,
    SHELF_BOARD,
    {"name": "shelf_side_left", "part": "shelf", "x_range": (SHELF_FRONT_X, _X1), "y_range": (_Y - SIDE_THICKNESS, _Y),
     "z_range": (TABLE_TOP_Z, SHELF_TOP_Z - SHELF_THICKNESS)},
    {"name": "shelf_side_right", "part": "shelf", "x_range": (SHELF_FRONT_X, _X1), "y_range": (-_Y, -_Y + SIDE_THICKNESS),
     "z_range": (TABLE_TOP_Z, SHELF_TOP_Z - SHELF_THICKNESS)},
]

# ---------------- Target points (common to all scenarios) ----------------
# Height: wrist = surface + 0.15 m (top grasp: the palm center, 0.12 m below the wrist, is then 3 cm above the surface)
WRIST_ABOVE_SURFACE: float = 0.15
LINE_Y: float = 0.0                 # the robot's center line, straight ahead
# FIXED coordinates [m]. Chosen with the numpy reach check (evaluate2 IK, on the center line):
#   arm_only reaches x <= ~0.59 m at z 1.25 and x <= ~0.49 m at z 0.87; arm+waist reaches x <= ~0.92-0.97 m;
#   arm+yaw (turning only) reaches A2 with ~60 deg of yaw but not B2 at x 0.80 (it does at x 0.78 with 90 deg).
POINTS: Dict[str, Tuple[float, float, float]] = {
    "A1": (0.52, LINE_Y, SHELF_TOP_Z + WRIST_ABOVE_SURFACE),   # on the shelf board, near
    "A2": (0.80, LINE_Y, SHELF_TOP_Z + WRIST_ABOVE_SURFACE),   # on the shelf board, far
    "B1": (0.46, LINE_Y, TABLE_TOP_Z + WRIST_ABOVE_SURFACE),   # on the table just under the board edge, near
    "B2": (0.80, LINE_Y, TABLE_TOP_Z + WRIST_ABOVE_SURFACE),   # on the table under the board, far
}
LAYOUT: Dict[str, str] = {"A1": "A", "A2": "A", "B1": "B", "B2": "B"}
SURFACE: Dict[str, str] = {"A1": "shelf board", "A2": "shelf board", "B1": "table (under the board)",
                           "B2": "table (under the board)"}
ROLE: Dict[str, str] = {"A1": "near", "A2": "far", "B1": "near", "B2": "far"}
# Pre-check (evaluate2 numpy mode, no self-collision check) — confirm with the team-mode measurement
#   arm         : arm_only reaches it (all conditions should)
#   waist_yaw   : arm_only fails; turning the waist (yaw only, arm+yaw) is enough
#   waist_pitch : arm_only and arm+yaw fail; bending the waist (pitch) is needed
EXPECTED_REACH: Dict[str, str] = {"A1": "arm", "A2": "waist_yaw", "B1": "arm", "B2": "waist_pitch"}


def surface_z(k: str) -> float:
    return SHELF_TOP_Z if LAYOUT[k] == "A" else TABLE_TOP_Z


def check_points(points=None) -> None:
    """Raises ValueError if a point is not where its layout says (on the board / under the board, at grasp height)."""
    points = points or POINTS
    (bx0, bx1), (by0, by1), (bz0, _) = SHELF_BOARD["x_range"], SHELF_BOARD["y_range"], SHELF_BOARD["z_range"]
    for k, (x, y, z) in points.items():
        if not (bx0 <= x <= bx1 and by0 <= y <= by1):
            raise ValueError(f"{k} {(x, y, z)} is not over the shelf board x {SHELF_BOARD['x_range']} y {SHELF_BOARD['y_range']}")
        if abs(z - (surface_z(k) + WRIST_ABOVE_SURFACE)) > 1e-6:
            raise ValueError(f"{k} wrist height {z} != surface {surface_z(k)} + {WRIST_ABOVE_SURFACE}")
        if LAYOUT[k] == "B" and z >= bz0:
            raise ValueError(f"{k} wrist height {z} is not under the shelf board (underside {bz0})")


check_points()

# ---------------- Object and S3 tasks: every task starts AT its target (reach -> grasp -> move) ----------------
OBJECT: Dict[str, object] = {"name": "cube_5cm", "size_m": 0.05, "mass_kg": 0.5}
# Where the box goes. Layout A: the handover spot in front of the chest, above the shelf height (taking the box down
# from the shelf to the table would sweep the fingers, ~0.2 m ahead of the wrist, through the board edge).
# Layout B: the front spot, the 5 cm strip of table in front of the shelf board.
HANDOVER_SPOT: Tuple[float, float, float] = (0.30, LINE_Y, SHELF_TOP_Z + WRIST_ABOVE_SURFACE)
FRONT_SPOT: Tuple[float, float, float] = (0.425, LINE_Y, TABLE_TOP_Z + WRIST_ABOVE_SURFACE)
TASKS: Dict[str, Dict[str, object]] = {
    "T-A1": {"from": "A1", "to": "handover", "motion": "reach A1 and grasp on the shelf, lift 5 cm, pull back to the handover spot in front of the chest, lower 5 cm (near)"},
    "T-A2": {"from": "A2", "to": "handover", "motion": "same as T-A1 but far: reaching in and pulling back over the board needs the waist"},
    "T-B1": {"from": "B1", "to": "front", "motion": "reach B1 and grasp under the board, lift 2 cm, slide out below the board, place at the front spot (near)"},
    "T-B2": {"from": "B2", "to": "front", "motion": "same as T-B1 but far: the bent body must stay clear of the board while sliding out"},
}
PHASES: Tuple[str, ...] = ("reach", "grasp", "lift or slide out", "transfer", "place")
VELOCITY_SCALING: float = 0.5       # same for all conditions
TRAJ_SAMPLE_DT_S: float = 0.01      # sample interval for the dynamic ZMP


def task_point(name: str) -> Tuple[float, float, float]:
    return {"front": FRONT_SPOT, "handover": HANDOVER_SPOT}.get(name) or POINTS[name]


def task_path(name: str) -> List[Tuple[float, float, float]]:
    """Wrist waypoints of one S3 task (the motion that is measured; task_phases gives the phase of each segment).
    Layout A: lift 5 cm off the shelf, pull back to the handover spot (staying 5 cm up), lower 5 cm.
    Layout B: lift 2 cm off the table, slide out under the board to the front spot, put down."""
    t = TASKS[name]
    a, b = task_point(t["from"]), task_point(t["to"])
    up = 0.05 if LAYOUT[t["from"]] == "A" else 0.02
    return [a, (a[0], a[1], a[2] + up), (b[0], b[1], b[2] + up), b]


def task_phases(name: str) -> List[str]:
    """Phase of each segment of task_path(name)."""
    return ["lift", "transfer", "place"]
