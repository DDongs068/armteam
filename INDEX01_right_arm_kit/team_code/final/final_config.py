"""
final_config.py — Settings of the final measurement run (run_final_all.sh). Change values only here.

Integrator PC: all reported values are produced on INTEGRATOR_PC (see final/README.md).
"""
from typing import Tuple

# ---------------- integrator PC ----------------
INTEGRATOR_PC: str = "Dongwoo Kim's laptop (MacBook, Ubuntu 24.04 VM, ROS 2 Jazzy)"

# ---------------- repetitions ----------------
# Three seeds. The first is the contract seed (shared/contract.py); the other two were drawn at random once and fixed.
# A seed fixes Python/numpy randomness (target order in evaluate2, numpy preview IK). MoveIt's KDL solver has internal
# randomness that cannot be seeded, which is why every measurement is repeated and reported as mean ± std.
SEEDS: Tuple[int, ...] = (20261127, 58217, 93604)

# ---------------- evaluate1 extensions (Notion 2-2) ----------------
TOLERANCES_M: Tuple[float, ...] = (0.005, 0.01, 0.02, 0.05)   # tolerance sensitivity (re-judged from the same runs)
GRID_FINE_M: float = 0.05                                    # grid sensitivity (15,225 goals per team)
FIXED_PITCH_DEG: Tuple[float, ...] = (0.0, 15.0, 30.0)       # second baseline: waist pitch fixed, waist yaw free

# ---------------- self-collision clearance ----------------
CLEARANCE_MAX_GOALS: int = 300      # reached postures evaluated per run (random subset with the run seed; all if fewer)
CLEARANCE_SAMPLES_PER_LINK: int = 250   # collision-mesh vertices sampled per link (approximate distance)
