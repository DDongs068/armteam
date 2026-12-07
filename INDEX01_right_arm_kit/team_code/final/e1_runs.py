"""
e1_runs.py — evaluate1 (contract grid) runs for the final measurement, without editing any team or shared file.

Adds to the standard runner (shared/runner.py):
    - a seed per run (patched at run time only; recorded in meta.json and contract_hash)
    - joints.csv: the joint values each solve() returned (needed for the self-collision clearance)
    - the fixed-waist baseline of Notion 2-2: waist pitch fixed at 0°, 15° or 30°, waist yaw free (tools/waist_sweep.py)

Subcommands (run from team_code/):
    python3 final/e1_runs.py baseline    --team team1 --seed 20261127 --mode real --out final_x/e1/seed_20261127/team1
    python3 final/e1_runs.py baseline    --team team2 --seed 58217 --grid 0.05 --mode mock --out ...
    python3 final/e1_runs.py fixed-waist --pitch 15 --seed 93604 --mode real --out ...
Modes: real = MoveIt + the team's solve() (reportable) · mock = MockIk · numpy = built-in IK preview (fixed-waist only)
"""
import argparse
import csv
import math
import sys
from pathlib import Path

TEAM_CODE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TEAM_CODE))
sys.path.insert(0, str(TEAM_CODE / "evaluate2"))

import shared.contract as C  # noqa: E402
import shared.mock_ik as MK  # noqa: E402
import shared.runner as RN  # noqa: E402
from shared.contract import ARM_JOINTS, GRID_STEP_M, RESULTS_DIR, TOLERANCE_M, WAIST_JOINTS  # noqa: E402
from shared.interfaces import Goal, IkResult, IkSolver  # noqa: E402

JOINT_COLUMNS = list(WAIST_JOINTS) + list(ARM_JOINTS)
_ORIG_SET_SEED = RN.set_seed


def apply_seed(seed: int) -> None:
    """Uses `seed` instead of the contract seed for this process only (no file is edited)."""
    for mod in (C, RN, MK):
        if hasattr(mod, "SEED"):
            mod.SEED = seed
    RN.set_seed = lambda s=seed: _ORIG_SET_SEED(s)


class Recorder(IkSolver):
    """Passes every call to the wrapped solver unchanged and remembers the joints it returned."""

    def __init__(self, inner: IkSolver):
        self.inner, self.rows = inner, []
        self.name, self.is_mock = inner.name, inner.is_mock

    def solve(self, goal: Goal) -> IkResult:
        r = self.inner.solve(goal)
        if isinstance(r, IkResult) and r.joints:
            self.rows.append([goal.index] + [r.joints.get(j, 0.0) for j in JOINT_COLUMNS])
        return r

    def save(self, out_dir: Path) -> None:
        with (out_dir / "joints.csv").open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["index"] + JOINT_COLUMNS)
            w.writerows(self.rows)


class FixedPitchIk(IkSolver):
    """Fixed-waist baseline: pitch fixed, yaw swept (tools/waist_sweep.py)."""

    def __init__(self, pitch_deg: float, mode: str, tolerance_m: float):
        self.pitch = math.radians(pitch_deg)
        self.mode, self.tol = mode, tolerance_m
        self.name = f"team1_fixed_pitch_{pitch_deg:g}deg_yaw_free_{mode}"
        self.is_mock = mode != "real"
        if mode == "real":
            from shared.moveit_client import MoveItClient
            self.mc = MoveItClient("e1_fixed_waist_client")
        else:
            import evaluate2 as E
            self.kin = E.Kin(E.load_model())
            self.reacher = E.NumpyReacher(self.kin)

    def solve(self, goal: Goal) -> IkResult:
        from tools.waist_sweep import sweep_moveit, sweep_numpy
        if self.mode == "real":
            return sweep_moveit(self.mc, goal.position, self.pitch, self.tol, goal.yaw)[0]
        return sweep_numpy(self.kin, self.reacher, goal.position, self.pitch, self.tol)[0]

    def close(self):
        if self.mode == "real":
            self.mc.close()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("baseline", help="evaluate1 for one team with its own solve()")
    b.add_argument("--team", choices=["team1", "team2"], required=True)
    b.add_argument("--mode", choices=["real", "mock"], required=True)
    f = sub.add_parser("fixed-waist", help="second baseline: waist pitch fixed, yaw free")
    f.add_argument("--pitch", type=float, required=True, help="waist pitch in degrees")
    f.add_argument("--mode", choices=["real", "numpy"], required=True)
    for p in (b, f):
        p.add_argument("--seed", type=int, required=True)
        p.add_argument("--grid", type=float, default=GRID_STEP_M)
        p.add_argument("--out", required=True, help="result folder, relative to results/")
        p.add_argument("--limit", type=int, default=None, help="first N goals only (quick check)")
    args = ap.parse_args()

    apply_seed(args.seed)
    closer = None
    if args.cmd == "baseline":
        team = args.team
        if args.mode == "mock":
            inner = MK.MockIk(team)
        else:
            from shared.moveit_client import MoveItClient
            mc = MoveItClient(f"e1_{team}_client")
            closer = mc.close
            if team == "team1":
                sys.path.insert(0, str(TEAM_CODE / "team1"))
                from ik_team1 import Team1ArmOnlyIk
                inner = Team1ArmOnlyIk(mc)
            else:
                sys.path.insert(0, str(TEAM_CODE / "team2"))
                from ik_team2 import Team2ArmTorsoIk
                inner = Team2ArmTorsoIk(mc)
    else:
        team = "team1"
        inner = FixedPitchIk(args.pitch, args.mode, TOLERANCE_M)
        closer = inner.close
    rec = Recorder(inner)
    out_dir = RESULTS_DIR / args.out
    try:
        RN.run_experiment(rec, team, out_dir, args.grid, TOLERANCE_M, args.limit)
        rec.save(out_dir)
    except (FileExistsError, RuntimeError, NotImplementedError, TypeError) as e:
        print(f"[e1_runs] {args.cmd} failed: {e}")
        return 1
    finally:
        if closer:
            closer()
    print(f"RUN_DIR={out_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
