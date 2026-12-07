"""
evaluate2.py — Posture stability evaluation: CoM, ZMP stability margin, tipping payload, torque-limited payload

evaluate1 (= shared/evaluate.py: reachable volume, max reach, self-collision) is left unchanged;
this file separately evaluates "how stable is the reached posture".
shared/ is only imported, never modified (this file is outside shared/, so shared_code_hash is unaffected).

Three output tables
    Table 1. N goals reached by both teams (randomly chosen from the contract grid with SEED): team1 vs team2 ZMP margin and difference
    Table 2. Team 1 max-reach points: the farthest reachable point along 5 fixed directions from the right shoulder
    Table 3. Team 2 max-reach points: the same 5 directions

Where the joint values come from (IK_MODE)
    "auto"  : "team" if MoveIt is reachable and the teams' solve() are implemented, otherwise "numpy"
    "team"  : calls each team's Team1ArmOnlyIk / Team2ArmTorsoIk.solve() as is -> results follow the team implementation (reportable)
    "numpy" : built-in IK without ROS. No self-collision check; solution choice differs from KDL -> reference only, do not report

Computation (static: zero velocity and acceleration)
    CoM                    : mass-weighted mean of all links (base_stand frame)
    ZMP margin             : statically, ZMP = ground projection of the CoM. Distance to the support polygon edge (base_stand footprint), inside +
    Tipping payload        : mass m at the grasp point (hand origin + GRASP_OFFSET) at which the ZMP reaches the edge
    Torque-limited payload : smallest m at which any joint has |tau| > effort (same torque model as shared/dynamics.py)

Usage (from the team_code folder):
    python3 evaluate2/evaluate2.py
    python3 evaluate2/evaluate2.py --mode numpy --n 5
    python3 evaluate2/evaluate2.py --team team1     # one team only (the other team's solve() is not needed)
"""
import argparse
import csv
import json
import math
import random
import struct
import sys
import time
import xml.etree.ElementTree as ET
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

TEAM_CODE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TEAM_CODE))   # to import shared/, team1/, team2/

from shared.contract import (GOAL_YAW, KIT_DIR, RESULTS_DIR, ROBOT_CONFIG_DIR, SEED, TEAM_GROUPS,  # noqa: E402
                             TIP_LINK, TOLERANCE_M, URDF_NAME, WAIST_JOINTS, contract_hash)
from shared.dynamics import G_VEC, GravityModel, _rot, load_model, max_torque_ratio  # noqa: E402
from shared.interfaces import Goal  # noqa: E402
from shared.runner import model_hashes, shared_code_hash  # noqa: E402
from shared.workspace import is_reached, make_goal_grid  # noqa: E402

# ---------------- Settings (team members normally do not need to change these) ----------------
IK_MODE: str = "auto"                                # "auto" | "team" | "numpy"
N_COMMON: int = 5                                    # number of goals in Table 1
GRASP_OFFSET = np.array([0.0, 0.0, -0.12])           # hand origin (wrist) -> palm center; the payload is applied here (TIP frame)
REACH_DIRS: Dict[str, Tuple[float, float]] = {       # (azimuth, elevation) [deg] from the right shoulder; negative azimuth = right
    "D1 front": (0.0, 0.0),
    "D2 front-down 30°": (0.0, -30.0),
    "D3 front-down 60°": (0.0, -60.0),
    "D4 front-right 45°": (-45.0, 0.0),
    "D5 front-up 30°": (0.0, 30.0),
}
REACH_R_MIN, REACH_R_MAX, REACH_STEP, REACH_TOL = 0.20, 1.60, 0.05, 0.01   # max-reach search [m]
FLOOR_Z: float = 0.05                                # points lower than this are not searched
TEAM1_PREFILTER_M: float = 0.70                      # Table 1 candidates farther than this from the shoulder are skipped (team1 cannot reach)
MAX_CANDIDATES: int = 400                            # max candidates tried for Table 1
# numpy mode only
NP_WAIST_WEIGHT: float = 10.0                        # makes the waist move less (the waist is used only when the arm alone fails)
NP_SEEDS: int = 24
RUN_SEED: int = SEED                                 # seed of this run (--seed); goal selection always uses the contract SEED
NP_ITERS: int = 300
NP_MAX_SOLUTIONS: int = 3                            # stop after this many solutions and keep the lowest-cost one


# ============================================================ Kinematics (uses the shared/dynamics.py model as is)
class Kin:
    """Wrapper that adds CoM, support polygon and payload computations on top of GravityModel."""

    def __init__(self, model: GravityModel):
        self.m = model
        self.M = sum(model.mass.values())
        parent_joint = {c: n for n, (p, c, *_) in model.params.items()}
        chain, link = [], TIP_LINK
        while link != model.base:
            n = parent_joint[link]
            chain.append(n)
            link = model.params[n][0]
        self.chain = chain[::-1]                     # joint chain base_stand -> right_hand_base
        self.hull = self._support_polygon()
        self.margin_ref = self.margin(self.hull.mean(axis=0))
        _, axes = self.fk({})
        self.shoulder = axes["right_arm_J1"][1]      # right shoulder (zero pose)

    # ---- Forward kinematics: same method as dynamics.static_torque
    def fk(self, q: Dict[str, float], joints: Optional[List[str]] = None):
        q = self.m.full(q)
        T = {self.m.base: (np.eye(3), np.zeros(3))}
        axes = {}
        for n in joints or self.m.order:
            p, c, kind, R, t, a = self.m.params[n]
            Rp, tp = T[p]
            R0, t0 = Rp @ R, tp + Rp @ t
            aw = R0 @ a
            axes[n] = (aw, t0)
            if kind == "revolute":
                T[c] = (R0 @ _rot(a, q[n]), t0)
            elif kind == "prismatic":
                T[c] = (R0, t0 + aw * q[n])
            else:
                T[c] = (R0, t0)
        return T, axes

    def tip(self, q):
        """Fast TIP-link pose only (chain joints only). Returns ((R, t), {joint: (axis, origin)})"""
        R, t, axes = np.eye(3), np.zeros(3), {}
        for n in self.chain:
            _, _, kind, Rj, tj, a = self.m.params[n]
            R0, t0 = R @ Rj, t + R @ tj
            aw = R0 @ a
            axes[n] = (aw, t0)
            v = q.get(n, 0.0)
            if kind == "revolute":
                R, t = R0 @ _rot(a, v), t0
            elif kind == "prismatic":
                R, t = R0, t0 + aw * v
            else:
                R, t = R0, t0
        return (R, t), axes

    # ---- Support polygon: convex hull of the ground-contact vertices of the URDF root link collision mesh
    def _support_polygon(self) -> np.ndarray:
        link = next(l for l in self.m.root.findall("link") if l.get("name") == self.m.base)
        fn = link.find("collision/geometry/mesh").get("filename")
        if fn.startswith("package://"):
            pkg, rel = fn[len("package://"):].split("/", 1)
            path = KIT_DIR / "ros2_ws" / "src" / pkg / rel
        else:
            path = (ROBOT_CONFIG_DIR / fn).resolve()
        v = _load_stl(path)
        bottom = v[v[:, 2] < v[:, 2].min() + 0.005][:, :2]
        return _convex_hull(bottom)

    def margin(self, p) -> float:
        """Signed distance from an xy point to the support polygon edge (inside +)."""
        d = []
        for i in range(len(self.hull)):
            a, b = self.hull[i], self.hull[(i + 1) % len(self.hull)]
            e = b - a
            n = np.array([e[1], -e[0]]) / np.linalg.norm(e)
            d.append(-float(np.dot(np.asarray(p) - a, n)))
        return min(d)

    # ---- Stability metrics
    def analyze(self, q: Dict[str, float]) -> Dict[str, object]:
        T, axes = self.fk(q)
        com = sum(self.m.mass[l] * (t + R @ self.m.com[l]) for l, (R, t) in T.items()) / self.M
        Rt, tt = T[TIP_LINK]
        grasp = tt + Rt @ GRASP_OFFSET
        s = self.margin(com[:2])
        if self.margin(grasp[:2]) >= 0:
            m_tip = math.inf                               # grasp point above the footprint -> never tips
        else:
            lo, hi = 0.0, 1.0                              # the combined CoM moves along the CoM -> grasp point segment
            for _ in range(60):
                mid = (lo + hi) / 2
                if self.margin(com[:2] + mid * (grasp[:2] - com[:2])) >= 0:
                    lo = mid
                else:
                    hi = mid
            m_tip = self.M * lo / (1 - lo)
        tau0 = self.m.static_torque(q)                     # shared torque model (same sign convention)
        m_tq, m_joint = math.inf, ""
        for j, t0 in tau0.items():
            E = self.m.effort.get(j, 0.0)
            if E <= 0:
                continue
            if j in self.chain:
                a, o = axes[j]
                kind = self.m.params[j][2]
                t1 = float(a @ G_VEC) if kind == "prismatic" else float(a @ np.cross(grasp - o, G_VEC))
            else:
                t1 = 0.0
            if abs(t0) > E:
                m = 0.0
            elif abs(t1) < 1e-12:
                m = math.inf
            else:
                m = (E - t0) / t1 if t1 > 0 else (E + t0) / (-t1)
            if m < m_tq:
                m_tq, m_joint = m, j
        return {"com": com, "grasp": grasp, "margin_m": s, "margin_pct": 100 * s / self.margin_ref,
                "tip_payload_kg": m_tip, "torque_payload_kg": m_tq, "torque_payload_joint": m_joint,
                "torque_ratio": max_torque_ratio(self.m, q)}


def _load_stl(path: Path) -> np.ndarray:
    data = Path(path).read_bytes()
    if data[:5] == b"solid" and b"facet" in data[:2000]:
        pts = [list(map(float, l.split()[1:4])) for l in data.decode(errors="ignore").splitlines()
               if l.strip().startswith("vertex")]
        return np.array(pts)
    n = struct.unpack("<I", data[80:84])[0]
    rec = np.frombuffer(data[84:84 + n * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return rec["v"].reshape(-1, 3).astype(float)


def _convex_hull(points: np.ndarray) -> np.ndarray:
    pts = sorted(set(map(tuple, np.round(points, 5))))
    cross = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1])             # counter-clockwise


# ============================================================ Joint-value providers
class TeamReacher:
    """Calls each team's solve() as is. Reaching is judged by the shared is_reached()."""
    mode = "team"

    def __init__(self, mc, solvers):
        self.mc, self.solvers, self.k = mc, solvers, 100000

    def reach(self, team: str, p) -> Tuple[Optional[Dict[str, float]], Optional[float]]:
        self.k += 1
        r = self.solvers[team].solve(Goal(self.k, tuple(float(v) for v in p), GOAL_YAW))
        return (dict(r.joints), r.position_error_m) if is_reached(r) and r.joints else (None, None)

    def close(self):
        self.mc.close()


class NumpyReacher:
    """Built-in IK without ROS (position only, weighted damped least squares). No self-collision check -> reference only."""
    mode = "numpy"

    def __init__(self, kin: Kin):
        self.kin, self.k = kin, 0
        self.groups = {t: list(TEAM_GROUPS[t]["joints"]) for t in TEAM_GROUPS}

    def reach(self, team: str, p):
        self.k += 1
        kin, group, target = self.kin, self.groups[team], np.asarray(p, float)
        rng = np.random.default_rng([RUN_SEED, self.k])
        w = np.array([1.0 / NP_WAIST_WEIGHT if j in WAIST_JOINTS else 1.0 for j in group])
        best, found = None, 0
        for s in range(NP_SEEDS):
            q = {}
            for j in group:
                lo, hi = kin.m.limits[j]
                q[j] = 0.0 if s == 0 or (j in WAIST_JOINTS and s % 2) else rng.uniform(max(lo, -np.pi), min(hi, np.pi))
            prev = np.inf
            for it in range(NP_ITERS):
                (_, pt), axes = kin.tip(q)
                e = target - pt
                en = np.linalg.norm(e)
                if en < 1e-4:
                    break
                if it % 25 == 24:
                    if prev - en < 1e-4:
                        break
                    prev = en
                J = np.column_stack([np.cross(axes[j][0], pt - axes[j][1]) for j in group])
                dq = w * (J.T @ np.linalg.solve((J * w) @ J.T + 0.03 ** 2 * np.eye(3), e))
                nrm = np.linalg.norm(dq)
                if nrm > 0.2:
                    dq *= 0.2 / nrm
                for i, j in enumerate(group):
                    lo, hi = kin.m.limits[j]
                    q[j] = float(np.clip(q[j] + dq[i], lo, hi))
            err = float(np.linalg.norm(target - kin.tip(q)[0][1]))
            if err <= TOLERANCE_M and max_torque_ratio(kin.m, q) <= 1.0:
                cost = sum((NP_WAIST_WEIGHT if j in WAIST_JOINTS else 1.0) * q[j] ** 2 for j in group)
                if best is None or cost < best[1]:
                    best = (dict(q), cost, err)
                found += 1
                if found >= NP_MAX_SOLUTIONS:
                    break
        return (best[0], best[2]) if best else (None, None)

    def close(self):
        pass


def make_reacher(mode: str, kin: Kin, teams=("team1", "team2")):
    """Creates the joint-value provider for IK_MODE. auto uses the team implementations when possible, otherwise numpy.

    teams: teams to load. With one team, only that team's solve() is imported and probed (works without the other team).
    """
    if mode == "numpy":
        return NumpyReacher(kin)
    reason = ""
    try:
        from shared.moveit_client import MoveItClient
        classes = {}
        if "team1" in teams:
            from team1.ik_team1 import Team1ArmOnlyIk
            classes["team1"] = Team1ArmOnlyIk
        if "team2" in teams:
            from team2.ik_team2 import Team2ArmTorsoIk
            classes["team2"] = Team2ArmTorsoIk
        mc = MoveItClient("evaluate2_client", model=kin.m)
        try:
            solvers = {t: c(mc) for t, c in classes.items()}
            probe = Goal(0, tuple(float(v) for v in kin.shoulder + np.array([0.4, 0.0, -0.1])), GOAL_YAW)
            for t, s in solvers.items():
                s.solve(probe)                         # NotImplementedError if not implemented yet
            return TeamReacher(mc, solvers)
        except BaseException:
            mc.close()
            raise
    except NotImplementedError as e:
        reason = f"team solve() is not implemented yet ({e})"
    except (RuntimeError, ImportError) as e:
        reason = f"cannot connect to MoveIt ({e})"
    if mode == "team":
        raise RuntimeError(f"cannot use --mode team: {reason}")
    print(f"[evaluate2] {reason} -> running in numpy mode (reference only, do not report)\n", flush=True)
    return NumpyReacher(kin)


# ============================================================ Experiment
def pick_common(kin: Kin, reacher, n: int, teams=("team1", "team2"), indices=None):
    """Picks n goals reached by all `teams`, in the order of the contract grid shuffled with SEED.

    indices: use exactly these grid indices instead (to keep the same goals across repeated runs); goals that a
    team does not reach in this run are kept and reported as not reached.
    """
    goals = make_goal_grid()
    if indices:
        by_index = {g.index: g for g in goals}
        out = []
        for i in indices:
            p = np.array(by_index[i].position)
            out.append((i, p, {t: reacher.reach(t, p) for t in teams}))
        return out
    random.Random(SEED).shuffle(goals)
    out, tried = [], 0
    for g in goals:
        if len(out) >= n or tried >= MAX_CANDIDATES:
            break
        p = np.array(g.position)
        if "team1" in teams and np.linalg.norm(p - kin.shoulder) > TEAM1_PREFILTER_M:
            continue
        tried += 1
        res = {t: reacher.reach(t, p) for t in teams}
        if all(res[t][0] is not None for t in res):
            out.append((g.index, p, res))
    if len(out) < n:
        print(f"[warn] found only {len(out)} goals reached by all teams among {tried} candidates.")
    return out


def direction(az: float, el: float) -> np.ndarray:
    az, el = math.radians(az), math.radians(el)
    return np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])


def max_reach(kin: Kin, reacher, team: str, d: np.ndarray):
    """Scans from the shoulder along d in REACH_STEP steps, then bisects past the last reached point down to REACH_TOL."""
    r_max = REACH_R_MAX if d[2] >= 0 else min(REACH_R_MAX, (kin.shoulder[2] - FLOOR_Z) / -d[2])
    best, miss = None, 0
    for r in np.arange(REACH_R_MIN, r_max + 1e-9, REACH_STEP):
        q, err = reacher.reach(team, kin.shoulder + r * d)
        if q is not None:
            best, miss = (float(r), q, err), 0
        elif best is not None:
            miss += 1
            if miss >= 3:                              # clearly past the boundary
                break
    if best is None:
        return None
    lo, hi = best[0], min(best[0] + REACH_STEP, r_max)
    while hi - lo > REACH_TOL:
        mid = (lo + hi) / 2
        q, err = reacher.reach(team, kin.shoulder + mid * d)
        if q is not None:
            lo, best = mid, (mid, q, err)
        else:
            hi = mid
    return best


def fkg(m: float) -> str:
    return "no tipping" if not math.isfinite(m) else f"{m:.1f}"


def waist(q) -> str:
    return f"{math.degrees(q.get('waist_J1', 0.0)):.0f}, {math.degrees(q.get('waist_J2', 0.0)):.0f}"


def main() -> int:
    ap = argparse.ArgumentParser(description="Posture stability evaluation (3 tables)")
    ap.add_argument("--mode", choices=["auto", "team", "numpy"], default=IK_MODE)
    ap.add_argument("--n", type=int, default=N_COMMON, help="number of goals in Table 1")
    ap.add_argument("--run-name", default=None, help="result folder name (default: evaluate2_<team>_<mode>_<time>)")
    ap.add_argument("--team", choices=["team1", "team2", "both"], default="both",
                    help="team to measure. With one team, only its solve() is used (the other team is not needed)")
    ap.add_argument("--seed", type=int, default=SEED, help="seed of this run (repetitions); goal selection is unchanged")
    ap.add_argument("--goals", default=None, help="comma-separated grid indices for Table 1 (same goals across repeats)")
    args = ap.parse_args()
    teams = ("team1", "team2") if args.team == "both" else (args.team,)
    global RUN_SEED
    RUN_SEED = args.seed
    random.seed(args.seed)
    np.random.seed(args.seed % (2 ** 32))
    fixed_goals = [int(v) for v in args.goals.split(",")] if args.goals else None

    kin = Kin(load_model())
    reacher = make_reacher(args.mode, kin, teams)
    t0 = time.perf_counter()
    lines: List[str] = []
    rows: List[Dict[str, object]] = []
    out = lambda s="": (print(s, flush=True), lines.append(s))

    def record(table, label, team, p, q, err, r, reach_m=None, gidx=None):
        if q is None or r is None:
            rows.append({"table": table, "point": label, "grid_index": gidx, "team": team, "reached": False,
                         "run_seed": RUN_SEED, "x": p[0], "y": p[1], "z": p[2]})
            return
        rows.append({"table": table, "point": label, "grid_index": gidx, "team": team, "reached": True,
                     "run_seed": RUN_SEED, "group": TEAM_GROUPS[team]["group"],
                     "ik_mode": reacher.mode, "x": p[0], "y": p[1], "z": p[2], "reach_from_shoulder_m": reach_m,
                     "position_error_m": err, "com_x": r["com"][0], "com_y": r["com"][1], "com_z": r["com"][2],
                     "zmp_margin_m": r["margin_m"], "zmp_margin_pct": r["margin_pct"],
                     "tip_payload_kg": r["tip_payload_kg"], "torque_payload_kg": r["torque_payload_kg"],
                     "torque_payload_joint": r["torque_payload_joint"], "max_torque_ratio_no_load": r["torque_ratio"],
                     **{f"q_{j}": q.get(j, 0.0) for j in TEAM_GROUPS["team2"]["joints"]}})

    try:
        out(f"# evaluate2 results (IK mode: {reacher.mode}, teams: {', '.join(teams)})")
        out()
        if reacher.mode == "numpy":
            out("> numpy mode: reference values from the built-in IK. Self-collision is not checked and values may differ from the team solve(); do not report them.")
            out()
        out(f"- Total robot mass {kin.M:.1f} kg; support polygon center to nearest edge {kin.margin_ref * 100:.1f} cm")
        out(f"- Measurement point `{TIP_LINK}`; payload applied at {GRASP_OFFSET.tolist()} m from the hand origin (palm center)")
        out(f"- Static; joints outside the group at 0 rad; goal selection SEED {SEED}; run seed {RUN_SEED}")
        out()

        # ---------- Table 1
        common = pick_common(kin, reacher, args.n, teams, fixed_goals)
        n_common_ok = sum(1 for _, _, res in common if all(res[t][0] is not None for t in res))
        missing_dirs = []
        f = lambda x: f"{x['margin_m'] * 100:.1f} ({x['margin_pct']:.0f}%)"
        if len(teams) == 2:
            out(f"## Table 1. Comparison at {len(common)} goals reached by both teams")
            out()
            out("| Point | Grid index | Goal x, y, z [m] | Team2 waist J1, J2 [°] | ZMP margin team1 [cm] | ZMP margin team2 [cm] "
                "| Difference (team2 − team1) [cm] | Tipping payload team1 [kg] | Tipping payload team2 [kg] |")
            out("|---|---|---|---|---|---|---|---|---|")
        else:
            out(f"## Table 1. {len(common)} goals reached by {teams[0]} (compare both teams in the combined run)")
            out()
            out("| Point | Grid index | Goal x, y, z [m] | Waist J1, J2 [°] | ZMP margin [cm] | Tipping payload [kg] |")
            out("|---|---|---|---|---|---|")
        for i, (gidx, p, res) in enumerate(common, 1):
            r = {t: (kin.analyze(res[t][0]) if res[t][0] is not None else None) for t in res}
            for t in res:
                record("common", f"P{i}", t, p, res[t][0], res[t][1], r[t], gidx=gidx)
            pt = f"{p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}"
            if any(v is None for v in r.values()):
                miss = ", ".join(t for t, v in r.items() if v is None)
                out(f"| P{i} | {gidx} | {pt} | not reached in this run by {miss} |" + " |" * (5 if len(teams) == 2 else 2))
                continue
            if len(teams) == 2:
                out(f"| P{i} | {gidx} | {pt} | {waist(res['team2'][0])} | {f(r['team1'])} "
                    f"| {f(r['team2'])} | {(r['team2']['margin_m'] - r['team1']['margin_m']) * 100:+.1f} "
                    f"| {fkg(r['team1']['tip_payload_kg'])} | {fkg(r['team2']['tip_payload_kg'])} |")
            else:
                t = teams[0]
                out(f"| P{i} | {gidx} | {pt} | {waist(res[t][0])} | {f(r[t])} | {fkg(r[t]['tip_payload_kg'])} |")
        out()

        # ---------- Tables 2, 3
        for k, team in enumerate(teams, 2):
            out(f"## Table {k}. {team} ({TEAM_GROUPS[team]['group']}) max-reach points (by direction from the right shoulder)")
            out()
            out("| Direction | Max reach [m] | Reached point x, y, z [m] | Waist J1, J2 [°] | CoM x, y, z [cm] "
                "| ZMP margin [cm] (%) | Tipping payload [kg] | Torque-limited payload [kg] (joint) |")
            out("|---|---|---|---|---|---|---|---|")
            for name, (az, el) in REACH_DIRS.items():
                d = direction(az, el)
                b = max_reach(kin, reacher, team, d)
                if b is None:
                    out(f"| {name} | not reached | - | - | - | - | - | - |")
                    missing_dirs.append(f"{team} {name}")
                    continue
                r_m, q, err = b
                p = kin.shoulder + r_m * d
                r = kin.analyze(q)
                c = r["com"] * 100
                record("max_reach", name, team, p, q, err, r, r_m)
                out(f"| {name} | {r_m:.2f} | {p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f} | {waist(q)} "
                    f"| {c[0]:.1f}, {c[1]:.1f}, {c[2]:.1f} | {r['margin_m'] * 100:.1f} ({r['margin_pct']:.0f}%) "
                    f"| {fkg(r['tip_payload_kg'])} | {fkg(r['torque_payload_kg'])} ({r['torque_payload_joint']}) |")
            out()
    finally:
        reacher.close()

    # ---------- Save (like runner, an existing folder is never overwritten)
    name = args.run_name or f"evaluate2_{args.team}_{reacher.mode}_{datetime.now():%Y%m%d_%H%M%S}"
    out_dir = RESULTS_DIR / name
    if out_dir.exists():
        raise FileExistsError(f"result folder already exists (old results are protected): {out_dir}")
    out_dir.mkdir(parents=True)
    (out_dir / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    keys: List[str] = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    with (out_dir / "evaluate2.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    not_ok = []
    if reacher.mode != "team":
        not_ok.append(f"IK mode is {reacher.mode}, not team")
    if n_common_ok < args.n:
        not_ok.append(f"only {n_common_ok} of {args.n} common goals reached by every team")
    if missing_dirs:
        not_ok.append("max reach not found: " + ", ".join(missing_dirs))
    meta = {"ik_mode": reacher.mode, "report_ok": not not_ok, "not_reportable_reasons": not_ok,
            "n_common_reached": n_common_ok, "teams": list(teams), "n_common": args.n,
            "run_seed": RUN_SEED, "goal_selection_seed": SEED, "common_grid_indices": [c[0] for c in common],
            "grasp_offset_m": GRASP_OFFSET.tolist(), "reach_dirs_deg": REACH_DIRS,
            "reach_search_m": [REACH_R_MIN, REACH_R_MAX, REACH_STEP, REACH_TOL],
            "numpy_waist_weight": NP_WAIST_WEIGHT if reacher.mode == "numpy" else None,
            "support_polygon_center_margin_m": kin.margin_ref, "robot_mass_kg": kin.M,
            "contract_hash": contract_hash(), "shared_code_hash": shared_code_hash(), "model_hashes": model_hashes(),
            "elapsed_s": round(time.perf_counter() - t0, 1), "finished": datetime.now().isoformat(timespec="seconds")}
    (out_dir / "meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"saved: {out_dir}  ({meta['elapsed_s']} s)")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (FileExistsError, RuntimeError) as e:
        print("[evaluate2] run failed:", e)
        sys.exit(1)
