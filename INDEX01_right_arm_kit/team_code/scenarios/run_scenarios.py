"""
run_scenarios.py — Scenario S1 (free space) and S2 (table + shelf) measurement: fixed points A1, A2, B1, B2 × 3 conditions

Three conditions (to separate the effects of waist yaw and waist pitch; used only in the S1–S3 measurements)
    arm_only   : Team 1 Team1ArmOnlyIk.solve() as is (waist yaw 0°, pitch 0°)
    arm+yaw    : solved with the arm_only group while only the waist yaw (waist_J1) is swept over YAW_SWEEP_DEG; pitch 0°
                 (a new SRDF group with yaw only would change model_hashes and break the evaluate1 comparison, so this method is used)
                 -> several IK requests per goal. The computation cost is the total time of all attempts
    arm+waist  : Team 2 Team2ArmTorsoIk.solve() as is (yaw and pitch both free)

Reach criterion: shared/workspace.is_reached() (wrist position error ≤ 0.01 m, no collision, torque ratio ≤ 1)
In S2 the furniture (table, shelf board, two side panels; scenario_config.OBSTACLES) is added to the MoveIt PlanningScene
and the same solve() is called (no team code changes).
Failures are recorded by cause: IK failure / position error / self-collision / table collision / shelf collision / torque limit.

Metrics (common to all scenarios, SCENARIO_PLAN.md section 6)
    task success rate, computation cost (solve time), torque cost (max torque ratio), ZMP stability margin (same computation as evaluate2)
    Success rate over all 4 points (and per layout A, B); cost metrics averaged only over points reached by all measured
    conditions (the near points A1, B1 when all goes as planned) in that scenario

Modes (same rules as evaluate2)
    team  : move_group running + team solve() implemented -> reportable
    numpy : built-in IK preview without ROS. No self-collision check, furniture collision approximated with collision meshes, time is Python IK time -> do not report

Usage (from the team_code folder):
    python3 scenarios/run_scenarios.py
    python3 scenarios/run_scenarios.py --mode numpy
    python3 scenarios/run_scenarios.py --team team1   # arm_only + arm+yaw only (Team 2 solve() is not needed)
"""
import argparse
import csv
import json
import math
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

TEAM_CODE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TEAM_CODE))
sys.path.insert(0, str(TEAM_CODE / "evaluate2"))

import evaluate2 as E  # noqa: E402
from shared.contract import (ARM_JOINTS, GOAL_YAW, RESULTS_DIR, TOLERANCE_M, contract_hash)  # noqa: E402
from shared.dynamics import max_torque_ratio  # noqa: E402
from shared.interfaces import Goal, IkResult  # noqa: E402
from shared.runner import model_hashes, shared_code_hash  # noqa: E402
from shared.workspace import is_reached  # noqa: E402
from scenarios.scenario_config import EXPECTED_REACH, LAYOUT, OBSTACLES, POINTS, ROLE, SURFACE  # noqa: E402

ALL_CONDITIONS = ("arm_only", "arm+yaw", "arm+waist")
TEAM_CONDITIONS = {"team1": ("arm_only", "arm+yaw"), "team2": ("arm+waist",), "both": ALL_CONDITIONS}
CONDITIONS = ALL_CONDITIONS                                 # set from --team in main()
SCENARIOS = {"S1": "free space", "S2": "table + shelf"}
from tools.waist_sweep import YAW_SWEEP_DEG  # noqa: E402  (shared with the fixed-waist baseline; smallest rotation first)
OBSTACLE_PART = {b["name"]: b["part"] for b in OBSTACLES}   # MoveIt collision object id -> "table" or "shelf"


# ============================================================ One result cell
def outcome(reached, q=None, err=math.inf, t=0.0, cause="", kin=None):
    o = {"reached": reached, "q": q or {}, "err": err, "time_s": t, "cause": cause}
    if reached and kin is not None:
        a = kin.analyze(q)
        o.update(torque=a["torque_ratio"], zmp=a["margin_pct"], com=a["com"].tolist(),
                 tip_kg=a["tip_payload_kg"], tq_kg=a["torque_payload_kg"])
    return o


def fail_cause(r: IkResult, self_col: bool, furniture: str) -> str:
    """furniture: "" (no contact), "table" or "shelf"."""
    if not r.joints:
        return "ik_fail"
    if r.position_error_m > TOLERANCE_M:
        return "position_error"
    if furniture:
        return f"{furniture}_collision"
    if self_col or r.self_collision:
        return "self_collision"
    if r.max_torque_ratio > 1.0:
        return "torque_limit"
    return "unknown"


# ============================================================ team mode (MoveIt)
class TeamBackend:
    """Team solve() + MoveIt PlanningScene (table + shelf) + collision cause separation."""
    mode = "team"

    def __init__(self, kin, reacher):
        self.kin, self.mc, self.solvers, self.k = kin, reacher.mc, reacher.solvers, 200000
        from moveit_msgs.srv import ApplyPlanningScene
        self._apply = self.mc.node.create_client(ApplyPlanningScene, "/apply_planning_scene")
        if not self._apply.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("service not available: /apply_planning_scene")

    # ---- Furniture (table + shelf), one collision object per box of OBSTACLES
    def set_furniture(self, present: bool):
        from geometry_msgs.msg import Pose
        from moveit_msgs.msg import CollisionObject, PlanningScene
        from moveit_msgs.srv import ApplyPlanningScene
        from shape_msgs.msg import SolidPrimitive
        objs = []
        for b in OBSTACLES:
            co = CollisionObject()
            co.id = b["name"]
            co.header.frame_id = "base_stand"
            if present:
                (x0, x1), (y0, y1), (z0, z1) = b["x_range"], b["y_range"], b["z_range"]
                box = SolidPrimitive()
                box.type = SolidPrimitive.BOX
                box.dimensions = [x1 - x0, y1 - y0, z1 - z0]
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2
                pose.orientation.w = 1.0
                co.primitives, co.primitive_poses = [box], [pose]
                co.operation = CollisionObject.ADD
            else:
                co.operation = CollisionObject.REMOVE
            objs.append(co)
        req = ApplyPlanningScene.Request()
        req.scene = PlanningScene()
        req.scene.is_diff = True
        req.scene.world.collision_objects = objs
        ans = self.mc._call(self._apply, req)
        if present and not ans.success:
            raise RuntimeError("could not add the furniture to the PlanningScene")
        time.sleep(0.5)                                 # wait for the scene update

    # ---- Collision cause: a contact pair involving a furniture box counts as a table or shelf collision
    def collisions(self, q):
        """Returns (self_collision, furniture) with furniture "" / "table" / "shelf"."""
        from moveit_msgs.srv import GetStateValidity
        req = GetStateValidity.Request()
        req.robot_state = self.mc._robot_state(q)
        req.group_name = ""
        ans = self.mc._call(self.mc._valid, req)
        parts = [OBSTACLE_PART.get(c.contact_body_1) or OBSTACLE_PART.get(c.contact_body_2) for c in ans.contacts]
        furniture = "table" if "table" in parts else ("shelf" if "shelf" in parts else "")
        other = any(p is None for p in parts)
        return (other or (not ans.valid and not ans.contacts)), furniture

    def _goal(self, p):
        self.k += 1
        return Goal(self.k, tuple(float(v) for v in p), GOAL_YAW)

    def solve(self, cond, p):
        if cond == "arm+yaw":
            return self._solve_yaw(p)
        team = "team1" if cond == "arm_only" else "team2"
        t0 = time.perf_counter()
        r = self.solvers[team].solve(self._goal(p))
        t = r.solve_time_s or (time.perf_counter() - t0)
        if is_reached(r) and r.joints:
            return outcome(True, dict(r.joints), r.position_error_m, t, "", self.kin)
        sc, fu = self.collisions(r.joints) if r.joints else (False, "")
        return outcome(False, dict(r.joints), r.position_error_m, t, fail_cause(r, sc, fu))

    def _solve_yaw(self, p):
        t0, last = time.perf_counter(), "ik_fail"
        for deg in YAW_SWEEP_DEG:
            th = math.radians(deg)
            sol = self.mc.compute_ik("arm_only", tuple(float(v) for v in p), GOAL_YAW,
                                     seed={"waist_J1": th, "waist_J2": 0.0})
            if sol is None:
                continue
            q = {j: sol[j] for j in ARM_JOINTS}
            q.update(waist_J1=th, waist_J2=0.0)
            err = math.dist(self.mc.fk_palm(q), p)
            sc, fu = self.collisions(q)
            r = IkResult(err, sc or bool(fu), max_torque_ratio(self.mc.model, q), 0.0, joints=q)
            if is_reached(r):
                return outcome(True, q, err, time.perf_counter() - t0, "", self.kin)
            last = fail_cause(r, sc, fu)
        return outcome(False, None, math.inf, time.perf_counter() - t0, last)

    def close(self):
        try:
            self.set_furniture(False)
        finally:
            self.mc.close()


# ============================================================ numpy mode (preview)
class NumpyBackend:
    mode = "numpy"

    def __init__(self, kin):
        from scenarios.scenario_geom import link_meshes
        self.kin, self.R, self.meshes, self.furniture = kin, E.NumpyReacher(kin), link_meshes(kin), False

    def set_furniture(self, present: bool):
        self.furniture = present

    def _hit(self, q) -> str:
        """"" if clear, else "table" or "shelf" (the overlapping part)."""
        if not self.furniture:
            return ""
        from scenarios.scenario_geom import obstacle_clearance
        d, _, _, part = obstacle_clearance(self.kin, self.meshes, q)
        return part if d < 0 else ""

    def _finish(self, q, err, t0):
        hit = self._hit(q)
        if hit:
            return outcome(False, q, err, time.perf_counter() - t0, f"{hit}_collision")
        return outcome(True, q, err, time.perf_counter() - t0, "", self.kin)

    def solve(self, cond, p):
        t0, p = time.perf_counter(), np.asarray(p, float)
        if cond == "arm+yaw":
            orig, last = self.kin.tip, "ik_fail"
            try:
                for deg in YAW_SWEEP_DEG:
                    th = math.radians(deg)
                    self.kin.tip = lambda q, th=th: orig({**q, "waist_J1": th})
                    q, err = self.R.reach("team1", p)
                    self.kin.tip = orig
                    if q is None:
                        continue
                    q = {**q, "waist_J1": th, "waist_J2": 0.0}
                    if max_torque_ratio(self.kin.m, q) > 1.0:
                        last = "torque_limit"
                        continue
                    hit = self._hit(q)
                    if hit:
                        last = f"{hit}_collision"
                        continue
                    return outcome(True, q, err, time.perf_counter() - t0, "", self.kin)
            finally:
                self.kin.tip = orig
            return outcome(False, None, math.inf, time.perf_counter() - t0, last)
        q, err = self.R.reach("team1" if cond == "arm_only" else "team2", p)
        if q is None:
            return outcome(False, None, math.inf, time.perf_counter() - t0, "ik_fail")
        return self._finish(q, err, t0)

    def close(self):
        pass


# ============================================================ Tables
def mean(v):
    return sum(v) / len(v) if v else None


def fmt(v, f="{:.1f}"):
    return "-" if v is None else f.format(v)


def summary(res, scen):
    """Per-condition metrics for one scenario. Cost metrics use only points reached by all measured conditions."""
    common = [k for k in POINTS if all(res[scen][c][k]["reached"] for c in CONDITIONS)]   # among the measured conditions
    out = {"common_points": common}
    for c in CONDITIONS:
        cells = res[scen][c]
        out[c] = {"success_pct": 100 * sum(cells[k]["reached"] for k in POINTS) / len(POINTS),
                  **{f"success_{lay}_pct": 100 * sum(cells[k]["reached"] for k in POINTS if LAYOUT[k] == lay)
                     / sum(1 for k in POINTS if LAYOUT[k] == lay) for lay in ("A", "B")},
                  "time_ms": mean([1000 * cells[k]["time_s"] for k in common]),
                  "torque_pct": mean([100 * cells[k]["torque"] for k in common]),
                  "zmp_pct": mean([cells[k]["zmp"] for k in common])}
    return out


def cell(o):
    if not o["reached"]:
        return f"✗ {o['cause']}"
    w = ""
    if abs(o["q"].get("waist_J1", 0)) > 1e-6 or abs(o["q"].get("waist_J2", 0)) > 1e-6:
        w = f" · waist {math.degrees(o['q'].get('waist_J1', 0)):.0f}°/{math.degrees(o['q'].get('waist_J2', 0)):.0f}°"
    return f"✓ {1000 * o['time_s']:.1f} ms · τ {100 * o['torque']:.0f}% · ZMP {o['zmp']:.0f}%{w}"


def main() -> int:
    ap = argparse.ArgumentParser(description="Scenario S1, S2 measurement")
    ap.add_argument("--mode", choices=["auto", "team", "numpy"], default="auto")
    ap.add_argument("--run-name", default=None)
    ap.add_argument("--team", choices=["team1", "team2", "both"], default="both",
                    help="team1: arm_only + arm+yaw / team2: arm+waist / both: all three conditions")
    ap.add_argument("--seed", type=int, default=E.SEED, help="seed of this run (repetitions)")
    args = ap.parse_args()
    E.RUN_SEED = args.seed
    np.random.seed(args.seed % (2 ** 32))
    global CONDITIONS
    CONDITIONS = TEAM_CONDITIONS[args.team]
    teams = ("team1", "team2") if args.team == "both" else (args.team,)

    kin = E.Kin(E.load_model())
    reacher = E.make_reacher(args.mode, kin, teams)
    backend = TeamBackend(kin, reacher) if reacher.mode == "team" else NumpyBackend(kin)
    t_start = time.perf_counter()
    res: Dict[str, Dict[str, Dict[str, dict]]] = {}
    try:
        for scen in SCENARIOS:
            backend.set_furniture(scen == "S2")
            res[scen] = {c: {} for c in CONDITIONS}
            for k, p in POINTS.items():
                for c in CONDITIONS:
                    res[scen][c][k] = backend.solve(c, p)
                print(f"[{scen}] {k} " + "  ".join(f"{c}:{'O' if res[scen][c][k]['reached'] else '-'}"
                                                   for c in CONDITIONS), flush=True)
    finally:
        backend.close()

    lines: List[str] = []
    out = lambda s="": lines.append(s)
    out(f"# Scenario S1/S2 results (mode: {backend.mode}, conditions: {', '.join(CONDITIONS)})")
    out()
    if backend.mode == "numpy":
        out("> numpy preview: no self-collision check, furniture collision approximated with collision meshes, time is Python IK time. Do not report.")
        out()
    sums = {s: summary(res, s) for s in SCENARIOS}
    out(f"## Table A. Common metrics (success rate over all {len(POINTS)} points; the rest averaged over points reached by all {len(CONDITIONS)} measured conditions)")
    out()
    head = " | ".join(f"{s} {c}" for s in SCENARIOS for c in CONDITIONS)
    out(f"| Metric | {head} |")
    out("|---|" + "---|" * (len(SCENARIOS) * len(CONDITIONS)))
    rows = [("Task success rate [%] ↑", "success_pct", "{:.0f}"), ("Computation cost [ms] ↓", "time_ms", "{:.1f}"),
            ("Torque cost [%] ↓", "torque_pct", "{:.0f}"), ("ZMP stability margin [%] ↑", "zmp_pct", "{:.0f}")]
    for label, key, f in rows:
        out(f"| {label} | " + " | ".join(fmt(sums[s][c][key], f) for s in SCENARIOS for c in CONDITIONS) + " |")
        if key == "success_pct":
            for lay in ("A", "B"):
                out(f"| &nbsp;&nbsp;layout {lay} success [%] | " + " | ".join(fmt(sums[s][c][f"success_{lay}_pct"], f) for s in SCENARIOS for c in CONDITIONS) + " |")
    out()
    for s in SCENARIOS:
        out(f"- {s} points used for cost averages (reached by all measured conditions): {', '.join(sums[s]['common_points']) or 'none'}")
    if args.team != "both":
        out("- Single-team result. Do the fair comparison (points common to all three conditions) in the combined run (--team both).")
    out()
    for s, name in SCENARIOS.items():
        out(f"## Table B-{s}. Per-point results ({name})")
        out()
        out("| Point | Layout | Position [m] | On | Expected | " + " | ".join(CONDITIONS) + " |")
        out("|---|---|---|---|---|" + "---|" * len(CONDITIONS))
        for k, p in POINTS.items():
            out(f"| {k} | {LAYOUT[k]} ({ROLE[k]}) | {p[0]:.2f}, {p[1]:+.2f}, {p[2]:.2f} | {SURFACE[k]} | {EXPECTED_REACH[k]} | "
                + " | ".join(cell(res[s][c][k]) for c in CONDITIONS) + " |")
        out()
    out("- ✓ cell: computation time · max torque ratio · ZMP stability margin · (if the waist is used) waist yaw/pitch angles")
    out("- ✗ cell: failure cause (ik_fail, position_error, self_collision, table_collision, shelf_collision, torque_limit)")
    out("- Expected: arm = the arm alone reaches it; waist_yaw = turning the waist is enough; waist_pitch = bending is needed")
    print("\n".join(lines))

    name = args.run_name or f"scenarios_{args.team}_{backend.mode}_{datetime.now():%Y%m%d_%H%M%S}"
    out_dir = RESULTS_DIR / name
    if out_dir.exists():
        raise FileExistsError(f"result folder already exists (old results are protected): {out_dir}")
    out_dir.mkdir(parents=True)
    (out_dir / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    with (out_dir / "points.csv").open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["scenario", "condition", "point", "x", "y", "z", "reached", "cause", "time_s", "position_error_m",
                    "max_torque_ratio", "zmp_margin_pct", "tip_payload_kg", "torque_payload_kg", "waist_J1", "waist_J2"]
                   + [f"q_{j}" for j in ARM_JOINTS])
        for s in SCENARIOS:
            for c in CONDITIONS:
                for k, p in POINTS.items():
                    o = res[s][c][k]
                    w.writerow([s, c, k, *p, int(o["reached"]), o["cause"], o["time_s"], o["err"],
                                o.get("torque"), o.get("zmp"), o.get("tip_kg"), o.get("tq_kg"),
                                o["q"].get("waist_J1"), o["q"].get("waist_J2")] + [o["q"].get(j) for j in ARM_JOINTS])
    not_ok = []
    if backend.mode != "team":
        not_ok.append(f"mode is {backend.mode}, not team")
    if args.team != "both":
        not_ok.append("only one team measured; the fair comparison needs --team both")
    n_cells = sum(len(res[s][c]) for s in res for c in res[s])
    if n_cells != len(SCENARIOS) * len(CONDITIONS) * len(POINTS):
        not_ok.append(f"{n_cells} of {len(SCENARIOS) * len(CONDITIONS) * len(POINTS)} cells measured")
    meta = {"mode": backend.mode, "report_ok": not not_ok, "not_reportable_reasons": not_ok, "team": args.team, "run_seed": args.seed, "conditions": CONDITIONS,
            "yaw_sweep_deg": YAW_SWEEP_DEG, "points": POINTS, "layout": LAYOUT, "obstacles": OBSTACLES, "summary": sums,
            "contract_hash": contract_hash(), "shared_code_hash": shared_code_hash(), "model_hashes": model_hashes(),
            "elapsed_s": round(time.perf_counter() - t_start, 1),
            "finished": datetime.now().isoformat(timespec="seconds")}
    (out_dir / "meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
    print(f"\nsaved: {out_dir}  ({meta['elapsed_s']} s)")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (FileExistsError, RuntimeError) as e:
        print("[run_scenarios] run failed:", e)
        sys.exit(1)
