"""
run_s3.py — Scenario S3 (pick and place): one task per target, ZMP and torque over time, one plot per task

S3 extends S2: the hand first reaches the target (as in S2), grasps the 0.5 kg box there, and carries it away
(scenario_config.TASKS, task_path). The furniture (table + shelf) is present the whole time.

How a motion is built (same for every condition, so the comparison stays fair)
    1. Grasp posture at the target: the same solver as S1/S2 (team solve(), or the arm+yaw sweep), furniture present
    2. Way out: the wrist path of task_path() sampled every 1 cm; each sample is solved by IK warm-started from the
       previous sample (MoveIt /compute_ik with the condition's group in team mode, a local numpy IK in numpy mode),
       so the joints move continuously. arm+yaw keeps the waist yaw it found at the target, pitch 0
    3. Way in (reach): the same chain continued from the end spot to a ready posture in front of the robot, then
       reversed, so the hand reaches the target by the route it leaves by (if the way out breaks, the reach is not
       built and the line starts at the grasp)
    4. Timing: each phase follows a minimum-jerk profile whose peak joint speed is VELOCITY_SCALING x the URDF limit;
       the motion is resampled every TRAJ_SAMPLE_DT_S
    5. At every sample: collision with the furniture (and self-collision in team mode), joint jump, torque ratio
       (with the 0.5 kg box at the palm once grasped) and the dynamic ZMP (cart-table model: zmp = com_xy - com_z a_xy / g)
    A condition that fails stops there: its line ends at the failure time and the failing phase and cause are recorded.

Phases: reach (ready posture -> target) -> grasp (0.5 s hold) -> lift -> transfer -> place

Outputs (results/s3_<team>_<mode>_<time>/)
    tables.md        Table D per task (phase x condition: success, duration, max torque ratio, min ZMP margin)
    timeseries.csv   t, phase, torque ratio, ZMP margin (dynamic and static), waist angles, per task and condition
    phases.csv       one row per task x condition x phase
    figures/s3_<task>.png   ZMP margin (top) and torque ratio (bottom) over time, one line per condition, phases shaded
    figures/s3_all_tasks.png   the four tasks side by side
    meta.json        settings, report_ok, hashes

Modes: team (move_group + team solve(), reportable) or numpy (preview without ROS, no self-collision check; do not report)

Usage (from the team_code folder):
    python3 scenarios/run_s3.py --mode numpy
    python3 scenarios/run_s3.py --team both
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
from shared.contract import ARM_JOINTS, GOAL_YAW, RESULTS_DIR, TOLERANCE_M, WAIST_JOINTS, contract_hash  # noqa: E402
from shared.dynamics import G_VEC  # noqa: E402
from shared.runner import model_hashes, shared_code_hash  # noqa: E402
from scenarios import run_scenarios as RS  # noqa: E402
from scenarios.scenario_config import (LAYOUT, OBJECT, POINTS, TASKS, TRAJ_SAMPLE_DT_S, VELOCITY_SCALING,  # noqa: E402
                                      task_path, task_phases)

PHASES = ("reach", "grasp", "lift", "transfer", "place")
READY = (0.20, 0.0, 0.95)            # ready posture of the wrist: on the center line in front of the base, clear of the furniture
STEP_M = 0.01                        # path sampling
GRASP_HOLD_S = 0.5
JUMP_RAD = 0.5                       # a joint moving more than this between two 1 cm samples = IK branch jump
SMOOTH_SAMPLES = 9                   # 90 ms moving average of the positions before the acceleration is taken
COLORS = {"arm_only": "#1D9E75", "arm+yaw": "#534AB7", "arm+waist": "#D85A30"}
PHASE_SHADE = {"reach": "#F1EFE8", "grasp": "#FAEEDA", "lift": "#E6F1FB", "transfer": "#E1F5EE", "place": "#FBEAF0"}


# ============================================================ geometry helpers
def sample_path(wp, step=STEP_M):
    """Cartesian samples along the waypoints; returns [(point, segment index)]."""
    out = [(np.asarray(wp[0], float), 0)]
    for s in range(len(wp) - 1):
        a, b = np.asarray(wp[s], float), np.asarray(wp[s + 1], float)
        n = max(1, int(math.ceil(np.linalg.norm(b - a) / step)))
        out += [(a + (b - a) * k / n, s) for k in range(1, n + 1)]
    return out


def joint_group(cond):
    return list(ARM_JOINTS) if cond in ("arm_only", "arm+yaw") else list(WAIST_JOINTS) + list(ARM_JOINTS)


def local_ik(kin, q0, joints, target, iters=150):
    """Damped least squares from q0 (numpy mode): small step, warm start, joint limits."""
    q = dict(q0)
    w = np.array([1.0 / E.NP_WAIST_WEIGHT if j in WAIST_JOINTS else 1.0 for j in joints])
    for _ in range(iters):
        (_, pt), axes = kin.tip(q)
        e = np.asarray(target) - pt
        if np.linalg.norm(e) < 1e-4:
            break
        J = np.column_stack([np.cross(axes[j][0], pt - axes[j][1]) for j in joints])
        dq = w * (J.T @ np.linalg.solve((J * w) @ J.T + 0.02 ** 2 * np.eye(3), e))
        nrm = np.linalg.norm(dq)
        if nrm > 0.1:
            dq *= 0.1 / nrm
        for i, j in enumerate(joints):
            lo, hi = kin.m.limits[j]
            q[j] = float(np.clip(q[j] + dq[i], lo, hi))
    return q, float(np.linalg.norm(np.asarray(target) - kin.tip(q)[0][1]))


def com_and_grasp(kin, q):
    """Robot CoM (without the box) and the palm point where the box is held."""
    T, _ = kin.fk(q)
    c = sum(kin.m.mass[l] * (t + R @ kin.m.com[l]) for l, (R, t) in T.items()) / kin.M
    Rt, tt = T["right_hand_base"]
    return c, tt + Rt @ E.GRASP_OFFSET


def smooth(x, w=SMOOTH_SAMPLES):
    """Centered moving average along time (rows), edges padded: removes the 1 mm IK jitter before differentiating."""
    if len(x) < w:
        return x
    pad = np.pad(x, ((w // 2, w // 2), (0, 0)), mode="edge")
    k = np.ones(w) / w
    return np.column_stack([np.convolve(pad[:, i], k, mode="valid") for i in range(x.shape[1])])


def torque_ratio(kin, q, payload_kg):
    """max_j |tau_j| / effort_j with the box (point mass) at the palm."""
    tau = kin.m.static_torque(q)
    if payload_kg:
        (R, t), axes = kin.tip(q)
        g = t + R @ E.GRASP_OFFSET
        for j, (a, o) in axes.items():
            if j in tau and kin.m.params[j][2] == "revolute":
                tau[j] += float(a @ np.cross(g - o, payload_kg * G_VEC))
    return max((abs(v) / kin.m.effort[j] for j, v in tau.items() if kin.m.effort.get(j, 0) > 0), default=0.0)


def velocity_limits(kin):
    v = {}
    for jt in kin.m.root.findall("joint"):
        lim = jt.find("limit")
        if lim is not None and lim.get("velocity"):
            v[jt.get("name")] = float(lim.get("velocity"))
    return v


# ============================================================ solvers for the path
class PathSolver:
    def __init__(self, backend, kin):
        self.b, self.kin, self.team = backend, kin, backend.mode == "team"

    def step(self, cond, q_prev, p):
        """IK warm-started from q_prev. Returns (q, cause or "")."""
        if self.team:
            group = "arm_torso" if cond == "arm+waist" else "arm_only"
            sol = self.b.mc.compute_ik(group, tuple(float(v) for v in p), GOAL_YAW, seed=q_prev)
            if sol is None:
                return None, "ik_fail"
            q = dict(q_prev)
            q.update({j: v for j, v in sol.items() if j in q_prev or j in ARM_JOINTS or j in WAIST_JOINTS})
            if cond != "arm+waist":
                q.update({j: q_prev.get(j, 0.0) for j in WAIST_JOINTS})
            err = math.dist(self.b.mc.fk_palm(q), p)
        else:
            q, err = local_ik(self.kin, q_prev, joint_group(cond), p)
        if err > TOLERANCE_M:
            return None, "position_error"
        if max(abs(q.get(j, 0.0) - q_prev.get(j, 0.0)) for j in joint_group(cond)) > JUMP_RAD:
            return None, "ik_jump"
        return q, ""

    def check(self, q):
        """"" if the posture is clear, else the collision cause."""
        if self.team:
            sc, fu = self.b.collisions(q)
            return f"{fu}_collision" if fu else ("self_collision" if sc else "")
        hit = self.b._hit(q)
        return f"{hit}_collision" if hit else ""


# ============================================================ one task x one condition
def follow(solver, cond, q, pts, labels):
    """Continuation along Cartesian samples. Returns (postures with labels, failure (label, cause) or None)."""
    out = []
    for p, lab in zip(pts, labels):
        q, cause = solver.step(cond, q, p)
        if q is None:
            return out, (lab, cause)
        c = solver.check(q)
        if c:
            return out, (lab, c)
        out.append((q, lab))
    return out, None


def run_one(kin, solver, backend, cond, task, vmax):
    """Build the motion of one task for one condition. Returns ({phase: [postures]}, failure (phase, cause) or None).
    One continuation chain from the grasp posture: target -> (lift, transfer, place) -> end spot -> ready posture.
    The way out is its first part; the way in (reach) is the whole chain reversed, so the hand reaches the target by the
    same route it leaves by."""
    t = TASKS[task]
    segs = {k: [] for k in PHASES}
    g = backend.solve(cond, np.asarray(POINTS[t["from"]], float))      # posture at the target: same solver as S2
    if not g["reached"]:
        return segs, ("reach", g["cause"] or "ik_fail")
    q_g = dict(kin.m.full(g["q"]))
    smp = sample_path(task_path(task))[1:]
    out, fail = follow(solver, cond, q_g, [p for p, _ in smp], [task_phases(task)[s] for _, s in smp])
    if fail is None:
        end = task_path(task)[-1]
        back_pts = [p for p, _ in sample_path([end, READY])[1:]]
        ready_leg, f2 = follow(solver, cond, out[-1][0], back_pts, ["reach"] * len(back_pts))
        if f2:
            return segs, ("reach", f2[1])                         # the hand cannot come in by this route
        chain = [q_g] + [q for q, _ in out] + [q for q, _ in ready_leg]
        segs["reach"] = chain[::-1]
    segs["grasp"] = [q_g, q_g]
    prev = q_g
    for q, lab in out:
        if not segs[lab]:
            segs[lab].append(prev)
        segs[lab].append(q)
        prev = q
    return segs, fail


def time_series(kin, segs, vmax, payload):
    """Minimum-jerk timing per phase, resampled every TRAJ_SAMPLE_DT_S; torque and dynamic ZMP at every sample."""
    ts, t0 = [], 0.0
    for ph in PHASES:
        qs = segs[ph]
        if len(qs) < 2:
            continue
        J = list(qs[0].keys())
        Q = np.array([[q[j] for j in J] for q in qs])
        if ph == "grasp":
            T = GRASP_HOLD_S
            tk = np.array([0.0, T])
        else:
            d = np.abs(np.diff(Q, axis=0))
            L = d.sum(0)
            v = np.array([VELOCITY_SCALING * vmax.get(j, 1.0) for j in J])
            T = max(0.3, float(np.max(1.875 * L / v)))
            s = np.r_[0, np.cumsum(np.linalg.norm(d, axis=1))]
            s = s / s[-1] if s[-1] > 0 else np.linspace(0, 1, len(s))
            tau_grid = np.linspace(0, 1, 2001)
            mj = 10 * tau_grid ** 3 - 15 * tau_grid ** 4 + 6 * tau_grid ** 5
            tk = np.interp(s, mj, tau_grid) * T
        tt = np.arange(0.0, T + 1e-9, TRAJ_SAMPLE_DT_S)
        Qt = np.column_stack([np.interp(tt, tk, Q[:, i]) for i in range(len(J))])
        hold = payload if ph in ("lift", "transfer", "place") else 0.0
        for k, row in enumerate(Qt):
            if k == 0 and ts:                                  # same instant as the end of the previous phase
                continue
            ts.append({"t": t0 + tt[k], "phase": ph, "q": dict(zip(J, row)), "payload": hold})
        t0 += T
    if not ts:
        return []
    cg = [com_and_grasp(kin, s["q"]) for s in ts]
    com, grasp = np.array([c for c, _ in cg]), np.array([g for _, g in cg])
    dt = TRAJ_SAMPLE_DT_S

    def accel(x):
        xs = smooth(x)
        return np.gradient(np.gradient(xs, dt, axis=0), dt, axis=0) if len(xs) > 2 else np.zeros_like(xs)
    a_c, a_g = accel(com), accel(grasp)
    g = abs(G_VEC[2])
    for i, s in enumerate(ts):
        m = s["payload"]
        # cart-table ZMP of robot + box: each body contributes its own position and acceleration (no jump at the grasp)
        num = kin.M * (com[i, :2] - com[i, 2] * a_c[i, :2] / g) + m * (grasp[i, :2] - grasp[i, 2] * a_g[i, :2] / g)
        zmp = num / (kin.M + m)
        stat = (kin.M * com[i, :2] + m * grasp[i, :2]) / (kin.M + m)
        s["zmp_pct"] = 100 * kin.margin(zmp) / kin.margin_ref
        s["zmp_static_pct"] = 100 * kin.margin(stat) / kin.margin_ref
        s["torque"] = torque_ratio(kin, s["q"], m)
    return ts


# ============================================================ plots
def plot_task(ax_z, ax_t, task, series, fails):
    ref = next((c for c in ("arm+waist", "arm+yaw", "arm_only") if series.get(c) and not fails.get(c)), None) \
        or max(series, key=lambda c: len(series[c]), default=None)
    ref = ref if ref and series.get(ref) else None
    if ref:
        cur, start = None, 0.0
        for s in series[ref] + [None]:
            ph = s["phase"] if s else None
            if ph != cur:
                if cur is not None:
                    for ax in (ax_z, ax_t):
                        ax.axvspan(start, prev_t, color=PHASE_SHADE[cur], alpha=0.8, lw=0)
                    ax_z.text((start + prev_t) / 2, 101, cur, ha="center", va="bottom", fontsize=7.5, color="#5F5E5A")
                cur, start = ph, (s["t"] if s else 0)
            if s:
                prev_t = s["t"]
    g0 = next((s["t"] for s in series[ref] if s["phase"] == "grasp"), 0.0) if ref else 0.0
    for c, ser in series.items():
        if ser and ser[0]["phase"] != "reach" and g0:          # no way in was built: align its grasp with the others
            ser = [{**s, "t": s["t"] + g0} for s in ser]
        if not ser:
            ax_z.plot([], [], color=COLORS[c], label=f"{c}: fails at {fails[c][0]} ({fails[c][1]})")
            continue
        t = [s["t"] for s in ser]
        lab = (c + ": complete") if not fails.get(c) else f"{c}: stops at {fails[c][0]} ({fails[c][1]})"
        ls = "--" if c == "arm+yaw" else "-"                   # dashed so it stays visible where it equals arm_only
        ax_z.plot(t, [s["zmp_pct"] for s in ser], color=COLORS[c], lw=1.4, ls=ls, label=lab)
        ax_t.plot(t, [100 * s["torque"] for s in ser], color=COLORS[c], lw=1.4, ls=ls)
        if fails.get(c):
            ax_z.plot(t[-1], ser[-1]["zmp_pct"], "x", color=COLORS[c], ms=8, mew=2)
            ax_t.plot(t[-1], 100 * ser[-1]["torque"], "x", color=COLORS[c], ms=8, mew=2)
    ax_z.set_ylim(0, 110)
    ax_z.set_ylabel("ZMP margin [%]")
    ax_t.set_ylabel("max torque ratio [%]")
    ax_t.set_xlabel("time [s]")
    top = max([100 * s["torque"] for ser in series.values() for s in ser] or [10])
    ax_t.set_ylim(0, top * 1.15)
    t = TASKS[task]
    ax_z.set_title(f"{task}: {t['from']} → {t['to']} spot", fontsize=11)
    ax_z.legend(fontsize=7.5, loc="lower left")
    for ax in (ax_z, ax_t):
        ax.grid(alpha=0.25)


def make_plots(out_dir, results, mode):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("[s3] matplotlib not installed: no plots (sudo apt install python3-matplotlib)")
        return
    fd = out_dir / "figures"
    fd.mkdir(exist_ok=True)
    note = "numpy preview (no self-collision check) — do not report" if mode != "team" else "team solve() + MoveIt IK"
    for task, (series, fails) in results.items():
        fig, (az, at) = plt.subplots(2, 1, figsize=(8, 6.2), sharex=True)
        plot_task(az, at, task, series, fails)
        fig.text(0.99, 0.005, note, ha="right", fontsize=7, color="#888")
        fig.tight_layout()
        fig.savefig(fd / f"s3_{task}.png", dpi=170)
        plt.close(fig)
    fig, axs = plt.subplots(2, len(results), figsize=(5.2 * len(results), 6.6))
    for i, (task, (series, fails)) in enumerate(results.items()):
        plot_task(axs[0, i], axs[1, i], task, series, fails)
    fig.text(0.99, 0.005, note, ha="right", fontsize=8, color="#888")
    fig.tight_layout()
    fig.savefig(fd / "s3_all_tasks.png", dpi=150)
    plt.close(fig)


# ============================================================ main
def main() -> int:
    ap = argparse.ArgumentParser(description="Scenario S3 (pick and place) measurement")
    ap.add_argument("--mode", choices=["auto", "team", "numpy"], default="auto")
    ap.add_argument("--run-name", default=None)
    ap.add_argument("--team", choices=["team1", "team2", "both"], default="both")
    ap.add_argument("--seed", type=int, default=E.SEED)
    args = ap.parse_args()
    E.RUN_SEED = args.seed
    np.random.seed(args.seed % (2 ** 32))
    conds = RS.TEAM_CONDITIONS[args.team]
    teams = ("team1", "team2") if args.team == "both" else (args.team,)
    kin = E.Kin(E.load_model())
    reacher = E.make_reacher(args.mode, kin, teams)
    backend = RS.TeamBackend(kin, reacher) if reacher.mode == "team" else RS.NumpyBackend(kin)
    solver, vmax, payload = PathSolver(backend, kin), velocity_limits(kin), float(OBJECT["mass_kg"])
    t_start = time.perf_counter()
    results, rows = {}, []
    try:
        backend.set_furniture(True)
        for task in TASKS:
            series, fails = {}, {}
            for c in conds:
                segs, fail = run_one(kin, solver, backend, c, task, vmax)
                ts = time_series(kin, segs, vmax, payload)
                series[c], fails[c] = ts, fail
                print(f"[S3] {task} {c}: " + ("complete" if not fail else f"fails at {fail[0]} ({fail[1]})")
                      + (f", {ts[-1]['t']:.2f} s" if ts else ""), flush=True)
            results[task] = (series, fails)
    finally:
        backend.close()

    out_dir = RESULTS_DIR / (args.run_name or f"s3_{args.team}_{backend.mode}_{datetime.now():%Y%m%d_%H%M%S}")
    if out_dir.exists():
        raise FileExistsError(f"result folder already exists (old results are protected): {out_dir}")
    out_dir.mkdir(parents=True)
    lines = [f"# Scenario S3 results (mode: {backend.mode}, conditions: {', '.join(conds)})", ""]
    if backend.mode != "team":
        lines += ["> numpy preview: no self-collision check, furniture collision approximated with collision meshes. Do not report.", ""]
    phase_rows = []
    for task, (series, fails) in results.items():
        t = TASKS[task]
        lines += [f"## Table D-{task}. {t['from']} → {t['to']} spot: {t['motion']}", "",
                  "| Phase | " + " | ".join(conds) + " |", "|---|" + "---|" * len(conds)]
        for ph in PHASES:
            cells = []
            for c in conds:
                ser = [s for s in series[c] if s["phase"] == ph]
                f = fails[c]
                failed_here = f and f[0] == ph
                done = PHASES.index(ph) < PHASES.index(f[0]) if f else True
                if ser and (done or failed_here):
                    dur = ser[-1]["t"] - ser[0]["t"]
                    mt, mz = max(s["torque"] for s in ser), min(s["zmp_pct"] for s in ser)
                    cells.append(("✗ " + f[1] + " · " if failed_here else "✓ ") + f"{dur:.2f} s · τ {100 * mt:.0f}% · ZMP {mz:.0f}%")
                    phase_rows.append([task, c, ph, int(not failed_here), round(dur, 3), mt, mz, f[1] if failed_here else ""])
                else:
                    cells.append(f"✗ {f[1]}" if failed_here else "–")
                    phase_rows.append([task, c, ph, 0, "", "", "", f[1] if failed_here else "not reached"])
            lines.append(f"| {ph} | " + " | ".join(cells) + " |")
        tot = []
        for c in conds:
            ser, f = series[c], fails[c]
            if not ser:
                tot.append(f"✗ {f[1]}")
                continue
            tot.append(("✓ all phases" if not f else f"✗ at {f[0]}") + f" · {ser[-1]['t']:.2f} s · τ max {100 * max(s['torque'] for s in ser):.0f}%"
                       f" · ZMP min {min(s['zmp_pct'] for s in ser):.0f}%")
        lines += [f"| **Total** | " + " | ".join(tot) + " |", "", f"![{task}](figures/s3_{task}.png)", ""]
    lines += ["- Cell: duration · max torque ratio (with the 0.5 kg box after the grasp) · min dynamic ZMP margin in that phase",
              "- ✗: failure cause (ik_fail, position_error, ik_jump, self_collision, table_collision, shelf_collision, torque_limit); the motion stops there",
              f"- Timing: minimum-jerk per phase, peak joint speed = {VELOCITY_SCALING} × URDF velocity limit; grasp = {GRASP_HOLD_S} s hold"]
    (out_dir / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    with (out_dir / "phases.csv").open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["task", "condition", "phase", "success", "duration_s", "max_torque_ratio", "min_zmp_margin_pct", "cause"])
        w.writerows(phase_rows)
    with (out_dir / "timeseries.csv").open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["task", "condition", "t_s", "phase", "payload_kg", "max_torque_ratio", "zmp_margin_pct",
                    "zmp_static_margin_pct", "waist_J1", "waist_J2"])
        for task, (series, _) in results.items():
            for c, ser in series.items():
                for s in ser:
                    w.writerow([task, c, round(s["t"], 4), s["phase"], s["payload"], round(s["torque"], 5),
                                round(s["zmp_pct"], 3), round(s["zmp_static_pct"], 3),
                                round(s["q"].get("waist_J1", 0.0), 5), round(s["q"].get("waist_J2", 0.0), 5)])
    make_plots(out_dir, results, backend.mode)
    not_ok = []
    if backend.mode != "team":
        not_ok.append(f"mode is {backend.mode}, not team")
    if args.team != "both":
        not_ok.append("only one team measured; the comparison needs --team both")
    meta = {"mode": backend.mode, "report_ok": not not_ok, "not_reportable_reasons": not_ok, "team": args.team,
            "run_seed": args.seed, "conditions": conds, "tasks": TASKS,
            "fails": {task: {c: f for c, f in fails.items()} for task, (_, fails) in results.items()},
            "settings": {"step_m": STEP_M, "velocity_scaling": VELOCITY_SCALING, "dt_s": TRAJ_SAMPLE_DT_S,
                         "grasp_hold_s": GRASP_HOLD_S, "payload_kg": payload, "ready": READY, "jump_rad": JUMP_RAD},
            "contract_hash": contract_hash(), "shared_code_hash": shared_code_hash(), "model_hashes": model_hashes(),
            "elapsed_s": round(time.perf_counter() - t_start, 1), "finished": datetime.now().isoformat(timespec="seconds")}
    (out_dir / "meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
    print("\n".join(lines))
    print(f"\nsaved: {out_dir}  ({meta['elapsed_s']} s)")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (FileExistsError, RuntimeError) as e:
        print("[run_s3] run failed:", e)
        sys.exit(1)
