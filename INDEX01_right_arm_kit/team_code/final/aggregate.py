"""
aggregate.py — Builds FINAL_RESULTS.md, tables/*.csv and figures/*.png from one final run folder.

Every value over repeated runs is reported as mean ± sample standard deviation over the seeds (n = number of seeds).

One team or two: a run of both teams (run_final_all.sh, run_e1_experiments.sh --team both) is checked with
shared/evaluate.compare_teams and reported side by side with the gains. A run of ONE team (run_e1_experiments.sh
--team team1|team2) is checked on its own (team, row count, shared_code_hash, settings, goals = contract grid) and
summarised for that team only; values that need both teams (gains, "solved together" rows) are left out.

Checks run FIRST: a seed whose team comparison is refused (shared/evaluate.compare_teams: contract, shared code, model
files, goal indices AND coordinates, row count) is excluded from every section; the report is marked NOT REPORTABLE when
anything is excluded or the run is a preview, used LIMIT, fewer seeds, numpy/mock solvers, or incomplete evaluate2 /
scenario runs. Exit code 1 on a refused comparison, or on a real run that is not reportable.

Usage (from team_code/):
    python3 final/aggregate.py final_20261207_210000
"""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

TEAM_CODE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TEAM_CODE))

from shared.contract import GRID_STEP_M, RESULTS_DIR, TOLERANCE_M, X_RANGE, Y_RANGE, Z_RANGE  # noqa: E402
from shared.evaluate import _goal_keys, check_reportable, compare_teams, load_team_result, summarize  # noqa: E402
from shared.workspace import make_goal_grid  # noqa: E402
from final.final_config import FIXED_PITCH_DEG, GRID_FINE_M, INTEGRATOR_PC, TOLERANCES_M  # noqa: E402

TEAMS = ("team1", "team2")
LABEL = {"team1": "arm_only (team1)", "team2": "arm+waist (team2)"}


# ============================================================ helpers
def fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def ms(vals, fmt="{:.3f}", scale=1.0):
    """mean ± std (sample) of finite values; '∞' if all infinite; '-' if empty."""
    v = [fnum(x) * scale for x in vals if x is not None and not (isinstance(x, float) and math.isnan(x))]
    v = [x for x in v if not math.isnan(x)]
    if not v:
        return "-"
    fin = [x for x in v if math.isfinite(x)]
    if not fin:
        return "∞"
    m = float(np.mean(fin))
    s = float(np.std(fin, ddof=1)) if len(fin) > 1 else 0.0
    txt = f"{fmt.format(m)} ± {fmt.format(s)}"
    if len(fin) < len(v):
        txt += f" (∞ in {len(v) - len(fin)}/{len(v)})"
    return txt


def read_csv(p):
    with Path(p).open(newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def read_json(p):
    p = Path(p)
    return json.loads(p.read_text(encoding="utf-8")) if p.exists() else None


def volume(rows, tol, step):
    n = sum(1 for r in rows if fnum(r["position_error_m"]) <= tol and not int(r["self_collision"])
            and fnum(r["max_torque_ratio"]) <= 1.0)
    return n * step ** 3, n


def table(lines, head, rows):
    lines.append("| " + " | ".join(head) + " |")
    lines.append("|" + "---|" * len(head))
    for r in rows:
        lines.append("| " + " | ".join(str(c) for c in r) + " |")
    lines.append("")


def save_csv(path, head, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)


def check_single(folder, team, step):
    """Checks ONE team's evaluate1 run on its own (when only one team was run). Raises ValueError when the run cannot
    be used: wrong team, rows missing (stopped midway), no shared_code_hash, grid/tolerance not the contract's, or goals
    (index AND coordinates) not equal to the contract grid in order. Returns the same keys as compare_teams, minus gains."""
    m, rows = load_team_result(Path(folder))
    if m.get("team") != team:
        raise ValueError(f"folder holds {m.get('team')}, expected {team}")
    if m.get("n_goals") != len(rows):
        raise ValueError(f"results.csv has {len(rows)} rows, meta.json says {m.get('n_goals')} (run stopped midway?)")
    if not m.get("shared_code_hash"):
        raise ValueError("shared_code_hash missing (result from an old runner)")
    if abs(fnum(m.get("grid_step_m")) - step) > 1e-12 or abs(fnum(m.get("tolerance_m")) - TOLERANCE_M) > 1e-12:
        raise ValueError(f"grid {m.get('grid_step_m')} / tolerance {m.get('tolerance_m')} differ from {step} / {TOLERANCE_M}")
    want = [(g.index, *(round(float(v), 9) for v in g.position)) for g in make_goal_grid(step)][:len(rows)]
    got = _goal_keys(rows)
    if got != want:
        diff = next(((a, b) for a, b in zip(got, want) if a != b), None)
        raise ValueError(f"goals differ from the contract grid (index and coordinates); first difference: {diff}")
    sm = summarize(rows, step)
    warnings = []
    try:
        check_reportable(sm)
    except ValueError as e:
        warnings.append(f"{team}: {e}")
    return {team: sm, "is_mock": bool(m.get("is_mock")), "n_goals": len(rows), "warnings": warnings}


# ============================================================ main
def main(final_rel: str) -> int:
    root = RESULTS_DIR / final_rel
    info = read_json(root / "run_info.json") or {}
    seeds = [int(s) for s in info.get("seeds", [])] or sorted(
        int(p.name.split("_")[1]) for p in (root / "e1").glob("seed_*"))
    preview = bool(info.get("preview"))
    L, figs = [], []
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        plt = None
    (root / "figures").mkdir(exist_ok=True)

    # one team or both. Only run_e1_experiments.sh --team team1|team2 declares a one-team run (run_info.json "teams").
    # The final run and any run without that field always need BOTH teams, so a missing team2 folder is a refused
    # comparison, never a silent one-team summary.
    declared = [t for t in TEAMS if t in (info.get("teams") or [])]
    teams = declared if declared and info.get("kind") != "final" else list(TEAMS)
    both = len(teams) == 2
    what = "comparison" if both else "check"

    def check_e1(d, prefix=""):
        """Both teams: compare_teams (strict). One team: check_single against the contract grid."""
        if both:
            return compare_teams(d / f"{prefix}team1", d / f"{prefix}team2")
        return check_single(d / f"{prefix}{teams[0]}", teams[0], GRID_FINE_M if prefix else GRID_STEP_M)

    # ================= validation first: only runs that pass go into the report =================
    n_full = len(make_goal_grid(GRID_STEP_M))
    n_fine = len(make_goal_grid(GRID_FINE_M))
    errors, notrep = [], []           # errors: comparison refused / data broken; notrep: valid but not reportable
    if preview:
        notrep.append("preview run (MockIk / numpy IK)")
    if info.get("limit"):
        notrep.append(f"evaluate1 ran with LIMIT={info['limit']} (not the full grid)")
    cfg = info.get("configured_seeds")
    if cfg and sorted(seeds) != sorted(cfg):
        notrep.append(f"seeds {seeds} differ from the configured seeds {cfg} (FINAL_SEEDS override)")
    e1_ok, e1_rep = [], {}
    for s_ in seeds:
        d = root / "e1" / f"seed_{s_}"
        try:
            rep = check_e1(d)
        except (ValueError, RuntimeError, KeyError, OSError) as e:
            errors.append(f"seed {s_}: evaluate1 {what} refused -> seed excluded: {e}")
            continue
        if rep["is_mock"]:
            notrep.append(f"seed {s_}: evaluate1 used MockIk")
        if rep["n_goals"] != n_full:
            notrep.append(f"seed {s_}: evaluate1 has {rep['n_goals']} goals, full grid is {n_full}")
        e1_ok.append(s_)
        e1_rep[s_] = rep
    grid_ok, fw_ok, ev2_ok, sc_ok, s3_ok = [], [], [], [], []
    for s_ in e1_ok:
        d = root / "e1" / f"seed_{s_}"
        if any((d / f"grid005_{t}").exists() for t in teams):
            try:
                g = check_e1(d, "grid005_")
                if g["n_goals"] != n_fine:
                    notrep.append(f"seed {s_}: 0.05 m grid has {g['n_goals']} goals, full is {n_fine}")
                grid_ok.append(s_)
            except (ValueError, RuntimeError, KeyError, OSError) as e:
                errors.append(f"seed {s_}: 0.05 m grid {what} refused -> excluded: {e}")
        pdirs = [d / f"fixed_pitch_{int(p):02d}" for p in FIXED_PITCH_DEG]
        if any(x.exists() for x in pdirs):
            ref_team = "team2" if "team2" in teams else teams[0]
            ref = _goal_keys(read_csv(d / ref_team / "results.csv"))
            bad_fw = []
            for x in pdirs:
                if not (x / "results.csv").exists():
                    bad_fw.append(f"{x.name} missing")
                    continue
                mfw = read_json(x / "meta.json") or {}
                keys = _goal_keys(read_csv(x / "results.csv"))
                if len(keys) != mfw.get("n_goals"):
                    bad_fw.append(f"{x.name} stopped early")
                elif set(keys) - set(ref):
                    bad_fw.append(f"{x.name} goals differ from {ref_team} (index or coordinates)")
                elif len(keys) != n_full:
                    notrep.append(f"seed {s_}: {x.name} evaluated {len(keys)} of {n_full} goals")
                if mfw.get("is_mock"):
                    notrep.append(f"seed {s_}: {x.name} is a numpy preview")
            if bad_fw:
                errors.append(f"seed {s_}: fixed-waist baseline excluded: {'; '.join(bad_fw)}")
            else:
                fw_ok.append(s_)
    for s_ in seeds:
        m2 = read_json(root / "evaluate2" / f"seed_{s_}" / "meta.json")
        if m2:
            ev2_ok.append(s_)
            if not m2.get("report_ok"):
                notrep.append(f"seed {s_}: evaluate2 not reportable: " + "; ".join(m2.get("not_reportable_reasons") or ["report_ok false"]))
        m3 = read_json(root / "scenarios" / f"seed_{s_}" / "meta.json")
        if m3:
            sc_ok.append(s_)
            if not m3.get("report_ok"):
                notrep.append(f"seed {s_}: scenarios not reportable: " + "; ".join(m3.get("not_reportable_reasons") or ["report_ok false"]))
        m4 = read_json(root / "s3" / f"seed_{s_}" / "meta.json")
        if m4:
            s3_ok.append(s_)
            if not m4.get("report_ok"):
                notrep.append(f"seed {s_}: S3 not reportable: " + "; ".join(m4.get("not_reportable_reasons") or ["report_ok false"]))
    if len(e1_ok) < len(seeds):
        notrep.append(f"only {len(e1_ok)} of {len(seeds)} seeds passed the evaluate1 {what}")
    hashes = {((read_json(root / "e1" / f"seed_{s_}" / t / "meta.json") or {}).get("shared_code_hash"),
               json.dumps((read_json(root / "e1" / f"seed_{s_}" / t / "meta.json") or {}).get("model_hashes"), sort_keys=True))
              for s_ in e1_ok for t in teams}
    if len(hashes) > 1:
        notrep.append("shared code or robot model files differ between the runs (shared_code_hash / model_hashes)")
    if not e1_ok:
        notrep.append("no evaluate1 result")
    if info.get("kind") == "final":     # run_final_all.sh: every section must be there for every seed
        for name, got in (("evaluate2", ev2_ok), ("scenarios", sc_ok), ("S3", s3_ok), ("fixed-waist baseline", fw_ok)):
            if sorted(got) != sorted(e1_ok):
                notrep.append(f"{name} present for seeds {got}, expected {e1_ok}")
        if not info.get("quick") and sorted(grid_ok) != sorted(e1_ok):
            notrep.append(f"0.05 m grid present for seeds {grid_ok}, expected {e1_ok} (use --quick to skip it on purpose)")
    reportable = not errors and not notrep

    L.append(f"# Final results — run from {INTEGRATOR_PC}")
    L.append("")
    if reportable and both:
        L.append(f"> **REPORTABLE** — every check passed ({len(e1_ok)} seeds, full grid, team solve(), comparisons accepted).")
    elif reportable:
        L.append(f"> **REPORTABLE ({teams[0]} only)** — every check passed for {LABEL[teams[0]]} ({len(e1_ok)} seeds, "
                 "full grid, team solve()). Values that compare the two teams (volume gain, max reach gain, "
                 "\"solved together\") need a run with both teams (`--team both` or `run_final_all.sh`).")
    else:
        L.append("> **NOT REPORTABLE** — do not use these values in the report.")
        for e in errors:
            L.append(f"> - ERROR: {e}")
        for e in dict.fromkeys(notrep):
            L.append(f"> - {e}")
    L.append("")
    L.append(f"Seeds used per section: evaluate1 {e1_ok or '-'} · 0.05 m grid {grid_ok or '-'} · fixed waist {fw_ok or '-'} "
             f"· evaluate2 {ev2_ok or '-'} · scenarios {sc_ok or '-'} · S3 {s3_ok or '-'} (seeds whose {what} was refused are excluded).")
    if not both:
        L.append("")
        L.append(f"**One-team run: {LABEL[teams[0]]}.** Each run was checked on its own against the contract grid; "
                 "nothing is compared with the other team here.")
    L.append("")
    L.append("## 0. Run conditions")
    L.append("")
    m0 = read_json(root / "e1" / f"seed_{seeds[0]}" / teams[0] / "meta.json") or {}
    table(L, ["Item", "Value"], [
        ["Integrator PC", INTEGRATOR_PC],
        ["Host name / user", f"{info.get('hostname', '-')} / {info.get('user', '-')}"],
        ["Started / finished", f"{info.get('started', '-')} / {info.get('finished', '-')}"],
        ["Mode", "preview (mock / numpy)" if preview else "real (MoveIt 2 + team solve())"],
        ["Teams in this run", ", ".join(LABEL[t] for t in teams) + ("" if both else "  (one-team run: no comparison)")],
        ["Seeds (repetitions)", ", ".join(map(str, seeds)) + f"  (n = {len(seeds)}; values are mean ± std)"],
        ["Reach tolerance", f"{TOLERANCE_M} m (sensitivity: {', '.join(f'{t * 100:g} cm' for t in TOLERANCES_M)})"],
        ["Grid", f"{GRID_STEP_M} m, {m0.get('n_goals', '-')} goals (sensitivity: {GRID_FINE_M} m)"],
        ["IK", "MoveIt 2 KDL, position-only, timeout 0.005 s, one request per goal from the zero pose (kinematics.yaml)"],
        ["Motion planner", "not used in these measurements (IK only); OMPL RRTConnect (MoveIt default) for videos"],
        ["contract_hash (seed 1)", str(m0.get("contract_hash", "-"))[:16] + "…"],
        ["model_hashes", ", ".join(f"{k}: {str(v)[:10]}…" for k, v in (m0.get("model_hashes") or {}).items())],
    ])

    # ---------------- 1. main table
    per = {t: {k: [] for k in ("success", "vol", "reach", "coll", "torque", "cl_min", "cl_p5", "cl_med")} for t in teams}
    gains, reach_gains, warns, curves = [], [], [], {t: {} for t in teams}
    reportable_runs = []
    for s in e1_ok:
        d = root / "e1" / f"seed_{s}"
        for t in teams:
            sm = read_json(d / t / "summary.json")
            if not sm:
                continue
            per[t]["success"].append(sm["success_rate"])
            per[t]["vol"].append(sm["reachable_volume_m3"])
            per[t]["reach"].append(sm["max_reach_m"])
            per[t]["coll"].append(sm["self_collision_count"])
            per[t]["torque"].append(sm["mean_max_torque_ratio"])
            reportable_runs.append((s, t, sm["self_collision_count"]))
            cl = read_json(d / t / "clearance.json") or {}
            per[t]["cl_min"].append(cl.get("min_m"))
            per[t]["cl_p5"].append(cl.get("p5_m"))
            per[t]["cl_med"].append(cl.get("median_m"))
            for b in sm["success_curve"]:
                curves[t].setdefault(b["distance_low_m"], []).append((b["rate"], b["n"]))
        rep = e1_rep[s]
        if both:
            gains.append(rep["volume_gain"])
            reach_gains.append(rep["max_reach_gain_m"])
        warns += [f"seed {s}: {w}" for w in rep["warnings"]]
    L.append("## 1. Main results (Notion results table)")
    L.append("")
    spec = [("Success rate [%]", "success", "{:.1f}", 100), ("Reachable volume [m³]", "vol", "{:.3f}", 1),
            ("Max reach from base origin [m]", "reach", "{:.3f}", 1), ("Self-collisions among reached goals", "coll", "{:.1f}", 1),
            ("Mean max torque ratio [%]", "torque", "{:.1f}", 100),
            ("Self-collision clearance, min [cm]", "cl_min", "{:.2f}", 100),
            ("Self-collision clearance, 5th percentile [cm]", "cl_p5", "{:.2f}", 100),
            ("Self-collision clearance, median [cm]", "cl_med", "{:.2f}", 100)]
    rows = [[lab] + [ms(per[t][k], fmt, sc_) for t in teams] for lab, k, fmt, sc_ in spec]
    rows.append(["Tolerance"] + [f"{TOLERANCE_M} m" for _ in teams])
    table(L, ["Metric"] + [LABEL[t] for t in teams], rows)
    save_csv(root / "tables" / "main_results.csv", ["metric"] + teams, rows)
    if both:
        L.append(f"**Volume gain (team2 / team1): {ms(gains, '{:.2f}')}** · **Max reach gain: {ms(reach_gains, '{:.3f}')} m**")
    else:
        L.append("Volume gain and max reach gain need both teams (not in this one-team run).")
    L.append("")
    L.append("Self-collision clearance: closest distance between two links that may collide, at reached postures "
             "(collision-mesh samples, approximate; up to 300 postures per run; link pairs ≤ 2 joints apart skipped).")
    L.append("")

    # ---------------- 2. check_reportable
    L.append("## 2. Self-collision check (check_reportable)")
    L.append("")
    bad = [(s, t, c) for s, t, c in reportable_runs if c]
    L.append("**FAIL** — " + ", ".join(f"seed {s} {t}: {c}" for s, t, c in bad) if bad else
             ("**PASS** — 0 self-collisions among reached goals in every included run." if reportable_runs else "- (no runs)"))
    for w in warns:
        L.append(f"- warning: {w}")
    L.append("")

    # ---------------- 3. success by distance
    L.append("## 3. Success rate by distance (0.1 m bins from the base origin)")
    L.append("")
    bins = sorted(set().union(*(set(curves[t]) for t in teams)))
    rows = []
    for b in bins:
        n = next(curves[t][b][0][1] for t in teams if curves[t].get(b))
        rows.append([f"{b:.1f}–{b + 0.1:.1f}", n] + [ms([r for r, _ in curves[t].get(b, [])], "{:.1f}", 100) for t in teams])
    table(L, ["Distance [m]", "Goals"] + [f"{LABEL[t]} [%]" for t in teams], rows)
    save_csv(root / "tables" / "success_by_distance.csv", ["distance_m", "n"] + [f"{t}_pct" for t in teams], rows)
    if plt and bins:
        fig, ax = plt.subplots(figsize=(7, 4.2))
        for t, c in (("team1", "#1D9E75"), ("team2", "#D85A30")):
            if t not in teams:
                continue
            xs = [b + 0.05 for b in bins]
            arr = [[r * 100 for r, _ in curves[t].get(b, [])] or [math.nan] for b in bins]
            mu = np.array([np.mean(a) for a in arr])
            sd = np.array([np.std(a, ddof=1) if len(a) > 1 else 0 for a in arr])
            ax.plot(xs, mu, "o-", color=c, label=LABEL[t])
            ax.fill_between(xs, mu - sd, mu + sd, color=c, alpha=0.2)
        ax.set_xlabel("distance from base origin [m]")
        ax.set_ylabel("success rate [%]")
        ax.set_ylim(-3, 103)
        ax.grid(alpha=0.3)
        ax.legend()
        ax.set_title(f"Success rate by distance (mean ± std, n = {len(seeds)} seeds)")
        fig.tight_layout()
        fig.savefig(root / "figures" / "success_by_distance.png", dpi=200)
        plt.close(fig)
        L.append("![success by distance](figures/success_by_distance.png)")
        L.append("")

    # ---------------- 4. tolerance sensitivity
    L.append("## 4. Tolerance sensitivity (same runs re-judged at each tolerance)")
    L.append("")
    tol_res = {tol: {"team1": [], "team2": [], "gain": []} for tol in TOLERANCES_M}
    for s in e1_ok:
        d = root / "e1" / f"seed_{s}"
        rr = {t: read_csv(d / t / "results.csv") for t in teams}
        for tol in TOLERANCES_M:
            v = {t: volume(rr[t], tol, GRID_STEP_M)[0] for t in teams}
            for t in teams:
                tol_res[tol][t].append(v[t])
            if both:
                tol_res[tol]["gain"].append(v["team2"] / v["team1"] if v["team1"] else math.nan)
    gain_col = ["Volume gain"] if both else []
    rows = [[f"{tol * 100:g}"] + [ms(tol_res[tol][t]) for t in teams]
            + ([ms(tol_res[tol]["gain"], "{:.2f}")] if both else []) for tol in TOLERANCES_M]
    table(L, ["Tolerance [cm]"] + [f"Volume {t} [m³]" for t in teams] + gain_col, rows)
    save_csv(root / "tables" / "tolerance_sensitivity.csv",
             ["tolerance_cm"] + [f"vol_{t}" for t in teams] + (["gain"] if both else []), rows)
    L.append("Note: the IK returns either an exact solution or none, so position errors of reached goals are tiny and "
             "the volume barely changes with the tolerance. That stability is itself the result to report.")
    L.append("")
    plot_key = "gain" if both else teams[0]
    if plt and tol_res[TOLERANCES_M[0]][plot_key]:
        fig, ax = plt.subplots(figsize=(5.5, 3.8))
        g = [tol_res[t][plot_key] for t in TOLERANCES_M]
        ax.errorbar([t * 100 for t in TOLERANCES_M], [np.nanmean(x) for x in g],
                    yerr=[np.nanstd(x, ddof=1) if len(x) > 1 else 0 for x in g], fmt="o-", capsize=4, color="#534AB7")
        ax.set_xscale("log")
        ax.set_xticks([t * 100 for t in TOLERANCES_M])
        ax.set_xticklabels([f"{t * 100:g}" for t in TOLERANCES_M])
        ax.set_xlabel("reach tolerance [cm]")
        ax.set_ylabel("volume gain (team2 / team1)" if both else f"reachable volume {teams[0]} [m³]")
        ax.grid(alpha=0.3)
        ax.set_title("Tolerance sensitivity (mean ± std)")
        fig.tight_layout()
        fig.savefig(root / "figures" / "tolerance_sensitivity.png", dpi=200)
        plt.close(fig)
        L.append("![tolerance sensitivity](figures/tolerance_sensitivity.png)")
        L.append("")

    # ---------------- 5. grid sensitivity
    L.append(f"## 5. Grid sensitivity ({GRID_STEP_M} m vs {GRID_FINE_M} m)")
    L.append("")
    gv = {(t, g): [] for t in teams for g in ("coarse", "fine")}
    gg = {"coarse": [], "fine": []}
    for s in grid_ok:
        d = root / "e1" / f"seed_{s}"
        for g, sub in (("coarse", "{t}"), ("fine", "grid005_{t}")):
            sm = {t: read_json(d / sub.format(t=t) / "summary.json") for t in teams}
            for t in teams:
                if sm[t]:
                    gv[(t, g)].append(sm[t]["reachable_volume_m3"])
            if both and all(sm.values()) and sm["team1"]["reachable_volume_m3"]:
                gg[g].append(sm["team2"]["reachable_volume_m3"] / sm["team1"]["reachable_volume_m3"])
    if gv[(teams[0], "fine")]:
        rows = [[lab] + [ms(gv[(t, g)]) for t in teams] + ([ms(gg[g], "{:.2f}")] if both else [])
                for lab, g in ((f"{GRID_STEP_M} m", "coarse"), (f"{GRID_FINE_M} m", "fine"))]
        table(L, ["Grid"] + [f"Volume {t} [m³]" for t in teams] + (["Volume gain"] if both else []), rows)
        save_csv(root / "tables" / "grid_sensitivity.csv", ["grid"] + [f"vol_{t}" for t in teams] + (["gain"] if both else []), rows)
    else:
        L.append("Not run (`--quick`).")
        L.append("")

    # ---------------- 6. fixed-waist baseline
    L.append("## 6. Fixed-waist baseline (waist pitch fixed, waist yaw free) vs solving together")
    L.append("")
    fw = {p: [] for p in FIXED_PITCH_DEG}
    cmp_rows, union_v, a2_v, only_joint, only_union = [], [], [], [], []
    scatter = None
    for s in fw_ok:
        d = root / "e1" / f"seed_{s}"
        sets, evaluated = {}, None
        for p in FIXED_PITCH_DEG:
            f = d / f"fixed_pitch_{int(p):02d}" / "results.csv"
            if not f.exists():
                continue
            rows_p = read_csv(f)
            idx = {int(r["index"]) for r in rows_p}
            evaluated = idx if evaluated is None else evaluated & idx
            sets[p] = {int(r["index"]) for r in rows_p if int(r["reached"])}
            fw[p].append(len(sets[p]) * GRID_STEP_M ** 3)
        if not sets:
            continue
        union = set().union(*sets.values()) & evaluated
        union_v.append(len(union) * GRID_STEP_M ** 3)
        t2 = d / "team2" / "results.csv"
        if "team2" not in teams or not t2.exists():
            continue                                   # one-team run: no "solved together" comparison
        r2 = read_csv(t2)
        a2 = {int(r["index"]) for r in r2 if int(r["reached"]) and int(r["index"]) in evaluated}
        a2_v.append(len(a2) * GRID_STEP_M ** 3)
        only_joint.append(len(a2 - union))
        only_union.append(len(union - a2))
        if scatter is None:
            pos = {int(r["index"]): (fnum(r["x"]), fnum(r["y"]), fnum(r["z"])) for r in r2}
            scatter = (pos, union, a2)
    if fw[FIXED_PITCH_DEG[0]]:
        n_eval = len(evaluated) if evaluated is not None else "-"
        rows = [[f"pitch {p:g}°, yaw free", ms(fw[p])] for p in FIXED_PITCH_DEG]
        rows += [["Union of fixed pitches", ms(union_v)]]
        if a2_v:
            rows += [["Solved together (arm+waist, team2)", ms(a2_v)],
                     ["Goals reached only by solving together", ms(only_joint, "{:.1f}")],
                     ["Goals reached only by a fixed pitch", ms(only_union, "{:.1f}")]]
        table(L, ["Condition", "Reachable volume [m³] / goals"], rows)
        save_csv(root / "tables" / "fixed_waist_baseline.csv", ["condition", "value"], rows)
        L.append(f"Evaluated goals: {n_eval} (same set for every condition in this table). Yaw is swept over "
                 "tools/waist_sweep.py YAW_SWEEP_DEG with the arm_only group (several IK requests per goal).")
        if not a2_v:
            L.append("The comparison with solving together (team2) needs team2's results in the same run.")
        L.append("")
        if plt and scatter:
            pos, union, a2 = scatter
            fig, axs = plt.subplots(1, 2, figsize=(11, 4.4))
            cats = [(union & a2, "#888780", "both"), (a2 - union, "#D85A30", "only solving together"),
                    (union - a2, "#534AB7", "only a fixed pitch")]
            for ax, (i, j, lab) in zip(axs, ((0, 2, "z"), (0, 1, "y"))):
                for st, c, name in cats:
                    pts = np.array([pos[k] for k in st if k in pos]) if st else np.empty((0, 3))
                    ax.scatter(pts[:, i] if len(pts) else [], pts[:, j] if len(pts) else [], s=10, c=c,
                               label=f"{name} ({len(st)})", alpha=0.8)
                ax.set_xlabel("x [m]")
                ax.set_ylabel(f"{lab} [m]")
                ax.set_xlim(X_RANGE[0] - 0.05, X_RANGE[1] + 0.05)
                yr = Z_RANGE if lab == "z" else Y_RANGE
                ax.set_ylim(yr[0] - 0.05, yr[1] + 0.05)
                ax.set_aspect("equal")
                ax.grid(alpha=0.3)
            axs[0].legend(fontsize=8, loc="upper left")
            axs[0].set_title("side view (x-z)")
            axs[1].set_title("top view (x-y)")
            fig.suptitle(f"Union of fixed-pitch baselines vs solving together (seed {fw_ok[0]})")
            fig.tight_layout()
            fig.savefig(root / "figures" / "fixed_waist_union.png", dpi=200)
            plt.close(fig)
            L.append("![fixed waist union](figures/fixed_waist_union.png)")
            L.append("")
    else:
        L.append("Not run.")
        L.append("")

    # ---------------- 7. evaluate2
    L.append("## 7. Posture stability (evaluate2)")
    L.append("")
    ev = []
    for s in ev2_ok:
        f = root / "evaluate2" / f"seed_{s}" / "evaluate2.csv"
        if f.exists():
            ev += read_csv(f)
    if ev:
        com = [r for r in ev if r["table"] == "common"]
        keys = sorted({(r["point"], r["grid_index"]) for r in com}, key=lambda k: int(k[0][1:]))
        rows = []
        for pt, gi in keys:
            g = {t: [r for r in com if r["point"] == pt and r["team"] == t] for t in TEAMS}
            ok = {t: [r for r in g[t] if r.get("reached", "True") == "True"] for t in TEAMS}
            x = g["team1"][0] if g["team1"] else g["team2"][0]
            rows.append([pt, gi, f"{fnum(x['x']):.2f}, {fnum(x['y']):.2f}, {fnum(x['z']):.2f}",
                         ms([r["zmp_margin_pct"] for r in ok["team1"]], "{:.1f}"),
                         ms([r["zmp_margin_pct"] for r in ok["team2"]], "{:.1f}"),
                         ms([r["tip_payload_kg"] for r in ok["team1"]], "{:.1f}"),
                         ms([r["tip_payload_kg"] for r in ok["team2"]], "{:.1f}"),
                         f"{len(ok['team1'])}/{len(g['team1'])}, {len(ok['team2'])}/{len(g['team2'])}"])
        L.append("### Table 7a. Common goals (same grid indices in every seed)")
        L.append("")
        table(L, ["Point", "Grid index", "Goal [m]", "ZMP margin team1 [%]", "ZMP margin team2 [%]",
                  "Tipping payload team1 [kg]", "Tipping payload team2 [kg]", "Reached runs (t1, t2)"], rows)
        save_csv(root / "tables" / "evaluate2_common.csv", ["point", "grid_index", "goal", "zmp1", "zmp2", "tip1", "tip2", "runs"], rows)
        mr = [r for r in ev if r["table"] == "max_reach"]
        dirs = list(dict.fromkeys(r["point"] for r in mr))
        for t in TEAMS:
            rows = []
            for dname in dirs:
                g = [r for r in mr if r["team"] == t and r["point"] == dname]
                rows.append([dname, ms([r["reach_from_shoulder_m"] for r in g]),
                             ms([r["q_waist_J1"] for r in g], "{:.0f}", 180 / math.pi),
                             ms([r["q_waist_J2"] for r in g], "{:.0f}", 180 / math.pi),
                             ms([r["zmp_margin_pct"] for r in g], "{:.1f}"), ms([r["tip_payload_kg"] for r in g], "{:.1f}"),
                             ms([r["torque_payload_kg"] for r in g], "{:.1f}"), f"{len(g)}/{len(ev2_ok)}"])
            L.append(f"### Table 7{'b' if t == 'team1' else 'c'}. Max-reach points, {LABEL[t]}")
            L.append("")
            table(L, ["Direction", "Max reach [m]", "Waist yaw [°]", "Waist pitch [°]", "ZMP margin [%]",
                      "Tipping payload [kg]", "Torque-limited payload [kg]", "Runs"], rows)
            save_csv(root / "tables" / f"evaluate2_max_reach_{t}.csv",
                     ["direction", "reach", "yaw", "pitch", "zmp", "tip", "torque_payload", "runs"], rows)
    else:
        L.append("Not run.")
        L.append("")

    # ---------------- 8. scenarios
    L.append("## 8. Scenarios S1 (free space) and S2 (table + shelf)")
    L.append("")
    sc = {}
    for s in sc_ok:
        f = root / "scenarios" / f"seed_{s}" / "points.csv"
        if f.exists():
            sc[s] = read_csv(f)
    if sc:
        conds = list(dict.fromkeys(r["condition"] for rows_ in sc.values() for r in rows_))
        scens = list(dict.fromkeys(r["scenario"] for rows_ in sc.values() for r in rows_))
        agg = {}
        for s, rows_ in sc.items():
            for scen in scens:
                sel = [r for r in rows_ if r["scenario"] == scen]
                pts = list(dict.fromkeys(r["point"] for r in sel))
                common = [p for p in pts if all(int(r["reached"]) for r in sel if r["point"] == p)]
                for c in conds:
                    cs = [r for r in sel if r["condition"] == c]
                    cm = [r for r in cs if r["point"] in common]
                    a = agg.setdefault((scen, c), {"succ": [], "time": [], "tq": [], "zmp": []})
                    a["succ"].append(100 * sum(int(r["reached"]) for r in cs) / len(cs))
                    if cm:
                        a["time"].append(1000 * np.mean([fnum(r["time_s"]) for r in cm]))
                        a["tq"].append(100 * np.mean([fnum(r["max_torque_ratio"]) for r in cm]))
                        a["zmp"].append(np.mean([fnum(r["zmp_margin_pct"]) for r in cm]))
        head = ["Metric"] + [f"{scen} {c}" for scen in scens for c in conds]
        rows = []
        for lab, k, fmt in (("Task success rate [%] ↑", "succ", "{:.0f}"), ("Computation cost [ms] ↓", "time", "{:.1f}"),
                            ("Torque cost [%] ↓", "tq", "{:.1f}"), ("ZMP stability margin [%] ↑", "zmp", "{:.1f}")):
            rows.append([lab] + [ms(agg[(scen, c)][k], fmt) for scen in scens for c in conds])
        L.append("### Table A. Common metrics (success over all points; costs over points reached by every condition)")
        L.append("")
        table(L, head, rows)
        save_csv(root / "tables" / "scenarios_table_A.csv", head, rows)
        L.append("arm+yaw computation cost is the total time over the swept yaw angles (several IK requests per goal).")
        L.append("")
        allrows = [r for rows_ in sc.values() for r in rows_]
        for scen in scens:
            rows = []
            for p in dict.fromkeys(r["point"] for r in allrows if r["scenario"] == scen):
                cells = []
                for c in conds:
                    g = [r for r in allrows if r["scenario"] == scen and r["point"] == p and r["condition"] == c]
                    ok = [r for r in g if int(r["reached"])]
                    if ok:
                        cells.append(f"{len(ok)}/{len(g)} · {ms([r['time_s'] for r in ok], '{:.1f}', 1000)} ms · "
                                     f"τ {ms([r['max_torque_ratio'] for r in ok], '{:.0f}', 100)}% · "
                                     f"ZMP {ms([r['zmp_margin_pct'] for r in ok], '{:.0f}')}%")
                    else:
                        causes = sorted({r["cause"] for r in g})
                        cells.append(f"0/{len(g)} · {', '.join(causes)}")
                rows.append([p] + cells)
            L.append(f"### Table B-{scen}. Per point (reached runs · time · max torque ratio · ZMP margin)")
            L.append("")
            table(L, ["Point"] + conds, rows)
            save_csv(root / "tables" / f"scenarios_table_B_{scen}.csv", ["point"] + conds, rows)
    else:
        L.append("Not run.")
        L.append("")

    # ---------------- 8b. S3
    L.append("## 8b. Scenario S3: pick and place over time (one task per target)")
    L.append("")
    ts3, ph3 = [], []
    for s in s3_ok:
        d = root / "s3" / f"seed_{s}"
        if (d / "timeseries.csv").exists():
            ts3 += [dict(r, seed=s) for r in read_csv(d / "timeseries.csv")]
        if (d / "phases.csv").exists():
            ph3 += [dict(r, seed=s) for r in read_csv(d / "phases.csv")]
    if ts3 or ph3:
        tasks = list(dict.fromkeys(r["task"] for r in ph3))
        conds = list(dict.fromkeys(r["condition"] for r in ph3))
        rows = []
        for tk in tasks:
            for c in conds:
                runs = []
                for s in s3_ok:
                    pr = [r for r in ph3 if r["seed"] == s and r["task"] == tk and r["condition"] == c]
                    sr = [r for r in ts3 if r["seed"] == s and r["task"] == tk and r["condition"] == c]
                    if not pr:
                        continue
                    ok = all(int(r["success"]) for r in pr)
                    fail = next((f"{r['phase']} ({r['cause']})" for r in pr if not int(r["success"]) and r["cause"] != "not reached"), "")
                    runs.append((ok, fail, [fnum(r["t_s"]) for r in sr], [fnum(r["max_torque_ratio"]) for r in sr],
                                 [fnum(r["zmp_margin_pct"]) for r in sr]))
                if not runs:
                    continue
                done = [r for r in runs if r[0]]
                fails = sorted({r[1] for r in runs if not r[0] and r[1]})
                rows.append([tk, c, f"{len(done)}/{len(runs)}",
                             ms([max(r[2]) for r in done if r[2]], "{:.2f}"),
                             ms([max(r[3]) for r in runs if r[3]], "{:.0f}", 100),
                             ms([min(r[4]) for r in runs if r[4]], "{:.0f}"),
                             ", ".join(fails) or "-"])
        table(L, ["Task", "Condition", "Completed runs", "Duration [s]", "Max torque ratio [%]", "Min dynamic ZMP margin [%]",
                  "Where it stops"], rows)
        save_csv(root / "tables" / "s3_summary.csv", ["task", "condition", "completed", "duration_s", "max_torque_pct",
                                                      "min_zmp_pct", "stops_at"], rows)
        L.append("Max torque and min ZMP are taken over the part of the motion each run completed (with the 0.5 kg box "
                 "after the grasp). Per-phase tables: `s3/seed_<s>/tables.md`.")
        L.append("")
        if plt and ts3:
            cols = {"arm_only": "#1D9E75", "arm+yaw": "#534AB7", "arm+waist": "#D85A30"}
            fig, axs = plt.subplots(2, len(tasks), figsize=(5.2 * len(tasks), 6.6), squeeze=False)
            for i, tk in enumerate(tasks):
                for c in conds:
                    for j, s in enumerate(s3_ok):
                        sr = [r for r in ts3 if r["seed"] == s and r["task"] == tk and r["condition"] == c]
                        if not sr:
                            continue
                        t = [fnum(r["t_s"]) for r in sr]
                        kw = dict(color=cols.get(c, "k"), lw=1.2, alpha=1.0 if j == 0 else 0.35,
                                  ls="--" if c == "arm+yaw" else "-", label=c if j == 0 else None)
                        axs[0, i].plot(t, [fnum(r["zmp_margin_pct"]) for r in sr], **kw)
                        axs[1, i].plot(t, [100 * fnum(r["max_torque_ratio"]) for r in sr], **kw)
                axs[0, i].set_title(tk, fontsize=11)
                axs[0, i].set_ylim(0, 105)
                axs[0, i].set_ylabel("dynamic ZMP margin [%]")
                axs[1, i].set_ylabel("max torque ratio [%]")
                axs[1, i].set_xlabel("time [s]")
                axs[1, i].set_ylim(bottom=0)
                axs[0, i].legend(fontsize=8, loc="lower left")
                for ax in axs[:, i]:
                    ax.grid(alpha=0.25)
            fig.suptitle(f"S3 over time, all seeds overlaid (seed {s3_ok[0]} solid, others faint)", fontsize=12)
            fig.tight_layout()
            fig.savefig(root / "figures" / "s3_all_tasks.png", dpi=170)
            plt.close(fig)
            L.append("![S3 over time](figures/s3_all_tasks.png)")
            L.append("")
    else:
        L.append("Not run.")
        L.append("")

    # ---------------- 9. Notion checklist
    L.append("## 9. Notion 2-2 completion checklist")
    L.append("")
    have = lambda p: (root / p).exists()
    full_e1 = bool(e1_ok) and all(e1_rep[x]["n_goals"] == n_full for x in e1_ok) and n_full >= 2000
    real_e1 = bool(e1_ok) and not any(e1_rep[x]["is_mock"] for x in e1_ok)
    all_seeds = len(e1_ok) == len(cfg or seeds) and not errors

    def status(ok_data, needs_real=True):
        if not ok_data:
            return "missing"
        if needs_real and (not real_e1 or preview):
            st = "preview only"
        else:
            st = "done" if all_seeds and not info.get("limit") else "incomplete (seeds or LIMIT)"
        return st if both else f"{st} for {teams[0]} — needs both teams"
    fw_full = bool(fw_ok) and not any("fixed_pitch" in x and "evaluated" in x for x in notrep)
    cl_ok = bool(e1_ok) and all((read_json(root / "e1" / f"seed_{x}" / t / "clearance.json") or {}).get("n_evaluated")
                                for x in e1_ok for t in teams)
    chk = [
        (f"Grid of 2,000+ goals ({n_full} here), same goals (index + coordinates) for both conditions, fixed seeds",
         status(full_e1), "Section 0, 1"),
        ("Results table: success rate, volume, max reach, self-collisions, mean torque ratio, tolerance",
         status(full_e1), "Section 1"),
        ("Success-by-distance curves of both conditions in one figure",
         status(full_e1 and have("figures/success_by_distance.png")), "Section 3"),
        ("0 self-collisions, check_reportable passes", status(full_e1 and bool(reportable_runs) and not bad), "Section 2"),
        ("Tolerance sensitivity (0.5, 1, 2, 5 cm)", status(full_e1 and bool(tol_res[TOLERANCES_M[0]]["gain"])), "Section 4"),
        ("rviz2 video: goal unreachable with the arm only, reached with the waist", "manual", "record in RViz"),
        ("Report paragraph on the scope of whole-body control", "manual", "report"),
        ("Extra: grid sensitivity (0.05 m)", status(bool(grid_ok) and len(grid_ok) == len(e1_ok)), "Section 5"),
        ("Extra: fixed-waist baseline on the full grid", status(fw_full and len(fw_ok) == len(e1_ok)), "Section 6"),
        ("Extra: self-collision clearance", status(cl_ok), "Section 1"),
        ("Extra: S3 pick and place, ZMP and torque over time per task", status(bool(s3_ok) and len(s3_ok) == len(e1_ok)), "Section 8b"),
    ]
    table(L, ["Item", "Status", "Where"],
          [[a, st, w] for a, st, w in chk])

    (root / "FINAL_RESULTS.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    (root / "report_status.json").write_text(json.dumps(
        {"reportable": reportable, "teams": teams, "scope": "both teams" if both else f"{teams[0]} only",
         "errors": errors, "not_reportable": list(dict.fromkeys(notrep)),
         "seeds_used": {"evaluate1": e1_ok, "grid005": grid_ok, "fixed_waist": fw_ok, "evaluate2": ev2_ok,
                        "scenarios": sc_ok, "s3": s3_ok}}, indent=2), encoding="utf-8")
    print(f"[aggregate] wrote {root / 'FINAL_RESULTS.md'}  ->  {'REPORTABLE' if reportable else 'NOT REPORTABLE'}"
          + ("" if both else f" ({teams[0]} only)"))
    for e in errors:
        print(f"[aggregate] ERROR: {e}")
    for e in dict.fromkeys(notrep):
        print(f"[aggregate] not reportable: {e}")
    # exit 1 when a comparison was refused, or when a real (non-preview) run is not reportable
    return 1 if errors or (not preview and not reportable) else 0


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    sys.exit(main(sys.argv[1]))
