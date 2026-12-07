"""
plot_scenario_layout.py — Layout figures: robot, furniture (table + shelf), targets A1, A2, B1, B2 and S3 tasks

The robot is drawn by projecting the URDF collision meshes in the actual posture.
    gray: zero pose
    outlines: reference arm+waist postures reaching A2 (purple) and B2 (coral) (evaluate2 numpy IK)

Output files
    scenario_layout.png                        for the docs (two views + legend)
    figures/scenario_layout_both_views.png     for slides, high resolution (two views + legend)
    figures/scenario_top_view.png              for slides, top view (with legend)
    figures/scenario_side_view.png             for slides, side view (with legend)
(figures/layout_A_3d.png and layout_B_3d.png, the 3D renders of the real meshes, are made separately.)

Usage (from the team_code folder):
    python3 scenarios/plot_scenario_layout.py
"""
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle

TEAM_CODE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TEAM_CODE))
sys.path.insert(0, str(TEAM_CODE / "evaluate2"))

import evaluate2 as E  # noqa: E402
from scenarios.scenario_geom import link_meshes  # noqa: E402
from scenarios.scenario_config import (BASE_FRONT_X, EXPECTED_REACH, OBJECT, OBSTACLES, POINTS, SHELF_TOP_Z,  # noqa: E402
                                      TABLE, TABLE_TOP_Z, TASKS, surface_z, task_path, task_point)

HERE = Path(__file__).resolve().parent
OUT = HERE / "scenario_layout.png"
FIG_DIR = HERE / "figures"
C_ARM, C_YAW, C_PITCH, C_ROBOT, C_TABLE, C_SHELF, C_TASK, C_BOX = (
    "#1D9E75", "#534AB7", "#D85A30", "#888780", "#BA7517", "#854F0B", "#444441", "#378ADD")
ROLE_COLOR = {"arm": C_ARM, "waist_yaw": C_YAW, "waist_pitch": C_PITCH}
ARM_REACH = 0.65
GHOSTS = (("A2", C_YAW), ("B2", C_PITCH))


def robot_polys(kin, meshes, q, idx):
    T, _ = kin.fk(q)
    polys = []
    for name, parts in meshes.items():
        R, t = T[name]
        for v in parts:
            pts = (v @ R.T + t)[:, idx]
            if len(pts) >= 3:
                polys.append(E._convex_hull(pts))
    return polys


def draw_panel(ax, view, kin, meshes, ghosts):
    """view: "side" (x-z) or "top" (x-y)"""
    idx = [0, 2] if view == "side" else [0, 1]
    sh = kin.shoulder
    for P in robot_polys(kin, meshes, {}, idx):
        ax.add_patch(Polygon(P, closed=True, fc=C_ROBOT, ec="none", alpha=0.35))
    for (k, c), q in zip(GHOSTS, ghosts):
        if q is not None:
            for P in robot_polys(kin, meshes, q, idx):
                ax.add_patch(Polygon(P, closed=True, fc="none", ec=c, lw=0.5, alpha=0.6))
    for o in OBSTACLES:
        (x0, x1), (y0, y1), (z0, z1) = o["x_range"], o["y_range"], o["z_range"]
        lo, hi = (z0, z1) if view == "side" else (y0, y1)
        c = C_TABLE if o["part"] == "table" else C_SHELF
        if view == "side" and o["name"].startswith("shelf_side"):        # at the table ends: outline only, behind
            ax.add_patch(Rectangle((x0, lo), x1 - x0, hi - lo, fc="none", ec=c, lw=0.6, ls="--", alpha=0.6))
            continue
        ax.add_patch(Rectangle((x0, lo), x1 - x0, hi - lo, fc=c, alpha=0.15 if o["part"] == "table" else 0.35,
                               ec=c, lw=1.0))
    size = float(OBJECT["size_m"])
    for k, p in POINTS.items():
        c = ROLE_COLOR[EXPECTED_REACH[k]]
        if view == "side":
            ax.add_patch(Rectangle((p[0] - size / 2, surface_z(k)), size, size, fc=C_BOX, alpha=0.7, ec="none"))
            ax.plot([p[0], p[0]], [surface_z(k) + size, p[2]], ls=":", color="#5F5E5A", lw=0.7)
            ax.text(p[0] + 0.02, p[2] + 0.035, k, fontsize=9, color=c, weight="bold")
        ax.plot(p[idx[0]], p[idx[1]], "o", color=c, ms=7, mec="white", mew=0.8, zorder=5)
    if view == "side":
        (x0, x1), _, _ = TABLE["x_range"], None, None
        ax.add_patch(Circle((sh[0], sh[2]), ARM_REACH, fill=False, ls="--", ec=C_ARM, lw=1))
        ax.text(x1 - 0.01, TABLE_TOP_Z / 2, f"table\ntop {TABLE_TOP_Z:.2f} m", ha="right", fontsize=8.5, color=C_TABLE)
        ax.text(x1 - 0.01, SHELF_TOP_Z - 0.04, f"shelf board {SHELF_TOP_Z:.2f} m\n(side panels dashed)", ha="right",
                va="top", fontsize=8, color=C_SHELF)
        for i, n in enumerate(sorted(TASKS)):
            path = np.array(task_path(n))
            dz = 0.012 * (i - 1.5)
            ax.plot(path[:, 0], path[:, 2] + dz, color=C_TASK, lw=0.9, alpha=0.8)
            ax.annotate("", xy=(path[-1, 0], path[-1, 2] + dz), xytext=(path[-2, 0], path[-2, 2] + dz),
                        arrowprops=dict(arrowstyle="->", lw=0.9, color=C_TASK))
        for spot, dz in (("front", -0.06), ("handover", 0.04)):
            f = task_point(spot)
            ax.plot(f[0], f[2], "s", color=C_TASK, ms=5)
            ax.text(f[0] - 0.02, f[2] + dz, f"{spot} spot", fontsize=8, ha="right", color=C_TASK)
        ax.annotate("", xy=(TABLE["x_range"][0], 0.04), xytext=(BASE_FRONT_X, 0.04), arrowprops=dict(arrowstyle="<->", lw=0.8))
        ax.text((TABLE["x_range"][0] + BASE_FRONT_X) / 2, 0.08, f"{TABLE['x_range'][0] - BASE_FRONT_X:.2f} m", ha="center",
                fontsize=8)
        ax.plot(sh[0], sh[2], "k+", ms=8)
        ax.text(sh[0] + 0.02, sh[2] + 0.03, "R shoulder", fontsize=8)
        ax.set_xlim(-0.40, 1.10)
        ax.set_ylim(0, 1.75)
        ax.set_ylabel("z [m]")
        ax.set_title("Side view (x-z)", fontsize=11)
    else:
        for z, lab in ((POINTS["A1"][2], "A"), (POINTS["B1"][2], "B")):
            rr = np.sqrt(max(ARM_REACH ** 2 - (z - sh[2]) ** 2, 0))
            ax.add_patch(Circle((sh[0], sh[1]), rr, fill=False, ls="--", ec=C_ARM, lw=0.8, alpha=0.8))
            ax.text(-0.38, -0.80 if lab == "A" else -0.86, f"arm reach at {lab} height: {rr:.2f} m (dashed)",
                    fontsize=7.5, color=C_ARM)
        ax.plot(sh[0], sh[1], "k+", ms=8)
        for k, p in POINTS.items():
            dy = 0.05 if k.startswith("A") else -0.08
            ax.text(p[0] - 0.02, p[1] + dy, k, fontsize=8.5, color=ROLE_COLOR[EXPECTED_REACH[k]], weight="bold")
        ax.set_xlim(-0.40, 1.10)
        ax.set_ylim(-0.90, 0.85)
        ax.set_ylabel("y [m]  (+ left)")
        ax.set_title("Top view (x-y)", fontsize=11)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]  (forward)")
    ax.grid(alpha=0.2)


def legend_handles():
    return [plt.Line2D([], [], marker="o", ls="", color=C_ARM, label="near: the arm alone reaches it (A1, B1)"),
            plt.Line2D([], [], marker="o", ls="", color=C_YAW, label="far: turning the waist is enough (A2)"),
            plt.Line2D([], [], marker="o", ls="", color=C_PITCH, label="far: bending the waist is needed (B2)"),
            Rectangle((0, 0), 1, 1, fc=C_ROBOT, alpha=0.35, label="robot, zero pose"),
            Rectangle((0, 0), 1, 1, fc="none", ec=C_YAW, label="arm+waist reaching A2 (reference IK)"),
            Rectangle((0, 0), 1, 1, fc="none", ec=C_PITCH, label="arm+waist reaching B2 (reference IK)"),
            Rectangle((0, 0), 1, 1, fc=C_TABLE, alpha=0.18, ec=C_TABLE, label="table (S2, S3)"),
            Rectangle((0, 0), 1, 1, fc=C_SHELF, alpha=0.35, ec=C_SHELF, label="shelf board + side panels (S2, S3)"),
            Rectangle((0, 0), 1, 1, fc=C_BOX, alpha=0.7, label="5 cm box to grasp"),
            plt.Line2D([], [], color=C_TASK, label="S3 task paths"),
            plt.Line2D([], [], ls="--", color=C_ARM, label=f"arm_only reach limit (~{ARM_REACH} m from the shoulder)")]


TITLE = ("INDEX01 scenario layout: table (top 0.72 m) with a shelf board (1.10 m) over its back; "
         "targets A1, A2 on the board, B1, B2 under it")


def main():
    kin = E.Kin(E.load_model())
    meshes = link_meshes(kin)
    R = E.NumpyReacher(kin)
    ghosts = [R.reach("team2", np.array(POINTS[k]))[0] for k, _ in GHOSTS]
    FIG_DIR.mkdir(exist_ok=True)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6.6), gridspec_kw={"width_ratios": [1.05, 1]})
    draw_panel(ax1, "side", kin, meshes, ghosts)
    draw_panel(ax2, "top", kin, meshes, ghosts)
    fig.legend(handles=legend_handles(), loc="lower center", ncol=4, fontsize=8.5, frameon=False)
    fig.suptitle(TITLE, fontsize=12)
    fig.tight_layout(rect=(0, 0.11, 1, 0.96))
    fig.savefig(OUT, dpi=160)
    fig.savefig(FIG_DIR / "scenario_layout_both_views.png", dpi=220)
    plt.close(fig)

    for view, name in (("top", "scenario_top_view.png"), ("side", "scenario_side_view.png")):
        f, ax = plt.subplots(figsize=(7.5, 8.6))
        draw_panel(ax, view, kin, meshes, ghosts)
        f.legend(handles=legend_handles(), loc="lower center", ncol=2, fontsize=8.5, frameon=False)
        f.tight_layout(rect=(0, 0.17, 1, 1))
        f.savefig(FIG_DIR / name, dpi=220)
        plt.close(f)
    print("saved", OUT, "and slide figures ->", FIG_DIR)


if __name__ == "__main__":
    main()
