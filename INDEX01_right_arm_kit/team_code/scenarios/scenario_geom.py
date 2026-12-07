"""
scenario_geom.py — Collision-mesh geometry utilities (shared by the figures and the numpy preview; no matplotlib needed)

Functions:
    link_meshes(kin)              -> {link: [vertices (link frame)]}
    table_clearance(kin, meshes, q, box) -> (min distance m, link)   negative = overlaps the box (approximate)
    obstacle_clearance(kin, meshes, q)   -> (min distance m, link, obstacle name, part)   over all OBSTACLES
"""
import sys
from pathlib import Path

import numpy as np

TEAM_CODE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TEAM_CODE))
sys.path.insert(0, str(TEAM_CODE / "evaluate2"))

import evaluate2 as E  # noqa: E402
from shared.contract import KIT_DIR  # noqa: E402
from shared.dynamics import _origin  # noqa: E402
from scenarios.scenario_config import OBSTACLES, TABLE  # noqa: E402

BODY_ONLY_SKIP = ("base_stand", "lift_stand")   # floor-fixed parts are skipped in the furniture check (always in front of it)
MESH_SAMPLES: int = 1500


def link_meshes(kin):
    out = {}
    for l in kin.m.root.findall("link"):
        for col in l.findall("collision"):
            mesh = col.find("geometry/mesh")
            if mesh is None:
                continue
            pkg, rel = mesh.get("filename")[len("package://"):].split("/", 1)
            v = E._load_stl(KIT_DIR / "ros2_ws" / "src" / pkg / rel)
            R, t = _origin(col.find("origin"))
            idx = np.random.default_rng(0).choice(len(v), size=min(len(v), MESH_SAMPLES), replace=False)
            out.setdefault(l.get("name"), []).append(v[idx] @ R.T + t)
    return out


def table_clearance(kin, meshes, q, table=TABLE):
    """Minimum signed distance between the robot collision meshes (sampled vertices) and one box. Negative = overlap. (approximation for the numpy preview)"""
    (x0, x1), (y0, y1), (z0, z1) = table["x_range"], table["y_range"], table["z_range"]
    T, _ = kin.fk(q)
    best = (np.inf, "")
    for name, parts in meshes.items():
        if name in BODY_ONLY_SKIP:
            continue
        R, t = T[name]
        for v in parts:
            w = v @ R.T + t
            d = np.stack([x0 - w[:, 0], w[:, 0] - x1, y0 - w[:, 1], w[:, 1] - y1, z0 - w[:, 2], w[:, 2] - z1], 1)
            outside = np.linalg.norm(np.clip(d, 0, None), axis=1)
            inside = d.max(1)
            sd = np.where(inside > 0, outside, inside)
            i = int(sd.argmin())
            if sd[i] < best[0]:
                best = (float(sd[i]), name)
    return best


def obstacle_clearance(kin, meshes, q, obstacles=OBSTACLES):
    """Closest obstacle of the furniture: (signed distance m, link, obstacle name, part "table"/"shelf"). Negative = overlap."""
    best = (float("inf"), "", "", "")
    for b in obstacles:
        d, link = table_clearance(kin, meshes, q, b)
        if d < best[0]:
            best = (d, link, b["name"], b["part"])
    return best
