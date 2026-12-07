"""
clearance.py — Self-collision clearance of reached postures (Notion 2-2: "distance of the closest link pair").

For each reached goal of an evaluate1 run (results.csv + joints.csv from final/e1_runs.py) this computes the smallest
distance between two robot links that are allowed to collide (pairs disabled in the SRDF ACM are skipped).
Distances use the URDF collision meshes, sampled at CLEARANCE_SAMPLES_PER_LINK vertices per link, so they are
approximate (a few mm). Only pairs that can change distance are checked: the right arm (incl. hand) against every other
link, and the torso subtree against the base, lift and waist (these move when the waist moves). Pairs inside the
hand (fingers are fixed at 0 rad) are skipped, and so are links at most MIN_HOPS joints apart in the kinematic tree
(e.g. torso and right_shoulder_R2Y, or lift_stand and torso): they sit about 1 cm apart by design in every posture,
so they would hide the posture-dependent clearance this metric is about.

Usage (from team_code/):
    python3 final/clearance.py <run folder relative to results/> --seed 20261127
Writes clearance.csv (per goal) and clearance.json (summary) into the run folder.
"""
import argparse
import csv
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

TEAM_CODE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TEAM_CODE))
sys.path.insert(0, str(TEAM_CODE / "evaluate2"))

import evaluate2 as E  # noqa: E402
from shared.contract import RESULTS_DIR, ROBOT_CONFIG_DIR, SRDF_NAME  # noqa: E402
from scenarios.scenario_geom import link_meshes  # noqa: E402
from final.final_config import CLEARANCE_MAX_GOALS, CLEARANCE_SAMPLES_PER_LINK  # noqa: E402

MIN_HOPS: int = 2   # skip link pairs this many joints apart or closer (structural neighbours)


def subtree_links(model, joint):
    """Links below `joint` (its child and everything under it)."""
    out, stack = set(), [model.params[joint][1]]
    while stack:
        link = stack.pop()
        out.add(link)
        for j in model.children.get(link, []):
            stack.append(model.params[j][1])
    return out


class Clearance:
    def __init__(self, kin, samples=CLEARANCE_SAMPLES_PER_LINK):
        self.kin = kin
        rng = np.random.default_rng(0)
        self.pts = {}
        for name, parts in link_meshes(kin).items():
            v = np.vstack(parts)
            idx = rng.choice(len(v), size=min(len(v), samples), replace=False)
            self.pts[name] = v[idx]
        root = ET.parse(ROBOT_CONFIG_DIR / SRDF_NAME).getroot()
        acm = {frozenset((d.get("link1"), d.get("link2"))) for d in root.findall("disable_collisions")}
        m = kin.m
        arm = subtree_links(m, "right_arm_J1")
        hand = subtree_links(m, "right_arm_J7")
        torso = subtree_links(m, "waist_J2")
        fixed_base = {"base_stand", "lift_stand", "waist"}
        pairs = set()
        for a in arm:
            for b in self.pts:
                if a == b or b in arm and (a in hand and b in hand):
                    continue
                pairs.add(frozenset((a, b)))
        for a in torso:
            for b in fixed_base:
                pairs.add(frozenset((a, b)))
        hops = self._hop_distances(m)
        self.pairs = [tuple(sorted(p)) for p in pairs
                      if len(p) == 2 and p not in acm and all(x in self.pts for x in p)
                      and hops.get(tuple(sorted(p)), 99) > MIN_HOPS]

    @staticmethod
    def _hop_distances(m):
        """Number of joints between every two links (tree distance)."""
        adj = {}
        for _, (p, c, *_rest) in m.params.items():
            adj.setdefault(p, set()).add(c)
            adj.setdefault(c, set()).add(p)
        out = {}
        for src in adj:
            dist, frontier = {src: 0}, [src]
            while frontier:
                nxt = []
                for u in frontier:
                    for v in adj[u]:
                        if v not in dist:
                            dist[v] = dist[u] + 1
                            nxt.append(v)
                frontier = nxt
            for dst, d in dist.items():
                out[tuple(sorted((src, dst)))] = d
        return out

    def compute(self, q):
        """Returns (clearance_m, link_a, link_b) for one posture."""
        T, _ = self.kin.fk(q)
        W = {n: p @ T[n][0].T + T[n][1] for n, p in self.pts.items() if n in T}
        box = {n: (w.min(0), w.max(0)) for n, w in W.items()}

        def box_dist(a, b):
            (amin, amax), (bmin, bmax) = box[a], box[b]
            gap = np.maximum(0.0, np.maximum(amin - bmax, bmin - amax))
            return float(np.linalg.norm(gap))
        cand = sorted(((box_dist(a, b), a, b) for a, b in self.pairs if a in W and b in W))
        best = (np.inf, "", "")
        for lb, a, b in cand:
            if lb >= best[0]:
                break
            d = float(np.sqrt(((W[a][:, None, :] - W[b][None, :, :]) ** 2).sum(-1).min()))
            if d < best[0]:
                best = (d, a, b)
        return best


def run(run_rel: str, seed: int):
    run_dir = RESULTS_DIR / run_rel
    reached = set()
    with (run_dir / "results.csv").open(newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if int(r["reached"]):
                reached.add(int(r["index"]))
    joints = {}
    jp = run_dir / "joints.csv"
    if jp.exists():
        with jp.open(newline="", encoding="utf-8") as f:
            for r in csv.DictReader(f):
                idx = int(r.pop("index"))
                if idx in reached:
                    joints[idx] = {k: float(v) for k, v in r.items()}
    ids = sorted(joints)
    if len(ids) > CLEARANCE_MAX_GOALS:
        ids = sorted(np.random.default_rng(seed).choice(ids, CLEARANCE_MAX_GOALS, replace=False).tolist())
    summary = {"n_reached": len(reached), "n_with_joints": len(joints), "n_evaluated": len(ids),
               "samples_per_link": CLEARANCE_SAMPLES_PER_LINK, "min_hops_skipped": MIN_HOPS, "approximate": True}
    if ids:
        cl = Clearance(E.Kin(E.load_model()))
        rows = [(i, *cl.compute(joints[i])) for i in ids]
        with (run_dir / "clearance.csv").open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["index", "clearance_m", "link_a", "link_b"])
            w.writerows(rows)
        d = np.array([r[1] for r in rows])
        pairs = {}
        for r in rows:
            pairs[f"{r[2]}-{r[3]}"] = pairs.get(f"{r[2]}-{r[3]}", 0) + 1
        summary.update(min_m=float(d.min()), p5_m=float(np.percentile(d, 5)), median_m=float(np.median(d)),
                       mean_m=float(d.mean()), share_below_1cm=float((d < 0.01).mean()),
                       most_common_closest_pair=max(pairs, key=pairs.get))
    (run_dir / "clearance.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"[clearance] {run_rel}: " + ", ".join(f"{k}={v:.4f}" if isinstance(v, float) else f"{k}={v}"
                                                for k, v in summary.items()))
    return summary


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="run folder relative to results/")
    ap.add_argument("--seed", type=int, required=True)
    a = ap.parse_args()
    run(a.run, a.seed)
