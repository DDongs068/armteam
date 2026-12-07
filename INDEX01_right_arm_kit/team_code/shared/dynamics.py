"""
dynamics.py — Static gravity torque over the whole URDF tree and the "max torque ratio" (do not edit)

Shared because the comparison is only fair if both teams compute the torque the same way.
Assumptions: static posture, gravity only (no payload, friction or acceleration). SI units.

Classes:
    GravityModel : URDF parsing + forward kinematics + static torque per joint
Functions:
    load_model() -> GravityModel              : loads the URDF from the contract path
    max_torque_ratio(model, q) -> float        : max_i |tau_i| / effort_i

Equations:
    static torque of revolute joint i  tau_i = a_i · ( Σ_{k∈subtree(i)} (m_k c_k − m_k o_i) × g )
      a_i: joint axis (world), o_i: joint origin, c_k: centre of mass of link k, g = (0, 0, 9.81)
    max torque ratio          r = max_i |tau_i| / effort_limit_i   (r ≤ 1 is required to count as reached)

Usage:
    model = load_model()
    r = max_torque_ratio(model, {"waist_J2": 0.5, "right_arm_J1": -1.2})
"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import numpy as np

from .contract import BASE_FRAME, MASSLESS_LINKS, ROBOT_CONFIG_DIR, URDF_NAME

G_VEC: np.ndarray = np.array([0.0, 0.0, 9.81])


def _vec(text: str) -> np.ndarray:
    return np.array([float(v) for v in text.split()], dtype=float)


def _rot(axis: Sequence[float], angle: float) -> np.ndarray:
    """Rodrigues rotation matrix (3x3)."""
    x, y, z = axis
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * (K @ K)


def _origin(el) -> Tuple[np.ndarray, np.ndarray]:
    """URDF <origin rpy xyz> → (R 3x3, t 3)."""
    if el is None:
        return np.eye(3), np.zeros(3)
    r, p, y = _vec(el.get("rpy", "0 0 0"))
    return _rot((0, 0, 1), y) @ _rot((0, 1, 0), p) @ _rot((1, 0, 0), r), _vec(el.get("xyz", "0 0 0"))


class GravityModel:
    """Reads mass, inertia and joint data from the URDF and computes the static gravity torque."""

    def __init__(self, urdf_path: Path, base: str = BASE_FRAME, massless_links: Sequence[str] = MASSLESS_LINKS):
        """
        Args:
            urdf_path: path of the URDF file
            base: root link name (base_stand)
            massless_links: links allowed without inertial (camera optical frames, etc.)
        """
        try:
            self.root = ET.parse(urdf_path).getroot()
        except (OSError, ET.ParseError) as e:
            raise RuntimeError(f"could not load the URDF: {urdf_path}: {e}") from e
        links = {l.get("name"): l for l in self.root.findall("link")}
        joints = {j.get("name"): j for j in self.root.findall("joint")}
        child_of = {j.find("child").get("link"): n for n, j in joints.items()}
        roots = set(links) - set(child_of)
        if roots != {base}:
            raise ValueError(f"root link mismatch: expected {base}, got {roots}")
        self.base = base
        self.children: Dict[str, List[str]] = {l: [] for l in links}
        self.mass: Dict[str, float] = {}
        self.com: Dict[str, np.ndarray] = {}
        self.limits: Dict[str, Tuple[float, float]] = {}
        self.effort: Dict[str, float] = {}
        self.params: Dict[str, tuple] = {}
        for n, l in links.items():
            i = l.find("inertial")
            if i is None:
                if n not in massless_links:
                    raise ValueError(f"missing inertial for link {n}")
                self.mass[n], self.com[n] = 0.0, np.zeros(3)
                continue
            self.mass[n] = float(i.find("mass").get("value"))
            self.com[n] = _origin(i.find("origin"))[1]
        for n, j in joints.items():
            p, c, kind = j.find("parent").get("link"), j.find("child").get("link"), j.get("type")
            if kind not in ("fixed", "revolute", "prismatic"):
                raise ValueError(f"unsupported joint type {kind} at {n}")
            R, t = _origin(j.find("origin"))
            a = j.find("axis")
            a = _vec(a.get("xyz")) if a is not None else np.array([1.0, 0.0, 0.0])
            self.params[n] = (p, c, kind, R, t, a / np.linalg.norm(a))
            self.children[p].append(n)
            if kind != "fixed":
                lim = j.find("limit")
                self.limits[n] = (float(lim.get("lower")), float(lim.get("upper")))
                self.effort[n] = float(lim.get("effort"))
        self.order: List[str] = []
        self._visit(self.base)

    def _visit(self, link: str) -> None:
        for j in self.children[link]:
            self.order.append(j)
            self._visit(self.params[j][1])

    def full(self, q: Dict[str, float]) -> Dict[str, float]:
        """Partial joint values → all joint values (missing joints 0 rad = default posture)."""
        unknown = set(q) - set(self.limits)
        if unknown:
            raise ValueError(f"unknown joints: {sorted(unknown)}")
        return {j: float(q.get(j, 0.0)) for j in self.limits}

    def out_of_bounds(self, q: Dict[str, float]) -> List[str]:
        """Names of the joints outside their limits."""
        return [j for j, v in self.full(q).items()
                if not math.isfinite(v) or not self.limits[j][0] - 1e-8 <= v <= self.limits[j][1] + 1e-8]

    def static_torque(self, q: Dict[str, float]) -> Dict[str, float]:
        """Gravity torque of each joint at static posture q (N·m or N)."""
        q = self.full(q)
        T = {self.base: (np.eye(3), np.zeros(3))}
        axes = {}
        for n in self.order:                                   # forward kinematics: parent → child
            p, c, kind, R, t, a = self.params[n]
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
        mass = dict(self.mass)
        moment = {l: self.mass[l] * (t + R @ self.com[l]) for l, (R, t) in T.items()}
        tau: Dict[str, float] = {}
        for n in reversed(self.order):                         # accumulate mass and moment from child → parent
            p, c, kind, *_ = self.params[n]
            a, o = axes[n]
            if kind == "revolute":
                tau[n] = float(a @ np.cross(moment[c] - mass[c] * o, G_VEC))
            elif kind == "prismatic":
                tau[n] = float(a @ (mass[c] * G_VEC))
            mass[p] += mass[c]
            moment[p] += moment[c]
        return tau


def load_model() -> GravityModel:
    """Builds a GravityModel from the contract's ROBOT_CONFIG_DIR/URDF_NAME."""
    path = ROBOT_CONFIG_DIR / URDF_NAME
    if not path.exists():
        raise FileNotFoundError(f"URDF not found: {path} (check contract.ROBOT_CONFIG_DIR)")
    return GravityModel(path)


def max_torque_ratio(model: GravityModel, q: Dict[str, float]) -> float:
    """max_i |tau_i| / effort_i. Above 1.0 the posture does not count as reached."""
    tau = model.static_torque(q)
    return max(abs(tau[j]) / model.effort[j] for j in tau if model.effort.get(j, 0) > 0)


if __name__ == "__main__":
    # Smoke test: torque ratio at the default posture vs a bent-waist posture
    try:
        m = load_model()
        print("joints with limits:", len(m.limits))
        r0 = max_torque_ratio(m, {})
        r1 = max_torque_ratio(m, {"waist_J2": 0.8, "right_arm_J1": -2.0})
        print(f"max torque ratio  zero pose: {r0:.4f}   waist 0.8 rad + arm forward: {r1:.4f}")
        if r1 <= r0:
            print("[warn] leaning pose did not increase torque ratio — check model")
    except (FileNotFoundError, RuntimeError, ValueError) as e:
        print("dynamics smoke test failed:", e)
        raise
