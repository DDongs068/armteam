"""
waist_sweep.py — IK with the waist pitch fixed and the waist yaw free (swept), using the arm_only group.

A MoveIt group that frees only the waist yaw would need a new SRDF group, which changes model_hashes and makes
evaluate1 comparisons fail. Instead, the arm_only group is solved with the waist yaw set to each angle of
YAW_SWEEP_DEG in turn (smallest rotation first); the first posture that passes the reach criterion is kept.
This sends several IK requests per goal, unlike the "one IK request per goal" rule; state this in the report.

Used by
    scenarios/run_scenarios.py   arm+yaw condition (pitch 0°)
    final/e1_runs.py             fixed-waist baseline (pitch 0°, 15°, 30°, yaw free)
"""
import math
import time
from typing import Dict, Optional, Tuple

import numpy as np

YAW_SWEEP_DEG: Tuple[int, ...] = (0, 15, -15, 30, -30, 45, -45, 60, -60, 75, -75, 90, -90)


def sweep_moveit(mc, position, pitch_rad: float, tolerance_m: float, yaw_goal: float = 0.0):
    """MoveIt version. Returns (IkResult of the kept or last posture, n_attempts).

    The IkResult has joints = 7 arm joints + waist_J1 (swept) + waist_J2 (fixed); solve_time_s is the total time.
    """
    from shared.contract import ARM_JOINTS
    from shared.dynamics import max_torque_ratio
    from shared.interfaces import IkResult
    from shared.workspace import is_reached
    t0, last, n = time.perf_counter(), None, 0
    for deg in YAW_SWEEP_DEG:
        th = math.radians(deg)
        n += 1
        sol = mc.compute_ik("arm_only", tuple(float(v) for v in position), yaw_goal,
                            seed={"waist_J1": th, "waist_J2": pitch_rad})
        if sol is None:
            continue
        q = {j: float(sol[j]) for j in ARM_JOINTS}
        q.update(waist_J1=th, waist_J2=pitch_rad)
        err = math.dist(mc.fk_palm(q), position)
        r = IkResult(err, mc.in_self_collision(q), max_torque_ratio(mc.model, q), 0.0, joints=q)
        last = r
        if is_reached(r, tolerance_m):
            break
    if last is None:
        return IkResult(solve_time_s=time.perf_counter() - t0), n
    last.solve_time_s = time.perf_counter() - t0
    return last, n


def sweep_numpy(kin, reacher, position, pitch_rad: float, tolerance_m: float):
    """Preview version with evaluate2's numpy IK (no self-collision check). Same return as sweep_moveit."""
    from shared.dynamics import max_torque_ratio
    from shared.interfaces import IkResult
    t0, orig, n = time.perf_counter(), kin.tip, 0
    p = np.asarray(position, float)
    try:
        for deg in YAW_SWEEP_DEG:
            th = math.radians(deg)
            n += 1
            kin.tip = lambda q, th=th: orig({**q, "waist_J1": th, "waist_J2": pitch_rad})
            q, err = reacher.reach("team1", p)
            kin.tip = orig
            if q is None:
                continue
            q = {**q, "waist_J1": th, "waist_J2": pitch_rad}
            r = IkResult(err, False, max_torque_ratio(kin.m, q), time.perf_counter() - t0, joints=q)
            if err <= tolerance_m and r.max_torque_ratio <= 1.0:
                return r, n
    finally:
        kin.tip = orig
    return IkResult(solve_time_s=time.perf_counter() - t0), n
