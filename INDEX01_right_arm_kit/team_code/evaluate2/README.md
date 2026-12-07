# evaluate2: posture stability (CoM, ZMP, tipping payload, torque-limited payload)

`shared/evaluate.py` (evaluate1) measures **how far and how widely the hand reaches**. `evaluate2.py` measures **how stable the reached posture is**. It answers the midterm feedback about the risk of tipping over when the waist bends (ZMP analysis).

- evaluate1 is left unchanged. The code in `shared/` is only imported, never modified.
- This folder is outside `shared/`, so `shared_code_hash` does not change and the team comparison checks are not affected.
- **Team members do not need to edit any code.** Once each team implements `solve()`, evaluate2 calls that `solve()` as is.

Normally you run it through the scripts in `HOW_TO_RUN.md`. To run it directly:

---

## Running

Run from the `team_code/` folder.

```bash
python3 evaluate2/evaluate2.py
```

| Situation | Mode chosen automatically | Use of the results |
|---|---|---|
| `move_group` running + team `solve()` implemented | `team` | **reportable** |
| No ROS, or `solve()` still empty | `numpy` (built-in IK) | reference only, **do not report** |

To choose the mode or the team yourself:

```bash
python3 evaluate2/evaluate2.py --mode team      # team solve() only; prints the reason and stops if it cannot
python3 evaluate2/evaluate2.py --mode numpy     # preview without ROS
python3 evaluate2/evaluate2.py --team team1     # one team only (the other team's solve() is not needed)
python3 evaluate2/evaluate2.py --n 5 --run-name evaluate2_final
```

A numpy-mode run takes about 20 seconds.

---

## The three output tables

| Table | Target points | What it shows |
|---|---|---|
| **Table 1** | N goals reached by **both** teams (default 5) | ZMP margin and its difference between team1 and team2 at the same points, tipping payload |
| **Table 2** | Team 1 **max-reach points** (5 directions) | Stability of team1 at full extension |
| **Table 3** | Team 2 **max-reach points** (same 5 directions) | Stability of team2 at full extension |

- **Table 1 goals:** the contract grid (2,145 goals) is shuffled with the contract `SEED` (20261127), and the first N goals reached by both teams are used. `Grid index` matches `index` in evaluate1's `results.csv`. With `--team team1` or `--team team2`, Table 1 lists the goals reached by that team only.
- **Directions for Tables 2 and 3:** from the right shoulder (zero pose): front, front-down 30°, front-down 60°, front-right 45°, front-up 30°. Along each direction the search steps by 0.05 m, then bisects past the last reached point to 1 cm.
- **Reach criterion:** the same `shared/workspace.is_reached()` as evaluate1 (error ≤ 0.01 m, no self-collision, torque ratio ≤ 1).

Results are saved in `results/evaluate2_<team>_<mode>_<time>/`; existing folders are never overwritten.

| File | Contents |
|---|---|
| `tables.md` | The three tables printed on screen (ready to paste into slides) |
| `evaluate2.csv` | Raw values per point and team (CoM, margin, payloads, 9 joint values) |
| `meta.json` | Mode, `report_ok` and `not_reportable_reasons`, teams, run seed, common grid indices, settings, `contract_hash`, `shared_code_hash`, `model_hashes` |

`report_ok` is `true` only when **all** of these hold: team mode (the teams' `solve()` through MoveIt), every requested
common goal was reached by every team, and the max-reach point was found in all five directions for every team.
Otherwise `not_reportable_reasons` says what is missing.

---

## Metric definitions

All values are in the `base_stand` frame and **static** (zero velocity and acceleration).

| Metric | Definition |
|---|---|
| **CoM** | Mass-weighted mean of the centers of mass of all links (base, lift, left arm and head included). `Σ mᵢ·pᵢ / M` |
| **ZMP margin** | Statically, the ZMP is the ground projection of the CoM. Distance to the nearest edge of the support polygon (inside +); % is relative to the margin at the polygon center (25.4 cm). |
| **Support polygon** | Convex hull of the ground-contact vertices of the URDF root link (`base_stand`) collision mesh (about 51 × 51 cm) |
| **Tipping payload** | Mass m held at the grasp point at which the combined CoM reaches the polygon edge. "no tipping" if the grasp point is above the footprint |
| **Torque-limited payload** | Smallest m at which any joint reaches `|τ| > effort`, and that joint. Torque uses the same model as `shared/dynamics.py`. |
| **Grasp point** | 12 cm below the origin of the measurement point `right_hand_base` (wrist) in the hand frame (palm center). Set by `GRASP_OFFSET`. |

Tipping payload: with a payload, the combined CoM moves along the `CoM → grasp point` segment by `t = m / (M + m)`. With t* where it reaches the edge, `m = M · t* / (1 − t*)`.

---

## Why the results depend on the team implementation

Team 2 (`arm_torso`) has 9 joints, so **the same point can be reached with infinitely many postures**. How far the waist bends changes the CoM and the ZMP margin. In team mode, evaluate2 uses **the `IkResult.joints` returned by each team's `solve()` as is**, so when the team implementation (KDL result) changes, the evaluate2 results follow automatically and nothing needs to be adjusted.

`solve()` must return the full posture in `joints=q` in TODO 5. If it is empty, that point counts as not reached.

---

## Limits of the numpy mode (why it must not be reported)

- **No self-collision check.** In team mode, MoveIt checks it inside `solve()`.
- **The solution choice differs from KDL.** The damped-least-squares IK is run from several start points, and the waist gets a weight of 10 so that "the waist is barely used when the arm alone can reach" (`NP_WAIST_WEIGHT`).
- Use numpy results only to preview trends without ROS; use team-mode results for slides and the report.

## Other assumptions and limits

- **Static analysis.** The dynamic ZMP during fast motion (acceleration terms) is not included. In the worst posture the ZMP can reach the edge if the CoM accelerates forward at about 2.5 m/s² or more.
- **The base is assumed to stand on the floor, not bolted down.** In the simulator (SRDF `world_joint`) the base is fixed and cannot tip, so these values are computed from the URDF, not from the simulator.
- `lift_J` and the joints outside the group (left arm, neck, fingers) are at 0 rad.
- KDL in team mode cannot be seeded, so the max reach can vary by 1–2 cm between runs. Repeating 3 times, as in evaluate1, is recommended.

## Settings (top of `evaluate2.py`)

| Constant | Default | Meaning |
|---|---|---|
| `IK_MODE` | `"auto"` | `auto` / `team` / `numpy` |
| `N_COMMON` | 5 | Number of goals in Table 1 |
| `GRASP_OFFSET` | (0, 0, −0.12) m | Point where the payload is applied |
| `REACH_DIRS` | 5 directions | Directions for Tables 2 and 3 (azimuth, elevation) |
| `REACH_R_MIN/MAX/STEP/TOL` | 0.20 / 1.60 / 0.05 / 0.01 m | Max-reach search range and precision |
| `TEAM1_PREFILTER_M` | 0.70 m | Table 1 candidates farther than this from the shoulder are skipped (team1 cannot reach them) |
| `NP_WAIST_WEIGHT` | 10 | Waist weight, numpy mode only |

When the teams compare results, keep the settings unchanged and identical. All settings are recorded in `meta.json`.
