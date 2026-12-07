# Scenarios S1–S3 and evaluation metrics (response to the midterm feedback)

> New to the scenarios? Read [`README.md`](README.md) first: the same plan in plain words, with pictures.

The project compares **arm only** with **arm + waist** in reach and cost. The grid experiment (evaluate1, 2,145 goals)
answers *how much farther* the waist lets the hand reach. The scenarios answer the next question: **when does using the
waist pay off?** They add **four fixed targets** at a table with a shelf, **three conditions** and **four common metrics**.

| File | Contents |
|---|---|
| `scenario_config.py` | Furniture, target points A1–B2, object, S3 tasks. Every scenario shares these values, so change them only here |
| `run_scenarios.py` | **S1 and S2 measurement script** (3 conditions × 4 points, prints Tables A and B) |
| `run_s3.py` | **S3 measurement script** (4 tasks × 3 conditions over time, Table D and one plot per task) |
| `show_in_rviz.py`, `show_in_rviz.sh` | Draws the furniture and the targets in RViz (display only, see `README.md` section 10) |
| `scenario_geom.py` | Geometry helpers based on the collision meshes (shared by the figures and the numpy preview) |
| `plot_scenario_layout.py` | Draws the 2D layout figures (`python3 scenarios/plot_scenario_layout.py` from `team_code`) |
| `scenario_layout.png` | Robot, furniture, targets and S3 task paths (side view + top view), used in this document |
| `figures/` | **Figures for the slides** (see section 9) |
| `../evaluate2/` | Stability evaluation (CoM, ZMP margin, tipping payload, torque-limited payload) |
| `../HOW_TO_RUN.md` | How to run everything with one script per team |

---

## 0. Message and decisions

**Message of S1–S3.** The waist lets the hand reach targets the arm alone cannot, but turning (yaw) and bending (pitch)
serve different targets, both have a price (torque, ZMP margin), and an obstacle above the hand removes the benefit of
bending first. The waist is worth using only when the arm alone is not enough.

| Scenario | Question | Answer it gives |
|---|---|---|
| S1 free space | Which targets need the waist, and what does using it cost? | Distance condition |
| S2 table + shelf | Does the benefit survive real furniture? | Environment condition |
| S3 pick and place | Does it hold during a motion with a payload? | Motion condition |

Decisions (team discussion, 2026-12-07):

| # | Item | Decision |
|---|---|---|
| 1 | Furniture | Table (front edge 10 cm from the base, 1.5 × 0.6 m, top **0.72 m**) with a **shelf board over its back part** (x 0.45–1.00 m, top **1.10 m**), two side panels at the table ends, open back. **The same furniture for every target**; only the targets move |
| 2 | Targets | **A1, A2 on the shelf board** (layout A) and **B1, B2 on the table under the board** (layout B), on the robot's center line y = 0 (straight ahead). "1" = near (arm alone reaches), "2" = far (the waist is needed). Old points P1–P6 removed |
| 3 | Table size | Kept: with the waist the wrist reaches about 0.90–0.95 m at these heights, so a deeper table would only add unreachable space |
| 4 | Obstacle-aware workspace (feedback item 3) | Not added as an experiment. **Explained as a concept in the slides** (box below) |
| 5 | Separating waist yaw and waist pitch | **Only in the S1–S3 measurements**, three conditions: arm_only / **arm+yaw (yaw only, pitch locked at 0°)** / arm+waist |
| 6 | Reach criterion | **Wrist (`right_hand_base`) position**. Error ≤ 1 cm, no self-collision or furniture collision, torque ratio ≤ 1 |
| 7 | Measurement method | Each team implements and shares `solve()`. The scripts call **both teams' `solve()` as is** (no team code needs editing) |
| 8 | Fixed-waist baseline (Notion 2-2) | Waist **pitch** fixed at 0°, 15°, 30° with the waist **yaw free** (`tools/waist_sweep.py`) |
| 9 | Repetitions | 3 seeds (20261127, 58217, 93604); every table reported as **mean ± std** |
| 10 | Integrator PC | **Dongwoo Kim's laptop**; reported values come from `final/run_final_all.sh` on it |
| 11 | S3 | **Continuation of S2**: one task per target; the hand reaches the target (as in S2), grasps there and carries the box away (reach → grasp → move). Layout A carries the box back to a handover spot in front of the chest, layout B slides it out to the front spot on the table (section 5). Measured over time by `run_s3.py`, one plot per task |

> **For the slides: obstacle-aware workspace (concept only)**
> Removing from the workspace the space occupied by the furniture, and the points whose reaching posture collides with
> it, gives the obstacle-aware workspace. The waist's reach gain comes mainly from the space **in front and below**,
> exactly where a table and a shelf sit. In this study the obstacle condition is evaluated with fixed targets on and
> under the shelf (A1–B2) instead of a volume.

## 1. Scenario summary (for team sharing)

| Scenario | Task | Targets | What changes | What it shows | Pass criterion |
|---|---|---|---|---|---|
| **S1** Point reach | Reach each fixed target | A1, A2, B1, B2 | Nothing (free space), baseline | Which targets need the waist, and its cost | Position error ≤ 1 cm, no self-collision, torque ratio ≤ 1 |
| **S2** Reach with furniture | Reach the same targets | Same | Table + shelf present | What the furniture takes away (S2 − S1) | S1 criterion + no collision with the table or the shelf |
| **S3** Pick and place | From each target, carry a 0.5 kg cube away (A: handover spot, B: front spot) | T-A1, T-A2, T-B1, T-B2 | Motion + payload | In which phase arm_only fails; dynamic ZMP and torque | All 5 phases succeed; no collision; torque ratio ≤ 1 with payload; dynamic ZMP margin > 0 |

**Conditions (S1–S3 only):** arm_only (waist locked) · arm+yaw (waist yaw only, pitch locked at 0°) · arm+waist (yaw and pitch free).
**Common metrics (all scenarios):** task success rate, computation cost, torque cost, ZMP stability margin.
**Fairness rules:** the same targets and furniture in every scenario; success rate over all targets; the three cost metrics only over targets that **all conditions** reach (the near targets A1, B1).
**Target roles:** A1, B1 = the arm alone reaches · A2 = turning the waist (yaw) is enough · B2 = bending the waist (pitch) is needed.

---

## 2. Furniture (obstacles, fixed in S2 and S3)

| Part | Value | Reason |
|---|---|---|
| Table front edge | x = 0.40 m | 10 cm from the front of the base (x = 0.30 m) |
| Table | x 0.40–1.00, y −0.75 to +0.75, top 0.72 m, solid to the floor | Standard desk height, below the base top (0.77 m) and the waist axis (0.945 m); most conservative model |
| Shelf board | x 0.45–1.00, full width, 1.08–1.10 m | Over the back of the table: targets can sit on it (layout A) or under it (layout B) |
| Side panels | 2 cm, at y = ±0.75, from the table top to the board | Hold the board, far from the targets |
| Back panel | none | The far targets would otherwise be decided by the fingers touching the back panel, not by the arm or the waist |

In S2 every box is added to the MoveIt PlanningScene as its own collision object (`OBSTACLES` in `scenario_config.py`).

## 3. Measurement point and grasp assumption (meaning of the wrist target height)

The reach target is the **wrist** (origin of `right_hand_base`). This is the measurement point fixed by the kit contract.
It does not move when the wrist rotates, so bending the wrist cannot inflate the reach.

The target height assumes a **top grasp**. With the hand pointing down, the palm center is about 12 cm below the wrist,
so the wrist must be **15 cm above the surface** for the palm to sit right above a 5 cm box.

| Part | Layout A (shelf board 1.10 m) | Layout B (table 0.72 m) |
|---|---|---|
| Wrist = IK target | 1.25 m | 0.87 m |
| Palm center | about 1.13 m | about 0.75 m |
| Box center (5 cm cube) | 1.125 m | 0.745 m |
| Surface | 1.10 m | 0.72 m |

- **It is an exact target, not a minimum.** A lower wrist would push the palm through the surface; a higher wrist would leave the palm above the box.
- **It is a necessary condition for grasping, not a sufficient one.** The IK matches position only (`position_only_ik: true`), so reaching a target does not guarantee that the hand points down. In S1 and S2, "reached" means "a candidate grasping posture exists". The grasp itself, including hand orientation, is checked in S3.

**Sentence for the slides:** Reach was judged assuming a top grasp: the wrist must reach the position (surface + 0.15 m)
that puts the palm right above the object. This is a necessary condition for grasping; the full grasp, including hand
orientation, is checked in S3.

## 4. Target points (common to all scenarios)

The targets stay **fixed** across scenarios and the furniture never moves, so any difference between scenarios can be
attributed to the condition. All targets are on the robot's center line (y = 0, straight ahead).

How they were chosen (kit numpy IK, center line, no furniture): arm_only reaches up to x ≈ 0.59 m at z = 1.25 m
and x ≈ 0.49 m at z = 0.87 m; arm+waist reaches up to x ≈ 0.92–0.97 m. arm+yaw (turning only) reaches B2 at x = 0.78 m
with 90° of yaw, so B2 sits at 0.80 m where only bending helps. Near targets sit inside the arm_only limit with a
margin, far targets well beyond it and inside the arm+waist limit.

| Target | x [m] | y [m] | z [m] | On | arm_only | arm+yaw | arm+waist | Role |
|---|---|---|---|---|---|---|---|---|
| A1 | 0.52 | 0.00 | 1.25 | shelf board | reach | reach | reach | Near, cost comparison |
| A2 | 0.80 | 0.00 | 1.25 | shelf board | fail | reach (yaw 60°) | reach (yaw 27°, pitch 22°) | Far, **yaw** effect (open above) |
| B1 | 0.46 | 0.00 | 0.87 | table, just under the board edge | reach | reach | reach | Near, cost comparison |
| B2 | 0.80 | 0.00 | 0.87 | table under the board | fail | fail | reach (yaw 32°, pitch 34°) | Far, **pitch** effect (closed above) |

These results come from the `run_scenarios.py --mode numpy` preview (no self-collision check, furniture collision
approximated with the meshes). **They must be confirmed in team mode (MoveIt).**

**Findings from the preview**
- Success rate: arm_only 50 % (A1, B1), arm+yaw 75 % (+A2), arm+waist 100 %, in both S1 and S2.
- The furniture blocked no target in the preview, but B2's posture passes the shelf board with **0.3 cm** to spare
  (upper arm), A1 and A2 with 4–5 cm. The real measurement decides between two meaningful outcomes: B2 fails in S2 (the
  furniture removes the benefit of bending) or succeeds with almost no clearance and a higher cost.
- The conclusion splits cleanly: **turning reaches far targets in open space, bending is needed under the shelf.**

## 5. Object and S3 tasks

| Item | Value |
|---|---|
| Object | 5 cm cube, 0.5 kg (mass included in torque and ZMP) |
| Rule | **S3 continues S2**: the hand reaches the target (the S2 posture, furniture present), grasps the box there, then moves it from the target. So S3 includes the S2 reach and adds the motion |
| Handover spot | (0.30, 0, 1.25): in front of the chest at the shelf target height, where layout A brings the box. Lowering it to the table instead would sweep the fingers (about 0.2 m ahead of the wrist, the hand orientation being free) through the board edge |
| Front spot | (0.425, 0, 0.87): the strip of table in front of the shelf board, where layout B puts the box down |
| T-A1 | A1 → handover spot: grasp on the shelf, lift 5 cm, pull back, lower 5 cm (near) |
| T-A2 | A2 → handover spot: the same, far: reaching in and pulling back over the board needs the waist |
| T-B1 | B1 → front spot: grasp under the board, lift 2 cm, slide out below the board, put down (near) |
| T-B2 | B2 → front spot: the same, far: the bent body must stay clear of the board while sliding out |
| Phases | reach → grasp → lift → transfer → place |
| Waypoints | `task_path()` in `scenario_config.py` (for the figures and RViz; the planner chooses the real path) |
| Velocity scaling | 0.5 (MoveIt `max_velocity_scaling_factor`, same for every condition) |
| Trajectory sampling | 10 ms (for the dynamic ZMP) |

![scenario layout](scenario_layout.png)

The outlines in the figure are reference postures of arm+waist reaching A2 (purple) and B2 (coral) (numpy IK). The actual
postures come from Team 2's `solve()`.

---

## 6. Four common metrics

The project question is **"how much more can the robot do with the waist, and what does it cost?"**. The metrics are
therefore **one gain and three costs**, applied identically to all three scenarios.

| # | Metric | Definition | Why this metric |
|---|---|---|---|
| 1 | **Task success rate** [%] (gain) | Share of targets (tasks) that pass every criterion; also per layout A, B | The purpose of adding the waist is to complete more tasks. It extends the `is_reached()` rule of evaluate1, so the criterion stays consistent |
| 2 | **Computation cost** [ms] | IK solve time of successful targets (planning time in S3) | Going from 7 to 9 joints enlarges the search space, and a real robot must solve in real time |
| 3 | **Torque cost** [%] | Max torque ratio `max |τᵢ| / τᵢ,max` and the joint | The waist carries the whole upper body (about 38 kg). As a ratio it is comparable across motor sizes, and it uses the same criterion as the contract's reach rule (≤ 1) |
| 4 | **ZMP stability margin** [%] | Distance to the support polygon edge ÷ margin at the center (25.4 cm) | Bending the waist moves the center of mass forward and creates a tipping risk. Direct answer to feedback item 1 |

**Not metrics:** self-collision and furniture collision are "pass or fail", not "how much", so they belong to the
**criterion** of metric 1. The failure causes (IK failure, position error, self-collision, table collision, shelf
collision, torque limit) are still recorded separately to explain why a condition fails.

**Fairness rules**
- Success rate is computed over **all targets (4)**, and per layout (2 each).
- The three cost metrics are averaged **only over targets reached by all three conditions (A1, B1)**. Including far targets that only the waist conditions reach would inflate their cost. The costs at the far targets are shown in the per-point table (Table B).
- We do not assume that the waist conditions always cost more computation; more joints can also make a solution easier to find.
- **The computation cost of arm+yaw has a different nature.** It tries several yaw angles (section 8), so the total time over all attempts is recorded. A footnote in the table states this.
- Every condition uses the same targets, furniture, velocity scaling and object.

---

## 7. Result table layout

### Table A. S1/S2 main table (every cell is the value of one static posture)

| Metric | S1 arm_only | S1 arm+yaw | S1 arm+waist | S2 arm_only | S2 arm+yaw | S2 arm+waist |
|---|---|---|---|---|---|---|
| Task success rate [%] ↑ | | | | | | |
| layout A success [%] | | | | | | |
| layout B success [%] | | | | | | |
| Computation cost [ms] ↓ | | | | | | |
| Torque cost [%] ↓ | | | | | | |
| ZMP stability margin [%] ↑ | | | | | | |

- In the slides, merge the scenario name across the top and put the three conditions below it (two-row header).
- Bold the best value in each scenario. Write the number of targets (n = 4) next to the scenario name.
- How to read it: **arm+yaw − arm_only = yaw effect**, **arm+waist − arm+yaw = pitch effect**, **S2 − S1 = cost of the furniture**, **layout A vs B = open vs closed above**.
- Preview success rates: in both S1 and S2, arm_only 50 % (2/4), arm+yaw 75 % (3/4), arm+waist 100 % (4/4).

### Table B. Per-point results (S1 and S2 each)

Rows are A1, A2, B1, B2 (with layout, surface and expected role) and columns are the three conditions. A reached cell
shows the computation time, max torque ratio, ZMP margin and waist yaw/pitch angles; a failed cell shows the failure
cause. `run_scenarios.py` produces it automatically.

### S3 only (kept separate because motion is involved)

S3 evaluates a whole motion, not one posture, so it is not mixed into the main table.

**Figure C. Time-axis plot (each task)**
- x axis: time [s], phases shaded in the background
- y axis, top: ZMP stability margin [%] (dynamic); bottom: max torque ratio [%] (with payload)
- One line per condition, overlaid. A line stops at the time a condition fails
- Can be shown side by side with the motion video, synchronized in time

**Table D. Phase summary (each task)**

| Phase | Success (per condition) | Planning time [ms] | Max torque ratio [%] | Min ZMP margin [%] |
|---|---|---|---|---|
| reach | | | | |
| grasp | | | | |
| lift | | | | |
| transfer | | | | |
| place | | | | |
| **Total** | All phases succeed | Sum | Max | Min |

`run_s3.py` produces Table D and Figure C for every task (`figures/s3_<task>.png`, `figures/s3_all_tasks.png`).

**How the S3 motion is built** (same for every condition): the grasp posture comes from the same solver as S1/S2; the
wrist path (`task_path()`) is sampled every 1 cm and each sample is solved by IK warm-started from the previous one
(MoveIt `/compute_ik` with the condition's group in team mode), so the joints move continuously; the hand comes in by
the same route it leaves by (the chain continued to a ready posture, reversed); each phase is timed with a minimum-jerk
profile whose peak joint speed is 0.5 × the URDF limit; every 10 ms the torque ratio (with the box at the palm after
the grasp) and the dynamic ZMP (cart-table model, positions smoothed over 90 ms before differentiating) are computed.
A condition that collides, jumps between IK branches, exceeds the torque limit or loses the path stops there.

**S3 preview (numpy):** T-A1 and T-B1 complete in all conditions; T-A2 completes only with arm+waist (arm+yaw hits the
shelf while pulling back; min dynamic ZMP margin 41 %); T-B2 completes only with arm+waist (min dynamic ZMP margin 32 %,
max torque ratio 27 %).

The metric names are the same as in the main table; only the rows become phases. The cost metrics of S3 use **the worst
moment of the trajectory** (max torque, min ZMP margin), which keeps the same meaning as in S1 and S2.

---

## 8. S1/S2 measurement script (`run_scenarios.py`)

**Normally you do not run it directly; use the run scripts** (`../HOW_TO_RUN.md`): team members run
`team1/run_team1_all.sh` or `team2/run_team2_all.sh` for their own conditions, and the integrator runs
`final/run_final_all.sh` (or `compare/run_compare_all.sh` for one seed) for all three conditions.

To run it directly, run from the `team_code` folder. Choose the conditions with `--team team1` (arm_only + arm+yaw),
`--team team2` (arm+waist) or `--team both` (default, all three).

```bash
python3 scenarios/run_scenarios.py              # team mode if move_group is running and solve() is implemented
python3 scenarios/run_scenarios.py --mode numpy # preview without ROS (do not report)
```

| Condition | How the joint values are obtained |
|---|---|
| arm_only | Team 1 `Team1ArmOnlyIk.solve()` as is |
| arm+yaw | IK with the `arm_only` group while the waist yaw is set to 0°, ±15°, …, ±90° in turn (pitch 0°; `tools/waist_sweep.py`, shared with the fixed-waist baseline). The first angle that passes the criterion (= the smallest rotation) is kept |
| arm+waist | Team 2 `Team2ArmTorsoIk.solve()` as is |

- **S2:** the table, the shelf board and the two side panels are added to the MoveIt PlanningScene as boxes, and the same `solve()` is called. The IK uses `avoid_collisions=True`, so it avoids them automatically. They are removed after the measurement.
- **Separating collision causes:** a contact pair returned by `/check_state_validity` that includes the table is recorded as a table collision, one with a shelf part as a shelf collision, any other as a self-collision.
- **Why arm+yaw is built this way:** a new "yaw only" group in the SRDF would change `model_hashes` and evaluate1 comparisons would be refused. So the SRDF is unchanged and the yaw angle is swept instead. This sends several IK requests per target, unlike the "one IK request per goal" rule; the report must state this.
- **Output:** `results/scenarios_<team>_<mode>_<time>/` with `tables.md` (Tables A and B), `points.csv` (raw values and joint values per point) and `meta.json` (settings, furniture, summary, hashes). Existing folders are never overwritten.
- **Requirement on team code:** `solve()` must return the full posture in `joints=q` (TODO 5).

## 9. Figures for the slides (`figures/`)

| File | Contents |
|---|---|
| `figures/layout_A_3d.png` | 3D render of the real INDEX01 meshes at the furniture: A1 reached with arm_only, A2 with arm+waist (preview postures) |
| `figures/layout_B_3d.png` | The same for B1 and B2 |
| `figures/scenario_side_view.png` | Side view: robot, table, shelf board, targets with their boxes, S3 task paths, reference postures for A2 and B2 |
| `figures/scenario_top_view.png` | Top view: robot, furniture, targets, arm_only reach at both target heights |
| `figures/scenario_layout_both_views.png` | Both 2D views side by side |

If the targets or the furniture change, regenerate the 2D figures with `python3 scenarios/plot_scenario_layout.py`.
The 3D renders were made from the kit's visual meshes posed by the URDF (trimesh + matplotlib, outside the kit).

## 10. Status and remaining work

| Item | Status |
|---|---|
| Furniture, targets, object, tasks (`scenario_config.py`) | Done |
| Layout figures, 3D renders and slide figures | Done |
| Stability metrics (ZMP, torque, ...) | Done (`evaluate2/`) |
| S1/S2 measurement script (3 conditions, table + shelf) | Done (`run_scenarios.py`). Checked with the numpy preview. **Team mode runs once the teams' `solve()` is available** |
| RViz display of the furniture, targets and S3 paths | Done (`show_in_rviz.sh`) |
| One-command run scripts per team and for the comparison | Done (`../HOW_TO_RUN.md`) |
| S3 measurement script | Done (`run_s3.py`): one plot per task over time. Checked with the numpy preview. The hand orientation is free (position-only IK, as in S1/S2); a top-grasp orientation constraint can be added later |
| Motion video | To do: run an S3 task and record RViz (`show_in_rviz.sh --tasks --furniture-collision` draws the furniture and the targets) |

**Rules for the implementation**
- Do not edit `shared/`. Scenario code lives in this folder.
- Do not change `kinematics.yaml` (`position_only_ik: true`) or the SRDF. Changing them changes `model_hashes` and evaluate1 comparisons are refused. The hand orientation of S3 (top grasp) is handled as a path constraint in planning, or by recording the orientation error.
