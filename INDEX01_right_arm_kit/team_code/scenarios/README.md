# Scenarios S1–S3: what we test, in plain words

> **The question.** The grid test (evaluate1) shows *how much farther* the hand reaches with the waist. The scenarios ask
> the next question: **when does using the waist actually pay off?** We put the robot at a table with a shelf, mark four
> spots, and reach them with the waist **locked**, **able to turn**, and **able to turn and bend**, measuring what each
> reach costs.

You do not need to know ROS or kinematics to read this page. Design details and every decision are in
[`SCENARIO_PLAN.md`](SCENARIO_PLAN.md); this page is the easy version.

---

## 1. The message, in one sentence

> The waist lets the hand reach spots the arm alone cannot, but **turning** and **bending** are good for different
> spots, both have a price (motor load, balance), and **an obstacle above the hand eats the benefit of bending first**.
> So the waist is worth using **only when the arm alone is not enough**.

| | Question | What our four spots show |
|---|---|---|
| evaluate1 (grid) | How much farther does the hand reach with the waist? | Reachable volume ×, max reach + (average over empty space) |
| **S1** free space | Which spots need the waist, and what does using it cost? | Near spots: the arm alone is enough, so the waist only adds cost. Far spots: the waist is needed, and we measure its price |
| **S2** table + shelf | Does the benefit survive real furniture? | On top of the shelf (open above): the benefit should stay. Under the shelf (closed above): the bent body must clear the board |
| **S3** pick and place | Does it hold while moving with a 0.5 kg box? | Where the arm alone gets stuck, and how balance and motor load change during the motion |

This answers three points of the midterm feedback: balance (ZMP margin in S1 and S3), obstacles (S2) and motion (S3).

## 2. The setup

![Layout A: targets on the shelf board](figures/layout_A_3d.png)

![Layout B: targets on the table under the shelf](figures/layout_B_3d.png)

*The real INDEX01 meshes, posed by the kit's URDF. Left: near spot reached with the arm only. Right: far spot reached with
the waist (preview postures).*

| Thing | Where it is | In everyday words |
|---|---|---|
| Robot | Base at the origin, facing +x (forward). +y is the robot's **left** | We use the **right** arm only |
| Table | Starts 10 cm in front of the robot base (x = 0.40 m), 60 cm deep, 1.5 m wide, **72 cm high** | An ordinary office desk pushed close to the robot |
| Shelf | A board over the back of the table: from x = 0.45 m to the back edge, **top at 1.10 m**, held by two side panels at the table ends, open at the back | A desk hutch: one shelf above the desk |
| Spots | Four, all on the robot's center line (y = 0, straight ahead), 15 cm above the surface they sit on | Where the **wrist** must be so the palm hovers right over a small box |

The table and the shelf are **the same for every spot**. Only the spots differ.

**Why 15 cm above the surface?** We assume the hand grabs from above (palm down). The palm is about 12 cm below the
wrist, so the wrist has to be 15 cm above the surface for the palm to hover over a 5 cm box.

## 3. The four spots (fixed, never move)

Side view, robot on the left:

```
   z
 1.25 m   wrist ·  A1 ·               A2 ·        <- on the shelf board (layout A)
 1.10 m         ┌────────────────────────────┐    <- shelf board (x 0.45 to 1.00)
 0.87 m   wrist · B1 ·                B2 ·        <- on the table, under the board (layout B)
 0.72 m   ┌─────┴────────────────────────────┤    <- table top
 robot    │ table                             │
          x = 0.40 0.46 0.52          0.80   1.00     (all on y = 0, straight ahead of the robot)
```

| Spot | x, y, z [m] | Sits on | Near or far | What it tests |
|---|---|---|---|---|
| A1 | 0.52, 0.00, 1.25 | shelf board | near | The arm alone reaches it: the **cost** of each condition, no benefit needed |
| A2 | 0.80, 0.00, 1.25 | shelf board | far | Too far for the arm alone; **turning** the waist is enough (the space above the shelf is open) |
| B1 | 0.46, 0.00, 0.87 | table, just under the board edge | near | The arm alone reaches it, in a space closed from above |
| B2 | 0.80, 0.00, 0.87 | table, under the board | far | Too far for the arm alone; turning is not enough, **bending** is needed, under a board |

The coordinates are fixed numbers in `scenario_config.py` (`POINTS`). If someone changes the furniture so that a spot no
longer sits where it should (on the board, or under it), the code stops with an error instead of silently moving the spot.

## 4. The three scenarios

| | What the robot does | What is different | What we learn |
|---|---|---|---|
| **S1 – Reach in free space** | Moves the wrist to each spot, one at a time | No furniture (only the spots in the air) | The baseline: which spots need the waist, and the price of using it |
| **S2 – Reach with the furniture** | Exactly the same task | The table and the shelf are really there; touching them is a failure | What the furniture takes away (compare S2 with S1) |
| **S3 – Pick and place** | Grasps a 0.5 kg box at each spot and carries it away (see below) | Motion and a payload | Whether the whole task works, where it fails, and how balance and motor load change **over time** (one plot per task) |

S3 is the **continuation of S2**: the hand first reaches the spot exactly as in S2 (with the furniture there), grasps the
box at the spot, then carries it away. So every task **goes to its spot and moves from there**. What differs is how the box has to come out:

| Task | From → to | Motion |
|---|---|---|
| T-A1 | A1 → handover spot | Grasp on the shelf, lift 5 cm, pull back to the handover spot in front of the chest (0.30, 0, 1.25), lower 5 cm |
| T-A2 | A2 → handover spot | The same, but far: reaching in and pulling back over the board needs the waist |
| T-B1 | B1 → front spot | Grasp under the board, lift 2 cm, slide out below the board to the front spot (the strip of table in front of the board, x = 0.425 m), put down |
| T-B2 | B2 → front spot | The same, but far: the bent body must stay clear of the board while sliding out |

Layout A does not lower the box to the table: the fingers reach about 20 cm ahead of the wrist and would sweep through
the board edge on the way down.

Each motion has five phases: **reach → grasp → lift → transfer → place**. For every task the script draws one plot with
time on the x axis: the **ZMP margin** on top and the **max torque ratio** (with the box after the grasp) below, one line
per condition, the phases shaded. A condition that fails stops there, marked with ×.

## 5. The three conditions ("how much of the waist may the robot use")

The robot's waist has two motors: **yaw** turns the upper body left/right (like turning to look behind you) and **pitch**
bends it forward (like bowing).

| Condition | Waist | Who provides it | Everyday picture |
|---|---|---|---|
| **arm_only** | Locked straight | Team 1's `solve()` | Standing stiff, only the arm moves |
| **arm+yaw** | May **turn**, may not bend | Team 1's arm solver, tried with the body turned 0°, ±15°, …, ±90° (smallest turn that works is kept) | Twisting at the waist |
| **arm+waist** | May turn **and** bend | Team 2's `solve()` | Leaning over the desk |

Team 1 measures arm_only and arm+yaw; Team 2 measures arm+waist. Nobody needs to edit anything for this: the scripts
call the teams' `solve()` as it is.

## 6. When does a spot count as "reached"?

All of these must be true (the same rule as the grid test):

1. The wrist is within **1 cm** of the spot.
2. The robot does not hit **itself**.
3. In S2: the robot does not hit the **table** or the **shelf**.
4. No motor needs more torque than it can give (**torque ratio ≤ 100 %**).

When a spot is not reached, the reason is recorded (no IK solution, too far, self-collision, table collision, shelf
collision, torque limit), so we can explain *why* a condition fails.

## 7. The four numbers we report

One **gain** and three **costs**:

| Number | What it means | Better when |
|---|---|---|
| **Success rate** [%] | How many of the 4 spots were reached (also per layout A, B) | Higher |
| **Computation cost** [ms] | How long the IK took to find the posture | Lower |
| **Torque cost** [%] | The most loaded motor, as a share of its limit (and which motor) | Lower |
| **ZMP margin** [%] | How far the robot is from tipping over. 100 % = balance point in the middle of the base, 0 % = on the edge | Higher |

**Fair comparison:** the success rate uses all 4 spots. The three costs are averaged **only over the spots that all three
conditions reached** (A1 and B1, the near spots), so an easy spot is never compared with a hard one. The costs at the far
spots are shown per spot in a second table.

## 8. What we expect (preview, not yet the real result)

A quick check without MoveIt (the kit's numpy IK, no self-collision check):

| Spot | arm_only | arm+yaw | arm+waist | Meaning |
|---|:-:|:-:|:-:|---|
| A1, B1 | ✓ | ✓ | ✓ | The arm alone is enough: the waist adds nothing here |
| A2 | ✗ | ✓ (turn 60°) | ✓ (turn 27°, bend 22°) | Turning is enough when the space above is open |
| B2 | ✗ | ✗ | ✓ (turn 32°, bend 34°) | Only bending reaches it; the upper arm passes **0.3 cm** from the shelf board |

In the preview the furniture did not block any spot (S2 = S1 in success), but B2 passes the board with less than 1 cm to
spare. In S3 (preview) the difference shows up in the motion: T-A1 and T-B1 complete in every condition with a dynamic ZMP
margin of 67–80 %; T-A2 completes only with arm+waist (arm+yaw hits the shelf while pulling back) and its ZMP margin drops
to 41 %; T-B2 completes only with arm+waist, with the ZMP margin down to **32 %** and the torque ratio up to 27 %: the
waist pays off there, at a clear price in balance. Two outcomes of the real measurement are both meaningful:
- **B2 fails in S2:** the furniture removes the benefit of bending.
- **B2 succeeds in S2:** the benefit stays, but with almost no clearance and a higher cost.

The real numbers come from the team-mode run with both teams' `solve()`.

## 9. How to run

You normally do not start anything here yourself:

- **Team members:** `bash team_code/team1/run_team1_all.sh` (or `team2/…`) runs S1 and S2 for your own conditions.
- **Integrator (Dongwoo Kim's laptop):** `bash team_code/final/run_final_all.sh` runs everything for the report, 3 seeds.

To run only the scenarios (from the `team_code` folder, `move_group` running):

```bash
python3 scenarios/run_scenarios.py --team both          # all three conditions (needs both teams' solve())
python3 scenarios/run_scenarios.py --team team1         # arm_only + arm+yaw
python3 scenarios/run_scenarios.py --mode numpy         # preview without ROS — never report these values
python3 scenarios/run_s3.py --team both                 # S3: the four tasks over time, one plot per task
```

The results go to `results/scenarios_<team>_<mode>_<time>/`:

| File | What to look at |
|---|---|
| `tables.md` | **Start here.** Table A: the 4 numbers × conditions for S1 and S2 (success also per layout). Table B: each spot, each condition (reached or why not, waist angles, costs) |
| `points.csv` | The same values as raw numbers, one row per spot × condition × scenario |
| `meta.json` | Settings, seed, furniture, model and code hashes, and `report_ok` (true only for a complete team-mode run with `--team both`) |

S3 goes to `results/s3_<team>_<mode>_<time>/`: `figures/s3_<task>.png` (one plot per task) and `figures/s3_all_tasks.png`
(all four side by side), `tables.md` (per task: phase × condition with duration, max torque, min ZMP), `timeseries.csv`
and `phases.csv` (raw values).

## 10. See the furniture and the spots in RViz

With RViz running (`ros2 launch idx_robot_moveit_config demo.launch.py`):

```bash
bash team_code/scenarios/show_in_rviz.sh            # furniture + A1, A2, B1, B2 (Ctrl+C to stop; the drawing stays)
bash team_code/scenarios/show_in_rviz.sh --tasks    # + blue S3 task paths
```

| You see | Meaning |
|---|---|
| See-through wooden boxes | The table, the shelf board and its two side panels (same size and place as in S2) |
| Coloured balls with names | The spots at wrist height. **Green** = the arm alone reaches it, **orange** = turning the waist is enough, **red** = bending is needed (preview) |
| Dotted line and light-blue cube under each ball | The 5 cm box to grasp, standing on its surface. The ball is where the **wrist** must be to grab it from above, which is why it floats 15 cm above the surface |
| Blue paths `T-A1` … `T-B2` (with `--tasks`) | The S3 tasks of section 4: each starts at its spot; the white balls are the handover and front spots |

The colour legend is printed in the terminal, not in RViz: labels in RViz are kept to one word, because RViz with
software rendering (`LIBGL_ALWAYS_SOFTWARE=1`) spreads multi-word labels apart.

It is only a drawing: nothing is measured and nothing changes. The display "Scenario (table, shelf, points)" is already in
the kit's RViz config; if you built the workspace before, rebuild once (`colcon build`) or add it by hand:
*Add → By topic → `/scenario_markers` → MarkerArray*.

**Want the arm to plan around the furniture in the MotionPlanning panel** (for example to record a video)? Add
`--furniture-collision`. This puts the furniture into MoveIt's planning scene. **Remove it before measuring** with
`bash team_code/scenarios/show_in_rviz.sh --clear`; otherwise it would count as a collision in evaluate1. The environment
check (`check_env.py`) reports leftover furniture as `FAIL`, so the run scripts stop instead of measuring wrong.

## 11. Questions people ask

**Why the wrist and not the fingertips?** The kit contract measures the wrist (`right_hand_base`). It does not move when
the wrist rotates, so bending the wrist cannot fake a longer reach.

**Why fixed spots instead of random ones?** So that every condition, every team and every repetition is tested on exactly
the same task. Any difference then comes from the condition, not from luck.

**Why all spots on one line?** The robot's center line keeps the comparison simple: near and far differ
only in distance, and A and B only in what is above the hand.

**Reaching the spot = grasping the box?** Not quite. The IK matches the wrist *position* only, not the hand direction.
"Reached" means "a grasping posture exists". The real grasp, with the hand pointing down, is S3.

**Why does arm+yaw try several angles?** A "turn only" mode would need a new robot group, which would change the robot
files and break the comparison with evaluate1. So the arm solver is called with the body turned to fixed angles instead.
This sends several IK requests per spot (the report must say so), and its computation cost is the total over all tries.

**Why not a deeper table, so the waist matters more?** With the waist the wrist reaches about 0.90–0.95 m at these
heights, so a deeper table would add space nobody can reach. The far spots already sit where only the waist helps.

## 12. Files in this folder

| File | Role |
|---|---|
| `README.md` | This page |
| `SCENARIO_PLAN.md` | Full design: decisions, furniture, grasp height, spots, metrics, table layout, status |
| `scenario_config.py` | **The only place** where the furniture, the spots, the box and the S3 tasks are defined |
| `run_scenarios.py` | Measures S1 and S2 (three conditions × four spots) |
| `run_s3.py` | Measures S3 (four tasks × three conditions over time) and draws one plot per task |
| `show_in_rviz.py`, `show_in_rviz.sh` | Draws the furniture and the spots in RViz (display only) |
| `scenario_geom.py` | Geometry helpers from the collision meshes (figures and preview) |
| `plot_scenario_layout.py` | Redraws the 2D figures (`python3 scenarios/plot_scenario_layout.py`) |
| `figures/` | Figures for the slides: 3D renders of layouts A and B, top view, side view, both views |
| `scenario_layout.png` | Combined 2D figure used in `SCENARIO_PLAN.md` |
