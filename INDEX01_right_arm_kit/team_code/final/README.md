# Final measurement — run from Dongwoo Kim's laptop

> **Integrator PC: Dongwoo Kim's laptop** (MacBook, Ubuntu 24.04 VM, ROS 2 Jazzy). Every reported value comes from
> `run_final_all.sh` on this machine. The label is set in `final_config.py` (`INTEGRATOR_PC`) and is printed at the top
> of every `FINAL_RESULTS.md`, together with the host name of the machine that actually ran it.

One command runs everything Notion 2-2 asks for (except the written report and the RViz video) plus the midterm-feedback
additions, using both teams' `solve()` as they are, and saves all results on this laptop.

```bash
ros2 launch idx_robot_moveit_config demo.launch.py          # terminal 1
bash team_code/final/run_final_all.sh                       # terminal 2: full run (about 1.5 h)
bash team_code/final/run_final_all.sh --quick               # skip the 0.05 m grid runs (about 45 min)
bash team_code/final/run_final_all.sh --preview             # without ROS: pipeline check only, do not report
```

Plots need matplotlib: `sudo apt install python3-matplotlib` (without it, tables are still written).

## What it measures (3 seeds, every value reported as mean ± std)

| # | Measurement | Notion 2-2 item | Output |
|---|---|---|---|
| 1 | evaluate1 on the contract grid (2,145 goals), team1 and team2 | results table, success-by-distance, self-collisions | Sections 1–3 |
| 2 | Self-collision clearance of reached postures | "self-collision margin" analysis | Section 1 |
| 3 | Tolerance sensitivity 0.5 / 1 / 2 / 5 cm (same runs re-judged) | required | Section 4 |
| 4 | Grid sensitivity 0.05 m (15,225 goals) | grid convergence | Section 5 |
| 5 | Fixed-waist baseline: pitch 0° / 15° / 30°, **yaw free** | second baseline ("union of fixed angles vs solving together") | Section 6 |
| 6 | evaluate2: CoM, ZMP margin, tipping and torque-limited payload | midterm feedback 1 | Section 7 |
| 7 | Scenarios S1 / S2, three conditions | midterm feedback 2–3 | Section 8 |
| 8 | Scenario S3: pick and place from each point, ZMP and torque over time (one plot per task, seeds overlaid) | midterm feedback 1, 3 | Section 8b |
| – | Notion completion checklist | | Section 9 |

Not included (manual): the RViz2 video of a goal reached only with the waist, and the report paragraph on whole-body control.

## Output: `results/final_<time>/`

```
final_<time>/
├─ FINAL_RESULTS.md        all tables (mean ± std), figures, run conditions, Notion checklist
├─ run_info.json           integrator label, host name, user, seeds, start and end time
├─ report_status.json      REPORTABLE or not, the reasons, refused comparisons, seeds used per section
├─ figures/                success_by_distance.png, tolerance_sensitivity.png, fixed_waist_union.png
├─ tables/                 every table as CSV (for slides)
├─ e1/seed_<s>/            team1, team2 (+ joints.csv, clearance.json), grid005_team*, fixed_pitch_00/15/30
├─ evaluate2/seed_<s>/     tables.md, evaluate2.csv, meta.json
├─ scenarios/seed_<s>/     tables.md, points.csv, meta.json
└─ s3/seed_<s>/            tables.md, timeseries.csv, phases.csv, figures/s3_<task>.png, meta.json
```

## Can I report these numbers? (report status)

The aggregation checks every run **before** it writes a table. The answer is printed at the top of `FINAL_RESULTS.md`,
in the terminal, and in `report_status.json`:

| You see | Meaning | Exit code |
|---|---|---|
| **REPORTABLE** | Every check passed. These are the numbers for the report | 0 |
| **NOT REPORTABLE** + a list of reasons | The tables are written so you can look at them, but **do not report them**. Fix the listed reasons and run again | 1 |
| `[aggregate] ERROR:` lines | A comparison was refused; that seed is **left out of every table** | 1 |

A seed is **left out** when `compare_teams` refuses its two evaluate1 results (different goals or coordinates, different
`contract_hash` or `shared_code_hash`, different robot model files, a `results.csv` that stopped midway), or when its
fixed-waist runs are incomplete. The line "Seeds used per section" shows which seeds each table really contains.

The run is **NOT REPORTABLE** when any of these holds:

- it was a `--preview` run, or evaluate1 ran with `LIMIT` (not the full 2,145 goals), or `FINAL_SEEDS` overrode the seeds;
- an evaluate1 result is a mock run, or fewer seeds than configured passed the comparison;
- evaluate2, the scenarios or S3 are not `report_ok` (not team mode, a goal not reached, a condition missing);
- a section is missing for some seeds: evaluate2, scenarios, S3, fixed-waist baseline, or the 0.05 m grid (unless `--quick`).

**One-team runs** (`run_e1_experiments.sh --team team1` or `--team team2`) are checked on their own instead: right team,
no missing rows, `shared_code_hash` present, contract grid and tolerance, and goals (index and coordinates) equal to the
contract grid. They give a one-team summary marked **REPORTABLE (team1 only)** (or team2); values that compare the
teams (volume gain, max reach gain, "solved together") appear only in a run with both teams. The final run always
needs both teams.

The Notion checklist (section 9) is filled from what the run actually contains: `done`, `preview only`, `incomplete`,
`missing`, or `manual` (video and report paragraph).

## Seeds and repetitions

`final_config.py`: `SEEDS = (20261127, 58217, 93604)`. The first is the contract seed; the other two were drawn at random
once and fixed. A seed fixes Python/numpy randomness. MoveIt's KDL solver has internal randomness that cannot be seeded,
so the spread between seeds is the run-to-run variation of the IK; that is why every table shows mean ± std.
The seed is applied at run time only (no shared file is edited) and is recorded in each run's `meta.json`; the two teams
always use the same seed, so their `contract_hash` values match and `compare_teams` accepts them.

## Does the PC matter?

- **Reach, volume, max reach, torque ratio, ZMP, clearance:** they depend on the robot model and the IK only, so any PC
  with the same kit (same `model_hashes`) gives the same values up to the KDL run-to-run spread.
- **Computation cost (ms):** depends on the CPU and the VM. Report it only from one machine, the integrator laptop.

## Definitions specific to this folder

| Item | Definition |
|---|---|
| Fixed-waist baseline | `tools/waist_sweep.py`: the `arm_only` group is solved with the waist pitch fixed and the waist yaw set to 0°, ±15°, …, ±90° in turn; the first posture that passes the reach criterion is kept. No SRDF change (so `model_hashes` stay identical); several IK requests per goal, unlike the "one request per goal" rule — state this in the report |
| Self-collision clearance | `clearance.py`: smallest distance between two links that may collide (not disabled in the SRDF ACM), using collision-mesh vertex samples (approximate, a few mm). Link pairs at most 2 joints apart are skipped because they sit about 1 cm apart by design in every posture. Up to 300 reached postures per run |
| Tolerance sensitivity | `aggregate.py` re-judges the same `results.csv` at each tolerance (the solver does not depend on the tolerance) |

## Files

| File | Role |
|---|---|
| `run_final_all.sh` | Full run (both teams) and aggregation |
| `run_e1_experiments.sh` | evaluate1 experiments only, for one team or both (team members can run their part) |
| `final_config.py` | Integrator label, seeds, tolerances, fine grid, fixed pitches, clearance settings |
| `e1_runs.py` | evaluate1 runs with a seed, joint recording and the fixed-waist solver |
| `clearance.py` | Self-collision clearance |
| `aggregate.py` | Checks every run, then mean ± std tables, figures, `FINAL_RESULTS.md`, `report_status.json` |
