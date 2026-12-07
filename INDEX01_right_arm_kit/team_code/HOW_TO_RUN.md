# How to run: get every result by filling in `solve()` only

> **Integrator PC: Dongwoo Kim's laptop.** Reported values come from `final/run_final_all.sh` on that laptop (section 2).

Each team implements only TODO 1–5 of `solve()` in `ik_teamN.py`. Everything else (grid measurement, stability, scenarios, comparison) is run by the scripts below **without editing any team or shared code**.

**What `solve()` must do:** in TODO 5, fill `q` in `IkResult(..., joints=q)` with the **full posture**. The torque and ZMP values of evaluate2 and the scenarios are computed from these joint values.

---

## 1. Get your own team's results (each team member)

First start MoveIt in terminal 1:

```bash
ros2 launch idx_robot_moveit_config demo.launch.py
```

Then run your team's script in terminal 2. It works from any folder inside the kit.

```bash
bash team_code/team1/run_team1_all.sh        # Team 1
bash team_code/team2/run_team2_all.sh        # Team 2
```

| Step | What it does | Result folder (`results/`) |
|---|---|---|
| 1 | Environment check (`check_env.py`). Stops if anything is `FAIL` | `env_<PC>.json` |
| 2 | **evaluate1**: contract grid, 2,145 goals (reachable volume, success by distance, max reach, self-collision) | `teamN_baseline_<time>/` |
| 3 | **evaluate2**: stability (CoM, ZMP margin, tipping and torque-limited payload) | `evaluate2_teamN_team_<time>/` |
| 4 | **Scenarios S1, S2**: fixed points A1, A2, B1, B2; free space, then a table with a shelf | `scenarios_teamN_team_<time>/` |
| 5 | **Scenario S3**: pick and place from each point, ZMP and torque over time, one plot per task | `s3_teamN_team_<time>/` |

- Scenario conditions: **Team 1 measures arm_only + arm+yaw** (waist yaw only), **Team 2 measures arm+waist**.
- Your team's results come out even if the other team's `solve()` is still empty.
- What the scenarios are, in plain words: `scenarios/README.md`. To see the table, the shelf and the points in RViz:
  `bash team_code/scenarios/show_in_rviz.sh`.

**Options**

```bash
LIMIT=20 bash team_code/team1/run_team1_all.sh     # evaluate1 on the first 20 goals only (first check)
bash team_code/team1/run_team1_all.sh --preview    # preview without ROS (do not report)
```

`--preview` runs evaluate1 with MockIk and evaluate2 and the scenarios with the built-in numpy IK. Use it only to check that the pipeline runs end to end; never report its values.

## 2. Final run for the report (integrator: Dongwoo Kim's laptop)

Collect both teams' `ik_team1.py` and `ik_team2.py` in the kit on the integrator laptop, start `move_group`, then:

```bash
bash team_code/final/run_final_all.sh            # everything, 3 seeds, mean ± std (about 1.5 h)
bash team_code/final/run_final_all.sh --quick    # without the 0.05 m grid runs (about 45 min)
```

It runs every Notion 2-2 measurement (results table, success-by-distance figure, tolerance sensitivity, grid
sensitivity, fixed-waist baseline with the waist yaw free, self-collision clearance) plus evaluate2 and scenarios S1/S2,
and writes `results/final_<time>/FINAL_RESULTS.md`. Details: `final/README.md`.
**Check the box at the top of `FINAL_RESULTS.md`:** report the numbers only if it says **REPORTABLE**. Otherwise it lists
what to fix (for example a preview run, `LIMIT`, a missing section, or a seed whose team comparison was refused).
Plots need `sudo apt install python3-matplotlib`.

Team members can run the evaluate1 experiments of their own team with
`bash team_code/final/run_e1_experiments.sh --team team1` (team1 also runs the fixed-waist baseline). A one-team run
gives a summary of that team only; the comparison between the teams comes from `--team both` or the final run.

## 3. Compare the two teams quickly (one seed)

Put both teams' `ik_team1.py` and `ik_team2.py` into the kit on one PC, start `move_group`, then run:

```bash
bash team_code/compare/run_compare_all.sh            # measure everything again
bash team_code/compare/run_compare_all.sh --reuse    # reuse the latest evaluate1 result of each team in results/
```

| Step | What it does | Result folder |
|---|---|---|
| 1 | Environment check | |
| 2 | evaluate1 for team1 and team2 | `team1_baseline_<time>/`, `team2_baseline_<time>/` |
| 3 | evaluate1 comparison (volume gain, max reach gain, success by distance) | `compare__<team1>__<team2>/` |
| 4 | evaluate2 for both teams (ZMP margin difference at common goals + max reach per team) | `evaluate2_both_team_<time>/` |
| 5 | Scenarios S1, S2 with **three conditions** (fair comparison Table A, per-point Table B) | `scenarios_both_team_<time>/` |

**Use the combined run for reported values.** The cost metrics in scenario Table A must be averaged over the points reached by all three conditions, which can only be computed when the three conditions run together.

## 4. Where to find the results

| Measurement | Files |
|---|---|
| evaluate1 | `summary.json`, `results.csv` / comparison: `comparison.json`, `distance_curve.csv` |
| evaluate2 | `tables.md` (Tables 1–3), `evaluate2.csv`, `meta.json` |
| Scenarios | `tables.md` (Tables A, B), `points.csv`, `meta.json` |

Check that `report_ok` is `true` in the `meta.json` of evaluate2 and the scenarios, and that `is_mock` is `false` in evaluate1's `meta.json`. Preview results show the opposite values.

## 5. Troubleshooting

| Message | Cause and fix |
|---|---|
| `move_group is not running` | Start `demo.launch.py` in terminal 1 first |
| `team solve() is not implemented yet` | TODOs are still left in `ik_teamN.py` |
| `result folder already exists` | A folder with the same name exists. The scripts add the time, so this happens only if you run twice within one second |
| `planning scene empty  FAIL` | A table (or other object) is still in MoveIt's planning scene, e.g. after `show_in_rviz.sh --furniture-collision`. Run `bash team_code/scenarios/show_in_rviz.sh --clear` |
| `FAIL` in the environment check | Fix the FAIL items in the `check_env.py` output (model files, SRDF groups, hashes) and run again |

## Files

| File | Role |
|---|---|
| `team1/run_team1_all.sh`, `team2/run_team2_all.sh` | Full run for one team |
| `compare/run_compare_all.sh` | Combined run and comparison of both teams |
| `tools/env.sh` | Shared settings for the scripts (ROS and move_group checks, options) |
| `tools/run_eval1.py` | Runs evaluate1 without editing `run_teamN.py` (sets `USE_MOCK`, `RUN_NAME`, `LIMIT` only at run time) |
| `tools/run_compare.py` | Compares two result folders without editing `compare_teams.py` |
| `final/run_final_all.sh` | Final run on the integrator laptop (3 seeds, every Notion item, `FINAL_RESULTS.md`) |
| `final/run_e1_experiments.sh` | evaluate1 experiments only, per team |
| `evaluate2/README.md` | Details of the stability metrics |
| `scenarios/README.md` | **The scenarios in plain words** (the question, table + shelf, A1–B2, S1–S3, conditions, metrics) |
| `scenarios/SCENARIO_PLAN.md` | Scenario design, decisions and result table layout |
| `scenarios/show_in_rviz.sh` | Draws the table, the shelf and A1–B2 in RViz (display only) |
| `scenarios/run_s3.py` | S3 over time (also run by the scripts above) |
| `tools/README.md` | What each helper in `tools/` does |
