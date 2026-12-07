# INDEX01 Team Base Code

This is the base code for measuring how far the **right hand** of the INDEX01 humanoid can reach, **with and without its waist**.

The work is split into two teams. Both teams use the **same shared code** (`shared/`). Each team implements **one function only**: the `solve()` method of its IK solver. Everything else (target grid, success rule, torque model, saving results, comparison) is shared. That is why the waist is the only difference between the two results.

| | Team 1 | Team 2 |
|---|---|---|
| Planning group (SRDF) | `arm_only` (7 DOF) | `arm_torso` (9 DOF) |
| Waist | **LOCKED** at 0 rad | **UNLOCKED** (free within URDF limits) |
| File you implement | `team1/ik_team1.py` → `Team1ArmOnlyIk.solve()` | `team2/ik_team2.py` → `Team2ArmTorsoIk.solve()` |
| File you run | `team1/run_team1.py` | `team2/run_team2.py` |
| Role | Baseline of the project | Comparison condition |

**Fastest path:** fill in `solve()` (section 3), then run `bash team_code/team1/run_team1_all.sh` (or `team2/…`).
That one command runs every measurement for your team; see `HOW_TO_RUN.md`. The scenarios (table + shelf, points A1, A2, B1, B2) are
explained in plain words in `scenarios/README.md`.

---

## 1. Folder layout

```
team_code/
├─ shared/                 SHARED CODE — DO NOT EDIT
│  ├─ contract.py          Experiment contract: grid, tolerance, seed, joints, groups (+ 2 path lines)
│  ├─ interfaces.py        Goal / IkResult / IkSolver — the interface your solver must follow
│  ├─ workspace.py         Target grid (2,145 goals), success rule, success-by-distance curve
│  ├─ dynamics.py          Static gravity torque → max torque ratio
│  ├─ moveit_client.py     MoveIt 2 service calls: /compute_ik, /compute_fk, /check_state_validity
│  ├─ mock_ik.py           Fake solver to test the pipeline without ROS (never report its numbers)
│  ├─ runner.py            Solves every goal and saves results
│  └─ evaluate.py          Summary metrics, self-collision check, team comparison
├─ team1/                  TEAM 1
│  ├─ ik_team1.py          ★ implement TODO 1–5
│  ├─ run_team1.py         edit only the constants at the top
├─ team2/                  TEAM 2
│  ├─ ik_team2.py          ★ implement TODO 1–5
│  ├─ run_team2.py
│  └─ run_team2_all.sh     one command for team 2
│  └─ run_team1_all.sh     one command: environment check + evaluate1 + evaluate2 + scenarios for team 1
├─ compare/
│  ├─ compare_teams.py     Combines both teams' results into the three evaluation metrics
│  └─ run_compare_all.sh   one command for both teams (single seed, quick comparison)
├─ evaluate2/              Posture stability (CoM, ZMP margin, payload) — see evaluate2/README.md
├─ scenarios/              Scenarios S1–S3 on four fixed points — see scenarios/README.md
├─ final/                  Final run for the report: 3 seeds, mean ± std, figures — see final/README.md
├─ tools/                  Helpers used by the run scripts — see tools/README.md
├─ HOW_TO_RUN.md           Every command in one place
├─ check_env.py            ★ Run FIRST: checks your environment and shows what differs from your teammates
└─ ../results/             One folder per run, created automatically at the kit root
```

---

## 2. The experiment contract (`shared/contract.py`)

These values come from the course guideline (Notion, page 2-2). Both teams read them; nobody changes them.

| Item | Value |
|---|---|
| Frame | `base_stand` (x forward, y left, z up) |
| Measurement point | `right_hand_base`. The origin of the right hand, at the wrist. It does not move when the wrist rotates, so wrist bending cannot add reach. |
| Target grid | x 0.2–1.2 m, y −0.6–0.6 m, z 0.0–1.4 m, 0.1 m step → **2,145 goals** |
| Success rule | position error ≤ **0.01 m** AND **no self-collision** AND max torque ratio ≤ **1.0** |
| Seed | `20261127` |
| Team 1 group | `arm_only`: `right_arm_J1`–`J7` |
| Team 2 group | `arm_torso`: `waist_J1`, `waist_J2` + `right_arm_J1`–`J7` |

**Paths:** `ROBOT_CONFIG_DIR` and `RESULTS_DIR` at the top of `contract.py` are computed from the kit folder (`ros2_ws/src/idx_robot_moveit_config/config` and `results/`). Edit them only if you move the folders.

---

## 3. What you implement: `solve(goal) -> IkResult`

Both teams follow the same five steps. The TODO comments in your file tell you which shared functions to call.

| Step | Team 1 (`arm_only`) | Team 2 (`arm_torso`) |
|---|---|---|
| TODO 1: start pose (seed) | All joints 0 rad; waist = `WAIST_LOCK_RAD` | All joints 0 rad |
| TODO 2: IK request | `self.mc.compute_ik(GROUP, goal.position, goal.yaw, seed=seed)`. If it returns `None`, return `IkResult()`. | same |
| TODO 3: build full pose `q` | Take the 7 arm joints, keep the waist locked. Raise `RuntimeError` if the waist moved. | Take all 9 joints. Raise `RuntimeError` if any joint is missing or out of bounds. |
| TODO 4: checks | `math.dist(self.mc.fk_palm(q), goal.position)`, `self.mc.in_self_collision(q)`, `max_torque_ratio(self.mc.model, q)` | same |
| TODO 5: return | `IkResult(error, collision, torque_ratio, time, joints=q)` | same |

**Rules (required for a fair comparison):**
- **One IK request per goal**, always starting from the all-zero pose. No random restarts, no extra retries, no custom seeds.
- **Do not decide "reached" yourself.** Return the raw numbers. `shared/workspace.is_reached()` applies the same rule to both teams.
- **When IK finds no solution, return `IkResult()`** instead of raising. Raise only for real errors (service failure, broken solution).
- **Do not edit anything in `shared/`.** If you think something is wrong there, tell the other team and change it together.

---

## 4. How to run

### Step 0: one-time setup
In this kit, the robot side is **already prepared**:
- `ROBOT_CONFIG_DIR` and `RESULTS_DIR` are computed from the kit folder, so there is nothing to edit as long as you keep the folder structure.
- The SRDF already defines both right-arm groups:
  - `arm_only`: `torso → right_hand_base`
  - `arm_torso`: `lift_stand → right_hand_base`
- Every PC uses the same `IDX_Robot.urdf`, `IDX_Robot.srdf` and `kinematics.yaml` from `ros2_ws/src/`.

What you still do:
1. Build the ROS workspace (see the kit's top-level `README.md`).
2. Run the environment check (next section).

Run all commands from the `team_code/` folder.

### Environment check: run this before every real measurement

```bash
python3 check_env.py
```

One command runs all three checks and prints `PASS` / `WARN` / `FAIL` for each item.

| Section | What it checks |
|---|---|
| **[1] Contract & shared code** | Contract is consistent (team2 = waist + team1 arm joints); prints `contract_hash` and `shared_code_hash` |
| **[2] Robot model files** | URDF / SRDF / `kinematics.yaml` exist in `ROBOT_CONFIG_DIR`, with their hashes. Both SRDF groups use the contract chain, and the URDF joints on that chain match the contract. Also: ACM pair count, URDF root link. |
| **[3] Runtime & MoveIt** | Python, numpy, OS, `ROS_DISTRO`, `rclpy` / `moveit_msgs`. If `move_group` is running, the **live** URDF/SRDF must match the files, and both groups must have `position_only_ik = true` with a solver set. |

**Comparing with teammates:**
1. The script saves your environment as `results/env_<your-PC-name>.json`. Send this file to your teammates.
2. Put your teammates' `env_*.json` files into your own `results/` folder and run the script again.
3. It prints a table of **every item that differs**:

```
  vs teammate-ubuntu  (env_teammate-ubuntu.json)
    level item                                     mine                 teammate
    FAIL  model_hashes.IDX_Robot.srdf              90a6dca14562da49b…   ababababababababa…
    FAIL  acm_disabled_pairs                       41                   58
    WARN  numpy                                    2.4.3                1.26.4
```

- `FAIL` means the results will **not** be comparable. These are differences in the contract, `shared/` code, model files, SRDF groups, ACM, or live IK settings.
- `WARN` means the difference is worth noting but does not break the comparison, such as library versions.
- The script exits with code 1 if anything is `FAIL`. Fix every `FAIL` before you report real results.
- To compare with one specific file only, set `PEER_FINGERPRINT` at the top of `check_env.py`.

### Step 1: test the pipeline without ROS (works on any PC)
`USE_MOCK = True` is the default in both run scripts.

```bash
python3 team1/run_team1.py
```

```bash
python3 team2/run_team2.py
```

```bash
python3 compare/compare_teams.py
```

Mock results are marked `is_mock: true`, and the comparison prints a warning. **Never report mock numbers.**

### Step 2: real measurement (Ubuntu 24.04 + ROS 2 Jazzy + MoveIt 2)
1. Source ROS 2 and your workspace:

```bash
source /opt/ros/jazzy/setup.bash
```

2. Start `move_group` with the INDEX01 MoveIt config.
3. Implement your `solve()`. For a quick check, set `LIMIT = 20` in your run script.
4. Set `USE_MOCK = False` and run your team's script.
5. In `compare/compare_teams.py`, set `TEAM1_RUN` and `TEAM2_RUN` to the two result folder names, then run it.

### Step 3: the planned experiments
Change only the constants at the top of `run_teamN.py`, and give every run a new `RUN_NAME`.

| Experiment | What to change | Who |
|---|---|---|
| Baseline | nothing (0.1 m grid, 0.01 m tolerance) | both |
| Tolerance | `TOLERANCE` = 0.005 / 0.01 / 0.02 / 0.05 | both, same values |
| Grid | `GRID_STEP = 0.05` (15,225 goals) | both |
| Repeat | same settings, 3 runs with different `RUN_NAME` | both |
| Fixed waist | `WAIST_LOCK_RAD` in `ik_team1.py` = 0°, 15°, 30° (in rad) | Team 1 |
| RViz2 check | one hard target, shown for both groups | both |

---

## 5. Output files

Each run writes one folder in `results/`. If the folder already exists, the run stops, so old results are never overwritten. If a run stops midway (an error, or `solve()` not implemented yet), its folder is renamed to `<RUN_NAME>__failed_<time>`. You can then rerun with the same `RUN_NAME`.

| File | Contents |
|---|---|
| `meta.json` | team, group, solver name, `is_mock`, grid step, tolerance, full contract, `contract_hash`, `shared_code_hash`, start time |
| `results.csv` | one row per goal: `index, team, group, x, y, z, position_error_m, self_collision, max_torque_ratio, solve_time_s, reached` |
| `summary.json` | goals, reached, success rate, reachable volume, max reach, self-collision count, mean torque ratio, success curve |

`compare_teams.py` writes `comparison.json` and `distance_curve.csv` (both teams' success rates side by side).

### Evaluation metrics
- **Volume gain**: `V_team2 / V_team1`, where `V = N_reached × step³`
- **Success by distance**: success rate in 0.1 m bins of distance from the `base_stand` origin
- **Max reach**: distance from the origin to the farthest reached goal
- **Validity**: a result is reportable only if the reached goals have **0 self-collisions**

---

## 6. Built-in fairness checks

`compare_teams.py` **refuses** to compare when:
- the two `contract_hash` values differ
- the two `shared_code_hash` values differ (someone edited `shared/`) or one is missing
- the grid step or tolerance differs
- the goals differ: every goal must have the same **index and coordinates** (x, y, z)
- a `results.csv` has fewer rows than `meta.json` says (a run that stopped midway)
- the folders are given in the wrong order (team1 first, team2 second)
- the robot model files differ between the two teams (real runs only, see below)

It **warns** when:
- either result is a mock run
- either team has self-collisions among its reached goals

The final run (`final/run_final_all.sh`) goes further: a seed whose comparison is refused is **left out of every table**,
and the report is marked **NOT REPORTABLE** at the top (see `final/README.md`).

### Same robot model and MoveIt settings on both PCs
`runner.py` checks the model before every run:
- **It records the SHA-256 hashes** of `IDX_Robot.urdf`, `IDX_Robot.srdf` (which includes the ACM) and `kinematics.yaml` (KDL solver, timeout, `position_only_ik`) in `meta.json` as `model_hashes`.
- **It checks the SRDF** for your team's group with the contract chain: `arm_only` = `torso → right_hand_base`, `arm_torso` = `lift_stand → right_hand_base`.

What happens when a check fails:
- **Real run** (`USE_MOCK = False`): a missing file or a wrong SRDF group **stops the run before any IK call**.
- **Mock run:** it only prints a warning.
- **Comparison:** `compare_teams.py` refuses to compare two real runs whose `model_hashes` differ.

Even if the teams use different PCs, the hashes prove they used identical model files.

One limit remains: the hashes cover the files in `ROBOT_CONFIG_DIR`, not the parameters loaded into the running `move_group`. Always launch `move_group` from the same config folder you set in `contract.py`.

---

## 7. FAQ

**How is the waist locked for Team 1?**
MoveIt moves only the joints in the requested group (`arm_only`). Joints outside the group keep their values from the seed, so a seed with waist = 0 keeps the waist at 0. TODO 3 double-checks this.

**Why is collision checked twice?**
The IK request already uses `avoid_collisions=True`. `in_self_collision()` re-checks the final pose as a safety net. Reached goals should therefore have 0 self-collisions.

**Same settings, slightly different results?**
The KDL solver has internal randomness that Python cannot seed. This is why the plan includes three repeated runs.

**Why measure at the wrist instead of the palm center?**
The IK is position-only. If we measured a point in front of the wrist, the solver could gain extra reach just by bending the wrist toward the target. That would mix wrist bending into the result. Measuring at `right_hand_base` keeps the comparison about the waist only. The real grasp point is a few centimeters further, which we mention as a limitation.
