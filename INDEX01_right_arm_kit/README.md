# INDEX01 Right-Arm Reach Kit

This folder is everything a team member needs to measure how far the **right hand** of the INDEX01 humanoid can reach, **with and without its waist**.

- The robot model and MoveIt configuration are **already set up for the right arm**.
- The shared measurement code is **complete**.
- The only code left to write is each team's IK solver, marked as **TODO** in `team_code/team1/ik_team1.py` and `team_code/team2/ik_team2.py`.

| | Team 1 | Team 2 |
|---|---|---|
| Planning group | `arm_only` (7 DOF) | `arm_torso` (9 DOF) |
| Waist | **LOCKED** at 0 rad | **UNLOCKED** (free within limits) |
| You implement | `Team1ArmOnlyIk.solve()` | `Team2ArmTorsoIk.solve()` |

---

## Start here

| I am… | Read this | Then run |
|---|---|---|
| **A team member** filling in `solve()` | `team_code/README.md` (section 3: what to implement) | `bash team_code/team1/run_team1_all.sh` (or `team2/…`) |
| **The integrator** producing the reported values (Dongwoo Kim's laptop) | `team_code/final/README.md` | `bash team_code/final/run_final_all.sh` |
| **Anyone** who wants to understand the scenarios (table + shelf, points A1–B2) | `team_code/scenarios/README.md` | – |
| Looking for every command in one place | `team_code/HOW_TO_RUN.md` | – |

Every folder in `team_code/` has its own README that explains what is inside and how to use it:

| Folder | What it is for | README |
|---|---|---|
| `team_code/shared/` | Common code of the contract (grid, success rule, torque, MoveIt calls, comparison). **Do not edit** | `team_code/README.md` |
| `team_code/team1/`, `team2/` | Each team's IK solver (**the only TODO**) and its run scripts | `team_code/README.md` |
| `team_code/compare/` | Compares the two teams' grid results | `team_code/README.md` |
| `team_code/evaluate2/` | Posture stability: CoM, ZMP margin, tipping and torque-limited payload | `team_code/evaluate2/README.md` |
| `team_code/scenarios/` | Our three scenarios (free space, table + shelf, pick-and-place) on four fixed points | `team_code/scenarios/README.md` |
| `team_code/final/` | One command for every reported value (3 seeds, mean ± std, figures) | `team_code/final/README.md` |
| `team_code/tools/` | Helpers used by the run scripts (no need to open) | `team_code/tools/README.md` |

---

## What is in this folder

```
INDEX01_right_arm_kit/
├─ README.md                         ← this file (setup + workflow)
├─ ros2_ws/src/                      ← ROS 2 workspace (build with colcon)
│  ├─ idx_robots/                    robot meshes, packaged so the URDF can use package://idx_robots/...
│  └─ idx_robot_moveit_config/       MoveIt 2 config for INDEX01, prepared for the right arm
│     ├─ config/IDX_Robot.urdf       robot body: links, joints, limits, masses, torque limits
│     ├─ config/IDX_Robot.srdf       planning groups (arm_only, arm_torso → right_hand_base) + ACM
│     ├─ config/kinematics.yaml      IK solver: KDL, position-only, 0.005 s timeout
│     ├─ config/*controllers*.yaml   used only to move the robot in the RViz demo
│     └─ launch/demo.launch.py       starts move_group + RViz
└─ team_code/                        ← Python code for the experiment (see team_code/README.md)
   ├─ HOW_TO_RUN.md                  every command in one place
   ├─ check_env.py                   run FIRST: checks your setup, compares it with teammates
   ├─ shared/                        shared code — do not edit
   ├─ team1/  team2/                 ★ your TODO is here (+ one-command run scripts)
   ├─ compare/                       combines both teams' results
   ├─ evaluate2/                     posture stability (ZMP, payload)
   ├─ scenarios/                     scenarios S1–S3 on four fixed points
   ├─ final/                         final run for the report (integrator laptop)
   └─ tools/                         helpers for the run scripts
```

Results are written to `results/` at the kit root, created automatically.

### What was changed from the original robot package
| File | Change | Why |
|---|---|---|
| `IDX_Robot.urdf` | Mesh paths changed from one person's absolute path to `package://idx_robots/meshes/...` | The file is now identical on every PC, so the environment check can compare hashes |
| `IDX_Robot.srdf` | Both groups now end at `right_hand_base` (was `left_hand_base`) | The experiment uses the right arm |
| ACM in the SRDF | **Not changed**. It keeps the 41 adjacent-link pairs, which already cover both arms. | No regeneration needed. The strict ACM is the same as in the original study. |
| `moveit_controllers.yaml`, `ros2_controllers.yaml`, `initial_positions.yaml`, `joint_limits.yaml`, `IDX_Robot.ros2_control.xacro` | `left_arm_J*` → `right_arm_J*` | So the RViz demo can move the right arm. These files do not affect the measurement. |
| `moveit.rviz` | Added a `MarkerArray` display on `/scenario_markers` | So RViz shows the scenario furniture and points (`team_code/scenarios/show_in_rviz.sh`). Display only; does not affect the measurement. Rebuild the workspace once (`colcon build`) so the installed copy is updated |
| `team_code/shared/evaluate.py` | `compare_teams` now also refuses when the goal **coordinates** differ (not only the indices), when `shared_code_hash` differs (was a warning), and when `results.csv` has fewer rows than `meta.json` says | Two results that were not measured on the same goals with the same code can no longer be compared by mistake |
| `kinematics.yaml` | Not changed | The group names are the same |
| `idx_robots/package.xml`, `CMakeLists.txt` | New | Installs the meshes as a ROS package |
| `.bak` / `.backup` files | Removed | Old versions, not used |

---

## Setup (once per PC): Ubuntu 24.04 + ROS 2 Jazzy

> **Cloned this kit from GitHub?** The public repo leaves out the robot model from the TA
> (`ros2_ws/src/idx_robots/meshes/` and `ros2_ws/src/idx_robot_moveit_config/config/IDX_Robot.urdf`).
> Copy them from the full kit zip shared inside the team before building:
> `bash team_code/tools/install_robot_model.sh <path to INDEX01_right_arm_kit_share_<date>.zip>`.
> Without them `colcon build` and `check_env.py` fail. The zip itself already contains everything.

1. Install ROS 2 Jazzy by following the official guide: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html

2. Install MoveIt 2 and the build tools:

```bash
sudo apt update && sudo apt install -y ros-jazzy-moveit python3-colcon-common-extensions python3-rosdep python3-numpy python3-yaml
```

3. Build the workspace from the kit folder:

```bash
cd INDEX01_right_arm_kit/ros2_ws && source /opt/ros/jazzy/setup.bash && rosdep install --from-paths src --ignore-src -r -y && colcon build
```

4. In **every new terminal**, source both setups:

```bash
source /opt/ros/jazzy/setup.bash && source INDEX01_right_arm_kit/ros2_ws/install/setup.bash
```

---

## Workflow

### 1) Start MoveIt (terminal 1)

```bash
ros2 launch idx_robot_moveit_config demo.launch.py
```

RViz opens with INDEX01. Leave this terminal running.

### 2) Check your environment (terminal 2)

```bash
cd INDEX01_right_arm_kit/team_code && python3 check_env.py
```

- **Every line should be `PASS`.**
  - `WARN` for ROS items is expected on a PC without ROS (mock only).
  - With `move_group` running, the script also checks the **live** URDF/SRDF and IK settings.
- **Compare with your teammates:**
  1. Send your `results/env_<PC>.json` to your teammates.
  2. Put theirs in your `results/` folder and run the check again.
  3. Any `FAIL` difference means your results cannot be compared yet.

### 3) Test the pipeline without your IK (any PC, no ROS needed)
`USE_MOCK = True` is the default:

```bash
python3 team1/run_team1.py
```

```bash
python3 team2/run_team2.py
```

```bash
python3 compare/compare_teams.py
```

Mock numbers are fake. **Never report them.**

### 4) Implement your TODO
Open your team's `ik_teamN.py` and fill in TODO 1–5 in `solve()`. The steps, the shared functions to call, and the rules are written in the file and in `team_code/README.md`.

**The rules, in short:**
- One IK request per goal, always from the all-zero pose.
- No retries and no custom seeds.
- Return `IkResult()` when no solution is found.
- Do not decide "reached" yourself.
- Do not edit `shared/`.

### 5) Measure
1. In `run_teamN.py`, set `USE_MOCK = False`. For a first test, also set `LIMIT = 20`.
2. Run it, then remove `LIMIT` and run the full grid of 2,145 goals.

### 6) Compare the two teams
In `compare/compare_teams.py`, set `TEAM1_RUN` and `TEAM2_RUN` to the two result folder names, then run:

```bash
python3 compare/compare_teams.py
```

It prints the **volume gain**, **max reach**, and self-collision counts, and saves the **success-by-distance** table.

It refuses to compare if:
- the contract or the robot model files differ between the two runs
- the target lists differ

---

## Sharing this kit
- Before sharing, remove generated files: the `results/` folder contents, every `__pycache__/`,
  `team_code/scenarios/layout_topview_draft.png` and `team_code/scenarios/figures/scenario_legend.png`.
- Send the whole `INDEX01_right_arm_kit` folder (or the `.zip`) to every team member, **unchanged**.
- If anyone needs to change the robot model or MoveIt config, **one person changes it and re-shares the whole kit**. Then everyone re-runs `check_env.py`.
- The robot model files are provided for coursework use. Ask before publishing them.

See **`team_code/README.md`** for the full code guide: interface, TODO steps, experiment plan, output files, fairness checks and FAQ.
