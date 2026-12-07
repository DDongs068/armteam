# tools/ — helpers used by the run scripts

You normally **do not run anything here yourself**: the one-command scripts (`team1/run_team1_all.sh`,
`team2/run_team2_all.sh`, `compare/run_compare_all.sh`, `final/run_final_all.sh`) call these files for you.
They exist so that the scripts can change run settings **without editing team or shared code**.

| File | What it does | Who uses it |
|---|---|---|
| `env.sh` | Common settings for every `.sh` script: kit paths, the options `--preview`, `--reuse`, `--quick`, the ROS and `move_group` check, the environment check, error handling. Sourced, never run directly | every run script |
| `run_eval1.py` | Runs evaluate1 for one team while overriding `USE_MOCK`, `RUN_NAME` and `LIMIT` of `run_teamN.py` at run time only (the file itself is not edited) | team scripts, compare script |
| `run_compare.py` | Compares two result folders without editing `compare/compare_teams.py` | compare script |
| `waist_sweep.py` | IK with the waist **pitch fixed** and the waist **yaw tried at 0°, ±15°, …, ±90°** (smallest turn first), using the `arm_only` group. Gives the *arm+yaw* scenario condition and the *fixed-waist baseline* without changing the SRDF | `scenarios/run_scenarios.py`, `final/e1_runs.py` |
| `install_robot_model.sh` | Copies the robot model (meshes + `IDX_Robot.urdf`) from the full kit zip into a kit cloned from GitHub, where these files are left out. Run once, before `colcon build` | you, by hand |

Manual use, if you need it (from the `team_code` folder):

```bash
python3 tools/run_eval1.py --team team1 --real --run-name team1_baseline_test --limit 50
python3 tools/run_compare.py --team1-run team1_baseline_test --team2-run team2_baseline_test
```

**Note on `waist_sweep.py`:** it sends several IK requests per goal, unlike the "one IK request per goal" rule of the
contract. The report must state this for the arm+yaw condition and the fixed-waist baseline.
