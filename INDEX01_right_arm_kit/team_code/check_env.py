"""
check_env.py — Checks in one go whether this PC's environment matches the contract and the teammates' environments, and prints what differs

One run checks all three stages below.
    [1] Contract & shared code : contract consistency, contract_hash, shared code hash
    [2] Robot model files      : URDF / SRDF / kinematics.yaml present and hashed, SRDF groups (right arm) chain and joints, ACM entry count
    [3] Runtime & MoveIt       : Python / numpy / OS / ROS_DISTRO, rclpy and moveit_msgs, (if possible) the running move_group's settings
Then
    - saves my check results as RESULTS_DIR/env_<PC name>.json (fingerprint)
    - compares them with the teammates' env_*.json in RESULTS_DIR and prints a table of what differs

Functions:
    check_contract() / check_model_files() / check_runtime() / check_live_moveit()
    build_fingerprint() -> dict, diff_fingerprints(mine, peer) -> list
    main()

Usage:
    cd INDEX01_team_base
    python3 check_env.py
    (to compare with a teammate: copy their results/env_<their PC>.json into your results/ folder and run again)
"""
import hashlib
import json
import platform
import socket
import sys
import xml.etree.ElementTree as ET
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))   # for the shared/ import

from shared.contract import (BASE_FRAME, MODEL_FILES, RESULTS_DIR, ROBOT_CONFIG_DIR, SRDF_NAME,  # noqa: E402
                             TEAM_GROUPS, TIP_LINK, URDF_NAME, contract_hash, validate_contract)
from shared.runner import model_hashes, shared_code_hash  # noqa: E402

# ---------------- Settings ----------------
PEER_FINGERPRINT: Optional[Path] = None      # path of one teammate's file to compare with (None = every results/env_*.json)
CHECK_LIVE_MOVEIT: bool = True               # with ROS, also check the running move_group's settings
LIVE_TIMEOUT_S: float = 5.0
PASS, WARN, FAIL = "PASS", "WARN", "FAIL"

Check = Tuple[str, str, str]                 # (status, item, detail)


# ======================================================================
# [1] Contract & shared code
# ======================================================================
def check_contract() -> Tuple[List[Check], Dict[str, object]]:
    """Checks the contract's consistency and the hashes."""
    out: List[Check] = []
    try:
        validate_contract()
        out.append((PASS, "contract consistency", "team2 = waist + team1 arm joints, ranges OK"))
    except ValueError as e:
        out.append((FAIL, "contract consistency", str(e)))
    info = {"contract_hash": contract_hash(), "shared_code_hash": shared_code_hash()}
    out.append((PASS, "contract_hash", info["contract_hash"][:16] + "…"))
    out.append((PASS, "shared_code_hash", info["shared_code_hash"][:16] + "…  (must match your teammates)"))
    return out, info


# ======================================================================
# [2] Robot model files
# ======================================================================
def _movable_chain(urdf_root, base: str, tip: str) -> Optional[List[str]]:
    """Moving joints on the URDF path base → tip. None if there is no path."""
    joints = {j.find("child").get("link"): j for j in urdf_root.findall("joint")}
    out, link = [], tip
    while link != base:
        j = joints.get(link)
        if j is None:
            return None
        if j.get("type") != "fixed":
            out.append(j.get("name"))
        link = j.find("parent").get("link")
    return out[::-1]


def check_model_files() -> Tuple[List[Check], Dict[str, object]]:
    """Checks the model files (present, hash), SRDF group chains and joints, and the ACM entry count."""
    out: List[Check] = []
    hashes = model_hashes()
    info: Dict[str, object] = {"model_hashes": hashes, "srdf_groups": {}, "acm_disabled_pairs": None}
    out.append((PASS if ROBOT_CONFIG_DIR.is_dir() else FAIL, "ROBOT_CONFIG_DIR", str(ROBOT_CONFIG_DIR)))
    for name, h in hashes.items():
        out.append((PASS, name, h[:16] + "…") if h else (FAIL, name, f"not found in {ROBOT_CONFIG_DIR}"))
    try:
        urdf = ET.parse(ROBOT_CONFIG_DIR / URDF_NAME).getroot()
        srdf = ET.parse(ROBOT_CONFIG_DIR / SRDF_NAME).getroot()
    except (OSError, ET.ParseError) as e:
        out.append((FAIL, "URDF/SRDF parse", str(e)))
        return out, info
    groups = {g.get("name"): [dict(c.attrib) for c in g.findall("chain")] for g in srdf.findall("group")}
    for team, spec in TEAM_GROUPS.items():
        gname = spec["group"]
        chains = groups.get(gname)
        info["srdf_groups"][gname] = chains
        expected = {"base_link": spec["base_link"], "tip_link": TIP_LINK}
        item = f"SRDF group {gname} ({team})"
        if chains is None:
            out.append((FAIL, item, f"missing (SRDF groups: {sorted(groups)})"))
        elif chains != [expected]:
            out.append((FAIL, item, f"chain {chains} ≠ expected {expected}"))
        else:
            got = _movable_chain(urdf, spec["base_link"], TIP_LINK)
            if got != spec["joints"]:
                out.append((FAIL, item, f"URDF chain joints {got} ≠ contract {spec['joints']}"))
            else:
                out.append((PASS, item, f"{spec['base_link']} → {TIP_LINK}, {len(got)} joints"))
    acm = srdf.findall("disable_collisions")
    info["acm_disabled_pairs"] = len(acm)
    reasons = sorted({a.get("reason") for a in acm})
    out.append((PASS if acm else WARN, "ACM disabled pairs", f"{len(acm)} pairs, reasons={reasons} (must match your teammates)"))
    roots = {l.get("name") for l in urdf.findall("link")} - {j.find("child").get("link") for j in urdf.findall("joint")}
    out.append((PASS if roots == {BASE_FRAME} else FAIL, "URDF root link", f"{roots} (expected {{'{BASE_FRAME}'}})"))
    return out, info


# ======================================================================
# [3] Runtime & MoveIt
# ======================================================================
def check_runtime() -> Tuple[List[Check], Dict[str, object]]:
    """Records and checks Python / packages / OS / ROS."""
    import os
    out: List[Check] = []
    info: Dict[str, object] = {
        "python": platform.python_version(), "os": f"{platform.system()} {platform.release()}",
        "ros_distro": os.environ.get("ROS_DISTRO"), "numpy": None, "rclpy": False, "moveit_msgs": False}
    major_minor = tuple(int(x) for x in platform.python_version_tuple()[:2])
    out.append((PASS if major_minor >= (3, 10) else WARN, "Python", info["python"]))
    try:
        import numpy
        info["numpy"] = numpy.__version__
        out.append((PASS, "numpy", numpy.__version__))
    except ImportError:
        out.append((FAIL, "numpy", "not installed (pip install numpy)"))
    out.append((PASS, "OS", info["os"]))
    rd = info["ros_distro"]
    out.append((PASS if rd == "jazzy" else WARN, "ROS_DISTRO", f"{rd} (expected jazzy; can be ignored if you only use mock)"))
    for mod in ("rclpy", "moveit_msgs"):
        try:
            __import__(mod)
            info[mod] = True
            out.append((PASS, mod, "importable"))
        except ImportError:
            out.append((WARN, mod, "not importable — real measurement impossible (mock works)"))
    return out, info


def _canon(e) -> tuple:
    """Turns an XML element into a tuple for comparison that ignores whitespace and order."""
    return (e.tag, tuple(sorted(e.attrib.items())), (e.text or "").strip(), tuple(_canon(x) for x in e))


def _urdf_core(root) -> list:
    return sorted((_canon(x) for x in root if x.tag in ("link", "joint")), key=lambda x: (x[0], x[1]))


def _check_scene_empty(node, rclpy) -> Check:
    """Any object left in MoveIt's planning scene (e.g. the furniture from scenarios/show_in_rviz.sh --furniture-collision)
    would be counted as a collision by evaluate1/evaluate2, so the scene must be empty before a measurement."""
    try:
        from moveit_msgs.msg import PlanningSceneComponents
        from moveit_msgs.srv import GetPlanningScene
    except ImportError as e:
        return (WARN, "planning scene empty", f"not checked ({e})")
    cli = node.create_client(GetPlanningScene, "/get_planning_scene")
    if not cli.wait_for_service(timeout_sec=LIVE_TIMEOUT_S):
        return (WARN, "planning scene empty", "not checked (/get_planning_scene not available)")
    req = GetPlanningScene.Request()
    req.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=LIVE_TIMEOUT_S)
    if not fut.done() or fut.result() is None:
        return (WARN, "planning scene empty", "not checked (request timed out)")
    names = [o.id for o in fut.result().scene.world.collision_objects]
    if not names:
        return (PASS, "planning scene empty", "no objects")
    return (FAIL, "planning scene empty",
            f"objects {names} would count as collisions — remove: bash team_code/scenarios/show_in_rviz.sh --clear")


def check_live_moveit(runtime: Dict[str, object]) -> Tuple[List[Check], Dict[str, object]]:
    """Checks that the running move_group's URDF/SRDF/IK settings match the files and the contract (only with ROS)."""
    out: List[Check] = []
    info: Dict[str, object] = {"live_checked": False}
    if not (CHECK_LIVE_MOVEIT and runtime.get("rclpy") and runtime.get("moveit_msgs")):
        out.append((WARN, "live move_group", "skipped (no ROS or CHECK_LIVE_MOVEIT=False)"))
        return out, info
    import rclpy
    from rcl_interfaces.srv import GetParameters
    own = not rclpy.ok()
    if own:
        rclpy.init()
    node = rclpy.create_node("index01_check_env")
    try:
        cli = node.create_client(GetParameters, "/move_group/get_parameters")
        if not cli.wait_for_service(timeout_sec=LIVE_TIMEOUT_S):
            out.append((WARN, "live move_group", "not running — start move_group and run again to also check its live settings"))
            return out, info
        groups = [spec["group"] for spec in TEAM_GROUPS.values()]
        req = GetParameters.Request()
        req.names = (["robot_description", "robot_description_semantic"]
                     + [f"robot_description_kinematics.{g}.{k}" for g in groups
                        for k in ("kinematics_solver", "position_only_ik", "kinematics_solver_timeout")])
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=LIVE_TIMEOUT_S)
        if not fut.done() or fut.result() is None:
            out.append((FAIL, "live move_group", "parameter request timed out"))
            return out, info
        vals = fut.result().values
        info["live_checked"] = True
        try:
            live_urdf = ET.fromstring(vals[0].string_value)
            file_urdf = ET.parse(ROBOT_CONFIG_DIR / URDF_NAME).getroot()
            same = _urdf_core(live_urdf) == _urdf_core(file_urdf)
            out.append((PASS if same else FAIL, "live URDF = file", "match" if same else "DIFFERENT — restart move_group with the same config"))
            live_srdf = ET.fromstring(vals[1].string_value)
            same = _canon(live_srdf) == _canon(ET.parse(ROBOT_CONFIG_DIR / SRDF_NAME).getroot())
            out.append((PASS if same else FAIL, "live SRDF = file", "match" if same else "DIFFERENT — ACM/groups differ from the file"))
        except ET.ParseError as e:
            out.append((FAIL, "live URDF/SRDF parse", str(e)))
        k = 2
        live_kin: Dict[str, Dict[str, object]] = {}
        for g in groups:
            solver, pos_only, timeout = vals[k], vals[k + 1], vals[k + 2]
            k += 3
            live_kin[g] = {"kinematics_solver": solver.string_value or None,
                           "position_only_ik": pos_only.bool_value if pos_only.type == 1 else None,
                           "timeout": timeout.double_value if timeout.type == 3 else None}
            ok = live_kin[g]["position_only_ik"] is True and bool(live_kin[g]["kinematics_solver"])
            out.append((PASS if ok else FAIL, f"live kinematics {g}", str(live_kin[g])))
        info["live_kinematics"] = live_kin
        try:
            out.append(_check_scene_empty(node, rclpy))
        except Exception as e:                      # never let this extra check crash the environment check
            out.append((WARN, "planning scene empty", f"not checked ({type(e).__name__}: {e})"))
    finally:
        node.destroy_node()
        if own and rclpy.ok():
            rclpy.shutdown()
    return out, info


# ======================================================================
# Save the fingerprint / compare with teammates
# ======================================================================
DIFF_KEYS: List[Tuple[str, str]] = [
    ("contract_hash", "contract (grid, tolerance, seed, groups)"),
    ("shared_code_hash", "shared/ code"),
    ("model_hashes", "URDF / SRDF / kinematics.yaml files"),
    ("srdf_groups", "SRDF group chains"),
    ("acm_disabled_pairs", "ACM disabled pairs"),
    ("live_kinematics", "live IK settings (move_group)"),
    ("python", "Python version"),
    ("numpy", "numpy version"),
    ("ros_distro", "ROS_DISTRO"),
]
CRITICAL_KEYS = {"contract_hash", "shared_code_hash", "model_hashes", "srdf_groups", "acm_disabled_pairs", "live_kinematics"}


def _flat(key: str, v: object) -> Dict[str, object]:
    """Flattens a nested dict into 'key.sub' keys (to show which file/group differs)."""
    if isinstance(v, dict):
        res: Dict[str, object] = {}
        for k2, v2 in v.items():
            res.update(_flat(f"{key}.{k2}", v2))
        return res
    return {key: v}


def diff_fingerprints(mine: Dict[str, object], peer: Dict[str, object]) -> List[Tuple[str, str, object, object]]:
    """List of differences between two fingerprints [(level, item, mine, peer)]. level is FAIL (results not comparable) / WARN."""
    diffs = []
    for key, _label in DIFF_KEYS:
        a, b = _flat(key, mine.get(key)), _flat(key, peer.get(key))
        for item in sorted(set(a) | set(b)):
            if a.get(item) != b.get(item):
                if key == "live_kinematics" and (mine.get(key) is None or peer.get(key) is None):
                    continue   # skip when only one side checked move_group
                diffs.append((FAIL if key in CRITICAL_KEYS else WARN, item, a.get(item), b.get(item)))
    return diffs


def build_fingerprint(*infos: Dict[str, object]) -> Dict[str, object]:
    fp: Dict[str, object] = {"host": socket.gethostname(), "created": datetime.now().isoformat(timespec="seconds")}
    for i in infos:
        fp.update(i)
    return fp


def _short(v: object, n: int = 18) -> str:
    s = json.dumps(v, ensure_ascii=False) if not isinstance(v, str) else v
    return s if len(s) <= n else s[: n - 1] + "…"


def _print_section(title: str, checks: List[Check]) -> None:
    print(f"\n{title}")
    for status, item, detail in checks:
        print(f"  [{status}] {item:34s} {detail}")


def main() -> int:
    """Runs every check. Returns 1 if there is any FAIL."""
    print("=" * 78)
    print(f"INDEX01 environment check   host={socket.gethostname()}   {datetime.now():%Y-%m-%d %H:%M}")
    print("=" * 78)
    c1, i1 = check_contract()
    c2, i2 = check_model_files()
    c3, i3 = check_runtime()
    c4, i4 = check_live_moveit(i3)
    _print_section("[1] Contract & shared code", c1)
    _print_section("[2] Robot model files", c2)
    _print_section("[3] Runtime & MoveIt", c3 + c4)

    fp = build_fingerprint(i1, i2, i3, {"live_kinematics": i4.get("live_kinematics")})
    try:
        RESULTS_DIR.mkdir(parents=True, exist_ok=True)
        mine_path = RESULTS_DIR / f"env_{fp['host']}.json"
        mine_path.write_text(json.dumps(fp, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"\nSaved my fingerprint -> {mine_path}  (share this file with your teammates)")
    except OSError as e:
        print(f"\n[FAIL] could not save the fingerprint: {e}")
        mine_path = None

    peers = [PEER_FINGERPRINT] if PEER_FINGERPRINT else sorted(p for p in RESULTS_DIR.glob("env_*.json") if p != mine_path)
    n_fail_diff = 0
    print("\n[Compare with teammates]")
    if not peers:
        print("  (no teammate fingerprint to compare with — put their env_*.json into results/ and run again)")
    for p in peers:
        try:
            peer = json.loads(Path(p).read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as e:
            print(f"  [FAIL] cannot read {p}: {e}")
            n_fail_diff += 1
            continue
        diffs = diff_fingerprints(fp, peer)
        print(f"\n  vs {peer.get('host', p)}  ({Path(p).name})")
        if not diffs:
            print("    identical — results from the two PCs can be compared fairly")
            continue
        print(f"    {'level':5s} {'item':40s} {'mine':20s} {'teammate':20s}")
        for level, item, a, b in diffs:
            print(f"    {level:5s} {item:40s} {_short(a):20s} {_short(b):20s}")
            n_fail_diff += level == FAIL

    all_checks = c1 + c2 + c3 + c4
    n_fail = sum(s == FAIL for s, *_ in all_checks)
    n_warn = sum(s == WARN for s, *_ in all_checks)
    print("\n" + "=" * 78)
    print(f"SUMMARY: {n_fail} FAIL, {n_warn} WARN in local checks; {n_fail_diff} critical differences vs teammates")
    if n_fail or n_fail_diff:
        print("→ Do not compare or report real-measurement (USE_MOCK=False) results before fixing the FAIL items.")
    else:
        print("→ OK. You can compare fairly with teammates who have the same results.")
    return 1 if (n_fail or n_fail_diff) else 0


if __name__ == "__main__":
    sys.exit(main())
