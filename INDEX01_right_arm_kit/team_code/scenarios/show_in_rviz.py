"""
show_in_rviz.py — Show the scenario furniture (table + shelf) and the four target points A1, A2, B1, B2 in RViz.

What you see (topic /scenario_markers, frame base_stand):
    - the furniture of scenario_config.OBSTACLES: the table (x 0.40–1.00 m, y ±0.75 m, top 0.72 m), the shelf board over
      its back part (x 0.45–1.00 m, top 1.10 m) and its two side panels; see-through so the hand stays visible
    - A1, A2 (on the shelf board) and B1, B2 (on the table under the board): a coloured ball at each wrist target, its
      name above it, a dotted line down to the surface, and the 5 cm box to grasp standing on that surface
      (labels are kept to one word: RViz's software rendering spreads multi-word labels apart; the legend is printed)
          green  = the arm alone reaches it (pre-check)
          orange = turning the waist (yaw) is enough
          red    = bending the waist (pitch) is needed
    - with --tasks: blue paths for the S3 tasks; each starts at its target (white balls: the end spots)
      (T-A1, T-A2: off the shelf, back to the handover spot in front of the chest; T-B1, T-B2: slide out from under
      the board to the front spot on the table)

This is DISPLAY ONLY. It never changes a measurement, unless you pass --furniture-collision.

Usage (from the kit root, with demo.launch.py running in another terminal):
    bash team_code/scenarios/show_in_rviz.sh                        furniture + points, keeps running (Ctrl+C to stop)
    bash team_code/scenarios/show_in_rviz.sh --tasks                + S3 task paths
    bash team_code/scenarios/show_in_rviz.sh --furniture-collision  also put the furniture into MoveIt's planning scene,
                                                                    so the MotionPlanning panel plans around it
    bash team_code/scenarios/show_in_rviz.sh --clear                remove the markers and the planning-scene furniture

--furniture-collision (old name --table-collision): remove it again (--clear) before running evaluate1/evaluate2/scenarios.
Furniture left in the planning scene would be counted as a collision; check_env.py reports it as FAIL.
"""
import argparse
import sys
from pathlib import Path
from typing import Dict, List

TEAM_CODE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TEAM_CODE))

from scenarios.scenario_config import (EXPECTED_REACH, OBJECT, OBSTACLES, POINTS, TASKS,  # noqa: E402
                                      surface_z, task_path, task_point)

FRAME = "base_stand"
TOPIC = "/scenario_markers"
# The collision objects use the same ids as run_scenarios.py (OBSTACLES names), so --clear also removes its furniture

COLORS = {                             # r, g, b, a
    "table": (0.60, 0.42, 0.25, 0.45),
    "shelf": (0.66, 0.45, 0.25, 0.75),
    "edge": (0.30, 0.20, 0.10, 1.0),
    "arm": (0.20, 0.80, 0.30, 1.0),
    "waist_yaw": (1.00, 0.60, 0.10, 1.0),
    "waist_pitch": (0.90, 0.20, 0.20, 1.0),
    "text": (1.0, 1.0, 1.0, 1.0),
    "drop": (0.85, 0.85, 0.85, 0.8),
    "task": (0.20, 0.50, 1.00, 0.9),
    "front": (1.0, 1.0, 1.0, 0.9),
    "object": (0.35, 0.75, 1.00, 0.9),
}
LEGEND = ("ball = wrist target (surface + 15 cm), light-blue cube below it = the 5 cm box to grasp; "
          "A1, A2 on the shelf board, B1, B2 on the table under it\n"
          "green: the arm alone reaches | orange: turning the waist is enough | red: bending the waist is needed")


def build_markers(tasks: bool = False) -> List[Dict[str, object]]:
    """Plain description of every marker (no ROS needed, so it can be tested without ROS)."""
    m: List[Dict[str, object]] = []

    def add(ns, mtype, pos=(0.0, 0.0, 0.0), scale=(1.0, 1.0, 1.0), color="text", points=None, text=""):
        m.append({"ns": ns, "id": len(m), "type": mtype, "pos": tuple(pos), "scale": tuple(scale),
                  "color": COLORS[color], "points": [tuple(p) for p in (points or [])], "text": text})

    for o in OBSTACLES:
        (x0, x1), (y0, y1), (z0, z1) = o["x_range"], o["y_range"], o["z_range"]
        add(o["part"], "CUBE", ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), (x1 - x0, y1 - y0, z1 - z0), o["part"])
        edge = [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1), (x0, y0, z1)]
        add(o["part"], "LINE_STRIP", scale=(0.006, 0, 0), color="edge", points=edge)

    size = float(OBJECT["size_m"])
    for name, (x, y, z) in POINTS.items():
        zs = surface_z(name)
        add("objects", "CUBE", (x, y, zs + size / 2), (size, size, size), "object")   # the box to grasp
        add("points", "SPHERE", (x, y, z), (0.04, 0.04, 0.04), EXPECTED_REACH[name])
        add("labels", "TEXT", (x, y, z + 0.07), (0, 0, 0.06), "text", text=name)
        steps = 6                                                     # dotted line wrist -> surface
        seg = [(x, y, zs + size + (z - zs - size) * k / steps) for k in range(steps + 1)]
        add("drop_lines", "LINE_LIST", scale=(0.004, 0, 0), color="drop",
            points=[p for k in range(0, steps, 2) for p in (seg[k], seg[k + 1])])

    # Only short labels without spaces: RViz with software rendering (LIBGL_ALWAYS_SOFTWARE) draws spaces in
    # text markers far too wide, which scatters multi-word labels across the scene. The legend is printed instead.

    if tasks:
        for spot in ("front", "handover"):
            f = task_point(spot)
            add("tasks", "SPHERE", f, (0.03, 0.03, 0.03), "front")
            add("tasks", "TEXT", (f[0] - 0.08, f[1], f[2] + 0.05), (0, 0, 0.05), "text", text=spot)
        for i, tname in enumerate(sorted(TASKS)):
            dy = 0.03 * (i - 1.5)                                     # keep the four paths apart
            path = [(p[0], p[1] + dy, p[2]) for p in task_path(tname)]
            add("tasks", "LINE_STRIP", scale=(0.008, 0, 0), color="task", points=path[:-1])
            add("tasks", "ARROW", scale=(0.010, 0.025, 0.035), color="task", points=path[-2:])
            # label at the middle of the transfer segment, just below the path: tasks sharing a destination
            # (T-A1/T-A2 -> handover, T-B1/T-B2 -> front) then no longer stack their labels on one spot,
            # and the label stays clear of the point labels drawn above the points
            mid = tuple((a + b) / 2 for a, b in zip(path[1], path[2]))
            add("tasks", "TEXT", (mid[0], mid[1], mid[2] - 0.06), (0, 0, 0.045), "text", text=tname)
    return m


def to_msg(markers: List[Dict[str, object]], stamp):
    from geometry_msgs.msg import Point
    from visualization_msgs.msg import Marker, MarkerArray
    arr = MarkerArray()
    clear = Marker()
    clear.header.frame_id = FRAME
    clear.action = Marker.DELETEALL
    arr.markers.append(clear)
    for d in markers:
        mk = Marker()
        mk.header.frame_id = FRAME
        mk.header.stamp = stamp
        mk.ns, mk.id = d["ns"], d["id"]
        mk.type = {"CUBE": Marker.CUBE, "SPHERE": Marker.SPHERE, "TEXT": Marker.TEXT_VIEW_FACING,
                   "LINE_STRIP": Marker.LINE_STRIP, "LINE_LIST": Marker.LINE_LIST, "ARROW": Marker.ARROW}[d["type"]]
        mk.action = Marker.ADD
        mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = (float(v) for v in d["pos"])
        mk.pose.orientation.w = 1.0
        mk.scale.x, mk.scale.y, mk.scale.z = (float(v) for v in d["scale"])
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = (float(v) for v in d["color"])
        for p in d["points"]:
            pt = Point()
            pt.x, pt.y, pt.z = (float(v) for v in p)
            mk.points.append(pt)
        mk.text = d["text"]
        arr.markers.append(mk)
    return arr


def set_scene_furniture(node, present: bool) -> bool:
    """Add or remove the furniture in MoveIt's planning scene (same boxes and ids as run_scenarios.py)."""
    import rclpy
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from moveit_msgs.srv import ApplyPlanningScene
    from shape_msgs.msg import SolidPrimitive
    cli = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    if not cli.wait_for_service(timeout_sec=10.0):
        print("[error] /apply_planning_scene not available. Is demo.launch.py running?")
        return False
    objs = []
    for o in OBSTACLES + [{"name": "table"}]:                     # "table" also removes an old single-table object
        if present and "x_range" not in o:
            continue
        co = CollisionObject()
        co.id, co.header.frame_id = o["name"], FRAME
        if present:
            (x0, x1), (y0, y1), (z0, z1) = o["x_range"], o["y_range"], o["z_range"]
            box = SolidPrimitive()
            box.type, box.dimensions = SolidPrimitive.BOX, [x1 - x0, y1 - y0, z1 - z0]
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2
            pose.orientation.w = 1.0
            co.primitives, co.primitive_poses, co.operation = [box], [pose], CollisionObject.ADD
        else:
            co.operation = CollisionObject.REMOVE
        objs.append(co)
    req = ApplyPlanningScene.Request()
    req.scene = PlanningScene()
    req.scene.is_diff = True
    req.scene.world.collision_objects = objs
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    return bool(fut.done() and fut.result() is not None and (fut.result().success or not present))


def main() -> int:
    ap = argparse.ArgumentParser(description="Show the scenario furniture and A1, A2, B1, B2 in RViz (display only).")
    ap.add_argument("--tasks", action="store_true", help="also draw the S3 task paths (T-A1, T-A2, T-B1, T-B2)")
    ap.add_argument("--furniture-collision", "--table-collision", dest="collision", action="store_true",
                    help="also add the furniture to MoveIt's planning scene (remove with --clear before measuring)")
    ap.add_argument("--clear", action="store_true", help="remove the markers and the planning-scene furniture, then exit")
    ap.add_argument("--once", action="store_true", help="publish once and exit (markers stay in RViz)")
    args = ap.parse_args()

    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from visualization_msgs.msg import MarkerArray

    rclpy.init()
    node = rclpy.create_node("scenario_markers")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    pub = node.create_publisher(MarkerArray, TOPIC, qos)
    try:
        if args.clear:
            pub.publish(to_msg([], node.get_clock().now().to_msg()))         # DELETEALL only
            ok = set_scene_furniture(node, False)
            rclpy.spin_once(node, timeout_sec=1.0)
            print("[ok] markers removed" + (", planning-scene furniture removed" if ok else
                                            " (planning scene not reachable; nothing else changed)"))
            return 0
        if args.collision:
            if not set_scene_furniture(node, True):
                print("[error] could not add the furniture to the planning scene")
                return 1
            print("[ok] furniture added to MoveIt's planning scene. REMOVE IT BEFORE MEASURING:"
                  " bash team_code/scenarios/show_in_rviz.sh --clear")
        markers = build_markers(tasks=args.tasks)
        pub.publish(to_msg(markers, node.get_clock().now().to_msg()))
        print("Legend: " + LEGEND.replace("\n", " | ")
              + (" | blue paths: " + ", ".join(f"{k} {t['from']}->{t['to']}" for k, t in sorted(TASKS.items()))
                 if args.tasks else ""))
        print(f"[ok] {len(markers)} markers on {TOPIC} (frame {FRAME}). In RViz: display 'Scenario (table, shelf, points)'"
              " — or Add > By topic > /scenario_markers > MarkerArray.")
        if args.once:
            rclpy.spin_once(node, timeout_sec=1.0)
            return 0
        print("Keeps running so RViz windows opened later also get the markers. Ctrl+C to stop "
              "(the markers stay visible until RViz restarts or you run --clear).")
        node.create_timer(2.0, lambda: pub.publish(to_msg(markers, node.get_clock().now().to_msg())))
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
