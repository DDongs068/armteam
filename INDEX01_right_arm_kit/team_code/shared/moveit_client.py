"""
moveit_client.py — Shared client for the MoveIt 2 services (/compute_ik, /compute_fk, /check_state_validity) (do not edit)

Shared so that both teams use the same services, the same request settings and the same initial posture (all joints 0 rad).
Team code implements solve() by calling only the methods of this class.

Before running (Ubuntu 24.04 + ROS 2 Jazzy):
    source /opt/ros/jazzy/setup.bash
    source <ws>/install/setup.bash
    ros2 launch idx_robot_moveit_config demo.launch.py   # move_group must be running

Classes:
    MoveItClient:
        compute_ik(group, position, yaw)  -> dict | None : IK solution (joint name → rad), None if there is no solution
        fk_palm(q)                        -> (x, y, z)   : position of TIP_LINK (right_hand_base, the wrist)
        in_self_collision(q)              -> bool        : whether the posture is in self-collision
        full_state(q)                     -> dict        : partial joint values → all joint values (others 0)
        close()                                          : cleans up the node

Usage:
    with MoveItClient() as mc:
        q = mc.compute_ik("arm_only", (0.6, -0.3, 1.0))
"""
import math
from typing import Dict, Optional, Tuple

from .contract import BASE_FRAME, TIP_LINK
from .dynamics import GravityModel, load_model

SERVICE_TIMEOUT_S: float = 15.0
WAIT_SERVICE_S: float = 10.0
MOVEIT_SUCCESS: int = 1
MOVEIT_NO_IK_SOLUTION: int = -31


class MoveItClient:
    """Shared client wrapping the MoveIt 2 service calls. rclpy is imported only when the object is created."""

    def __init__(self, node_name: str = "index01_team_client", model: Optional[GravityModel] = None):
        """
        Args:
            node_name: ROS 2 node name
            model: GravityModel for joint limits and the full joint list (None = load from the contract path)
        """
        try:
            import rclpy
            from moveit_msgs.srv import GetPositionFK, GetPositionIK, GetStateValidity
        except ImportError as e:
            raise RuntimeError("rclpy / moveit_msgs not found. Source the ROS 2 Jazzy environment. "
                               "To check without ROS, use shared.mock_ik.MockIk.") from e
        self._rclpy = rclpy
        self._own_init = not rclpy.ok()
        if self._own_init:
            rclpy.init()
        self.model = model or load_model()
        self.node = rclpy.create_node(node_name)
        self._ik = self.node.create_client(GetPositionIK, "/compute_ik")
        self._fk = self.node.create_client(GetPositionFK, "/compute_fk")
        self._valid = self.node.create_client(GetStateValidity, "/check_state_validity")
        for c in (self._ik, self._fk, self._valid):
            if not c.wait_for_service(timeout_sec=WAIT_SERVICE_S):
                self.close()
                raise RuntimeError(f"service not available: {c.srv_name} (check that move_group is running)")

    # ---------------- internal ----------------
    def _call(self, client, req):
        """Calls a service synchronously. RuntimeError on timeout or empty response."""
        fut = client.call_async(req)
        self._rclpy.spin_until_future_complete(self.node, fut, timeout_sec=SERVICE_TIMEOUT_S)
        if not fut.done():
            fut.cancel()
            raise RuntimeError(f"service timeout: {client.srv_name}")
        res = fut.result()
        if res is None:
            raise RuntimeError(f"empty response: {client.srv_name}")
        return res

    def _robot_state(self, q: Dict[str, float]):
        """dict of all joint values → moveit_msgs/RobotState."""
        from moveit_msgs.msg import RobotState
        full = self.full_state(q)
        s = RobotState()
        s.is_diff = False
        s.joint_state.name = list(full)
        s.joint_state.position = list(full.values())
        return s

    # ---------------- public API ----------------
    def full_state(self, q: Dict[str, float]) -> Dict[str, float]:
        """Fills partial joint values into all joint values. Joints not given (waist included) are 0 rad."""
        return self.model.full(q)

    def compute_ik(self, group: str, position: Tuple[float, float, float], yaw: float = 0.0,
                   seed: Optional[Dict[str, float]] = None) -> Optional[Dict[str, float]]:
        """Sends one position-only IK request to MoveIt /compute_ik.

        Args:
            group: SRDF planning group name ("arm_only" or "arm_torso")
            position: target position of TIP_LINK (the wrist) in the base_stand frame, m
            yaw: recorded only (ignored with the position-only IK setting)
            seed: initial posture. None = all joints 0 rad (common rule for both teams)
        Returns:
            dict | None: solution for the group's joints {joint: rad}. None if there is no solution
        """
        from moveit_msgs.srv import GetPositionIK
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name = group
        r.ik_link_name = TIP_LINK
        r.pose_stamped.header.frame_id = BASE_FRAME
        p = r.pose_stamped.pose
        p.position.x, p.position.y, p.position.z = (float(v) for v in position)
        p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        r.robot_state = self._robot_state(seed or {})
        r.avoid_collisions = True
        ans = self._call(self._ik, req)
        if ans.error_code.val == MOVEIT_NO_IK_SOLUTION:
            return None
        if ans.error_code.val != MOVEIT_SUCCESS:
            raise RuntimeError(f"IK service error code {ans.error_code.val} for group={group}, goal={position}")
        return dict(zip(ans.solution.joint_state.name, ans.solution.joint_state.position))

    def fk_palm(self, q: Dict[str, float]) -> Tuple[float, float, float]:
        """Position of TIP_LINK (the wrist) in the base_stand frame at joint values q."""
        from moveit_msgs.srv import GetPositionFK
        req = GetPositionFK.Request()
        req.header.frame_id = BASE_FRAME
        req.fk_link_names = [TIP_LINK]
        req.robot_state = self._robot_state(q)
        ans = self._call(self._fk, req)
        if ans.error_code.val != MOVEIT_SUCCESS or len(ans.pose_stamped) != 1:
            raise RuntimeError(f"FK failed (code {ans.error_code.val})")
        pos = ans.pose_stamped[0].pose.position
        return (pos.x, pos.y, pos.z)

    def in_self_collision(self, q: Dict[str, float]) -> bool:
        """True if joint values q are in self-collision (with the regenerated ACM)."""
        from moveit_msgs.srv import GetStateValidity
        req = GetStateValidity.Request()
        req.robot_state = self._robot_state(q)
        req.group_name = ""
        ans = self._call(self._valid, req)
        return bool(ans.contacts) or not ans.valid

    def close(self) -> None:
        """Cleans up the node, and shuts rclpy down if this class initialised it."""
        try:
            self.node.destroy_node()
        except AttributeError:
            pass
        if self._own_init and self._rclpy.ok():
            self._rclpy.shutdown()

    def __enter__(self) -> "MoveItClient":
        return self

    def __exit__(self, *exc) -> None:
        self.close()


if __name__ == "__main__":
    # Smoke test: with ROS, connect to the services + FK at the zero posture; otherwise print a note only
    try:
        with MoveItClient() as mc:
            print("palm position at zero pose:", mc.fk_palm({}))
            print("zero pose in self-collision:", mc.in_self_collision({}))
    except RuntimeError as e:
        print("[info] MoveIt not connected (normal on a PC without ROS):", e)
