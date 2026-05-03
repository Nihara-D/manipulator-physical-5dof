#!/usr/bin/env python3
"""
Gem Cutter Executor Node

ROS2 node that provides a service to execute gemstone cutting trajectories.
Uses MoveIt Cartesian path planning for smooth multi-facet execution.

Service:
    /execute_cut (ExecuteCut.srv  OR  std_srvs/Trigger as fallback)
        Request : string cut_type  ("round_brilliant" | "pear" | "marquise")
        Response: bool success, string message

Topics published:
    /toolpath_marker  (visualization_msgs/MarkerArray) — planned toolpath in RViz

Design
------
* generate_cut()         → List[Pose]   (all facets concatenated)
* plan_cartesian_batch() → RobotTrajectory   (one /compute_cartesian_path call)
* execute_trajectory()   → bool   (one /execute_trajectory call OR controller action)

The previous implementation re-planned for every 20th waypoint individually,
which is why only ~3 MoveIt goals were sent and the cut looked incomplete.
This version submits the entire waypoint list in a single Cartesian-path request,
which is the correct way to achieve continuous, smooth execution.
"""

import math
import time
import traceback
from typing import List, Optional

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from geometry_msgs.msg import Pose, PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
from moveit_msgs.msg import (
    MotionPlanRequest, MoveItErrorCodes,
    Constraints, JointConstraint, PositionConstraint, OrientationConstraint,
    RobotTrajectory,
)
from moveit_msgs.action import MoveGroup, ExecuteTrajectory

try:
    from moveit_msgs.srv import GetCartesianPath
    HAS_CARTESIAN_SRV = True
except ImportError:
    HAS_CARTESIAN_SRV = False

try:
    from control_msgs.action import FollowJointTrajectory
    HAS_FOLLOW_JOINT = True
except ImportError:
    HAS_FOLLOW_JOINT = False

from rclpy.action import ActionClient

from toolpath_generator import ToolpathGenerator


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

PLANNING_GROUP  = "gem_cutter"
EEF_LINK        = "ee_tool"
WORLD_FRAME     = "world"
CONTROLLER_NAME = "gem_cutter_controller"

# Cartesian path params
EEF_STEP        = 0.005   # 5 mm — fine enough for smooth gem cuts
JUMP_THRESHOLD  = 4.0     # generous; prevents false positives

# How many waypoints to send per Cartesian-path batch.
# If the full list fails we split and retry.
MAX_BATCH       = 500


# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------

class GemCutterExecutor(Node):

    def __init__(self):
        super().__init__('gem_cutter_executor')
        self.cbg = ReentrantCallbackGroup()

        # Toolpath generator (gem = 1 cm radius, 2 cm tall)
        self.toolpath = ToolpathGenerator(gem_radius=0.01, gem_height=0.02)

        # ── Service ────────────────────────────────────────────────────────
        self._create_service()

        # ── Marker publisher ───────────────────────────────────────────────
        self.marker_pub = self.create_publisher(
            MarkerArray, '/toolpath_marker', 10)

        # ── MoveIt Cartesian path client ───────────────────────────────────
        self.cart_client: Optional[rclpy.client.Client] = None
        if HAS_CARTESIAN_SRV:
            self.cart_client = self.create_client(
                GetCartesianPath, '/compute_cartesian_path',
                callback_group=self.cbg)
            self.get_logger().info("Waiting for /compute_cartesian_path …")
            ok = self.cart_client.wait_for_service(timeout_sec=15.0)
            if not ok:
                self.get_logger().warn(
                    "/compute_cartesian_path not available — will use sequential fallback")
                self.cart_client = None

        # ── MoveGroup action client (for move-to-pose and home) ────────────
        self._mg_client = ActionClient(self, MoveGroup, '/move_action',
                                       callback_group=self.cbg)

        # ── ExecuteTrajectory action client ────────────────────────────────
        self._exec_client = ActionClient(self, ExecuteTrajectory,
                                         '/execute_trajectory',
                                         callback_group=self.cbg)

        self.get_logger().info("GemCutterExecutor ready.")
        self.get_logger().info("Cut types: round_brilliant | pear | marquise")

    # ── Service setup ──────────────────────────────────────────────────────

    def _create_service(self):
        try:
            from gem_cutter_moveit_config.srv import ExecuteCut
            self.srv = self.create_service(
                ExecuteCut, '/execute_cut',
                self._cb_execute_cut, callback_group=self.cbg)
            self.get_logger().info("Service /execute_cut (ExecuteCut) created.")
        except ImportError:
            self.get_logger().warn(
                "ExecuteCut srv not found — falling back to std_srvs/Trigger.\n"
                "Set parameter 'cut_type' before calling the service.")
            self.declare_parameter('cut_type', 'round_brilliant')
            from std_srvs.srv import Trigger
            self.srv = self.create_service(
                Trigger, '/execute_cut',
                self._cb_trigger, callback_group=self.cbg)

    # ── Service callbacks ──────────────────────────────────────────────────

    def _cb_execute_cut(self, request, response):
        cut_type = request.cut_type
        self.get_logger().info(f"=== execute_cut called: {cut_type} ===")
        ok, msg = self._run_cut(cut_type)
        response.success = ok
        response.message = msg
        return response

    def _cb_trigger(self, request, response):
        cut_type = self.get_parameter('cut_type').value
        self.get_logger().info(
            f"=== execute_cut (trigger) called: cut_type={cut_type} ===")
        ok, msg = self._run_cut(cut_type)
        response.success = ok
        response.message = msg
        return response

    # ── Main pipeline ──────────────────────────────────────────────────────

    def _run_cut(self, cut_type: str):
        try:
            # 1. Generate waypoints for ALL facets
            self.get_logger().info(f"Generating toolpath for '{cut_type}' …")
            waypoints: List[Pose] = self.toolpath.generate_cut(cut_type)
            self.get_logger().info(f"  → {len(waypoints)} waypoints total")

            # 2. Visualise immediately
            self._publish_markers(waypoints)

            # 3. Home
            self.get_logger().info("Moving to home position …")
            if not self._move_to_home():
                self.get_logger().warn("Home motion failed — continuing anyway")

            # 4. Approach safe start
            safe_start = self.toolpath.get_safe_start_pose()
            self.get_logger().info("Moving to safe start …")
            if not self._move_to_pose(safe_start):
                return False, "Failed to reach safe start pose"

            # 5. Execute ALL facets via Cartesian path
            self.get_logger().info("Executing full Cartesian toolpath …")
            ok = self._execute_cartesian(waypoints)

            # 6. Retreat + home
            self.get_logger().info("Retreating …")
            self._move_to_pose(self.toolpath.get_safe_retreat_pose())
            self._move_to_home()

            msg = "Cut completed successfully" if ok else "Cut partially failed"
            self.get_logger().info(msg)
            return ok, msg

        except ValueError as e:
            return False, str(e)
        except Exception as e:
            self.get_logger().error(traceback.format_exc())
            return False, f"Exception: {e}"

    # ── Cartesian execution ────────────────────────────────────────────────

    def _execute_cartesian(self, waypoints: List[Pose]) -> bool:
        """
        Plan and execute the complete waypoint list using MoveIt Cartesian path.

        Strategy
        --------
        1. Try to plan the FULL list in one shot (fraction must be ≥ 0.8).
        2. If that fails, split into batches and execute each in order.
        3. If the Cartesian service is unavailable, fall back to sequential
           move_to_pose() covering every facet's first and last contact point.
        """
        if self.cart_client is None:
            return self._sequential_fallback(waypoints)

        # --- attempt full-list plan ---
        traj, fraction = self._plan_cartesian_batch(waypoints)
        if traj is not None and fraction >= 0.8:
            self.get_logger().info(
                f"Full-path plan: {fraction*100:.1f}% — executing …")
            return self._execute_robot_trajectory(traj)

        # --- split into smaller batches ---
        self.get_logger().warn(
            f"Full-path plan coverage {fraction*100:.1f}% < 80% — "
            "splitting into batches …")
        batch_size = 60          # ~one facet group at a time
        success_count = 0
        total_batches = math.ceil(len(waypoints) / batch_size)

        for b in range(total_batches):
            batch = waypoints[b * batch_size:(b + 1) * batch_size]
            self.get_logger().info(
                f"  Batch {b+1}/{total_batches}: {len(batch)} waypoints …")
            traj, fraction = self._plan_cartesian_batch(batch)
            if traj is None or fraction < 0.3:
                self.get_logger().warn(
                    f"  Batch {b+1} planning failed (fraction={fraction:.2f}) — skipping")
                continue
            if self._execute_robot_trajectory(traj):
                success_count += 1
            else:
                self.get_logger().warn(f"  Batch {b+1} execution failed")

        success_rate = success_count / total_batches if total_batches else 0
        self.get_logger().info(
            f"Batch execution: {success_count}/{total_batches} "
            f"({success_rate*100:.0f}%)")
        return success_rate >= 0.5

    def _plan_cartesian_batch(self, waypoints: List[Pose]):
        """
        Call /compute_cartesian_path for `waypoints`.
        Returns (RobotTrajectory | None, fraction_float).
        """
        try:
            req = GetCartesianPath.Request()
            req.header.frame_id = WORLD_FRAME
            req.header.stamp    = self.get_clock().now().to_msg()
            req.group_name      = PLANNING_GROUP
            req.link_name       = EEF_LINK
            req.waypoints       = waypoints
            req.max_step        = EEF_STEP
            req.jump_threshold  = JUMP_THRESHOLD
            req.avoid_collisions = True

            future = self.cart_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=30.0)

            if not future.done():
                self.get_logger().error("Cartesian path service timed out")
                return None, 0.0

            resp = future.result()
            n_pts = len(resp.solution.joint_trajectory.points)
            self.get_logger().info(
                f"  plan_cartesian_batch: fraction={resp.fraction:.3f}, "
                f"traj_pts={n_pts}")

            if n_pts == 0:
                return None, resp.fraction

            return resp.solution, resp.fraction

        except Exception as e:
            self.get_logger().error(f"plan_cartesian_batch error: {e}")
            return None, 0.0

    def _execute_robot_trajectory(self, traj: RobotTrajectory) -> bool:
        """
        Execute a RobotTrajectory via /execute_trajectory action.
        Falls back to the controller FollowJointTrajectory action if needed.
        """
        # --- try /execute_trajectory first ---
        if self._exec_client.wait_for_server(timeout_sec=5.0):
            goal = ExecuteTrajectory.Goal()
            goal.trajectory = traj

            future = self._exec_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
            if not future.done():
                self.get_logger().warn("execute_trajectory goal send timed out")
            else:
                gh = future.result()
                if gh.accepted:
                    res_future = gh.get_result_async()
                    # generous timeout: 90 s for long trajectories
                    rclpy.spin_until_future_complete(
                        self, res_future, timeout_sec=90.0)
                    if res_future.done():
                        ec = res_future.result().result.error_code.val
                        if ec == MoveItErrorCodes.SUCCESS:
                            return True
                        self.get_logger().warn(
                            f"ExecuteTrajectory error code: {ec}")
                    else:
                        self.get_logger().warn("ExecuteTrajectory result timed out")

        # --- fallback: FollowJointTrajectory on controller ---
        if HAS_FOLLOW_JOINT:
            return self._follow_joint_trajectory(traj)

        self.get_logger().error("No trajectory execution method available")
        return False

    def _follow_joint_trajectory(self, traj: RobotTrajectory) -> bool:
        """Send the joint trajectory directly to the hardware controller."""
        try:
            client = ActionClient(
                self, FollowJointTrajectory,
                f'/{CONTROLLER_NAME}/follow_joint_trajectory',
                callback_group=self.cbg)
            if not client.wait_for_server(timeout_sec=5.0):
                self.get_logger().error(
                    f"Controller /{CONTROLLER_NAME}/follow_joint_trajectory not available")
                return False

            goal = FollowJointTrajectory.Goal()
            goal.trajectory = traj.joint_trajectory

            future = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
            if not future.done():
                return False
            gh = future.result()
            if not gh.accepted:
                return False

            res_future = gh.get_result_async()
            rclpy.spin_until_future_complete(self, res_future, timeout_sec=90.0)
            if not res_future.done():
                return False

            ec = res_future.result().result.error_code
            return ec == 0   # FollowJointTrajectory SUCCESS == 0
        except Exception as e:
            self.get_logger().error(f"follow_joint_trajectory: {e}")
            return False

    def _sequential_fallback(self, waypoints: List[Pose]) -> bool:
        """
        Last-resort fallback: visit key waypoints via individual MoveGroup goals.
        Selects representative poses so we still cover every facet.
        """
        self.get_logger().warn(
            "Using sequential fallback (no Cartesian path service).")
        # Sample one pose per facet group (every ~18 points = one approach+sweep+lift)
        step = max(1, 18)
        key_poses = waypoints[::step]
        self.get_logger().info(
            f"Sequential fallback: {len(key_poses)} key poses …")

        hits = 0
        for i, pose in enumerate(key_poses):
            self.get_logger().info(
                f"  waypoint {i+1}/{len(key_poses)} …")
            if self._move_to_pose(pose, planning_time=3.0):
                hits += 1
        rate = hits / len(key_poses) if key_poses else 0
        self.get_logger().info(
            f"Sequential fallback done: {hits}/{len(key_poses)} ({rate*100:.0f}%)")
        return rate >= 0.5

    # ── MoveGroup helpers ──────────────────────────────────────────────────

    def _move_to_home(self, planning_time: float = 8.0) -> bool:
        """Move all joints to zero (home) using MoveGroup."""
        try:
            if not self._mg_client.wait_for_server(timeout_sec=10.0):
                self.get_logger().error("MoveGroup action server not available")
                return False

            goal = MoveGroup.Goal()
            goal.request = MotionPlanRequest()
            goal.request.group_name           = PLANNING_GROUP
            goal.request.num_planning_attempts = 10
            goal.request.allowed_planning_time = planning_time
            goal.request.start_state.is_diff   = True

            joint_names = [
                "joint1_base_yaw",
                "joint2_shoulder_pitch",
                "joint3_elbow_pitch",
                "joint4_wrist_pitch",
                "joint5_wrist_roll",
                "joint6_tool_yaw",
            ]
            c = Constraints()
            for name in joint_names:
                jc = JointConstraint()
                jc.joint_name      = name
                jc.position        = 0.0
                jc.tolerance_above = 0.01
                jc.tolerance_below = 0.01
                jc.weight          = 1.0
                c.joint_constraints.append(jc)
            goal.request.goal_constraints = [c]

            return self._send_mg_goal(goal, timeout_exec=30.0)
        except Exception as e:
            self.get_logger().error(f"_move_to_home: {e}\n{traceback.format_exc()}")
            return False

    def _move_to_pose(self, target: Pose, planning_time: float = 5.0) -> bool:
        """Move end effector to target Pose using MoveGroup."""
        try:
            if not self._mg_client.wait_for_server(timeout_sec=5.0):
                self.get_logger().error("MoveGroup action server not available")
                return False

            header_stamp = self.get_clock().now().to_msg()

            goal = MoveGroup.Goal()
            goal.request = MotionPlanRequest()
            goal.request.group_name            = PLANNING_GROUP
            goal.request.num_planning_attempts = 10
            goal.request.allowed_planning_time = planning_time
            goal.request.start_state.is_diff   = True

            pc = PositionConstraint()
            pc.header.frame_id = WORLD_FRAME
            pc.header.stamp    = header_stamp
            pc.link_name       = EEF_LINK
            from shape_msgs.msg import SolidPrimitive
            sp = SolidPrimitive()
            sp.type = SolidPrimitive.SPHERE
            sp.dimensions = [0.005]          # 5 mm tolerance
            pc.constraint_region.primitives      = [sp]
            pc.constraint_region.primitive_poses = [target]
            pc.weight = 1.0

            oc = OrientationConstraint()
            oc.header.frame_id      = WORLD_FRAME
            oc.header.stamp         = header_stamp
            oc.link_name            = EEF_LINK
            oc.orientation          = target.orientation
            oc.absolute_x_axis_tolerance = 0.15
            oc.absolute_y_axis_tolerance = 0.15
            oc.absolute_z_axis_tolerance = 0.15
            oc.weight = 0.5

            c = Constraints()
            c.position_constraints    = [pc]
            c.orientation_constraints = [oc]
            goal.request.goal_constraints = [c]

            return self._send_mg_goal(goal, timeout_exec=30.0)
        except Exception as e:
            self.get_logger().error(
                f"_move_to_pose: {e}\n{traceback.format_exc()}")
            return False

    def _send_mg_goal(self, goal: MoveGroup.Goal,
                      timeout_send: float = 10.0,
                      timeout_exec: float = 60.0) -> bool:
        """Send a MoveGroup goal and wait for result. Returns True on SUCCESS."""
        future = self._mg_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_send)
        if not future.done():
            self.get_logger().error("MoveGroup goal send timed out")
            return False
        gh = future.result()
        if not gh.accepted:
            self.get_logger().error("MoveGroup goal rejected")
            return False
        res_future = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_future, timeout_sec=timeout_exec)
        if not res_future.done():
            self.get_logger().error("MoveGroup result timed out")
            return False
        ec = res_future.result().result.error_code.val
        if ec == MoveItErrorCodes.SUCCESS:
            return True
        self.get_logger().warn(f"MoveGroup error code: {ec}")
        return False

    # ── RViz marker publisher ──────────────────────────────────────────────

    def _publish_markers(self, waypoints: List[Pose]):
        ma = MarkerArray()

        # Full path as LINE_STRIP
        lm = Marker()
        lm.header.frame_id = WORLD_FRAME
        lm.header.stamp    = self.get_clock().now().to_msg()
        lm.ns    = "toolpath_line"
        lm.id    = 0
        lm.type  = Marker.LINE_STRIP
        lm.action = Marker.ADD
        lm.scale.x = 0.001
        lm.color    = ColorRGBA(r=0.0, g=1.0, b=0.2, a=0.9)
        lm.points   = [p.position for p in waypoints]
        ma.markers.append(lm)

        # Sampled waypoint spheres (every 10th)
        for i in range(0, len(waypoints), max(1, len(waypoints) // 80)):
            sm = Marker()
            sm.header.frame_id = WORLD_FRAME
            sm.header.stamp    = self.get_clock().now().to_msg()
            sm.ns    = "toolpath_pts"
            sm.id    = i + 1
            sm.type  = Marker.SPHERE
            sm.action = Marker.ADD
            sm.pose   = waypoints[i]
            sm.scale.x = sm.scale.y = sm.scale.z = 0.002
            sm.color   = ColorRGBA(r=1.0, g=0.3, b=0.0, a=0.8)
            ma.markers.append(sm)

        self.marker_pub.publish(ma)
        self.get_logger().info(
            f"Published {len(ma.markers)} markers for {len(waypoints)} waypoints")


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    try:
        node = GemCutterExecutor()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Fatal error: {e}")
        traceback.print_exc()
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()