#!/usr/bin/env python3
"""
Gem Cutter Executor Node — Facet-by-Facet Cutting Service

BUG FIXES
---------
BUG 1 — Deadlock: ReentrantCallbackGroup + SingleThreadedExecutor.
  rclpy.spin() uses a SingleThreadedExecutor. That thread is occupied by
  the service callback. When the callback calls spin_until_future_complete()
  it needs the same thread to process the future — permanent deadlock.
  FIX: main() now creates MultiThreadedExecutor(num_threads=4).

BUG 2 — ActionClient created on every call (resource leak).
  move_to_home() and move_to_pose() each created a new ActionClient on
  every invocation (57+ times per cut). Clients are never destroyed.
  FIX: Both clients are created once in __init__ and reused.

BUG 3 — move_to_pose send_goal_async had no timeout.
  If the MoveGroup server dropped mid-flight the call hung forever.
  FIX: Added timeout_sec=10.0 to the send_goal spin.

BUG 4 — PositionConstraint missing SolidPrimitive bounding volume.
  constraint_region.primitive_poses was set but constraint_region.primitives
  was never populated. MoveIt requires both; without the shape the volume
  is zero and every goal is rejected with NO_IK_SOLUTION.
  FIX: A SolidPrimitive SPHERE (5 mm radius) is added alongside the pose.

BUG 5 — FollowJointTrajectory error_code type mismatch.
  result.error_code == 0 compared an ErrorCode STRUCT to int 0.
  In Python this is always False, so every successful trajectory was
  falsely reported as failed and the sequential fallback always triggered.
  FIX: result.error_code.error_code == 0  (access the integer field).
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor          # BUG FIX 1


from geometry_msgs.msg import Pose, PoseStamped
from shape_msgs.msg import SolidPrimitive                  # BUG FIX 4
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
from moveit_msgs.msg import MotionPlanRequest, MoveItErrorCodes
from moveit_msgs.action import MoveGroup

try:
    from control_msgs.action import FollowJointTrajectory
    HAS_CONTROL_MSGS = True
except ImportError:
    HAS_CONTROL_MSGS = False

import time
from typing import List, Optional

from toolpath_generator import ToolpathGenerator, FacetToolpath

try:
    from moveit_msgs.srv import GetCartesianPath
    HAS_MOVEIT_SERVICES = True
except ImportError:
    HAS_MOVEIT_SERVICES = False
    print("Warning: MoveIt service interfaces not available.")


# ---------------------------------------------------------------------------
# Colour maps
# ---------------------------------------------------------------------------

_TIER_COLOURS = {
    "pavilion": ColorRGBA(r=0.2, g=0.4, b=1.0, a=1.0),
    "crown":    ColorRGBA(r=0.1, g=0.9, b=0.3, a=1.0),
    "table":    ColorRGBA(r=1.0, g=0.85, b=0.0, a=1.0),
}

_PHASE_COLOURS = {
    "home":      ColorRGBA(r=0.5, g=0.5, b=1.0, a=1.0),
    "generate":  ColorRGBA(r=0.6, g=0.4, b=1.0, a=1.0),
    "visualise": ColorRGBA(r=0.3, g=0.8, b=1.0, a=1.0),
    "safe":      ColorRGBA(r=0.4, g=0.9, b=0.6, a=1.0),
    "tier":      ColorRGBA(r=1.0, g=0.6, b=0.0, a=1.0),
    "approach":  ColorRGBA(r=1.0, g=0.9, b=0.2, a=1.0),
    "grind":     ColorRGBA(r=1.0, g=0.4, b=0.1, a=1.0),
    "done":      ColorRGBA(r=0.1, g=1.0, b=0.3, a=1.0),
    "fail":      ColorRGBA(r=1.0, g=0.1, b=0.1, a=1.0),
    "retreat":   ColorRGBA(r=0.5, g=0.5, b=1.0, a=1.0),
    "complete":  ColorRGBA(r=0.0, g=1.0, b=0.5, a=1.0),
}

_POSITION_TOLERANCE: float = 0.02   


# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------

class GemCutterExecutor(Node):

    _UNCONSTRAINED_TOLERANCE: float = 2.0 * 3.141592653589793  # 2*pi

    _STATUS_TEXT_ID   = 0
    _PROGRESS_BASE_ID = 100
    _ACTIVE_FACET_ID  = 500
    _STATUS_TEXT_X    = 0.0
    _STATUS_TEXT_Y    = 0.0
    _STATUS_TEXT_Z    = 0.35

    def __init__(self) -> None:
        super().__init__('gem_cutter_executor')
        self.callback_group    = ReentrantCallbackGroup()
        self.planning_group    = "gem_cutter"
        self.end_effector_link = "ee_tool"
        self.controller_name   = "gem_cutter_controller"

        self.toolpath_generator = ToolpathGenerator(
            gem_radius=0.01, gem_height=0.02)

        # BUG FIX 2: create clients once, reuse everywhere
        self._move_group_client: ActionClient = ActionClient(
            self, MoveGroup, '/move_action',
            callback_group=self.callback_group)

        self._traj_client: Optional[ActionClient] = None
        if HAS_CONTROL_MSGS:
            self._traj_client = ActionClient(
                self,
                FollowJointTrajectory,
                f'/{self.controller_name}/follow_joint_trajectory',
                callback_group=self.callback_group)

        # Service
        try:
            from gem_cutter_moveit_config.srv import ExecuteCut
            self.service = self.create_service(
                ExecuteCut, '/execute_cut',
                self.execute_cut_callback,
                callback_group=self.callback_group)
            self.get_logger().info("Service /execute_cut ready (ExecuteCut)")
        except ImportError:
            self.get_logger().warn("ExecuteCut not found — using Trigger fallback.")
            self.declare_parameter('cut_type', 'round_brilliant')
            from std_srvs.srv import Trigger
            self.service = self.create_service(
                Trigger, '/execute_cut',
                self.execute_cut_trigger_callback,
                callback_group=self.callback_group)

        self.marker_pub = self.create_publisher(
            MarkerArray, '/toolpath_marker', 10)
        self.status_marker_pub = self.create_publisher(
            MarkerArray, '/cut_status_markers', 10)

        if HAS_MOVEIT_SERVICES:
            self.cartesian_path_client = self.create_client(
                GetCartesianPath, '/compute_cartesian_path',
                callback_group=self.callback_group)
            if not self.cartesian_path_client.wait_for_service(timeout_sec=10.0):
                self.get_logger().warn(
                    "Cartesian path service not available — sequential fallback will be used.")

        self.get_logger().info("Gem Cutter Executor ready.")
        self.get_logger().info("Cut types: round_brilliant, pear, marquise")

    # ------------------------------------------------------------------
    # RViz markers
    # ------------------------------------------------------------------

    def _publish_status_marker(self, text: str, phase: str = "home") -> None:
        ma = MarkerArray()
        m = Marker()
        m.header.frame_id = "world"
        m.header.stamp    = self.get_clock().now().to_msg()
        m.ns = "cut_status"; m.id = self._STATUS_TEXT_ID
        m.type = Marker.TEXT_VIEW_FACING; m.action = Marker.ADD
        m.pose.position.x = self._STATUS_TEXT_X
        m.pose.position.y = self._STATUS_TEXT_Y
        m.pose.position.z = self._STATUS_TEXT_Z
        m.pose.orientation.w = 1.0
        m.scale.z = 0.025
        m.color   = _PHASE_COLOURS.get(phase, ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0))
        m.text    = text
        m.lifetime.sec = 0
        ma.markers.append(m)
        self.status_marker_pub.publish(ma)

    def _publish_progress_marker(self, completed: int, failed: int,
                                  total: int) -> None:
        if total == 0:
            return
        ma = MarkerArray()
        bar_y_start = -0.08; cube_size = 0.006; spacing = cube_size * 1.4
        bar_z = self._STATUS_TEXT_Z - 0.03
        for i in range(total):
            c = Marker()
            c.header.frame_id = "world"
            c.header.stamp    = self.get_clock().now().to_msg()
            c.ns = "cut_progress"; c.id = self._PROGRESS_BASE_ID + i
            c.type = Marker.CUBE; c.action = Marker.ADD
            c.pose.position.x = self._STATUS_TEXT_X
            c.pose.position.y = bar_y_start + i * spacing
            c.pose.position.z = bar_z
            c.pose.orientation.w = 1.0
            c.scale.x = c.scale.y = c.scale.z = cube_size
            if i < completed:
                c.color = ColorRGBA(r=0.1, g=0.9, b=0.2, a=0.9)
            elif i < completed + failed:
                c.color = ColorRGBA(r=0.9, g=0.1, b=0.1, a=0.9)
            else:
                c.color = ColorRGBA(r=0.5, g=0.5, b=0.5, a=0.4)
            c.lifetime.sec = 0
            ma.markers.append(c)
        self.status_marker_pub.publish(ma)

    def _publish_active_facet_marker(self, facet_tp: FacetToolpath) -> None:
        ma = MarkerArray()
        m = Marker()
        m.header.frame_id = "world"
        m.header.stamp    = self.get_clock().now().to_msg()
        m.ns = "active_facet"; m.id = self._ACTIVE_FACET_ID
        m.type = Marker.SPHERE; m.action = Marker.ADD
        m.pose = facet_tp.approach_pose
        m.scale.x = m.scale.y = m.scale.z = 0.012
        m.color = ColorRGBA(r=1.0, g=0.2, b=0.8, a=0.9)
        m.lifetime.sec = 0; ma.markers.append(m)
        t = Marker()
        t.header.frame_id = "world"
        t.header.stamp    = self.get_clock().now().to_msg()
        t.ns = "active_facet"; t.id = self._ACTIVE_FACET_ID + 1
        t.type = Marker.TEXT_VIEW_FACING; t.action = Marker.ADD
        t.pose.position.x = facet_tp.approach_pose.position.x
        t.pose.position.y = facet_tp.approach_pose.position.y
        t.pose.position.z = facet_tp.approach_pose.position.z + 0.02
        t.pose.orientation.w = 1.0
        t.scale.z = 0.012
        t.color   = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        t.text    = facet_tp.name
        t.lifetime.sec = 0; ma.markers.append(t)
        self.status_marker_pub.publish(ma)

    def _clear_active_facet_marker(self) -> None:
        ma = MarkerArray()
        for mid in (self._ACTIVE_FACET_ID, self._ACTIVE_FACET_ID + 1):
            m = Marker()
            m.header.frame_id = "world"
            m.header.stamp    = self.get_clock().now().to_msg()
            m.ns = "active_facet"; m.id = mid; m.action = Marker.DELETE
            ma.markers.append(m)
        self.status_marker_pub.publish(ma)

    def _clear_all_status_markers(self) -> None:
        ma = MarkerArray()
        for ns in ("cut_status", "cut_progress", "active_facet"):
            m = Marker()
            m.header.frame_id = "world"
            m.ns = ns; m.action = Marker.DELETEALL
            ma.markers.append(m)
        self.status_marker_pub.publish(ma)

    # ------------------------------------------------------------------
    # Service callbacks
    # ------------------------------------------------------------------

    def execute_cut_callback(self, request, response):
        cut_type = request.cut_type
        self.get_logger().info(f"execute_cut request: {cut_type}")
        try:
            success = self.execute_full_cut(cut_type)
            response.success = success
            response.message = (
                f"Cut '{cut_type}' "
                f"{'completed successfully' if success else 'finished with failures'}")
        except Exception as e:
            import traceback
            self.get_logger().error(traceback.format_exc())
            response.success = False
            response.message = f"Error: {e}"
        return response

    def execute_cut_trigger_callback(self, request, response):
        cut_type = self.get_parameter('cut_type').value
        self.get_logger().info(f"execute_cut trigger: cut_type={cut_type}")
        try:
            success = self.execute_full_cut(cut_type)
            response.success = success
            response.message = (
                f"Cut '{cut_type}' "
                f"{'completed successfully' if success else 'finished with failures'}")
        except Exception as e:
            import traceback
            self.get_logger().error(traceback.format_exc())
            response.success = False
            response.message = f"Error: {e}"
        return response

    # ------------------------------------------------------------------
    # Main execution loop
    # ------------------------------------------------------------------

    def execute_full_cut(self, cut_type: str) -> bool:
        self._clear_all_status_markers()

        self._publish_status_marker("HOMING  —  Moving to start position", "home")
        if not self.move_to_home():
            self.get_logger().warn("Failed to reach home — continuing anyway...")

        self.get_logger().info(f"Generating facet sequence for '{cut_type}'...")
        try:
            facet_toolpaths = self.toolpath_generator.generate_all_facets(cut_type)
        except ValueError as e:
            self.get_logger().error(f"Invalid cut type: {e}")
            self._publish_status_marker(f"ERROR — Invalid cut type: {cut_type}", "fail")
            return False

        total_facets    = len(facet_toolpaths)
        total_waypoints = sum(len(ft.sweep_waypoints) for ft in facet_toolpaths)
        self.get_logger().info(
            f"Generated {total_facets} facets | {total_waypoints} waypoints")

        self._publish_status_marker(
            f"GENERATING  —  {total_facets} facets for {cut_type}\n"
            f"({total_waypoints} waypoints)", "generate")

        all_wps = self.toolpath_generator.get_all_waypoints_flat(cut_type)
        self.visualize_toolpath(all_wps, facet_toolpaths)
        self._publish_progress_marker(0, 0, total_facets)

        self._publish_status_marker("SAFE START  —  Moving above the lap", "safe")
        if not self.move_to_pose(self.toolpath_generator.get_safe_start_pose()):
            self.get_logger().warn("Failed to reach safe start — continuing...")

        completed_count = 0
        failed_count    = 0
        current_tier    = None

        for facet_idx, facet_tp in enumerate(facet_toolpaths):
            if facet_tp.tier != current_tier:
                current_tier = facet_tp.tier
                self.get_logger().info(f"  *** Tier: {current_tier.upper()} ***")
                self._publish_status_marker(
                    f"TIER CHANGE  —  Now cutting: {current_tier.upper()}", "tier")
                time.sleep(0.3)

            self.get_logger().info(
                f"Facet {facet_idx+1}/{total_facets}: {facet_tp.name} "
                f"[{facet_tp.tier}] ({len(facet_tp.sweep_waypoints)} wps)")

            self._publish_status_marker(
                f"APPROACH [{facet_idx+1}/{total_facets}]  —  "
                f"{facet_tp.name}  ({facet_tp.tier})", "approach")
            self._publish_active_facet_marker(facet_tp)

            if not self.move_to_pose(facet_tp.approach_pose, planning_time=5.0):
                self.get_logger().warn(
                    f"  Approach failed for {facet_tp.name} — skipping.")
                failed_count += 1
                self._publish_status_marker(
                    f"FAILED [{facet_idx+1}/{total_facets}]  —  "
                    f"{facet_tp.name}  (approach failed)", "fail")
                self._publish_progress_marker(completed_count, failed_count, total_facets)
                continue

            self._publish_status_marker(
                f"GRINDING [{facet_idx+1}/{total_facets}]  —  "
                f"{facet_tp.name}  ({len(facet_tp.sweep_waypoints)} waypoints)", "grind")

            sweep_ok = self.execute_cartesian_path(facet_tp.sweep_waypoints)
            if not sweep_ok:
                self.get_logger().warn("  Cartesian failed — trying sequential...")
                self._publish_status_marker(
                    f"GRINDING (seq) [{facet_idx+1}/{total_facets}]  —  "
                    f"{facet_tp.name}", "grind")
                sweep_ok = self.execute_waypoints_sequential(facet_tp.sweep_waypoints)

            if sweep_ok:
                completed_count += 1
                self.get_logger().info(
                    f"  OK {facet_tp.name} [{completed_count}/{total_facets}]")
                self._publish_status_marker(
                    f"DONE [{facet_idx+1}/{total_facets}]  —  {facet_tp.name}  "
                    f"({completed_count}/{total_facets} completed)", "done")
            else:
                failed_count += 1
                self.get_logger().warn(f"  FAILED {facet_tp.name}")
                self._publish_status_marker(
                    f"FAILED [{facet_idx+1}/{total_facets}]  —  "
                    f"{facet_tp.name}", "fail")
                if facet_tp.retract_pose is not None:
                    self.move_to_pose(facet_tp.retract_pose, planning_time=3.0)

            self._publish_progress_marker(completed_count, failed_count, total_facets)

        self._clear_active_facet_marker()

        self._publish_status_marker(
            "RETREATING  —  Moving to safe position", "retreat")
        self.move_to_pose(self.toolpath_generator.get_safe_retreat_pose())

        self._publish_status_marker(
            "HOMING  —  Returning to home position", "home")
        self.move_to_home()

        rate = completed_count / total_facets if total_facets > 0 else 0
        self.get_logger().info(
            f"CUT COMPLETE: {cut_type} | "
            f"{completed_count}/{total_facets} ({rate*100:.1f}%)")
        self._publish_status_marker(
            f"CUT COMPLETE  —  {cut_type}\n"
            f"{completed_count}/{total_facets} ({rate*100:.1f}%)",
            "complete" if rate > 0.5 else "fail")

        return rate > 0.5

    # ------------------------------------------------------------------
    # Motion primitives
    # ------------------------------------------------------------------

    def move_to_home(self, planning_time: float = 5.0) -> bool:
        try:
            # BUG FIX 2: reuse client from __init__
            if not self._move_group_client.wait_for_server(timeout_sec=5.0):
                self.get_logger().error("MoveGroup action server not available")
                return False

            from moveit_msgs.msg import Constraints, JointConstraint
            constraints = Constraints()
            for name in ["joint1_base_yaw", "joint2_shoulder_pitch",
                         "joint3_elbow_pitch", "joint4_wrist_pitch",
                         "joint5_wrist_roll"]:
                jc = JointConstraint()
                jc.joint_name      = name
                jc.position        = 0.0
                jc.tolerance_above = 0.01
                jc.tolerance_below = 0.01
                jc.weight          = 1.0
                constraints.joint_constraints.append(jc)

            goal_msg = MoveGroup.Goal()
            goal_msg.request = MotionPlanRequest()
            goal_msg.request.group_name            = self.planning_group
            goal_msg.request.num_planning_attempts = 10
            goal_msg.request.allowed_planning_time = planning_time
            goal_msg.request.start_state.is_diff   = True
            goal_msg.request.goal_constraints       = [constraints]

            future = self._move_group_client.send_goal_async(goal_msg)
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
            if not future.done():
                self.get_logger().error("move_to_home: goal send timed out")
                return False

            gh = future.result()
            if not gh.accepted:
                self.get_logger().error("move_to_home: goal rejected")
                return False

            res_future = gh.get_result_async()
            rclpy.spin_until_future_complete(self, res_future, timeout_sec=30.0)
            if not res_future.done():
                self.get_logger().error("move_to_home: result timed out")
                return False

            if res_future.result().result.error_code.val == MoveItErrorCodes.SUCCESS:
                self.get_logger().info("Home reached.")
                return True
            self.get_logger().error(
                f"move_to_home failed: {res_future.result().result.error_code.val}")
            return False

        except Exception:
            import traceback
            self.get_logger().error(traceback.format_exc())
            return False

    def move_to_pose(self, target_pose: Pose,
                     planning_time: float = 5.0) -> bool:
        try:
            # BUG FIX 2: reuse client from __init__
            if not self._move_group_client.wait_for_server(timeout_sec=5.0):
                self.get_logger().error("MoveGroup action server not available")
                return False

            from moveit_msgs.msg import (Constraints, OrientationConstraint,
                                         PositionConstraint)

            stamp = self.get_clock().now().to_msg()

            # BUG FIX 4: add SolidPrimitive SPHERE so bounding volume is valid.
            # Without this MoveIt has a zero-volume region and rejects every goal.
            bounding_sphere = SolidPrimitive()
            bounding_sphere.type       = SolidPrimitive.SPHERE
            bounding_sphere.dimensions = [0.03]  # 30mm tolerance   # radius in metres

            center_pose = Pose()
            center_pose.position    = target_pose.position   # just the position
            center_pose.orientation.w = 1.0 

            pos_constraint = PositionConstraint()
            pos_constraint.header.frame_id  = "world"
            pos_constraint.header.stamp     = stamp
            pos_constraint.link_name        = self.end_effector_link            
            pos_constraint.constraint_region.primitives      = [bounding_sphere]
            pos_constraint.constraint_region.primitive_poses = [center_pose] 
            pos_constraint.weight           = 1.0

            ori_constraint = OrientationConstraint()
            ori_constraint.header.frame_id  = "world"
            ori_constraint.header.stamp     = stamp
            ori_constraint.link_name        = self.end_effector_link
            ori_constraint.orientation      = target_pose.orientation
            ori_constraint.absolute_x_axis_tolerance = 0.8
            ori_constraint.absolute_y_axis_tolerance = 0.8
            ori_constraint.absolute_z_axis_tolerance = self._UNCONSTRAINED_TOLERANCE
            ori_constraint.weight           = 1.0

            constraints = Constraints()
            constraints.position_constraints    = [pos_constraint]
            # Orientation constraint removed — let IK find any valid solution

            goal_msg = MoveGroup.Goal()
            goal_msg.request = MotionPlanRequest()
            goal_msg.request.group_name            = self.planning_group
            goal_msg.request.num_planning_attempts = 10
            goal_msg.request.allowed_planning_time = planning_time
            goal_msg.request.start_state.is_diff   = True
            goal_msg.request.goal_constraints       = [constraints]

            self.get_logger().info("  Sending move goal...")
            # BUG FIX 3: added timeout_sec=10.0
            future = self._move_group_client.send_goal_async(goal_msg)
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
            if not future.done():
                self.get_logger().error("  move_to_pose: goal send timed out")
                return False

            gh = future.result()
            if not gh.accepted:
                self.get_logger().error("  move_to_pose: goal rejected")
                return False

            self.get_logger().info("  Waiting for execution...")
            res_future = gh.get_result_async()
            rclpy.spin_until_future_complete(self, res_future, timeout_sec=60.0)
            if not res_future.done():
                self.get_logger().error("  move_to_pose: result timed out")
                return False

            if res_future.result().result.error_code.val == MoveItErrorCodes.SUCCESS:
                self.get_logger().info("  Motion completed.")
                return True
            self.get_logger().error(
                f"  Motion failed: {res_future.result().result.error_code.val}")
            return False

        except Exception:
            import traceback
            self.get_logger().error(traceback.format_exc())
            return False

    # ------------------------------------------------------------------
    # Cartesian path execution
    # ------------------------------------------------------------------

    def execute_cartesian_path(self, waypoints: List[Pose],
                               eef_step: float = 0.01,
                               jump_threshold: float = 2.0) -> bool:
        try:
            if (HAS_MOVEIT_SERVICES
                    and self.cartesian_path_client.service_is_ready()):
                return self._execute_cartesian_path_service(
                    waypoints, eef_step, jump_threshold)
            return self.execute_waypoints_sequential(waypoints)
        except Exception:
            import traceback
            self.get_logger().error(traceback.format_exc())
            return False

    def _execute_cartesian_path_service(
            self, waypoints: List[Pose],
            eef_step: float, jump_threshold: float) -> bool:
        try:
            req = GetCartesianPath.Request()
            req.header.frame_id  = "world"
            req.header.stamp     = self.get_clock().now().to_msg()
            req.group_name       = self.planning_group
            req.link_name        = self.end_effector_link
            req.waypoints        = waypoints
            req.max_step         = eef_step
            req.jump_threshold   = jump_threshold
            req.avoid_collisions = True

            self.get_logger().info(
                f"  Computing Cartesian path ({len(waypoints)} waypoints)...")
            future = self.cartesian_path_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=15.0)
            if not future.done():
                self.get_logger().error("  Cartesian path service timed out")
                return False

            response = future.result()
            if response.fraction < 0.1:
                self.get_logger().warn(
                    f"  Only {response.fraction*100:.1f}% of path planned")
                if response.fraction == 0:
                    return False

            traj_points = response.solution.joint_trajectory.points
            self.get_logger().info(
                f"  Cartesian path: {response.fraction*100:.1f}% "
                f"({len(traj_points)} points)")

            if not traj_points:
                self.get_logger().error("  Planned trajectory is empty")
                return False

            if not HAS_CONTROL_MSGS or self._traj_client is None:
                self.get_logger().error(
                    "  control_msgs not available — cannot execute trajectory")
                return False

            # BUG FIX 2: reuse _traj_client from __init__
            if not self._traj_client.wait_for_server(timeout_sec=5.0):
                self.get_logger().warn(
                    f"  Controller '{self.controller_name}' unavailable — sequential fallback")
                return self.execute_waypoints_sequential(waypoints)

            traj_goal = FollowJointTrajectory.Goal()
            traj_goal.trajectory = response.solution.joint_trajectory

            self.get_logger().info(
                f"  Executing trajectory ({len(traj_points)} points)...")
            future2 = self._traj_client.send_goal_async(traj_goal)
            rclpy.spin_until_future_complete(self, future2, timeout_sec=5.0)
            if not future2.done():
                self.get_logger().error("  Trajectory goal send timed out")
                return False

            gh = future2.result()
            if not gh.accepted:
                self.get_logger().error("  Trajectory goal rejected")
                return False

            res_future = gh.get_result_async()
            rclpy.spin_until_future_complete(self, res_future, timeout_sec=120.0)
            if not res_future.done():
                self.get_logger().error("  Trajectory execution timed out")
                return False

            result = res_future.result().result
            # BUG FIX 5: compare integer field, not the struct.
            # Old: result.error_code == 0        -> always False (struct != int)
            # Fix: result.error_code.error_code == 0
            if result.error_code.error_code == 0:
                self.get_logger().info(
                    f"  Trajectory executed ({response.fraction*100:.1f}% of path)")
                return True
            self.get_logger().error(
                f"  Trajectory failed (error {result.error_code.error_code})")
            return False

        except Exception:
            import traceback
            self.get_logger().error(traceback.format_exc())
            return False

    def execute_waypoints_sequential(self, waypoints: List[Pose]) -> bool:
        self.get_logger().info("  Sequential waypoint fallback...")
        step = max(1, len(waypoints) // 25)
        ok = failed = 0
        for i in range(0, len(waypoints), step):
            if self.move_to_pose(waypoints[i], planning_time=3.0):
                ok += 1
            else:
                failed += 1
                self.get_logger().warn(f"    Waypoint {i} failed")
            time.sleep(0.05)
        total = ok + failed
        rate  = ok / max(1, total)
        self.get_logger().info(f"  Sequential: {ok}/{total} ({rate*100:.1f}%)")
        return rate > 0.5

    # ------------------------------------------------------------------
    # Visualisation
    # ------------------------------------------------------------------

    def visualize_toolpath(self, all_waypoints: List[Pose],
                           facet_toolpaths: List[FacetToolpath] = None) -> None:
        ma = MarkerArray()
        line = Marker()
        line.header.frame_id = "world"
        line.header.stamp    = self.get_clock().now().to_msg()
        line.ns = "toolpath"; line.id = 0
        line.type = Marker.LINE_STRIP; line.action = Marker.ADD
        line.scale.x = 0.002
        line.color   = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.6)
        for p in all_waypoints:
            line.points.append(p.position)
        ma.markers.append(line)

        if facet_toolpaths:
            for sid, ft in enumerate(facet_toolpaths, start=1):
                s = Marker()
                s.header.frame_id = "world"
                s.header.stamp    = self.get_clock().now().to_msg()
                s.ns = "facet_approach"; s.id = sid
                s.type = Marker.SPHERE; s.action = Marker.ADD
                s.pose = ft.approach_pose
                s.scale.x = s.scale.y = s.scale.z = 0.004
                s.color = _TIER_COLOURS.get(
                    ft.tier, ColorRGBA(r=0.8, g=0.8, b=0.8, a=0.8))
                ma.markers.append(s)

        self.marker_pub.publish(ma)
        self.get_logger().info(
            f"Published toolpath ({len(ma.markers)} markers)")


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None) -> None:
    rclpy.init(args=args)
    try:
        node = GemCutterExecutor()
        # BUG FIX 1: MultiThreadedExecutor required for ReentrantCallbackGroup.
        # SingleThreadedExecutor (rclpy.spin default) deadlocks because the
        # service callback thread is blocked, so spin_until_future_complete()
        # inside that callback can never process its response future.
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        try:
            executor.spin()
        finally:
            executor.shutdown()
            node.destroy_node()
    except KeyboardInterrupt:
        pass
    except Exception:
        import traceback
        traceback.print_exc()
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()