#!/usr/bin/env python3
"""
Gem Cutter Executor Node — Facet-by-Facet Cutting Service

ROS 2 node that provides a long-running service to execute complete gemstone
cutting trajectories.  When a service call is received the node:

  1. Generates the full facet sequence for the requested cut type.
  2. Iterates through every facet:
       a) Point-to-point move to the facet's approach (hover) pose.
       b) Cartesian path execution of the lowering + sweep + lift motion.
  3. Returns to the home position only after ALL facets have been processed.

The service runs continuously for many minutes (one facet at a time), which
keeps the robot moving for the entire duration of the cut.

Service:
    /execute_cut (ExecuteCut.srv)
        Request:  string cut_type  ("round_brilliant", "pear", "marquise")
        Response: bool success, string message

Topics:
    /toolpath_marker (visualization_msgs/MarkerArray) — RViz toolpath overlay
"""

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from geometry_msgs.msg import Pose, PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
from moveit_msgs.msg import MotionPlanRequest, PlanningOptions, MoveItErrorCodes
from moveit_msgs.action import MoveGroup

# Try to import control_msgs for trajectory execution
try:
    from control_msgs.action import FollowJointTrajectory
    HAS_CONTROL_MSGS = True
except ImportError:
    HAS_CONTROL_MSGS = False

import sys
import time
from typing import List

# Import toolpath generator
from toolpath_generator import ToolpathGenerator, FacetToolpath

# Try to import MoveIt interfaces
try:
    from moveit_msgs.srv import GetCartesianPath, GetPositionIK
    HAS_MOVEIT_SERVICES = True
except ImportError:
    HAS_MOVEIT_SERVICES = False
    print("Warning: MoveIt service interfaces not available. Some features may be limited.")


# Tier → RViz colour mapping
_TIER_COLOURS = {
    "pavilion": ColorRGBA(r=0.2, g=0.4, b=1.0, a=1.0),   # blue
    "crown":    ColorRGBA(r=0.1, g=0.9, b=0.3, a=1.0),   # green
    "table":    ColorRGBA(r=1.0, g=0.85, b=0.0, a=1.0),   # yellow
}


class GemCutterExecutor(Node):
    """ROS 2 node that orchestrates facet-by-facet gem cutting."""

    def __init__(self):
        super().__init__('gem_cutter_executor')

        # Use ReentrantCallbackGroup for service callbacks
        self.callback_group = ReentrantCallbackGroup()

        # Planning group name (from SRDF)
        self.planning_group = "gem_cutter"
        self.end_effector_link = "ee_tool"

        # Initialize toolpath generator
        self.toolpath_generator = ToolpathGenerator(
            gem_radius=0.01,   # 1 cm radius
            gem_height=0.02    # 2 cm height
        )

        # Create service — import will be available after building
        try:
            from gem_cutter_moveit_config.srv import ExecuteCut
            self.service = self.create_service(
                ExecuteCut,
                '/execute_cut',
                self.execute_cut_callback,
                callback_group=self.callback_group
            )
            self.get_logger().info("Service /execute_cut created with ExecuteCut interface")
        except ImportError:
            # Fallback: use a parameter-based approach
            self.get_logger().warn("ExecuteCut service not found. Using parameter-based approach.")
            self.declare_parameter('cut_type', 'round_brilliant')
            from std_srvs.srv import Trigger
            self.service = self.create_service(
                Trigger,
                '/execute_cut',
                self.execute_cut_trigger_callback,
                callback_group=self.callback_group
            )

        # Create marker publisher for toolpath visualization
        self.marker_pub = self.create_publisher(
            MarkerArray, '/toolpath_marker', 10)

        # Create clients for MoveIt services
        if HAS_MOVEIT_SERVICES:
            self.cartesian_path_client = self.create_client(
                GetCartesianPath,
                '/compute_cartesian_path',
                callback_group=self.callback_group
            )
            self.get_logger().info("Waiting for MoveIt services...")
            if not self.cartesian_path_client.wait_for_service(timeout_sec=10.0):
                self.get_logger().warn(
                    "Cartesian path service not available. "
                    "Will use alternative planning.")

        self.get_logger().info("Gem Cutter Executor node started")
        self.get_logger().info("Service /execute_cut is ready")
        self.get_logger().info("Available cut types: round_brilliant, pear, marquise")

    # ------------------------------------------------------------------
    # Service callbacks
    # ------------------------------------------------------------------

    def execute_cut_callback(self, request, response):
        """Service callback for ``ExecuteCut``."""
        cut_type = request.cut_type
        self.get_logger().info(f"Received execute_cut request for: {cut_type}")
        try:
            success = self.execute_full_cut(cut_type)
            response.success = success
            response.message = (
                f"Cut '{cut_type}' {'completed successfully' if success else 'finished with failures'}"
            )
            return response
        except Exception as e:
            self.get_logger().error(f"Error executing cut: {e}")
            import traceback
            self.get_logger().error(traceback.format_exc())
            response.success = False
            response.message = f"Error: {str(e)}"
            return response

    def execute_cut_trigger_callback(self, request, response):
        """Fallback callback using ``Trigger`` service (reads cut_type from parameter)."""
        cut_type = self.get_parameter('cut_type').value
        self.get_logger().info(
            f"Received execute_cut trigger (cut_type={cut_type} from parameter)")
        try:
            success = self.execute_full_cut(cut_type)
            response.success = success
            response.message = (
                f"Cut '{cut_type}' {'completed successfully' if success else 'finished with failures'}"
            )
            return response
        except Exception as e:
            self.get_logger().error(f"Error executing cut: {e}")
            import traceback
            self.get_logger().error(traceback.format_exc())
            response.success = False
            response.message = f"Error: {str(e)}"
            return response

    # ------------------------------------------------------------------
    # Main execution loop — processes ALL facets sequentially
    # ------------------------------------------------------------------

    def execute_full_cut(self, cut_type: str) -> bool:
        """Execute a complete gemstone cut, processing every facet in order.

        This method runs for a long time (many minutes) because it
        individually approaches, grinds, and retracts from each of the
        57 facets (for a round brilliant) before finally returning home.

        Args:
            cut_type: ``"round_brilliant"``, ``"pear"``, or ``"marquise"``.

        Returns:
            ``True`` if > 50 % of facets were completed, ``False`` otherwise.
        """
        # ------ Step 0: move to home for a known start state ------
        self.get_logger().info("Moving to home position...")
        if not self.move_to_home():
            self.get_logger().warn("Failed to reach home — continuing anyway...")

        # ------ Step 1: generate all facet toolpaths ------
        self.get_logger().info(f"Generating facet sequence for '{cut_type}' cut...")
        try:
            facet_toolpaths = self.toolpath_generator.generate_all_facets(cut_type)
        except ValueError as e:
            self.get_logger().error(f"Invalid cut type: {e}")
            return False

        total_facets = len(facet_toolpaths)
        total_waypoints = sum(len(ft.sweep_waypoints) for ft in facet_toolpaths)
        self.get_logger().info(
            f"Generated {total_facets} facets  |  "
            f"{total_waypoints} total sweep waypoints")

        # ------ Step 2: visualise the complete toolpath ------
        all_waypoints = self.toolpath_generator.get_all_waypoints_flat(cut_type)
        self.visualize_toolpath(all_waypoints, facet_toolpaths)

        # ------ Step 3: move to safe start position ------
        safe_start = self.toolpath_generator.get_safe_start_pose()
        self.get_logger().info("Moving to safe start position above the lap...")
        if not self.move_to_pose(safe_start):
            self.get_logger().warn("Failed to reach safe start — attempting to continue...")

        # ------ Step 4: iterate through every facet ------
        completed_count = 0
        failed_count = 0
        current_tier = None

        for facet_idx, facet_tp in enumerate(facet_toolpaths):
            # Log tier transitions
            if facet_tp.tier != current_tier:
                current_tier = facet_tp.tier
                self.get_logger().info(
                    f"\n{'#' * 60}\n"
                    f"  Starting tier: {current_tier.upper()}\n"
                    f"{'#' * 60}")

            self.get_logger().info(
                f"\n{'=' * 55}\n"
                f"  Facet {facet_idx + 1}/{total_facets}: {facet_tp.name}"
                f"  [{facet_tp.tier}]\n"
                f"  Sweep waypoints: {len(facet_tp.sweep_waypoints)}\n"
                f"{'=' * 55}")

            # 4a — Point-to-point move to the approach (hover) pose
            self.get_logger().info(
                f"  Approaching facet {facet_tp.name} (hover above lap)...")
            if not self.move_to_pose(facet_tp.approach_pose, planning_time=5.0):
                self.get_logger().warn(
                    f"  Could not reach approach pose for {facet_tp.name} — skipping.")
                failed_count += 1
                continue

            # 4b — Execute sweep as a Cartesian path
            self.get_logger().info(
                f"  Grinding facet {facet_tp.name} "
                f"({len(facet_tp.sweep_waypoints)} waypoints)...")
            sweep_ok = self.execute_cartesian_path(facet_tp.sweep_waypoints)

            if sweep_ok:
                completed_count += 1
                self.get_logger().info(
                    f"  ✓ Facet {facet_tp.name} done  "
                    f"[{completed_count}/{total_facets} completed]")
            else:
                # Fallback: try executing waypoints one-by-one
                self.get_logger().warn(
                    f"  Cartesian sweep failed — trying sequential fallback...")
                if self.execute_waypoints_sequential(facet_tp.sweep_waypoints):
                    completed_count += 1
                    self.get_logger().info(
                        f"  ✓ Facet {facet_tp.name} done (sequential)  "
                        f"[{completed_count}/{total_facets} completed]")
                else:
                    failed_count += 1
                    self.get_logger().warn(
                        f"  ✗ Facet {facet_tp.name} FAILED")
                    # Try to recover to retract pose so the next facet can start
                    if facet_tp.retract_pose is not None:
                        self.move_to_pose(facet_tp.retract_pose, planning_time=3.0)

        # ------ Step 5: return to safe position, then home ------
        self.get_logger().info("All facets processed — retreating to safe position...")
        safe_retreat = self.toolpath_generator.get_safe_retreat_pose()
        self.move_to_pose(safe_retreat)

        self.get_logger().info("Returning to home position...")
        self.move_to_home()

        # ------ Report ------
        success_rate = completed_count / total_facets if total_facets > 0 else 0
        self.get_logger().info(
            f"\n{'*' * 60}\n"
            f"  CUT COMPLETE: {cut_type}\n"
            f"  Facets completed : {completed_count} / {total_facets}"
            f"  ({success_rate * 100:.1f} %)\n"
            f"  Facets failed    : {failed_count} / {total_facets}\n"
            f"{'*' * 60}")

        return success_rate > 0.5

    # ------------------------------------------------------------------
    # Motion primitives
    # ------------------------------------------------------------------

    def move_to_home(self, planning_time: float = 5.0) -> bool:
        """Move robot to home position (all joints at zero).

        Args:
            planning_time: Maximum planning time in seconds.

        Returns:
            True if motion succeeded, False otherwise.
        """
        try:
            from rclpy.action import ActionClient
            action_client = ActionClient(self, MoveGroup, '/move_action')

            if not action_client.wait_for_server(timeout_sec=5.0):
                self.get_logger().error("MoveGroup action server not available")
                return False

            goal_msg = MoveGroup.Goal()
            goal_msg.request = MotionPlanRequest()
            goal_msg.request.group_name = self.planning_group
            goal_msg.request.num_planning_attempts = 10
            goal_msg.request.allowed_planning_time = planning_time
            goal_msg.request.start_state.is_diff = True

            from moveit_msgs.msg import Constraints, JointConstraint

            constraints = Constraints()
            joint_names = [
                "joint1_base_yaw",
                "joint2_shoulder_pitch",
                "joint3_elbow_pitch",
                "joint4_wrist_pitch",
                "joint5_wrist_roll",
                "joint6_tool_yaw",
            ]
            joint_values = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

            for name, value in zip(joint_names, joint_values):
                jc = JointConstraint()
                jc.joint_name = name
                jc.position = value
                jc.tolerance_above = 0.01
                jc.tolerance_below = 0.01
                jc.weight = 1.0
                constraints.joint_constraints.append(jc)

            goal_msg.request.goal_constraints = [constraints]

            send_goal_future = action_client.send_goal_async(goal_msg)
            rclpy.spin_until_future_complete(self, send_goal_future, timeout_sec=5.0)

            if not send_goal_future.done():
                self.get_logger().error("Move-to-home goal send timed out")
                return False

            goal_handle = send_goal_future.result()
            if not goal_handle.accepted:
                self.get_logger().error("Move-to-home goal was rejected")
                return False

            get_result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(
                self, get_result_future, timeout_sec=30.0)

            if not get_result_future.done():
                self.get_logger().error("Move-to-home result timed out")
                return False

            result = get_result_future.result().result
            if result.error_code.val == MoveItErrorCodes.SUCCESS:
                self.get_logger().info("Reached home position")
                return True
            else:
                self.get_logger().error(
                    f"Move-to-home failed (error {result.error_code.val})")
                return False

        except Exception as e:
            self.get_logger().error(f"Error in move_to_home: {e}")
            import traceback
            self.get_logger().error(traceback.format_exc())
            return False

    def move_to_pose(self, target_pose: Pose,
                     planning_time: float = 5.0) -> bool:
        """Point-to-point move of the end effector to *target_pose*.

        Args:
            target_pose:  Target pose for the end effector.
            planning_time: Maximum planning time in seconds.

        Returns:
            True on success.
        """
        try:
            from rclpy.action import ActionClient
            action_client = ActionClient(self, MoveGroup, '/move_action')

            if not action_client.wait_for_server(timeout_sec=5.0):
                self.get_logger().error("MoveGroup action server not available")
                return False

            goal_msg = MoveGroup.Goal()
            goal_msg.request = MotionPlanRequest()
            goal_msg.request.group_name = self.planning_group
            goal_msg.request.num_planning_attempts = 10
            goal_msg.request.allowed_planning_time = planning_time
            # Use current state — don't re-check start-state collisions
            goal_msg.request.start_state.is_diff = True

            goal_pose = PoseStamped()
            goal_pose.header.frame_id = "world"
            goal_pose.header.stamp = self.get_clock().now().to_msg()
            goal_pose.pose = target_pose

            from moveit_msgs.msg import (Constraints,
                                         OrientationConstraint,
                                         PositionConstraint)

            pos_constraint = PositionConstraint()
            pos_constraint.header = goal_pose.header
            pos_constraint.link_name = self.end_effector_link
            pos_constraint.constraint_region.primitive_poses = [goal_pose.pose]
            pos_constraint.weight = 1.0

            ori_constraint = OrientationConstraint()
            ori_constraint.header = goal_pose.header
            ori_constraint.link_name = self.end_effector_link
            ori_constraint.orientation = goal_pose.pose.orientation
            ori_constraint.absolute_x_axis_tolerance = 0.1
            ori_constraint.absolute_y_axis_tolerance = 0.1
            ori_constraint.absolute_z_axis_tolerance = 0.1
            ori_constraint.weight = 1.0

            constraints = Constraints()
            constraints.position_constraints = [pos_constraint]
            constraints.orientation_constraints = [ori_constraint]
            goal_msg.request.goal_constraints = [constraints]

            self.get_logger().info("  Sending move goal...")
            send_goal_future = action_client.send_goal_async(goal_msg)
            rclpy.spin_until_future_complete(self, send_goal_future)

            goal_handle = send_goal_future.result()
            if not goal_handle.accepted:
                self.get_logger().error("  Goal was rejected")
                return False

            self.get_logger().info("  Waiting for execution to complete...")
            get_result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, get_result_future)

            result = get_result_future.result().result
            if result.error_code.val == MoveItErrorCodes.SUCCESS:
                self.get_logger().info("  Motion completed successfully")
                return True
            else:
                self.get_logger().error(
                    f"  Motion failed (error {result.error_code.val})")
                return False

        except Exception as e:
            self.get_logger().error(f"Error in move_to_pose: {e}")
            import traceback
            self.get_logger().error(traceback.format_exc())
            return False

    # ------------------------------------------------------------------
    # Cartesian path execution
    # ------------------------------------------------------------------

    def execute_cartesian_path(self, waypoints: List[Pose],
                               eef_step: float = 0.01,
                               jump_threshold: float = 2.0) -> bool:
        """Execute a Cartesian path through *waypoints*.

        Tries the ``/compute_cartesian_path`` MoveIt service first; falls
        back to sequential waypoint execution if the service is unavailable.

        Args:
            waypoints:      Ordered poses for the ee_tool to follow.
            eef_step:       Max interpolation step between consecutive
                            waypoints (metres).
            jump_threshold: Max allowed jump in configuration space.

        Returns:
            True on success.
        """
        try:
            if (HAS_MOVEIT_SERVICES
                    and self.cartesian_path_client.service_is_ready()):
                return self._execute_cartesian_path_service(
                    waypoints, eef_step, jump_threshold)
            else:
                return self.execute_waypoints_sequential(waypoints)
        except Exception as e:
            self.get_logger().error(f"Error in execute_cartesian_path: {e}")
            import traceback
            self.get_logger().error(traceback.format_exc())
            return False

    def _execute_cartesian_path_service(
            self, waypoints: List[Pose],
            eef_step: float, jump_threshold: float) -> bool:
        """Plan and execute a Cartesian path via the MoveIt service."""
        try:
            request = GetCartesianPath.Request()
            request.header.frame_id = "world"
            request.header.stamp = self.get_clock().now().to_msg()
            request.group_name = self.planning_group
            request.link_name = self.end_effector_link
            request.waypoints = waypoints
            request.max_step = eef_step
            request.jump_threshold = jump_threshold
            request.avoid_collisions = True

            self.get_logger().info(
                f"  Computing Cartesian path ({len(waypoints)} waypoints)...")
            future = self.cartesian_path_client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=15.0)

            if not future.done():
                self.get_logger().error("  Cartesian path service timed out")
                return False

            response = future.result()

            if response.fraction < 0.1:
                self.get_logger().warn(
                    f"  Only {response.fraction * 100:.1f} % of path planned")
                if response.fraction == 0:
                    return False

            trajectory_points = response.solution.joint_trajectory.points
            self.get_logger().info(
                f"  Cartesian path: {response.fraction * 100:.1f} %  "
                f"({len(trajectory_points)} joint-trajectory points)")

            if len(trajectory_points) == 0:
                self.get_logger().error("  Planned trajectory is empty")
                return False

            # Execute via the controller
            from rclpy.action import ActionClient

            if not HAS_CONTROL_MSGS:
                self.get_logger().error(
                    "  control_msgs not available — cannot execute trajectory")
                return False

            controller_name = "gem_cutter_controller"
            execute_client = ActionClient(
                self, FollowJointTrajectory,
                f'/{controller_name}/follow_joint_trajectory')

            if not execute_client.wait_for_server(timeout_sec=5.0):
                self.get_logger().warn(
                    f"  Controller '{controller_name}' unavailable — "
                    f"falling back to sequential execution...")
                return self.execute_waypoints_sequential(waypoints)

            goal_msg = FollowJointTrajectory.Goal()
            goal_msg.trajectory = response.solution.joint_trajectory

            self.get_logger().info(
                f"  Executing trajectory ({len(trajectory_points)} points)...")
            send_goal_future = execute_client.send_goal_async(goal_msg)
            rclpy.spin_until_future_complete(
                self, send_goal_future, timeout_sec=5.0)

            if not send_goal_future.done():
                self.get_logger().error("  Trajectory goal send timed out")
                return False

            goal_handle = send_goal_future.result()
            if not goal_handle.accepted:
                self.get_logger().error("  Trajectory goal was rejected")
                return False

            get_result_future = goal_handle.get_result_async()
            # Allow generous timeout for long sweeps
            rclpy.spin_until_future_complete(
                self, get_result_future, timeout_sec=120.0)

            if not get_result_future.done():
                self.get_logger().error("  Trajectory execution timed out")
                return False

            result = get_result_future.result().result
            if result.error_code == 0:  # SUCCESS
                self.get_logger().info(
                    f"  Trajectory executed  "
                    f"({response.fraction * 100:.1f} % of path)")
                return True
            else:
                self.get_logger().error(
                    f"  Trajectory failed (error {result.error_code})")
                return False

        except Exception as e:
            self.get_logger().error(
                f"Error in _execute_cartesian_path_service: {e}")
            import traceback
            self.get_logger().error(traceback.format_exc())
            return False

    def execute_waypoints_sequential(self, waypoints: List[Pose]) -> bool:
        """Execute waypoints one at a time (fallback for Cartesian failure).

        Every Nth waypoint is sent as a point-to-point goal to avoid
        excessive planning calls while still covering the path.
        """
        self.get_logger().info("  Executing waypoints sequentially (fallback)...")

        # For small waypoint lists execute every point; for large ones
        # subsample to keep the total number of planning calls reasonable.
        step = max(1, len(waypoints) // 25)

        success_count = 0
        attempted = 0
        for i in range(0, len(waypoints), step):
            attempted += 1
            self.get_logger().info(
                f"    Sequential waypoint {attempted}"
                f" (index {i}/{len(waypoints)})...")
            if self.move_to_pose(waypoints[i], planning_time=3.0):
                success_count += 1
            else:
                self.get_logger().warn(
                    f"    Failed to reach waypoint index {i}")
            time.sleep(0.05)

        success_rate = success_count / max(1, attempted)
        self.get_logger().info(
            f"  Sequential: {success_count}/{attempted} waypoints reached "
            f"({success_rate * 100:.1f} %)")
        return success_rate > 0.5

    # ------------------------------------------------------------------
    # Visualisation
    # ------------------------------------------------------------------

    def visualize_toolpath(self, all_waypoints: List[Pose],
                           facet_toolpaths: List[FacetToolpath] = None):
        """Publish RViz markers for the complete cutting path.

        If *facet_toolpaths* is provided, each facet tier is drawn in a
        different colour (pavilion = blue, crown = green, table = yellow).

        Args:
            all_waypoints:    Flat list of all waypoints (for the line-strip).
            facet_toolpaths:  Optional per-facet data for coloured markers.
        """
        marker_array = MarkerArray()

        # --- Full-path line strip ---
        line_marker = Marker()
        line_marker.header.frame_id = "world"
        line_marker.header.stamp = self.get_clock().now().to_msg()
        line_marker.ns = "toolpath"
        line_marker.id = 0
        line_marker.type = Marker.LINE_STRIP
        line_marker.action = Marker.ADD
        line_marker.scale.x = 0.002   # 2 mm line width
        line_marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.6)
        for pose in all_waypoints:
            line_marker.points.append(pose.position)
        marker_array.markers.append(line_marker)

        # --- Per-tier sphere markers ---
        if facet_toolpaths:
            sphere_id = 1
            for facet_tp in facet_toolpaths:
                colour = _TIER_COLOURS.get(
                    facet_tp.tier,
                    ColorRGBA(r=0.8, g=0.8, b=0.8, a=0.8))

                # Mark the approach pose (where the robot arrives before
                # sweeping this facet)
                sphere = Marker()
                sphere.header.frame_id = "world"
                sphere.header.stamp = self.get_clock().now().to_msg()
                sphere.ns = "facet_approach"
                sphere.id = sphere_id
                sphere.type = Marker.SPHERE
                sphere.action = Marker.ADD
                sphere.pose = facet_tp.approach_pose
                sphere.scale.x = 0.004
                sphere.scale.y = 0.004
                sphere.scale.z = 0.004
                sphere.color = colour
                marker_array.markers.append(sphere)
                sphere_id += 1

        self.marker_pub.publish(marker_array)
        self.get_logger().info(
            f"Published toolpath visualisation "
            f"({len(marker_array.markers)} markers)")


# ------------------------------------------------------------------
# Entry point
# ------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    try:
        executor_node = GemCutterExecutor()
        rclpy.spin(executor_node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
