#!/usr/bin/env python3
import math
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive


def make_pose(x, y, z, qx=0.0, qy=0.0, qz=0.0, qw=1.0) -> Pose:
    p = Pose()
    p.position.x = float(x)
    p.position.y = float(y)
    p.position.z = float(z)
    p.orientation.x = float(qx)
    p.orientation.y = float(qy)
    p.orientation.z = float(qz)
    p.orientation.w = float(qw)
    return p


class SceneSpawner(Node):
    def __init__(self):
        super().__init__("gem_cutter_scene_spawner")

        # Use "world" if you have a virtual joint world->base_link (you do in SRDF),
        # and static_virtual_joint_tfs.launch.py is running in the demo.
        self.declare_parameter("frame_id", "world")
        frame_id = self.get_parameter("frame_id").value

        self.pub = self.create_publisher(CollisionObject, "/collision_object", 10)

        # Small delay so move_group + PlanningSceneMonitor are fully up.
        time.sleep(2.0)

        self.get_logger().info(f"Publishing collision objects in frame: {frame_id}")

        # ---- Ground plane (MoveIt has no infinite plane; use a thin large box) ----
        ground = CollisionObject()
        ground.header.frame_id = frame_id
        ground.id = "ground_plane"

        ground_prim = SolidPrimitive()
        ground_prim.type = SolidPrimitive.BOX
        # SDF: <size>10 10</size> plane. Approximate with 10x10 box, 2 cm thick.
        ground_prim.dimensions = [10.0, 10.0, 0.02]

        # Place top surface slightly below z=0 to avoid collision with base_link
        # Base link center is at z=0.0025, bottom is at z=0
        # Lower ground plane so top is at z=-0.001 (1mm gap)
        # thickness=0.02 => center at z=-0.011 so top is at -0.001
        ground_pose = make_pose(0.0, 0.0, -0.011)

        ground.primitives.append(ground_prim)
        ground.primitive_poses.append(ground_pose)
        ground.operation = CollisionObject.ADD
        self.pub.publish(ground)

        # ---- Faceting Machine Structure ----
        # Positioned for good arm reachability: x=0.22m, y=0.18m
        # Base platform at 2 inches (0.05m) above ground
        machine_x = 0
        machine_y = -0.15
        machine_base_z = 0.03  # 2 inches above ground

        

        # 4. Cutting wheel/lap (positioned to the side for cutting operations)
        cutting_wheel = CollisionObject()
        cutting_wheel.header.frame_id = frame_id
        cutting_wheel.id = "faceting_machine_cutting_wheel"

        wheel_prim = SolidPrimitive()
        wheel_prim.type = SolidPrimitive.CYLINDER
        wheel_prim.dimensions = [0.06, 0.05] 

        wheel_pose = make_pose(
            machine_x,  # To the right of the mast
            machine_y,
            machine_base_z
        )

        cutting_wheel.primitives.append(wheel_prim)
        cutting_wheel.primitive_poses.append(wheel_pose)
        cutting_wheel.operation = CollisionObject.ADD
        self.pub.publish(cutting_wheel)

        self.get_logger().info("Scene objects published.")
        # Small delay to ensure messages are sent
        time.sleep(0.5)


def main():
    rclpy.init()
    node = SceneSpawner()
    try:
        rclpy.spin_once(node, timeout_sec=1.0)
        # Give time for messages to be published
        time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
