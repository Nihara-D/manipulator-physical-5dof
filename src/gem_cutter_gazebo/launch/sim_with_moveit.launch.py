"""
MoveIt Simulation Launch File (No Gazebo)

This launch file provides MoveIt integration with easy switching between:
- SIMULATION mode: Uses mock_components (no Gazebo, no hardware required)
- HARDWARE mode: Uses real hardware via gem_cutter_hardware plugin

Usage:
    # Simulation mode (default):
    ros2 launch gem_cutter_gazebo sim_with_moveit.launch.py
    
    # Hardware mode:
    ros2 launch gem_cutter_gazebo sim_with_moveit.launch.py \
        use_simulation:=false \
        serial_port:=/dev/ttyUSB0

Note: This file was modified to remove Gazebo dependencies and use pure simulation
      (mock_components) by default. Gazebo integration has been removed.
"""

import os
import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter, Node

from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import (
    generate_move_group_launch,
    generate_moveit_rviz_launch,
    generate_static_virtual_joint_tfs_launch,
)


def generate_launch_setup(context, *args, **kwargs):
    """
    OpaqueFunction to handle conditional logic based on launch arguments.
    This allows us to switch between simulation and hardware URDF files.
    """
    # Get launch argument values
    use_simulation = LaunchConfiguration('use_simulation').perform(context).lower() == 'true'
    serial_port = LaunchConfiguration('serial_port').perform(context)
    
    # 1) Build MoveIt config from your generated package
    moveit_config = (
        MoveItConfigsBuilder("gem_cutter_arm", package_name="gem_cutter_moveit_config")
        .to_moveit_configs()
    )

    # 2) Get robot description - choose between simulation and hardware URDF
    package_share = get_package_share_directory("gem_cutter_moveit_config")
    
    if use_simulation:
        # SIMULATION MODE: Use mock_components (no Gazebo, no hardware)
        urdf_path = os.path.join(package_share, "config", "gem_cutter_arm.urdf.xacro")
        print("[sim_with_moveit] Using SIMULATION mode (mock_components)")
    else:
        # HARDWARE MODE: Use real hardware plugin
        urdf_path = os.path.join(package_share, "config", "gem_cutter_arm_hardware.urdf.xacro")
        print(f"[sim_with_moveit] Using HARDWARE mode (serial_port={serial_port})")
        # For hardware, we need to pass serial_port to xacro
        # Note: Hardware URDF uses xacro args with defaults, so we only need to override serial_port
        # Other args (baud_rate, joint_mapping_file, joint_calibration_file) use defaults from URDF
        xacro_cmd = f'xacro {urdf_path} serial_port:={serial_port}'
        robot_description_content = subprocess.check_output(
            xacro_cmd, shell=True, text=True
        )
        robot_description = {"robot_description": robot_description_content}
        
        # Return actions for hardware mode
        controllers_file = os.path.join(
            get_package_share_directory("gem_cutter_moveit_config"),
            "config",
            "ros2_controllers.yaml"
        )
        
        controller_manager = Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[robot_description, controllers_file],
            output="screen",
        )
        
        # Spawn controllers with delay to ensure controller_manager is ready
        spawn_controllers = TimerAction(
            period=5.0,  # Wait for controller_manager to fully initialize and load controller definitions
            actions=[
                Node(
                    package="controller_manager",
                    executable="spawner",
                    arguments=[
                        "joint_state_broadcaster",
                        "gem_cutter_controller",
                        "--controller-manager",
                        "/controller_manager",
                        "--controller-manager-timeout",
                        "30",
                    ],
                    output="screen",
                )
            ],
        )
        
        robot_state_publisher = Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[robot_description],
            output="screen"
        )
        
        # Spawn faceting machine scene objects into MoveIt planning scene
        scene_spawner = TimerAction(
            period=4.0,  # Wait for move_group to be ready
            actions=[
                Node(
                    package="gem_cutter_moveit_config",
                    executable="spawn_scene.py",
                    name="gem_cutter_scene_spawner",
                    output="screen",
                    parameters=[{
                        "frame_id": "world"
                    }],
                )
            ],
        )
        
        # Gem cutter executor node for executing cutting trajectories
        gem_cutter_executor = TimerAction(
            period=6.0,  # Wait for move_group and scene to be ready
            actions=[
                Node(
                    package="gem_cutter_moveit_config",
                    executable="gem_cutter_executor.py",
                    name="gem_cutter_executor",
                    output="screen",
                )
            ],
        )
        
        return [
            SetParameter(name="use_sim_time", value=False),
            generate_static_virtual_joint_tfs_launch(moveit_config),
            robot_state_publisher,  # Start RSP first to publish robot_description
            TimerAction(
                period=1.0,  # Wait for robot_description to be published
                actions=[controller_manager]
            ),
            spawn_controllers,
            generate_move_group_launch(moveit_config),
            generate_moveit_rviz_launch(moveit_config),
            scene_spawner,  # Add faceting machine to planning scene
            gem_cutter_executor,  # Start gem cutter executor
        ]
    
    # SIMULATION MODE: Generate URDF from xacro for simulation
    xacro_cmd = f'xacro {urdf_path}'
    robot_description_content = subprocess.check_output(
        xacro_cmd, shell=True, text=True
    )
    robot_description = {"robot_description": robot_description_content}

    # 3) Controller manager for ros2_control
    controllers_file = os.path.join(
        get_package_share_directory("gem_cutter_moveit_config"),
        "config",
        "ros2_controllers.yaml"
    )

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, controllers_file],
        output="screen",
    )

    # 4) Spawn controllers with delay to ensure controller_manager is ready
    spawn_controllers = TimerAction(
        period=5.0,  # Wait for controller_manager to fully initialize and load controller definitions
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "joint_state_broadcaster",
                    "gem_cutter_controller",
                    "--controller-manager",
                    "/controller_manager",
                    "--controller-manager-timeout",
                    "30",
                ],
                output="screen",
            )
        ],
    )

    # Robot description and TF
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
        output="screen"
    )
    
    # Spawn faceting machine scene objects into MoveIt planning scene
    scene_spawner = TimerAction(
        period=4.0,  # Wait for move_group to be ready
        actions=[
            Node(
                package="gem_cutter_moveit_config",
                executable="spawn_scene.py",
                name="gem_cutter_scene_spawner",
                output="screen",
                parameters=[{
                    "frame_id": "world"
                }],
            )
        ],
    )
    
    # Gem cutter executor node for executing cutting trajectories
    gem_cutter_executor = TimerAction(
        period=6.0,  # Wait for move_group and scene to be ready
        actions=[
            Node(
                package="gem_cutter_moveit_config",
                executable="gem_cutter_executor.py",
                name="gem_cutter_executor",
                output="screen",
            )
        ],
    )
    
    return [
        SetParameter(name="use_sim_time", value=False),
        generate_static_virtual_joint_tfs_launch(moveit_config),
        robot_state_publisher,  # Start RSP first to publish robot_description
        TimerAction(
            period=1.0,  # Wait for robot_description to be published
            actions=[controller_manager]
        ),
        spawn_controllers,
        generate_move_group_launch(moveit_config),
        generate_moveit_rviz_launch(moveit_config),
        scene_spawner,  # Add faceting machine to planning scene
        gem_cutter_executor,  # Start gem cutter executor
    ]


def generate_launch_description():
    # Launch arguments
    use_simulation_arg = DeclareLaunchArgument(
        'use_simulation',
        default_value='true',
        description='If true, use simulation (mock_components). If false, use hardware.'
    )
    
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyUSB0',
        description='Serial port for hardware communication (only used if use_simulation=false)'
    )

    ld = LaunchDescription()

    # Add launch arguments
    ld.add_action(use_simulation_arg)
    ld.add_action(serial_port_arg)
    
    # Add actions via OpaqueFunction to handle conditional logic
    ld.add_action(OpaqueFunction(function=generate_launch_setup))

    return ld
