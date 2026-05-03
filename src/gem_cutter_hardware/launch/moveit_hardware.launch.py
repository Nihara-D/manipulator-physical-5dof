"""
MoveIt Hardware Launch File — PCA9685 I2C hardware interface (no ESP32)

Launches:
  - robot_state_publisher (with hardware URDF)
  - ros2_control_node (controller_manager)
  - joint_state_broadcaster + gem_cutter_controller
  - MoveIt move_group (with hardware robot description)
  - MoveIt RViz
  - scene_spawner (collision objects for the faceting machine)
  - gem_cutter_executor (provides /execute_cut service)

Usage:
    ros2 launch gem_cutter_hardware moveit_hardware.launch.py
    ros2 launch gem_cutter_hardware moveit_hardware.launch.py i2c_bus:=1
"""

import os
import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter, Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import (
    generate_move_group_launch,
    generate_moveit_rviz_launch,
    generate_static_virtual_joint_tfs_launch,
)
from ament_index_python.packages import get_package_share_directory


def generate_launch_setup(context, *args, **kwargs):
    """OpaqueFunction that builds all nodes with the hardware URDF."""

    # --- Read launch arguments ---
    i2c_bus = context.launch_configurations.get('i2c_bus', '1')
    i2c_address = context.launch_configurations.get('i2c_address', '0x40')
    pwm_frequency = context.launch_configurations.get('pwm_frequency', '50')
    use_rviz = context.launch_configurations.get('use_rviz', 'true').lower() == 'true'

    # --- Generate hardware robot description from xacro ---
    urdf_file = os.path.join(
        get_package_share_directory('gem_cutter_moveit_config'),
        'config',
        'gem_cutter_arm_hardware.urdf.xacro'
    )

    xacro_cmd = (
        f'xacro {urdf_file}'
        f' i2c_bus:={i2c_bus}'
        f' i2c_address:={i2c_address}'
        f' pwm_frequency:={pwm_frequency}'
    )
    robot_description_content = subprocess.check_output(
        xacro_cmd, shell=True, text=True
    )
    robot_description = {"robot_description": robot_description_content}

    # --- Build MoveIt configuration ---
    moveit_config = MoveItConfigsBuilder(
        "gem_cutter_arm",
        package_name="gem_cutter_moveit_config"
    ).robot_description(
        file_path="config/gem_cutter_arm_hardware.urdf.xacro",
        mappings={
            "i2c_bus": i2c_bus,
            "i2c_address": i2c_address,
            "pwm_frequency": pwm_frequency
        }
    ).to_moveit_configs()

    controllers_file = os.path.join(
        get_package_share_directory('gem_cutter_moveit_config'),
        'config',
        'ros2_controllers.yaml'
    )

    # --- Robot State Publisher (with hardware URDF) ---
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            robot_description,
            {'use_sim_time': False}
        ]
    )

    # --- Controller Manager (with hardware URDF + controllers config) ---
    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, controllers_file],
        output='screen'
    )

    # --- Spawn joint_state_broadcaster + gem_cutter_controller ---
    spawn_controllers = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'joint_state_broadcaster',
                    'gem_cutter_controller',
                    '--controller-manager', '/controller_manager',
                    '--controller-manager-timeout', '30',
                ],
                output='screen'
            )
        ],
    )

    # --- Spawn faceting machine scene objects into MoveIt planning scene ---
    scene_spawner = TimerAction(
        period=4.0,
        actions=[
            Node(
                package="gem_cutter_moveit_config",
                executable="spawn_scene.py",
                name="gem_cutter_scene_spawner",
                output="screen",
                parameters=[{"frame_id": "world"}],
            )
        ],
    )

    # --- Gem cutter executor (provides /execute_cut service) ---
    gem_cutter_executor = TimerAction(
        period=6.0,
        actions=[
            Node(
                package="gem_cutter_moveit_config",
                executable="gem_cutter_executor.py",
                name="gem_cutter_executor",
                output="screen",
            )
        ],
    )

    # --- Collect actions ---
    actions = [
        SetParameter(name="use_sim_time", value=False),
        # Static TF for the virtual joint (world -> base_link)
        generate_static_virtual_joint_tfs_launch(moveit_config),
        robot_state_publisher,
        # Delay controller_manager slightly to let robot_state_publisher start
        TimerAction(period=1.0, actions=[controller_manager]),
        spawn_controllers,
        # MoveIt move_group (uses the default URDF from MoveItConfigsBuilder,
        # but robot_state_publisher already publishes the hardware description
        # on /robot_description, which move_group subscribes to)
        generate_move_group_launch(moveit_config),
        scene_spawner,
        gem_cutter_executor,
    ]

    # --- RViz (optional) ---
    if use_rviz:
        actions.append(generate_moveit_rviz_launch(moveit_config))

    return actions


def generate_launch_description():
    # Declare launch arguments — I2C parameters
    i2c_bus_arg = DeclareLaunchArgument(
        'i2c_bus', default_value='1',
        description='I2C bus number (e.g. 1 for /dev/i2c-1)')

    i2c_address_arg = DeclareLaunchArgument(
        'i2c_address', default_value='0x40',
        description='PCA9685 I2C address (default 0x40)')

    pwm_frequency_arg = DeclareLaunchArgument(
        'pwm_frequency', default_value='50',
        description='PWM frequency in Hz (50 for standard servos)')

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='Launch RViz with MoveIt')

    return LaunchDescription([
        i2c_bus_arg,
        i2c_address_arg,
        pwm_frequency_arg,
        use_rviz_arg,
        OpaqueFunction(function=generate_launch_setup),
    ])
