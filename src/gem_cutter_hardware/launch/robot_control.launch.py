"""
Robot Control Launch File — PCA9685 I2C hardware interface

Launches ros2_control with the PCA9685 hardware plugin (no MoveIt).
For MoveIt planning + trajectory execution, use moveit_hardware.launch.py instead.

Launches:
  - robot_state_publisher (with hardware URDF)
  - ros2_control_node (controller_manager)
  - joint_state_broadcaster + gem_cutter_controller
  - optional basic RViz (robot model only, no MoveIt planning)

Usage:
    # Headless (default) — just ros2_control, no GUI
    ros2 launch gem_cutter_hardware robot_control.launch.py

    # With basic RViz to see the robot model
    ros2 launch gem_cutter_hardware robot_control.launch.py use_rviz:=true

    # For MoveIt planning + execution, use this instead:
    ros2 launch gem_cutter_hardware moveit_hardware.launch.py
"""

import os
import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def get_robot_description(context):
    """Get robot description as a string from xacro with I2C parameters."""
    i2c_bus = context.launch_configurations.get('i2c_bus', '1')
    i2c_address = context.launch_configurations.get('i2c_address', '0x40')
    pwm_frequency = context.launch_configurations.get('pwm_frequency', '50')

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
    return robot_description_content


def generate_robot_state_publisher(context):
    """Generate robot_state_publisher node with hardware URDF."""
    robot_description = get_robot_description(context)
    return [Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': False}
        ]
    )]


def generate_controller_manager(context):
    """Generate controller_manager node with hardware URDF."""
    robot_description = get_robot_description(context)
    controllers_file = os.path.join(
        get_package_share_directory('gem_cutter_moveit_config'),
        'config',
        'ros2_controllers.yaml'
    )
    return [Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            {'robot_description': robot_description},
            controllers_file
        ],
        output='screen'
    )]


def generate_rviz_node(context):
    """Generate a basic RViz node (robot model + TF only, no MoveIt panels).

    This uses the gem_cutter_description rviz config which only shows the
    robot model and TF tree.  For MoveIt planning, use moveit_hardware.launch.py
    which launches move_group and publishes the SRDF that MoveIt RViz panels need.
    """
    use_rviz = context.launch_configurations.get('use_rviz', 'false').lower() == 'true'
    if not use_rviz:
        return []

    # Use the basic description-only rviz config (no MoveIt dependency)
    rviz_config = os.path.join(
        get_package_share_directory('gem_cutter_description'),
        'config', 'rviz', 'config.rviz'
    )
    return [Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': False}]
    )]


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

    # Default to no RViz — this is a headless hardware control launch.
    # For MoveIt + RViz, use moveit_hardware.launch.py instead.
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='false',
        description='Launch basic RViz (robot model only, no MoveIt)')

    # Nodes
    robot_state_publisher_node = OpaqueFunction(function=generate_robot_state_publisher)
    controller_manager_node = OpaqueFunction(function=generate_controller_manager)

    spawn_controllers_node = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            'gem_cutter_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '10'
        ],
        output='screen'
    )

    rviz_node = OpaqueFunction(function=generate_rviz_node)

    return LaunchDescription([
        i2c_bus_arg,
        i2c_address_arg,
        pwm_frequency_arg,
        use_rviz_arg,
        robot_state_publisher_node,
        controller_manager_node,
        spawn_controllers_node,
        rviz_node,
    ])
