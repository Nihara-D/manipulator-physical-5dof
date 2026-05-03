from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder
import os
import subprocess
from ament_index_python.packages import get_package_share_directory


def get_robot_description(context):
    """Get robot description as a string from xacro."""
    serial_port = context.launch_configurations['serial_port']
    baud_rate = context.launch_configurations.get('baud_rate', '115200')
    
    # Get package share directory
    package_share = get_package_share_directory('gem_cutter_moveit_config')
    urdf_file = os.path.join(package_share, 'config', 'gem_cutter_arm_hardware.urdf.xacro')
    
    # Execute xacro command
    xacro_cmd = f'xacro {urdf_file} serial_port:={serial_port} baud_rate:={baud_rate}'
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
    package_share = get_package_share_directory('gem_cutter_moveit_config')
    controllers_file = os.path.join(package_share, 'config', 'ros2_controllers.yaml')
    
    return [Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            {'robot_description': robot_description},
            controllers_file
        ],
        output='screen'
    )]


def generate_launch_description():
    # Declare launch arguments
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyUSB0',
        description='Serial port for ESP32 communication'
    )
    
    baud_rate_arg = DeclareLaunchArgument(
        'baud_rate',
        default_value='115200',
        description='Serial baud rate'
    )
    
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz'
    )

    # Get launch arguments
    use_rviz = LaunchConfiguration('use_rviz')

    # Build MoveIt configuration
    moveit_config = MoveItConfigsBuilder(
        "gem_cutter_arm", 
        package_name="gem_cutter_moveit_config"
    ).to_moveit_configs()

    # Robot State Publisher
    robot_state_publisher_node = OpaqueFunction(function=generate_robot_state_publisher)

    # Controller Manager
    controller_manager_node = OpaqueFunction(function=generate_controller_manager)

    # Spawn controllers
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

    # Note: MoveIt included launches will use their default robot_description
    # To use hardware URDF, we need to pass robot_description parameter
    # For now, robot_state_publisher handles the hardware URDF
    # MoveIt planning will work but may show 6 DOF in planning (joint6 is virtual)
    
    # MoveIt Move Group
    move_group_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('gem_cutter_moveit_config'),
                'launch',
                'move_group.launch.py'
            ])
        ]),
        launch_arguments={
            'use_sim_time': 'false',
        }.items()
    )

    # RViz with MoveIt
    rviz_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('gem_cutter_moveit_config'),
                'launch',
                'moveit_rviz.launch.py'
            ])
        ]),
        launch_arguments={
            'use_sim_time': 'false',
        }.items(),
        condition=IfCondition(use_rviz)
    )

    return LaunchDescription([
        serial_port_arg,
        baud_rate_arg,
        use_rviz_arg,
        robot_state_publisher_node,
        controller_manager_node,
        spawn_controllers_node,
        move_group_node,
        rviz_node,
    ])

