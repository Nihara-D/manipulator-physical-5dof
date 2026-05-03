# Gem Cutter Manipulator - Complete Documentation

A comprehensive ROS2 workspace for a 6-DOF gem cutter manipulator robot with MoveIt motion planning framework integration. This project includes robot description (URDF), Gazebo simulation, hardware control via ESP32, and automated gemstone cutting capabilities.

## Table of Contents

1. [Project Overview](#project-overview)
2. [Quick Start](#quick-start)
3. [Project Structure](#project-structure)
4. [Prerequisites](#prerequisites)
5. [Building the Workspace](#building-the-workspace)
6. [Simulation vs Hardware](#simulation-vs-hardware)
7. [Hardware Setup](#hardware-setup)
8. [Gem Cutting System](#gem-cutting-system)
9. [Robot Description (URDF)](#robot-description-urdf)
10. [MoveIt Configuration](#moveit-configuration)
11. [Kinematics Solver (KDL)](#kinematics-solver-kdl)
12. [Arm Configuration Details](#arm-configuration-details)
13. [Usage Examples](#usage-examples)
14. [Troubleshooting](#troubleshooting)
15. [Additional Resources](#additional-resources)

---

## Project Overview

This workspace contains four main ROS2 packages:

1. **`gem_cutter_description`**: Contains the robot's URDF/XACRO description files, visual materials, and RViz configuration
2. **`gem_cutter_gazebo`**: Gazebo simulation launch files and world definitions (simulation only)
3. **`gem_cutter_moveit_config`**: Complete MoveIt configuration package with automated gem cutting system
4. **`gem_cutter_hardware`**: Hardware interface for real robot control via ESP32 serial communication

### Robot Specifications

The robot is a 6-DOF manipulator designed for gem cutting operations:

- **J1**: Base yaw (rotation around Z-axis) - ±180°
- **J2**: Shoulder pitch (rotation around Y-axis) - -72° to +77°
- **J3**: Elbow pitch (rotation around Y-axis) - ±120°
- **J4**: Wrist pitch (rotation around Y-axis) - ±97°
- **J5**: Wrist roll (rotation around X-axis) - ±180°
- **J6**: Tool yaw (rotation around Z-axis) - ±180°

**Workspace**: Approximately 0.25-0.30 meters reach from base  
**Total Mass**: ~1.22 kg  
**End Effector**: Fixed cutting tool (~3.3cm long)

### Key Features

- ✅ **MoveIt Integration**: Full motion planning and execution
- ✅ **Simulation Support**: Gazebo physics simulation
- ✅ **Hardware Control**: ESP32-based real robot control
- ✅ **Automated Cutting**: Predefined gemstone cutting patterns
- ✅ **Collision Avoidance**: MoveIt collision checking
- ✅ **Visualization**: RViz integration with toolpath display

---

## Quick Start

### Simulation (No Hardware Required)

```bash
# 1. Build workspace
cd ~/development/ros/gem_cutter_manipulator
./rebuild.sh  # or: colcon build --symlink-install && source install/setup.bash

# 2. Launch MoveIt demo
ros2 launch gem_cutter_moveit_config demo.launch.py

# 3. Launch Gazebo simulation (optional)
ros2 launch gem_cutter_gazebo sim_with_moveit.launch.py
```

### Hardware (Real Robot)

```bash
# 1. Build workspace
cd ~/development/ros/gem_cutter_manipulator
colcon build --symlink-install
source install/setup.bash

# 2. Identify serial port
ls /dev/ttyUSB* /dev/ttyACM*

# 3. Launch hardware control
ros2 launch gem_cutter_hardware moveit_hardware.launch.py serial_port:=/dev/ttyUSB0
```

### Execute Gem Cutting

```bash
# Launch simulator with gem cutting system
ros2 launch gem_cutter_gazebo sim_with_moveit.launch.py

# Execute a cut (in another terminal)
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'round_brilliant'}"
```

**See [QUICK_START.md](QUICK_START.md) for detailed quick start guide.**

---

## Project Structure

```
gem_cutter_manipulator/
├── build/                    # Build artifacts (generated)
├── install/                  # Installed packages (generated)
├── log/                     # Build logs (generated)
├── rebuild.sh               # Build script
├── README.md                # Main documentation (this file)
├── docs/                    # Comprehensive documentation
│   ├── README.md            # This file
│   ├── QUICK_START.md       # Quick start guide
│   ├── GEM_CUTTING.md       # Gem cutting system guide
│   ├── HARDWARE_SETUP.md    # Hardware setup and calibration
│   ├── SIMULATION_VS_HARDWARE.md  # File reference guide
│   └── TROUBLESHOOTING.md   # Troubleshooting guide
├── src/
│   ├── gem_cutter_description/
│   │   ├── urdf/
│   │   │   ├── gem_cutter_arm.urdf.xacro  # Main robot URDF (XACRO)
│   │   │   ├── gem_cutter.urdf            # Plain URDF (non-XACRO)
│   │   │   └── materials.xacro            # Visual materials definition
│   │   ├── launch/
│   │   │   └── display.launch.py          # RViz visualization launch
│   │   └── package.xml
│   ├── gem_cutter_gazebo/                  # SIMULATION ONLY
│   │   ├── launch/
│   │   │   ├── sim.launch.py              # Basic Gazebo simulation
│   │   │   └── sim_with_moveit.launch.py  # Gazebo + MoveIt + Gem Cutting
│   │   ├── worlds/
│   │   │   └── gem_cutter_world.sdf       # Gazebo world definition
│   │   └── package.xml
│   ├── gem_cutter_hardware/                # HARDWARE CONTROL
│   │   ├── include/gem_cutter_hardware/
│   │   │   ├── serial_interface.hpp      # Serial communication
│   │   │   └── gem_cutter_hardware.hpp    # Hardware interface
│   │   ├── src/
│   │   │   ├── serial_interface.cpp       # Serial implementation
│   │   │   └── gem_cutter_hardware.cpp    # Hardware interface implementation
│   │   ├── config/
│   │   │   ├── joint_mapping.yaml         # ROS joint to servo ID mapping
│   │   │   └── joint_calibration.yaml     # Joint angle calibration
│   │   ├── launch/
│   │   │   ├── robot_control.launch.py    # Basic control (no MoveIt)
│   │   │   └── moveit_hardware.launch.py  # MoveIt + hardware integration
│   │   └── README.md                      # Hardware package documentation
│   └── gem_cutter_moveit_config/
│       ├── config/
│       │   ├── gem_cutter_arm.srdf         # Semantic Robot Description Format
│       │   ├── gem_cutter_arm.urdf.xacro   # URDF for simulation
│       │   ├── gem_cutter_arm_hardware.urdf.xacro  # URDF for hardware
│       │   ├── gem_cutter_arm.ros2_control.xacro  # Simulation ros2_control
│       │   ├── gem_cutter_arm_hardware.ros2_control.xacro  # Hardware ros2_control
│       │   ├── kinematics.yaml            # Kinematics solver configuration
│       │   ├── joint_limits.yaml           # Joint limits (simulation)
│       │   ├── joint_limits_hardware.yaml  # Joint limits (hardware)
│       │   ├── moveit_controllers.yaml    # MoveIt controller configuration
│       │   ├── ros2_controllers.yaml       # ROS2 controller configuration
│       │   └── moveit.rviz                 # MoveIt RViz configuration
│       ├── launch/
│       │   ├── demo.launch.py              # Main demo launch (SIMULATION)
│       │   ├── setup_assistant.launch.py   # MoveIt Setup Assistant
│       │   ├── move_group.launch.py        # MoveIt move_group node
│       │   └── moveit_rviz.launch.py       # MoveIt RViz visualization
│       ├── scripts/
│       │   ├── spawn_scene.py              # Scene object spawner
│       │   ├── toolpath_generator.py      # Gem cutting toolpath generator
│       │   ├── gem_cutter_executor.py     # Gem cutting executor node
│       │   └── test_cut.py                # Test script for cutting
│       ├── srv/
│       │   └── ExecuteCut.srv             # Gem cutting service interface
│       └── package.xml
└── DoF-5_ros_arm/                          # ESP32 FIRMWARE
    ├── src/
    │   └── main.cpp                        # ESP32 firmware code
    ├── platformio.ini                      # PlatformIO configuration
    └── README.md                           # Firmware documentation
```

---

## Prerequisites

### ROS2 Distribution

- **ROS2**: Jazzy Jalisco (Ubuntu 24.04)

### Required ROS2 Packages

```bash
sudo apt update
sudo apt install \
    ros-jazzy-moveit2 \
    ros-jazzy-moveit-configs-utils \
    ros-jazzy-ros-gz-sim \
    ros-jazzy-ros-gz-bridge \
    ros-jazzy-xacro \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-rviz2 \
    ros-jazzy-controller-manager \
    ros-jazzy-joint-trajectory-controller \
    ros-jazzy-hardware-interface \
    libyaml-cpp-dev
```

### Hardware Requirements (Optional)

For hardware control:
- ESP32 development board
- PCA9685 PWM servo driver
- 5x MG996R servos
- USB-to-Serial cable (FTDI or CP2102)
- Arduino IDE or PlatformIO for ESP32 firmware

---

## Building the Workspace

### Using the Rebuild Script (Recommended)

```bash
cd ~/development/ros/gem_cutter_manipulator
./rebuild.sh
```

**What `rebuild.sh` does:**
1. Cleans previous build artifacts (`build/`, `install/`, `log/`)
2. Sources ROS2 Jazzy base installation
3. Builds the workspace using `colcon build --symlink-install`
4. Sources the workspace overlay
5. Sets up Gazebo resource paths

### Manual Build Process

```bash
# 1. Source ROS2 base
source /opt/ros/jazzy/setup.bash

# 2. Navigate to workspace
cd ~/development/ros/gem_cutter_manipulator

# 3. Build workspace
colcon build --symlink-install

# 4. Source workspace overlay
source install/setup.bash

# 5. Set Gazebo resource path (optional, for simulation)
export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH:+$GZ_SIM_RESOURCE_PATH:}$(ros2 pkg prefix gem_cutter_description)/share"
```

**Note**: The `--symlink-install` flag creates symbolic links instead of copying files, allowing you to edit source files without rebuilding.

### Building Individual Packages

```bash
# Build specific package
colcon build --packages-select gem_cutter_moveit_config

# Build after service changes
colcon build --packages-select gem_cutter_moveit_config
source install/setup.bash
```

---

## Simulation vs Hardware

This workspace supports both **simulation** and **real hardware** operation. Choose the appropriate mode based on your needs.

### Simulation Mode (No Hardware Required)

**Launch Files:**
- `gem_cutter_moveit_config/launch/demo.launch.py` - MoveIt demo (simulation/mock hardware)
- `gem_cutter_gazebo/launch/sim.launch.py` - Gazebo simulation only
- `gem_cutter_gazebo/launch/sim_with_moveit.launch.py` - Gazebo + MoveIt + Gem Cutting

**Use Cases:**
- Testing motion planning algorithms
- Visualizing robot behavior
- Developing without physical hardware
- Learning MoveIt
- Testing gem cutting trajectories

**Hardware Plugin:** Uses `mock_components/GenericSystem` (simulated joints)

### Hardware Mode (Real Robot)

**Launch Files:**
- `gem_cutter_hardware/launch/moveit_hardware.launch.py` - MoveIt with real hardware
- `gem_cutter_hardware/launch/robot_control.launch.py` - Basic control (no MoveIt)

**Use Cases:**
- Controlling physical robot arm
- Real-world motion execution
- Hardware-in-the-loop testing
- Actual gem cutting operations

**Hardware Plugin:** Uses `gem_cutter_hardware/GemCutterHardware` (ESP32 serial communication)

**Requirements:**
- ESP32 with firmware uploaded
- Serial connection to ESP32
- Physical robot arm assembled

### Key Differences

| Feature | Simulation | Hardware |
|---------|-----------|----------|
| Robot Description | `gem_cutter_arm.urdf.xacro` | `gem_cutter_arm_hardware.urdf.xacro` |
| Hardware Plugin | `mock_components/GenericSystem` | `gem_cutter_hardware/GemCutterHardware` |
| Joint 6 | Full control | Fixed at 0 (virtual joint) |
| Calibration | Not needed | Required |
| Serial Port | Not needed | Required (`/dev/ttyUSB0`) |

**See [SIMULATION_VS_HARDWARE.md](SIMULATION_VS_HARDWARE.md) for detailed file reference guide.**

---

## Hardware Setup

### 1. ESP32 Firmware Setup

The ESP32 firmware controls the servos via PCA9685. You need to upload the firmware before using hardware mode.

**Location:** `DoF-5_ros_arm/src/main.cpp`

**Upload Instructions:**

**Using PlatformIO (Recommended):**
```bash
cd DoF-5_ros_arm
pio run -t upload
```

**Using Arduino IDE:**
1. Install ESP32 board support in Arduino IDE
2. Install libraries:
   - Adafruit PWM Servo Driver Library
   - ArduinoJson (v6.x)
3. Open `DoF-5_ros_arm/src/main.cpp`
4. Select board: ESP32 Dev Module
5. Select port: Your ESP32 port
6. Upload

**Firmware Features:**
- JSON serial protocol (115200 baud)
- Servo control via PCA9685
- Angle and pulse width control
- Status reporting
- Rate limiting for smooth motion

### 2. Hardware Connection

1. **Connect ESP32 to PC** via USB-to-Serial cable
2. **Identify serial port:**
   ```bash
   ls /dev/ttyUSB* /dev/ttyACM*
   ```
3. **Set permissions:**
   ```bash
   sudo usermod -a -G dialout $USER
   # Log out and back in for changes to take effect
   ```

### 3. Joint Calibration

The hardware interface supports per-joint calibration to account for:
- ESP32 servo offset (if servo 90° ≠ joint 0°)
- Direction reversal (if joint moves opposite to RViz)

**Configuration File:** `src/gem_cutter_hardware/config/joint_calibration.yaml`

**See [HARDWARE_SETUP.md](HARDWARE_SETUP.md) for detailed calibration instructions.**

### 4. Launch Hardware Control

**With MoveIt (Recommended):**
```bash
source install/setup.bash
ros2 launch gem_cutter_hardware moveit_hardware.launch.py serial_port:=/dev/ttyUSB0
```

**Basic Control (No MoveIt):**
```bash
source install/setup.bash
ros2 launch gem_cutter_hardware robot_control.launch.py serial_port:=/dev/ttyUSB0
```

---

## Gem Cutting System

The gem cutting system allows you to execute predefined gemstone cutting patterns using MoveIt motion planning.

### Supported Cut Types

1. **Round Brilliant Cut** - Classic round diamond cut
2. **Pear Cut** - Teardrop-shaped cut
3. **Marquise Cut** - Boat/eye-shaped cut

### Quick Usage

```bash
# Launch simulator with gem cutting system
ros2 launch gem_cutter_gazebo sim_with_moveit.launch.py

# Execute a cut (in another terminal)
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'round_brilliant'}"

# Or use test script
ros2 run gem_cutter_moveit_config test_cut.py round_brilliant
```

### Service Interface

**Service Name:** `/execute_cut`

**Service Type:** `gem_cutter_moveit_config/srv/ExecuteCut`

**Request:**
```
string cut_type  # "round_brilliant", "pear", or "marquise"
```

**Response:**
```
bool success
string message
```

**See [GEM_CUTTING.md](GEM_CUTTING.md) for complete gem cutting system documentation.**

---

## Robot Description (URDF)

### URDF Structure

The robot is defined using URDF (Unified Robot Description Format) with XACRO macros for parameterization.

### Joint Configuration

| Joint | Name | Type | Axis | Limits (rad) | Effort | Velocity |
|-------|------|------|------|--------------|--------|----------|
| J1 | `joint1_base_yaw` | Revolute | Z (0,0,1) | ±π | 2.0 N⋅m | 2.0 rad/s |
| J2 | `joint2_shoulder_pitch` | Revolute | Y (0,1,0) | -1.25 to 1.35 | 2.0 N⋅m | 2.0 rad/s |
| J3 | `joint3_elbow_pitch` | Revolute | Y (0,1,0) | ±2.10 | 2.0 N⋅m | 2.0 rad/s |
| J4 | `joint4_wrist_pitch` | Revolute | Y (0,1,0) | ±1.70 | 1.5 N⋅m | 2.5 rad/s |
| J5 | `joint5_wrist_roll` | Revolute | X (1,0,0) | ±π | 1.0 N⋅m | 4.0 rad/s |
| J6 | `joint6_tool_yaw` | Revolute | Z (0,0,1) | ±π | 0.8 N⋅m | 4.0 rad/s |

### Link Chain

```
base_link
  └── joint1_base_yaw (Z-axis rotation)
      └── link1_pedestal
          └── joint2_shoulder_pitch (Y-axis rotation)
              └── link2_upper_arm
                  └── joint3_elbow_pitch (Y-axis rotation)
                      └── link3_forearm
                          └── joint4_wrist_pitch (Y-axis rotation)
                              └── link4_wrist_pitch_link
                                  └── joint5_wrist_roll (X-axis rotation)
                                      └── link5_roll_body
                                          └── joint6_tool_yaw (Z-axis rotation)
                                              └── tool_mount
                                                  └── ee_fixed (fixed joint)
                                                      └── ee_tool (end effector)
```

### Coordinate Frames

The robot follows REP-103 convention:
- **X**: Forward
- **Y**: Left
- **Z**: Up

### Physical Properties

Each link includes:
- **Inertial properties**: Mass, center of mass, inertia tensor
- **Visual geometry**: For visualization in RViz/Gazebo
- **Collision geometry**: For collision checking (can be simplified)

### Key Design Features

1. **Base Plate**: 9cm × 8.4cm rectangular base
2. **Pedestal**: Cylindrical pedestal with shoulder servo block
3. **Upper Arm**: 11cm long link (purple)
4. **Forearm**: 10cm long link (light blueish green)
5. **Wrist**: Compact wrist assembly with pitch and roll
6. **End Effector**: Fixed tool (cutter/screwdriver style) ~3.3cm long

---

## MoveIt Configuration

### What is MoveIt?

MoveIt is a motion planning framework for ROS that provides:
- **Motion Planning**: Path planning algorithms (OMPL planners)
- **Kinematics**: Forward/inverse kinematics solvers
- **Collision Checking**: Self-collision and environment collision detection
- **Trajectory Execution**: Controller integration for executing planned paths
- **Visualization**: RViz integration for interactive planning

### Configuration Components

#### 1. Planning Groups (`gem_cutter_arm.srdf`)

The `gem_cutter` planning group includes:
- All 7 links (base_link through ee_tool)
- All 6 revolute joints
- Virtual joint connecting to world frame

#### 2. End Effector

- **Name**: `ee_tool`
- **Parent Link**: `tool_mount`
- **Planning Group**: `gem_cutter`

#### 3. Virtual Joint

- **Name**: `virtual_joint`
- **Type**: Fixed
- **Parent Frame**: `world`
- **Child Link**: `base_link`

This connects the robot to a fixed world frame, allowing MoveIt to plan motions relative to the world.

#### 4. Disabled Collisions

MoveIt disables collision checking between:
- Adjacent links (always in contact)
- Links that never collide (optimization)
- Example: `ee_tool` and `link3_forearm` (never collide)

#### 5. Group States (Named Poses)

Predefined poses:
- **home**: All joints at 0
- **pose1**: Extended pose
- **pose2**: Different extended pose with rotation

### Planning Pipeline

MoveIt uses OMPL (Open Motion Planning Library) planners:
- **Default Planner**: RRTConnect
- **Planning Time**: Configurable (default ~5 seconds)
- **Planning Attempts**: Multiple attempts if first fails

### Controller Integration

MoveIt communicates with controllers via:
- **Action Interface**: `FollowJointTrajectory` action
- **Controller**: `gem_cutter_controller`
- **Trajectory Execution**: Monitors execution and handles errors

---

## Kinematics Solver (KDL)

### What is KDL?

**KDL (Kinematics and Dynamics Library)** is a C++ library that provides:
- Forward kinematics (joint angles → end effector pose)
- Inverse kinematics (end effector pose → joint angles)
- Jacobian computation
- Dynamics computations

### KDL Kinematics Plugin

MoveIt uses `kdl_kinematics_plugin/KDLKinematicsPlugin` which:
- Implements MoveIt's kinematics plugin interface
- Uses KDL's numerical inverse kinematics solver
- Supports 6-DOF manipulators (like this robot)

### Configuration (`kinematics.yaml`)

```yaml
gem_cutter:
  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
  kinematics_solver_search_resolution: 0.005
  kinematics_solver_timeout: 0.005
```

**Parameters**:
- **`kinematics_solver`**: Plugin name
- **`kinematics_solver_search_resolution`**: 0.005 rad (~0.29°) - discretization for IK search
- **`kinematics_solver_timeout`**: 0.005 seconds - timeout per IK attempt

### How KDL IK Works

1. **Numerical Method**: Uses iterative numerical optimization (not analytical)
2. **Seed State**: Requires initial joint configuration (seed)
3. **Search**: Explores joint space around seed to find solution
4. **Resolution**: Smaller resolution = more accurate but slower
5. **Timeout**: If no solution found within timeout, returns failure

### Advantages of KDL

- **General**: Works for any robot configuration
- **No Closed-Form Required**: Doesn't need analytical IK solution
- **Well-Tested**: Mature, widely-used library
- **ROS Integration**: Native ROS support

### Limitations

- **Slower**: Numerical methods are slower than analytical IK
- **No Guarantee**: May not find solution even if one exists
- **Local Minima**: Can get stuck in local minima
- **Seed Dependent**: Quality depends on seed configuration

---

## Arm Configuration Details

### Joint Limits Explained

#### Joint 1 (Base Yaw)
- **Range**: ±π radians (±180°)
- **Purpose**: Full rotation for workspace coverage
- **Limitation**: None (full rotation)

#### Joint 2 (Shoulder Pitch)
- **Range**: -1.25 to 1.35 radians (~-72° to +77°)
- **Purpose**: Prevents upper arm from hitting pedestal/base
- **Limitation**: Asymmetric limits prevent collision with base structure

#### Joint 3 (Elbow Pitch)
- **Range**: ±2.10 radians (±120°)
- **Purpose**: Allows large fold/unfold motions
- **Limitation**: Prevents extreme back-bending that could cause self-collision

#### Joint 4 (Wrist Pitch)
- **Range**: ±1.70 radians (±97°)
- **Purpose**: Tool orientation control
- **Limitation**: Prevents tool from colliding with forearm

#### Joint 5 (Wrist Roll)
- **Range**: ±π radians (±180°)
- **Purpose**: Tool roll orientation
- **Limitation**: None (full rotation)

#### Joint 6 (Tool Yaw)
- **Range**: ±π radians (±180°)
- **Purpose**: Final tool orientation
- **Limitation**: None (full rotation)

### Dynamics Parameters

Each joint includes dynamics:
- **Damping**: Friction-like resistance (0.05-0.25)
- **Friction**: Static friction (0.05-0.10)

Higher damping/friction values make motion more realistic but require more effort.

### Workspace Analysis

**Reach**: Approximately 0.25-0.30 meters from base
- Base to shoulder: ~0.065 m
- Upper arm: 0.11 m
- Forearm: 0.10 m
- Wrist + tool: ~0.07 m
- **Total**: ~0.35 m theoretical, ~0.25-0.30 m practical

**Workspace Shape**: Spherical shell (due to J1 full rotation)

### Mass Distribution

Total robot mass: ~1.22 kg
- Base: 0.35 kg
- Link 1: 0.25 kg
- Link 2: 0.22 kg
- Link 3: 0.18 kg
- Link 4: 0.10 kg
- Link 5: 0.09 kg
- Tool mount: 0.03 kg
- End effector: 0.05 kg

---

## Usage Examples

### Example 1: Visualize Robot Model

```bash
# Terminal 1: Launch visualization
source install/setup.bash
ros2 launch gem_cutter_description display.launch.py

# In RViz:
# - Use joint_state_publisher_gui to move joints
# - Robot model updates in real-time
```

### Example 2: Plan and Execute Motion

```bash
# Terminal 1: Launch MoveIt demo
source install/setup.bash
ros2 launch gem_cutter_moveit_config demo.launch.py

# In RViz Motion Planning plugin:
# 1. Click "Planning" tab
# 2. Select "gem_cutter" planning group
# 3. Drag end effector to desired pose
# 4. Click "Plan" button
# 5. Review planned path (green line)
# 6. Click "Execute" to execute trajectory
```

### Example 3: Execute Gem Cutting

```bash
# Terminal 1: Launch simulator with gem cutting
source install/setup.bash
ros2 launch gem_cutter_gazebo sim_with_moveit.launch.py

# Terminal 2: Execute a cut
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'round_brilliant'}"

# Or use test script
ros2 run gem_cutter_moveit_config test_cut.py round_brilliant
```

### Example 4: Gazebo Simulation

```bash
# Terminal 1: Launch Gazebo + MoveIt
source install/setup.bash
ros2 launch gem_cutter_gazebo sim_with_moveit.launch.py

# This launches:
# - Gazebo with physics simulation
# - Robot model in Gazebo
# - MoveIt planning
# - RViz visualization
# - Gem cutting executor
```

---

## Troubleshooting

### Simulation Issues

#### Issue: MoveIt can't find robot description

**Solution**:
```bash
# Make sure workspace is sourced
source install/setup.bash

# Verify robot description is available
ros2 param get /robot_state_publisher robot_description
```

#### Issue: Planning fails

**Possible causes**:
1. Target pose unreachable
2. Collision with environment
3. Self-collision
4. IK solver timeout too short

**Solutions**:
- Check target pose is within workspace
- Increase `kinematics_solver_timeout` in `kinematics.yaml`
- Increase planning time in RViz
- Check collision objects in scene

#### Issue: Controllers not found

**Solution**:
```bash
# Check if controllers are loaded
ros2 control list_controllers

# If not, spawn them manually
ros2 launch gem_cutter_moveit_config spawn_controllers.launch.py
```

### Hardware Issues

#### Issue: ESP32 not responding (no ACKs)

**Solutions**:
1. Upload updated firmware
2. Check serial connection
3. Test ESP32 directly: `echo '{"cmd":"status"}' > /dev/ttyUSB0`
4. Check serial port permissions

#### Issue: Robot moves opposite to RViz

**Solution**:
- Edit `src/gem_cutter_hardware/config/joint_calibration.yaml`
- Set `reverse_direction: true` for joints moving opposite
- Rebuild and restart

#### Issue: Unsmooth trajectories

**Solutions**:
1. Verify ESP32 firmware is updated
2. Check rate limiting (commands should be ~50Hz)
3. Reduce planning velocity in `joint_limits_hardware.yaml`

**See [TROUBLESHOOTING.md](TROUBLESHOOTING.md) for comprehensive troubleshooting guide.**

---

## Additional Resources

### Documentation Files

- **[QUICK_START.md](QUICK_START.md)** - Quick start guide for simulation and hardware
- **[GEM_CUTTING.md](GEM_CUTTING.md)** - Complete gem cutting system documentation
- **[HARDWARE_SETUP.md](HARDWARE_SETUP.md)** - Hardware setup and calibration guide
- **[SIMULATION_VS_HARDWARE.md](SIMULATION_VS_HARDWARE.md)** - File reference guide
- **[TROUBLESHOOTING.md](TROUBLESHOOTING.md)** - Comprehensive troubleshooting guide
- **[src/gem_cutter_hardware/README.md](../src/gem_cutter_hardware/README.md)** - Hardware package documentation
- **[DoF-5_ros_arm/README.md](../DoF-5_ros_arm/README.md)** - ESP32 firmware documentation

### External Resources

- [MoveIt Documentation](https://moveit.picknik.ai/)
- [ROS2 Documentation](https://docs.ros.org/)
- [URDF Tutorial](http://wiki.ros.org/urdf)
- [MoveIt Setup Assistant Guide](https://moveit.picknik.ai/main/doc/tutorials/setup_assistant/setup_assistant_tutorial.html)
- [KDL Documentation](https://www.orocos.org/kdl.html)
- [ROS2 Control Documentation](https://control.ros.org/)
- [ESP32 Arduino Core](https://github.com/espressif/arduino-esp32)

---

## License

- `gem_cutter_description`: Apache-2.0
- `gem_cutter_gazebo`: Apache-2.0
- `gem_cutter_moveit_config`: BSD-3-Clause
- `gem_cutter_hardware`: Apache-2.0

---

## Maintainer

Nihara Randini (shniharad@gmail.com)

---

## Version

- Workspace: Current
- MoveIt Config: 0.3.0
- ROS2: Jazzy Jalisco
