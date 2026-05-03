# Simulation vs Hardware - File Reference Guide

This document clarifies which files are for **simulation only** vs **hardware control**.

## Quick Reference

| File Type | Simulation | Hardware |
|-----------|-----------|----------|
| **URDF** | `gem_cutter_arm.urdf.xacro` | `gem_cutter_arm_hardware.urdf.xacro` |
| **ros2_control** | `gem_cutter_arm.ros2_control.xacro` | `gem_cutter_arm_hardware.ros2_control.xacro` |
| **Joint Limits** | `joint_limits.yaml` | `joint_limits_hardware.yaml` |
| **Hardware Plugin** | `mock_components/GenericSystem` | `gem_cutter_hardware/GemCutterHardware` |
| **Launch Files** | `demo.launch.py`, `sim*.launch.py` | `moveit_hardware.launch.py`, `robot_control.launch.py` |

---

## Simulation Files (No Hardware Required)

### URDF Files
- **`src/gem_cutter_moveit_config/config/gem_cutter_arm.urdf.xacro`**
  - Uses `gem_cutter_arm.ros2_control.xacro` (mock hardware)
  - All 6 joints controllable
  - Used by: `demo.launch.py`, Gazebo launches

### ros2_control Files
- **`src/gem_cutter_moveit_config/config/gem_cutter_arm.ros2_control.xacro`**
  - Hardware plugin: `mock_components/GenericSystem`
  - Simulates all 6 joints
  - No serial communication needed

### Joint Limits
- **`src/gem_cutter_moveit_config/config/joint_limits.yaml`**
  - Simulation joint limits
  - Used by simulation launches

### Launch Files
- **`src/gem_cutter_moveit_config/launch/demo.launch.py`**
  - MoveIt demo with mock hardware
  - No ESP32 required

- **`src/gem_cutter_gazebo/launch/sim.launch.py`**
  - Gazebo simulation only
  - No hardware required

- **`src/gem_cutter_gazebo/launch/sim_with_moveit.launch.py`**
  - Gazebo + MoveIt integration
  - Physics simulation

---

## Hardware Files (Real Robot Required)

### URDF Files
- **`src/gem_cutter_moveit_config/config/gem_cutter_arm_hardware.urdf.xacro`**
  - Uses `gem_cutter_arm_hardware.ros2_control.xacro` (real hardware)
  - Joint 6 is virtual (fixed at 0)
  - Requires ESP32 connection
  - Used by: `gem_cutter_hardware/launch/moveit_hardware.launch.py`

### ros2_control Files
- **`src/gem_cutter_moveit_config/config/gem_cutter_arm_hardware.ros2_control.xacro`**
  - Hardware plugin: `gem_cutter_hardware/GemCutterHardware`
  - Serial communication with ESP32
  - Requires calibration configuration

### Joint Limits
- **`src/gem_cutter_moveit_config/config/joint_limits_hardware.yaml`**
  - Hardware-specific joint limits
  - Lower velocity/acceleration for safety
  - Used by hardware launches

### Configuration Files
- **`src/gem_cutter_hardware/config/joint_mapping.yaml`**
  - Maps ROS joints to ESP32 servo IDs
  - Hardware-specific

- **`src/gem_cutter_hardware/config/joint_calibration.yaml`**
  - Joint angle calibration (servo offset & direction)
  - Per-joint configuration
  - Required for accurate motion

### Launch Files
- **`src/gem_cutter_hardware/launch/moveit_hardware.launch.py`**
  - MoveIt + real hardware integration
  - Requires ESP32 connected
  - Requires serial port argument

- **`src/gem_cutter_hardware/launch/robot_control.launch.py`**
  - Basic hardware control (no MoveIt)
  - For testing hardware interface

---

## Shared Files (Used by Both)

### Robot Description
- **`src/gem_cutter_description/urdf/gem_cutter_arm.urdf.xacro`**
  - Base robot description
  - Used by both simulation and hardware URDF files
  - Contains joint/link definitions

### MoveIt Configuration
- **`src/gem_cutter_moveit_config/config/gem_cutter_arm.srdf`**
  - MoveIt semantic description
  - Used by both modes

- **`src/gem_cutter_moveit_config/config/kinematics.yaml`**
  - Kinematics solver configuration
  - Same for both modes

- **`src/gem_cutter_moveit_config/config/moveit.rviz`**
  - RViz configuration
  - Works for both modes

---

## How Launch Files Choose Files

### Simulation Launches
```python
# demo.launch.py uses:
robot_description_file = "gem_cutter_arm.urdf.xacro"  # Simulation URDF
# Which includes:
#   gem_cutter_arm.ros2_control.xacro  # Mock hardware
#   joint_limits.yaml                  # Simulation limits
```

### Hardware Launches
```python
# moveit_hardware.launch.py uses:
robot_description_file = "gem_cutter_arm_hardware.urdf.xacro"  # Hardware URDF
# Which includes:
#   gem_cutter_arm_hardware.ros2_control.xacro  # Real hardware
#   joint_limits_hardware.yaml                   # Hardware limits
```

---

## Key Differences

### Joint 6 (Tool Yaw)
- **Simulation**: Fully controllable (all 6 DOF)
- **Hardware**: Fixed at 0 (virtual joint, not mapped to servo)

### Hardware Plugin
- **Simulation**: `mock_components/GenericSystem` (simulated joints)
- **Hardware**: `gem_cutter_hardware/GemCutterHardware` (ESP32 serial)

### Calibration
- **Simulation**: Not needed (perfect simulation)
- **Hardware**: Required (`joint_calibration.yaml`)

### Serial Communication
- **Simulation**: None
- **Hardware**: Required (ESP32 via `/dev/ttyUSB0`)

---

## When to Use Which

### Use Simulation When:
- ✅ Testing motion planning algorithms
- ✅ Learning MoveIt
- ✅ Developing without hardware
- ✅ Visualizing robot behavior
- ✅ No physical robot available

### Use Hardware When:
- ✅ Controlling physical robot
- ✅ Real-world motion execution
- ✅ Hardware-in-the-loop testing
- ✅ Actual gem cutting operations

---

## Migration Guide

### Switching from Simulation to Hardware

1. **Update launch file:**
   ```bash
   # From:
   ros2 launch gem_cutter_moveit_config demo.launch.py
   
   # To:
   ros2 launch gem_cutter_hardware moveit_hardware.launch.py serial_port:=/dev/ttyUSB0
   ```

2. **Upload ESP32 firmware:**
   - Upload `DoF-5_ros_arm/src/main.cpp` to ESP32

3. **Calibrate joints:**
   - Edit `src/gem_cutter_hardware/config/joint_calibration.yaml`
   - Test and adjust per joint

4. **Rebuild hardware package:**
   ```bash
   colcon build --packages-select gem_cutter_hardware
   source install/setup.bash
   ```

### Switching from Hardware to Simulation

1. **Update launch file:**
   ```bash
   # From:
   ros2 launch gem_cutter_hardware moveit_hardware.launch.py serial_port:=/dev/ttyUSB0
   
   # To:
   ros2 launch gem_cutter_moveit_config demo.launch.py
   ```

2. **No ESP32 needed** - simulation uses mock hardware

---

## File Locations Summary

### Simulation-Only Files
```
src/gem_cutter_moveit_config/config/
├── gem_cutter_arm.urdf.xacro              # Simulation URDF
├── gem_cutter_arm.ros2_control.xacro      # Mock hardware plugin
└── joint_limits.yaml                      # Simulation limits

src/gem_cutter_gazebo/launch/
├── sim.launch.py                          # Gazebo only
└── sim_with_moveit.launch.py             # Gazebo + MoveIt

src/gem_cutter_moveit_config/launch/
└── demo.launch.py                         # Simulation demo
```

### Hardware-Only Files
```
src/gem_cutter_moveit_config/config/
├── gem_cutter_arm_hardware.urdf.xacro           # Hardware URDF
├── gem_cutter_arm_hardware.ros2_control.xacro    # Real hardware plugin
└── joint_limits_hardware.yaml                    # Hardware limits

src/gem_cutter_hardware/
├── config/
│   ├── joint_mapping.yaml                # Servo ID mapping
│   └── joint_calibration.yaml            # Angle calibration
└── launch/
    ├── moveit_hardware.launch.py         # MoveIt + hardware
    └── robot_control.launch.py           # Basic hardware control
```

### Shared Files
```
src/gem_cutter_description/urdf/
└── gem_cutter_arm.urdf.xacro             # Base robot description

src/gem_cutter_moveit_config/config/
├── gem_cutter_arm.srdf                    # MoveIt semantic description
├── kinematics.yaml                        # Kinematics solver
└── moveit.rviz                           # RViz config
```

---

## See Also

- **[README.md](README.md)** - Complete documentation
- **[QUICK_START.md](QUICK_START.md)** - Quick start guide
- **[ANGLE_CALIBRATION_GUIDE.md](ANGLE_CALIBRATION_GUIDE.md)** - Hardware calibration
- **[TROUBLESHOOTING.md](TROUBLESHOOTING.md)** - Troubleshooting guide


