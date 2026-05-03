# Hardware Setup and Calibration Guide

Complete guide for setting up and calibrating the gem cutter manipulator hardware.

## Table of Contents

1. [Overview](#overview)
2. [Prerequisites](#prerequisites)
3. [ESP32 Firmware Setup](#esp32-firmware-setup)
4. [Hardware Connection](#hardware-connection)
5. [Joint Calibration](#joint-calibration)
6. [Launching Hardware Control](#launching-hardware-control)
7. [Verification](#verification)
8. [Troubleshooting](#troubleshooting)

---

## Overview

The hardware interface connects ROS2 to the physical robot arm via ESP32 serial communication. This guide covers:

- ESP32 firmware upload
- Hardware connections
- Joint calibration
- Launching hardware control
- Troubleshooting common issues

### Hardware Components

- **ESP32**: Microcontroller for servo control
- **PCA9685**: PWM servo driver board
- **5x MG996R Servos**: Joint actuators
- **USB-to-Serial Cable**: FTDI or CP2102

---

## Prerequisites

### Required Hardware

1. **ESP32 Development Board**
   - ESP32 DevKit or similar
   - USB-to-Serial interface

2. **PCA9685 PWM Servo Driver**
   - 16-channel PWM driver
   - I2C interface

3. **5x MG996R Servos**
   - Standard servo motors
   - 180° rotation range

4. **USB-to-Serial Cable**
   - FTDI FT232RL or CP2102
   - USB-A to USB-A or USB-A to micro-USB

5. **Power Supply**
   - 5V power supply for servos
   - Sufficient current capacity (~2A minimum)

### Required Software

- **Arduino IDE** or **PlatformIO**
- **ESP32 Board Support**
- **Libraries**:
  - Adafruit PWM Servo Driver Library
  - ArduinoJson (v6.x)

---

## ESP32 Firmware Setup

### Firmware Location

The ESP32 firmware is located at: `DoF-5_ros_arm/src/main.cpp`

### Upload Using PlatformIO (Recommended)

```bash
cd DoF-5_ros_arm
pio run -t upload
```

**Prerequisites**:
- PlatformIO installed
- ESP32 board connected via USB

### Upload Using Arduino IDE

1. **Install ESP32 Board Support**:
   - File → Preferences → Additional Board Manager URLs
   - Add: `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`
   - Tools → Board → Boards Manager → Search "ESP32" → Install

2. **Install Required Libraries**:
   - Sketch → Include Library → Manage Libraries
   - Install:
     - **Adafruit PWM Servo Driver Library**
     - **ArduinoJson** (version 6.x)

3. **Configure Board**:
   - Tools → Board → ESP32 Arduino → ESP32 Dev Module
   - Tools → Port → Select your ESP32 port
   - Tools → Upload Speed → 115200

4. **Upload Firmware**:
   - Open `DoF-5_ros_arm/src/main.cpp`
   - Click Upload button

### Firmware Features

- **JSON Serial Protocol**: 115200 baud, newline-terminated
- **Servo Control**: Via PCA9685 PWM driver
- **Angle Control**: 0-180 degrees per servo
- **Pulse Width Control**: Alternative control method
- **Status Reporting**: JSON status messages
- **Rate Limiting**: Smooth motion control
- **ACK Messages**: Command acknowledgment

### Serial Protocol

**Commands (PC → ESP32)**:
```json
{"cmd":"set","servo":0,"angle":90}        // Set servo angle (0-180 degrees)
{"cmd":"set_us","servo":0,"us":1500}      // Set pulse width (microseconds)
{"cmd":"status"}                          // Request status
{"cmd":"enable","state":true}            // Enable/disable outputs
```

**Responses (ESP32 → PC)**:
```json
{"type":"status","servos":[...],"enabled":true}  // Status update
{"type":"log","msg":"..."}                       // Log message
{"type":"error","msg":"..."}                     // Error message
{"type":"ack","cmd":"set"}                       // Command acknowledgment
```

---

## Hardware Connection

### 1. Physical Connections

**ESP32 to PCA9685**:
- ESP32 SDA → PCA9685 SDA
- ESP32 SCL → PCA9685 SCL
- ESP32 GND → PCA9685 GND
- ESP32 5V → PCA9685 VCC (if using ESP32 power)

**Servos to PCA9685**:
- Servo 0 → Channel 0 (Joint 1 - Base Yaw)
- Servo 1 → Channel 1 (Joint 2 - Shoulder Pitch)
- Servo 2 → Channel 2 (Joint 3 - Elbow Pitch)
- Servo 3 → Channel 3 (Joint 4 - Wrist Pitch)
- Servo 4 → Channel 4 (Joint 5 - Wrist Roll)

**Power Supply**:
- 5V power supply → PCA9685 V+ and GND
- Ensure sufficient current capacity (~2A minimum)

**USB Connection**:
- ESP32 → PC via USB-to-Serial cable

### 2. Identify Serial Port

```bash
# List available serial ports
ls /dev/ttyUSB* /dev/ttyACM*

# Check port permissions
ls -l /dev/ttyUSB0
```

### 3. Set Serial Port Permissions

```bash
# Add user to dialout group
sudo usermod -a -G dialout $USER

# Log out and back in for changes to take effect
# Or use newgrp:
newgrp dialout
```

### 4. Test Serial Connection

```bash
# Send test command
echo '{"cmd":"status"}' > /dev/ttyUSB0

# Read response (in another terminal)
cat /dev/ttyUSB0
```

You should receive a JSON status response.

---

## Joint Calibration

### Overview

Joint calibration accounts for:
- **Servo Offset**: ESP32 servo angle that corresponds to joint 0°
- **Direction Reversal**: If joint moves opposite to RViz

### Configuration File

**Location**: `src/gem_cutter_hardware/config/joint_calibration.yaml`

**Format**:
```yaml
joint_calibration:
  joint1_base_yaw:
    servo_offset: 90.0      # ESP32 servo angle offset (degrees)
    reverse_direction: false # Set true if positive angle moves opposite
    
  joint2_shoulder_pitch:
    servo_offset: 90.0
    reverse_direction: false
    
  joint3_elbow_pitch:
    servo_offset: 90.0
    reverse_direction: false
    
  joint4_wrist_pitch:
    servo_offset: 90.0
    reverse_direction: false
    
  joint5_wrist_roll:
    servo_offset: 90.0
    reverse_direction: false
```

### Calibration Parameters

#### Servo Offset

**Purpose**: Maps ESP32 servo angle to ROS joint angle

**Values**:
- `90.0`: ESP32 servo 90° = joint 0° (default, typical)
- `0.0`: ESP32 servo 0° = joint 0° (if ESP32 uses 0° as center)

**How to Determine**:
1. Move joint to 0° in RViz
2. Check ESP32 servo angle
3. Set `servo_offset` to that angle

#### Direction Reversal

**Purpose**: Fixes joints moving opposite to RViz

**Values**:
- `false`: Normal direction (default)
- `true`: Reverse direction (if joint moves opposite to RViz)

**How to Determine**:
1. Move joint positive in RViz
2. Observe physical robot motion
3. If opposite, set `reverse_direction: true`

### Calibration Procedure

#### Step 1: Launch Hardware Control

```bash
source install/setup.bash
ros2 launch gem_cutter_hardware moveit_hardware.launch.py serial_port:=/dev/ttyUSB0
```

#### Step 2: Test Each Joint Individually

1. **Open RViz** (should open automatically)
2. **Use Joint Sliders**:
   - Go to Motion Planning plugin
   - Use joint sliders to move one joint at a time
3. **Observe Physical Robot**:
   - Check if motion matches RViz
   - Check if direction is correct
   - Check if pose matches RViz

#### Step 3: Fix Direction Issues

**If joint moves opposite to RViz**:
1. Edit `joint_calibration.yaml`
2. Set `reverse_direction: true` for that joint
3. Rebuild:
   ```bash
   colcon build --packages-select gem_cutter_hardware
   source install/setup.bash
   ```
4. Restart launch file
5. Test again

#### Step 4: Fix Offset Issues

**If pose doesn't match RViz (but direction is correct)**:
1. Move joint to 0° in RViz
2. Check ESP32 servo angle
3. Edit `joint_calibration.yaml`
4. Set `servo_offset` to ESP32 servo angle
5. Rebuild and restart
6. Test with various poses

#### Step 5: Fine-Tune

1. Test with multiple poses (home, pose1, pose2)
2. Adjust `servo_offset` in small increments (±5°)
3. Verify accuracy across full joint range
4. Repeat for all joints

### Example Scenarios

#### Scenario 1: Joint Moves Opposite Direction

```yaml
joint2_shoulder_pitch:
  servo_offset: 90.0
  reverse_direction: true  # Fix opposite motion
```

#### Scenario 2: ESP32 Uses 0° as Center

```yaml
joint1_base_yaw:
  servo_offset: 0.0  # ESP32 servo 0° = joint 0°
  reverse_direction: false
```

#### Scenario 3: Both Issues

```yaml
joint3_elbow_pitch:
  servo_offset: 0.0
  reverse_direction: true
```

### Joint Mapping

**Location**: `src/gem_cutter_hardware/config/joint_mapping.yaml`

**Purpose**: Maps ROS joint names to ESP32 servo IDs

**Format**:
```yaml
joint_mapping:
  joint1_base_yaw: 0
  joint2_shoulder_pitch: 1
  joint3_elbow_pitch: 2
  joint4_wrist_pitch: 3
  joint5_wrist_roll: 4
```

**Note**: `joint6_tool_yaw` is not mapped (virtual joint, fixed at 0 on hardware)

---

## Launching Hardware Control

### With MoveIt (Recommended)

```bash
source install/setup.bash
ros2 launch gem_cutter_hardware moveit_hardware.launch.py serial_port:=/dev/ttyUSB0
```

**What Happens**:
1. Connects to ESP32 via serial port
2. Enables servo outputs
3. Moves servos to home position (90°)
4. Starts MoveIt move_group node
5. Launches RViz with MoveIt plugin
6. Commands are sent to ESP32 at ~50Hz (rate-limited for smooth motion)

### Basic Control (No MoveIt)

```bash
source install/setup.bash
ros2 launch gem_cutter_hardware robot_control.launch.py serial_port:=/dev/ttyUSB0
```

**Use Cases**:
- Testing hardware interface
- Basic joint control
- Debugging serial communication

### Launch Arguments

**Serial Port**:
```bash
serial_port:=/dev/ttyUSB0  # Default: /dev/ttyUSB0
```

**Baud Rate**:
```bash
baud_rate:=115200  # Default: 115200
```

**Example**:
```bash
ros2 launch gem_cutter_hardware moveit_hardware.launch.py \
    serial_port:=/dev/ttyACM0 \
    baud_rate:=115200
```

---

## Verification

### Check Serial Connection

**Look for in logs**:
- `✓ ACK #X: Command 'set' acknowledged` - ESP32 is responding
- `Serial interface initialized` - Connection successful
- `Outputs enabled - servos ready to move` - Servos are enabled

### Check Hardware Interface

**Verify hardware interface is active**:
```bash
ros2 control list_controllers
```

Should show:
- `joint_state_broadcaster` (active)
- `gem_cutter_controller` (active)

### Check Joint States

**Monitor joint states**:
```bash
ros2 topic echo /joint_states
```

Should show:
- All 6 joints publishing
- Position values updating
- Velocity values (may be 0)

### Test Motion

1. **In RViz**:
   - Use Motion Planning plugin
   - Plan a simple motion
   - Execute trajectory

2. **Observe Physical Robot**:
   - Should move in sync with RViz
   - Motion should be smooth
   - Pose should match RViz

---

## Troubleshooting

### Serial Port Issues

**Symptoms**: Cannot connect to ESP32

**Solutions**:
1. **Check port exists**:
   ```bash
   ls /dev/ttyUSB* /dev/ttyACM*
   ```

2. **Check permissions**:
   ```bash
   ls -l /dev/ttyUSB0
   # Should show: crw-rw----
   ```

3. **Add to dialout group**:
   ```bash
   sudo usermod -a -G dialout $USER
   # Log out and back in
   ```

4. **Check USB cable**: Try different cable
5. **Check ESP32 power**: Ensure ESP32 is powered

### ESP32 Not Responding

**Symptoms**:
- No ACK messages received
- Serial buffer overflow warnings
- Commands sent but robot doesn't move

**Solutions**:
1. **Upload updated firmware**:
   - Critical for proper operation
   - Firmware must handle rapid commands

2. **Check serial connection**:
   ```bash
   dmesg | tail
   # Look for USB device connection
   ```

3. **Test ESP32 directly**:
   ```bash
   echo '{"cmd":"status"}' > /dev/ttyUSB0
   # Should receive JSON response
   ```

4. **Verify firmware is flashed correctly**:
   - Check upload succeeded
   - Try re-uploading firmware

5. **Check power supply**:
   - Ensure servos have sufficient power
   - Check power supply current capacity

### Joints Not Moving

**Solutions**:
1. **Verify joint mapping** (`joint_mapping.yaml`)
2. **Check servo connections** to PCA9685
3. **Ensure outputs are enabled** (check logs)
4. **Check power supply** current capacity
5. **Verify calibration settings** (`joint_calibration.yaml`)

### Robot Moves Opposite to RViz

**Solution**:
- Edit `config/joint_calibration.yaml`
- Set `reverse_direction: true` for affected joints
- Rebuild: `colcon build --packages-select gem_cutter_hardware`
- Restart launch file

### Unsmooth Motion / Large Steps

**Solutions**:
1. **Upload updated ESP32 firmware** - Critical for smooth motion
2. **Check rate limiting** - Commands should be ~50Hz
3. **Reduce planning velocity**:
   ```yaml
   # Edit joint_limits_hardware.yaml
   default_velocity_scaling_factor: 0.3  # Reduce from 0.5
   ```
4. **Verify serial communication** is stable (no buffer overflow)

### Serial Buffer Overflow

**Symptoms**:
- Frequent "Serial buffer overflow" warnings
- ESP32 sending too much data

**Solutions**:
1. **Upload updated ESP32 firmware** - Firmware now sends ACK only (not status) after commands
2. **Check ESP32 isn't stuck** in a loop sending status
3. **Verify serial cable quality** - Use quality USB-to-Serial cable
4. **Check baud rate matches** - Must be 115200 on both sides

### Robot Doesn't Reach Same Pose as RViz

**Solutions**:
1. **Check `servo_offset`** in `joint_calibration.yaml`
2. **If ESP32 uses 0° as center**: Set `servo_offset: 0.0`
3. **If ESP32 uses 90° as center** (default): Keep `servo_offset: 90.0`
4. **Fine-tune offset values** (±5°) as needed
5. **Test with multiple poses** to verify accuracy

### Calibration Not Applied

**Symptoms**: Changes to `joint_calibration.yaml` not taking effect

**Solutions**:
1. **Rebuild hardware package**:
   ```bash
   colcon build --packages-select gem_cutter_hardware
   source install/setup.bash
   ```
2. **Restart launch file** completely
3. **Check YAML syntax** - Ensure valid YAML format
4. **Verify file path** - Check calibration file is being loaded

---

## Rate Limiting

### Overview

Commands are rate-limited to prevent ESP32 overload:
- **Maximum Rate**: 50Hz (20ms between command batches)
- **Purpose**: Prevents JSON parse errors and ensures smooth motion
- **Implementation**: Non-blocking rate limiting in hardware interface

### Adjusting Rate Limit

**Location**: `src/gem_cutter_hardware/src/gem_cutter_hardware.cpp`

**Find**:
```cpp
const double min_command_interval_ = 0.020;  // 20ms = 50Hz max
```

**Modify**:
```cpp
const double min_command_interval_ = 0.010;  // 10ms = 100Hz max (faster)
// or
const double min_command_interval_ = 0.050;  // 50ms = 20Hz max (slower)
```

**Rebuild**:
```bash
colcon build --packages-select gem_cutter_hardware
source install/setup.bash
```

---

## Files Reference

### Configuration Files

- `src/gem_cutter_hardware/config/joint_mapping.yaml` - ROS joint to servo ID mapping
- `src/gem_cutter_hardware/config/joint_calibration.yaml` - Joint angle calibration

### Launch Files

- `src/gem_cutter_hardware/launch/moveit_hardware.launch.py` - MoveIt + hardware integration
- `src/gem_cutter_hardware/launch/robot_control.launch.py` - Basic hardware control

### Source Files

- `src/gem_cutter_hardware/src/gem_cutter_hardware.cpp` - Hardware interface implementation
- `src/gem_cutter_hardware/src/serial_interface.cpp` - Serial communication implementation
- `DoF-5_ros_arm/src/main.cpp` - ESP32 firmware

---

## See Also

- **[README.md](README.md)** - Main documentation
- **[QUICK_START.md](QUICK_START.md)** - Quick start guide
- **[TROUBLESHOOTING.md](TROUBLESHOOTING.md)** - Comprehensive troubleshooting guide
- **[SIMULATION_VS_HARDWARE.md](SIMULATION_VS_HARDWARE.md)** - File reference guide


