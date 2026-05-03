# Gem Cutter Hardware Interface

ROS2 hardware interface package for controlling the 5-DOF gem cutter manipulator via ESP32 serial communication.

## Package Structure

```
gem_cutter_hardware/
├── include/gem_cutter_hardware/
│   ├── serial_interface.hpp          # Serial communication library
│   └── gem_cutter_hardware.hpp       # ROS2 Control hardware interface
├── src/
│   ├── serial_interface.cpp          # Serial implementation
│   └── gem_cutter_hardware.cpp       # Hardware interface implementation
├── config/
│   ├── joint_mapping.yaml            # ROS joint to servo ID mapping
│   └── joint_calibration.yaml        # Joint angle calibration (servo offset & direction)
├── launch/
│   ├── robot_control.launch.py        # Basic control (no MoveIt)
│   └── moveit_hardware.launch.py     # Full MoveIt integration
└── hardware_interface_plugin_description.xml
```

## Quick Start

### 1. Build the package

```bash
cd ~/development/ros/gem_cutter_manipulator
colcon build --packages-select gem_cutter_hardware
source install/setup.bash
```

### 2. Connect ESP32

Ensure ESP32 is connected and identify the serial port:

```bash
ls /dev/ttyUSB* /dev/ttyACM*
```

### 3. Launch robot control

**Basic control:**
```bash
ros2 launch gem_cutter_hardware robot_control.launch.py \
    serial_port:=/dev/ttyUSB0
```

**With MoveIt:**
```bash
ros2 launch gem_cutter_hardware moveit_hardware.launch.py \
    serial_port:=/dev/ttyUSB0
```

## Configuration

### Joint Mapping

Edit `config/joint_mapping.yaml` to change ROS joint to servo ID mapping:

```yaml
joint_mapping:
  joint1_base_yaw: 0
  joint2_shoulder_pitch: 1
  joint3_elbow_pitch: 2
  joint4_wrist_pitch: 3
  joint5_wrist_roll: 4
```

**Note:** `joint6_tool_yaw` is not mapped (virtual joint, fixed at 0 on hardware)

### Joint Calibration

Edit `config/joint_calibration.yaml` to calibrate joint angles:

```yaml
joint_calibration:
  joint1_base_yaw:
    servo_offset: 90.0      # ESP32 servo angle offset (degrees)
    reverse_direction: false # Set true if positive angle moves opposite
    
  joint2_shoulder_pitch:
    servo_offset: 90.0
    reverse_direction: false  # Try true if motion is opposite to RViz
    
  # ... etc for other joints
```

**Calibration Parameters:**
- **`servo_offset`**: ESP32 servo angle that corresponds to joint 0°
  - `90.0` = ESP32 servo 90° = joint 0° (default, typical)
  - `0.0` = ESP32 servo 0° = joint 0° (if ESP32 uses 0° as center)
- **`reverse_direction`**: Reverse positive direction
  - `false` = Normal direction (default)
  - `true` = Reverse direction (if joint moves opposite to RViz)

**How to Calibrate:**
1. Launch MoveIt hardware and test each joint individually
2. If joint moves opposite to RViz → set `reverse_direction: true`
3. If pose doesn't match RViz → adjust `servo_offset`
4. Rebuild after changes: `colcon build --packages-select gem_cutter_hardware`

See [ANGLE_CALIBRATION_GUIDE.md](../../ANGLE_CALIBRATION_GUIDE.md) for detailed instructions.

### Serial Port

Default: `/dev/ttyUSB0` at `115200` baud

Override via launch arguments:
```bash
ros2 launch gem_cutter_hardware robot_control.launch.py \
    serial_port:=/dev/ttyACM0 \
    baud_rate:=115200
```

## Architecture

### Serial Protocol

The ESP32 firmware uses JSON over serial (115200 baud, newline-terminated):

**Commands (PC → ESP32):**
- `{"cmd":"set","servo":0,"angle":90}` - Set servo angle (0-180 degrees)
- `{"cmd":"set_us","servo":0,"us":1500}` - Set servo pulse width (microseconds)
- `{"cmd":"status"}` - Request status
- `{"cmd":"enable","state":true}` - Enable/disable outputs

**Responses (ESP32 → PC):**
- `{"type":"status","servos":[...],"enabled":true}` - Status update
- `{"type":"log","msg":"..."}` - Log message
- `{"type":"error","msg":"..."}` - Error message

### Hardware Interface

The `GemCutterHardware` class implements `hardware_interface::SystemInterface`:

- **Read**: Reads servo positions from ESP32, converts degrees to radians using calibration
- **Write**: Sends joint commands to ESP32, converts radians to degrees using calibration
- **Virtual Joint**: `joint6_tool_yaw` is kept at 0 (not mapped to any servo)
- **Rate Limiting**: Commands are rate-limited to 50Hz (20ms intervals) for smooth motion

### Joint Conversion

**Basic Conversion:**
- **ROS2**: Joint positions in radians (typically -π to π for full range)
- **ESP32**: Servo angles in degrees (0-180)
- **Base Conversion**: `angle_deg = 90.0 + (joint_angle_rad * 180.0 / joint_range)`

**With Calibration:**
- **Servo Offset**: `servo_angle = servo_offset + (joint_angle * 180.0 / joint_range)`
- **Direction Reversal**: If `reverse_direction: true`, angle is inverted around offset
- **Per-Joint**: Each joint can have different offset and direction settings

**Example:**
- Joint range: -π to π (full rotation)
- Joint angle: 0 rad (center)
- Servo offset: 90.0°
- Result: `servo_angle = 90.0 + (0 * 180.0 / 2π) = 90.0°` ✓

## Features

### Rate Limiting

Commands are rate-limited to prevent ESP32 overload:
- **Maximum Rate**: 50Hz (20ms between command batches)
- **Purpose**: Prevents JSON parse errors and ensures smooth motion
- **Implementation**: Non-blocking rate limiting in `write()` function

### Serial Communication

- **Protocol**: JSON over serial (115200 baud, newline-terminated)
- **Buffering**: Improved buffer management prevents overflow
- **Error Handling**: Filters non-printable data, handles corrupted messages
- **Status Requests**: Reduced frequency (every 1 second) to minimize traffic

### Calibration System

- **Per-Joint Configuration**: Each joint can have unique offset and direction
- **Runtime Loading**: Calibration loaded from YAML file at startup
- **Default Values**: If calibration file missing, uses defaults (90° offset, no reversal)

## Troubleshooting

### Serial Port Issues

```bash
# Check permissions
ls -l /dev/ttyUSB0

# Add user to dialout group
sudo usermod -a -G dialout $USER
# Log out and back in
```

### ESP32 Not Responding

**Symptoms:**
- No ACK messages received
- Serial buffer overflow warnings
- Commands sent but robot doesn't move

**Solutions:**
1. **Upload updated firmware** - Firmware must be updated to handle rapid commands
2. Check serial connection: `dmesg | tail`
3. Test ESP32 directly:
   ```bash
   echo '{"cmd":"status"}' > /dev/ttyUSB0
   # Should receive JSON response
   ```
4. Verify firmware is flashed correctly
5. Check power supply

See [TROUBLESHOOTING.md](../../TROUBLESHOOTING.md) for detailed troubleshooting.

### Joints Not Moving

1. Verify joint mapping configuration (`joint_mapping.yaml`)
2. Check servo connections to PCA9685
3. Ensure outputs are enabled (check logs for "Outputs enabled")
4. Check power supply current capacity
5. Verify calibration settings (`joint_calibration.yaml`)

### Robot Moves Opposite to RViz

**Solution:**
- Edit `config/joint_calibration.yaml`
- Set `reverse_direction: true` for affected joints
- Rebuild: `colcon build --packages-select gem_cutter_hardware`
- Restart launch file

### Unsmooth Motion / Large Steps

**Solutions:**
1. **Upload updated ESP32 firmware** - Critical for smooth motion
2. Check rate limiting is working (commands should be ~50Hz)
3. Reduce velocity scaling in `joint_limits_hardware.yaml`
4. Verify serial communication is stable (no buffer overflow)

### Serial Buffer Overflow

**Symptoms:**
- Frequent "Serial buffer overflow" warnings
- ESP32 sending too much data

**Solutions:**
1. **Upload updated ESP32 firmware** - Firmware now sends ACK only (not status) after commands
2. Check ESP32 isn't stuck in a loop sending status
3. Verify serial cable quality
4. Check baud rate matches (115200)

## See Also

- **[ANGLE_CALIBRATION_GUIDE.md](../../ANGLE_CALIBRATION_GUIDE.md)** - Detailed joint calibration guide
- **[TROUBLESHOOTING.md](../../TROUBLESHOOTING.md)** - Hardware troubleshooting guide
- **[ESP32 Firmware](../../DoF-5_ros_arm/README.md)** - ESP32 firmware documentation
- **[Main README](../../README.md)** - Complete workspace documentation



