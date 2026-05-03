# Hardware Setup Guide — Raspberry Pi 5 + PCA9685 I2C

Complete setup guide for running the gem cutter 5-DOF manipulator on a Raspberry Pi 5
with direct PCA9685 I2C servo control (no ESP32).

---

## 1. Raspberry Pi 5 I2C Setup (Ubuntu 24.04 + ROS 2 Jazzy)

### 1.1 Enable I2C

The Raspberry Pi 5 running Ubuntu 24.04 uses the Device Tree overlay system.

```bash
# Edit the firmware config
sudo nano /boot/firmware/config.txt
```

Add or uncomment this line:
```
dtparam=i2c_arm=on
```

Reboot:
```bash
sudo reboot
```

### 1.2 Install I2C Tools and Libraries

```bash
sudo apt update
sudo apt install -y i2c-tools libi2c-dev
```

### 1.3 Add User to I2C Group

This gives your user permission to access `/dev/i2c-*` without sudo:

```bash
sudo usermod -aG i2c $USER
```

Log out and back in (or reboot) for the group change to take effect.

### 1.4 Load I2C Kernel Module

```bash
# Load the i2c-dev module (provides /dev/i2c-* device nodes)
sudo modprobe i2c-dev

# Make it load automatically on boot
echo "i2c-dev" | sudo tee /etc/modules-load.d/i2c-dev.conf
```

### 1.5 Verify PCA9685 Connection

Connect the PCA9685 board to the Raspberry Pi (see wiring section below), then:

```bash
# List available I2C buses
ls /dev/i2c-*

# Scan for devices on bus 1 (the default user I2C bus on RPi 5)
i2cdetect -y 1
```

Expected output — the PCA9685 at address 0x40:
```
     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f
00:                         -- -- -- -- -- -- -- --
10: -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
20: -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
30: -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
40: 40 -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
50: -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
60: -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
70: -- -- -- -- -- -- -- --
```

If you don't see `40`, check:
- Wiring (SDA/SCL connections)
- I2C is enabled in `/boot/firmware/config.txt`
- The PCA9685 board has power (VCC and external servo power)

### 1.6 Quick Test (Optional)

Test direct register access to verify PCA9685 communication:

```bash
# Read MODE1 register (should return a value, typically 0x11 after reset)
i2cget -y 1 0x40 0x00
```

---

## 2. ROS 2 Workspace Setup

### 2.1 Install ROS 2 Jazzy Dependencies

```bash
# Core ros2_control packages
sudo apt install -y \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-controller-manager \
  ros-jazzy-joint-state-broadcaster \
  ros-jazzy-joint-trajectory-controller

# MoveIt 2
sudo apt install -y \
  ros-jazzy-moveit \
  ros-jazzy-moveit-configs-utils \
  ros-jazzy-moveit-ros-move-group \
  ros-jazzy-moveit-ros-visualization \
  ros-jazzy-moveit-kinematics \
  ros-jazzy-moveit-planners \
  ros-jazzy-moveit-simple-controller-manager

# Additional dependencies
sudo apt install -y \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-rviz2 \
  ros-jazzy-tf2-ros \
  ros-jazzy-control-msgs

# Build dependencies
sudo apt install -y \
  libyaml-cpp-dev \
  python3-colcon-common-extensions
```

### 2.2 Build the Workspace

```bash
cd ~/development/ros/gem_cutter_manipulator

# Source ROS 2
source /opt/ros/jazzy/setup.bash

# Build all packages
colcon build --symlink-install

# Source the workspace
source install/setup.bash
```

### 2.3 Verify Build

```bash
# Check that the hardware plugin is registered
ros2 pkg list | grep gem_cutter

# Verify the plugin is discoverable
ros2 pkg prefix gem_cutter_hardware
```

---

## 3. Hardware Wiring — Raspberry Pi 5 ↔ PCA9685

### 3.1 I2C Connections (4 wires)

| RPi 5 Pin  | Signal | PCA9685 Pin |
|------------|--------|-------------|
| Pin 1      | 3.3V   | VCC         |
| Pin 3      | SDA    | SDA         |
| Pin 5      | SCL    | SCL         |
| Pin 6      | GND    | GND         |

> **Note:** The PCA9685's VCC pin powers the logic side of the chip (3.3V or 5V).
> The servo power comes from a separate terminal block — see below.

### 3.2 RPi 5 GPIO Pinout (I2C relevant)

```
                    RPi 5 Header
    ┌───────────────────────────────┐
    │  (1) 3V3       5V  (2)       │
    │  (3) SDA1      5V  (4)       │
    │  (5) SCL1      GND (6)       │
    │  ...                         │
    └───────────────────────────────┘
```

### 3.3 PCA9685 Servo Power

The PCA9685 board has a separate V+ terminal block for servo power:

- Connect **5V–6V servo power supply** to the V+ and GND terminal block
- This powers the servos directly (not through the RPi)
- **Do NOT power servos from the RPi's 5V pin** — servos draw too much current

> You mentioned the PCA9685 is already wired with external power and servos.
> Only the 4 I2C wires (SDA, SCL, VCC, GND) need to be connected to the RPi.

### 3.4 Power Considerations

- **RPi 5**: Use a quality 5V/5A USB-C power supply
- **Servo supply**: 5V–6V, rated for the total current draw of all servos
  - MG996R servos can draw up to 2A each under load
  - 5 servos × 2A = 10A peak → use a 10A+ power supply
  - SG90 servos draw much less (~0.5A each)
- **Common ground**: Ensure RPi GND and servo power supply GND are connected
  (the PCA9685 board typically connects these on-board)

---

## 4. Launching the System

### 4.1 Simulation Only (no hardware needed)

```bash
source install/setup.bash

# Launch MoveIt demo with mock hardware
ros2 launch gem_cutter_moveit_config demo.launch.py
```

### 4.2 Hardware — Basic Control

```bash
source install/setup.bash

# Launch ros2_control with PCA9685 hardware interface
ros2 launch gem_cutter_hardware robot_control.launch.py

# Override I2C parameters if needed
ros2 launch gem_cutter_hardware robot_control.launch.py \
    i2c_bus:=1 \
    i2c_address:=0x40 \
    pwm_frequency:=50
```

### 4.3 Hardware — Full MoveIt Integration

```bash
source install/setup.bash

# Launch ros2_control + MoveIt + RViz
ros2 launch gem_cutter_hardware moveit_hardware.launch.py
```

### 4.4 Hardware via sim_with_moveit (alternative)

```bash
source install/setup.bash

# Switch to hardware mode
ros2 launch gem_cutter_gazebo sim_with_moveit.launch.py \
    use_simulation:=false \
    i2c_bus:=1
```

### 4.5 Verify Controllers Are Running

```bash
# List active controllers
ros2 control list_controllers

# Expected output:
# joint_state_broadcaster  [joint_state_broadcaster/JointStateBroadcaster] active
# gem_cutter_controller    [joint_trajectory_controller/JointTrajectoryController] active
```

### 4.6 Command a Joint (manual test)

```bash
# Publish a trajectory to move joint1 to 0.5 rad
ros2 topic pub --once /gem_cutter_controller/joint_trajectory \
  trajectory_msgs/msg/JointTrajectory \
  "{joint_names: ['joint1_base_yaw', 'joint2_shoulder_pitch', 'joint3_elbow_pitch', 'joint4_wrist_pitch', 'joint5_wrist_roll'],
    points: [{positions: [0.5, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 2}}]}"
```

---

## 5. Parameter Alignment — Simulation ↔ Real Robot

### 5.1 Joint Limits Consistency

The URDF defines joint limits that must match the physical servo range:

| Joint                  | URDF Lower (rad) | URDF Upper (rad) | Degrees       |
|------------------------|-------------------|-------------------|---------------|
| joint1_base_yaw        | -1.7453           | +1.7453           | ±100°         |
| joint2_shoulder_pitch  | -1.25             | +1.35             | -71.6°/+77.3° |
| joint3_elbow_pitch     | -1.7453           | +1.7453           | ±100°         |
| joint4_wrist_pitch     | -1.70             | +1.70             | ±97.4°        |
| joint5_wrist_roll      | -1.7453           | +1.7453           | ±100°         |

- joint2 and joint4 have tighter limits due to mechanical constraints
- All others are clamped to the ±100° servo range

### 5.2 Joint Direction Matching

To ensure simulation and real robot move in the same direction:

1. Set all joints to 0 rad (home position) on both simulation and real hardware
2. For each joint, command a small positive angle (e.g., +0.3 rad)
3. Observe the real robot:
   - If it moves in the **same** direction as the simulation → `reverse_direction: false`
   - If it moves in the **opposite** direction → `reverse_direction: true`
4. Update `config/joint_calibration.yaml` accordingly

### 5.3 Zero Position Matching

1. Command all joints to 0 rad
2. The real robot should be in the same pose as the simulation's home position
3. If a joint is offset, measure the offset angle in degrees
4. Set `offset_deg` in `config/joint_calibration.yaml`

### 5.4 Servo PWM Calibration

Calibration values are in **raw PCA9685 ticks** (0–4095), not microseconds.
The tested defaults are: `min_ticks=70`, `mid_ticks=280`, `max_ticks=490`.
These match the proven ESP32 firmware values (`SERVO_MIN=70`, `SERVO_MID=280`, `SERVO_MAX=490`).

To fine-tune per-channel values in `config/servo_calibration.yaml`:

1. Set a joint to -100° → adjust `min_ticks` until the servo reaches its mechanical limit
2. Set a joint to 0° → adjust `mid_ticks` until the link is at its zero position
3. Set a joint to +100° → adjust `max_ticks` until the servo reaches its other mechanical limit

You can use `i2cset` to test tick values directly without running the full stack:
```bash
# Set channel 0 to mid position (280 ticks):  ON=0, OFF=280
# Register: LED0_ON_L=0x06, write ON_L=0, ON_H=0, OFF_L=0x18, OFF_H=0x01
i2cset -y 1 0x40 0x06 0x00 0x00 0x18 0x01 i
```

---

## 6. Troubleshooting

### PCA9685 not detected on I2C

```bash
# Check if I2C is enabled
ls /dev/i2c-*

# If /dev/i2c-1 doesn't exist:
sudo modprobe i2c-dev
# And check /boot/firmware/config.txt has dtparam=i2c_arm=on

# Scan bus
i2cdetect -y 1
```

### Permission denied on /dev/i2c-1

```bash
# Add user to i2c group
sudo usermod -aG i2c $USER
# Log out and back in

# Or set permissions directly (temporary)
sudo chmod 666 /dev/i2c-1
```

### Servos don't move

1. Check external servo power supply is connected and on
2. Verify PCA9685 is detected: `i2cdetect -y 1`
3. Check controller is active: `ros2 control list_controllers`
4. Check hardware interface logs: look for "PCA9685 initialised" in the console output

### Servo jitter

- Increase `pwm_frequency` slightly (e.g., 60 Hz) — some servos prefer higher frequencies
- Check power supply — insufficient current causes jitter
- Add a large capacitor (1000µF) across the servo power terminals

### Joint moves wrong direction

Set `reverse_direction: true` for that joint in `config/joint_calibration.yaml`

### Joint offset from expected position

Adjust `offset_deg` in `config/joint_calibration.yaml`
