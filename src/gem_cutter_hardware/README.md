# gem_cutter_hardware

ROS 2 hardware interface for the **5-DOF gem cutter manipulator**.
Controls servos through a **PCA9685 PWM driver** connected via **I2C** directly from a **Raspberry Pi 5** — no ESP32 or serial communication needed.

## Architecture

```
┌──────────────┐     ┌──────────────┐     ┌───────────┐     ┌─────────┐
│  MoveIt /    │     │ ros2_control │     │  PCA9685  │     │ Servos  │
│  Trajectory  │────▶│  Hardware    │────▶│   I2C     │────▶│ Ch 0-4  │
│  Controller  │     │  Interface   │     │  Driver   │     │         │
└──────────────┘     └──────────────┘     └───────────┘     └─────────┘
                         RPi 5              /dev/i2c-1
```

## Features

- **Direct I2C control** — no microcontroller intermediary
- **ros2_control SystemInterface** plugin (`gem_cutter_hardware/GemCutterHardware`)
- **5-DOF** — joints 1–5 on PCA9685 channels 0–4 (bottom to top)
- **Configurable servo calibration** — per-channel min/center/max pulse widths
- **Per-joint offset and direction** — for mechanical alignment
- **Command de-duplication** — skips redundant I2C writes for efficiency
- **Smooth position tracking** — exponential smoothing on reported state

## Joint → Channel Mapping

| Joint                  | PCA9685 Channel | Servo Range |
|------------------------|-----------------|-------------|
| joint1_base_yaw        | 0               | ±100°       |
| joint2_shoulder_pitch  | 1               | ±100°       |
| joint3_elbow_pitch     | 2               | ±100°       |
| joint4_wrist_pitch     | 3               | ±100°       |
| joint5_wrist_roll      | 4               | ±100°       |

## Configuration Files

| File                     | Purpose |
|--------------------------|---------|
| `config/joint_mapping.yaml`      | Maps ROS joint names → PCA9685 channels |
| `config/servo_calibration.yaml`  | Per-channel PWM calibration in raw PCA9685 ticks (min/mid/max) |
| `config/joint_calibration.yaml`  | Per-joint angular offset and direction reversal |

## Hardware Parameters (ros2_control xacro)

| Parameter                | Default  | Description |
|--------------------------|----------|-------------|
| `i2c_bus`                | `1`      | I2C bus number (`/dev/i2c-1`) |
| `i2c_address`            | `0x40`   | PCA9685 I2C address |
| `pwm_frequency`          | `50`     | PWM frequency in Hz (50 for servos) |
| `servo_calibration_file` | (path)   | Path to servo calibration YAML |
| `joint_mapping_file`     | (path)   | Path to joint mapping YAML |
| `joint_calibration_file` | (path)   | Path to joint calibration YAML |

## Launch Files

### Basic control (ros2_control + controllers)
```bash
ros2 launch gem_cutter_hardware robot_control.launch.py
```

### Full MoveIt integration
```bash
ros2 launch gem_cutter_hardware moveit_hardware.launch.py
```

### Override I2C parameters
```bash
ros2 launch gem_cutter_hardware robot_control.launch.py i2c_bus:=1 i2c_address:=0x40
```

## Angle Mapping

1. MoveIt sends joint commands in **radians**
2. Hardware interface converts to **degrees** (`deg = rad × 180/π`)
3. Per-joint calibration applied (offset + direction reversal)
4. Clamped to **±100°** (physical servo range)
5. Mapped to raw PCA9685 ticks using the servo calibration: `map(angle, -100, 100, min_ticks, max_ticks)`
6. Written directly to PCA9685 registers via I2C (ON=0, OFF=ticks)

## Prerequisites

- Raspberry Pi 5 with I2C enabled
- PCA9685 connected to I2C bus (SDA/SCL)
- `i2c-tools` and `libi2c-dev` system packages
- User in the `i2c` group (for `/dev/i2c-*` access)
