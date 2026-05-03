# Quick Start Guide

## Simulation (No Hardware Required)

### 1. Build Workspace
```bash
cd ~/development/ros/gem_cutter_manipulator
colcon build --symlink-install
source install/setup.bash
```

### 2. Launch MoveIt Demo
```bash
ros2 launch gem_cutter_moveit_config demo.launch.py
```

**What you get:**
- MoveIt motion planning
- RViz visualization
- Mock/simulated hardware
- Interactive motion planning

### 3. Launch Gazebo Simulation
```bash
ros2 launch gem_cutter_gazebo sim_with_moveit.launch.py
```

**What you get:**
- Gazebo physics simulation
- MoveIt integration
- Realistic motion dynamics

---

## Hardware (Real Robot)

### Prerequisites

1. **ESP32 Firmware Uploaded**
   - Location: `DoF-5_ros_arm/src/main.cpp`
   - Upload using PlatformIO or Arduino IDE
   - See [DoF-5_ros_arm/README.md](DoF-5_ros_arm/README.md)

2. **Hardware Connected**
   - ESP32 connected via USB-to-Serial
   - Servos connected to PCA9685
   - Power supply connected

3. **Serial Port Permissions**
   ```bash
   sudo usermod -a -G dialout $USER
   # Log out and back in
   ```

### Quick Start

1. **Build Workspace**
   ```bash
   cd ~/development/ros/gem_cutter_manipulator
   colcon build --symlink-install
   source install/setup.bash
   ```

2. **Identify Serial Port**
   ```bash
   ls /dev/ttyUSB* /dev/ttyACM*
   ```

3. **Launch Hardware Control**
   ```bash
   ros2 launch gem_cutter_hardware moveit_hardware.launch.py serial_port:=/dev/ttyUSB0
   ```

4. **Calibrate Joints** (if needed)
   - Edit `src/gem_cutter_hardware/config/joint_calibration.yaml`
   - Set `reverse_direction: true` for joints moving opposite to RViz
   - Adjust `servo_offset` if poses don't match
   - Rebuild and restart

### Verify It's Working

**Check logs for:**
- `✓ ACK #X: Command 'set' acknowledged` - ESP32 responding
- `Outputs enabled - servos ready to move` - Servos enabled
- `Hardware activated` - Hardware interface ready

**In RViz:**
- Plan motions using Motion Planning plugin
- Execute trajectories
- Physical robot should move in sync with RViz

---

## Troubleshooting

### Simulation Issues
- **MoveIt can't find robot**: `source install/setup.bash`
- **Planning fails**: Check target pose is reachable
- **Controllers not found**: Check `ros2 control list_controllers`

### Hardware Issues
- **No ACKs from ESP32**: Upload updated firmware
- **Serial buffer overflow**: Upload updated firmware (sends ACK only)
- **Robot moves opposite**: Edit `joint_calibration.yaml`, set `reverse_direction: true`
- **Unsmooth motion**: Upload updated firmware, check rate limiting

See [TROUBLESHOOTING.md](TROUBLESHOOTING.md) for detailed solutions.

---

## Next Steps

- **[README.md](README.md)** - Complete documentation
- **[ANGLE_CALIBRATION_GUIDE.md](ANGLE_CALIBRATION_GUIDE.md)** - Joint calibration
- **[TROUBLESHOOTING.md](TROUBLESHOOTING.md)** - Hardware troubleshooting


