# Troubleshooting Guide

Comprehensive troubleshooting guide for the gem cutter manipulator system.

## Table of Contents

1. [Simulation Issues](#simulation-issues)
2. [Hardware Issues](#hardware-issues)
3. [Gem Cutting Issues](#gem-cutting-issues)
4. [MoveIt Issues](#moveit-issues)
5. [General Issues](#general-issues)

---

## Simulation Issues

### MoveIt Can't Find Robot Description

**Symptoms:**
- Error: "Robot model not found"
- Planning fails immediately
- RViz shows no robot model

**Solutions:**

1. **Source workspace:**
   ```bash
   source install/setup.bash
   ```

2. **Verify robot description is available:**
   ```bash
   ros2 param get /robot_state_publisher robot_description
   ```
   Should output URDF content.

3. **Check robot_state_publisher is running:**
   ```bash
   ros2 node list | grep robot_state_publisher
   ```

4. **Rebuild workspace:**
   ```bash
   colcon build --symlink-install
   source install/setup.bash
   ```

### Planning Fails

**Symptoms:**
- Planning always fails
- "No solution found" errors
- Planning times out

**Possible Causes:**
1. Target pose unreachable
2. Collision with environment
3. Self-collision
4. IK solver timeout too short
5. Target pose outside workspace

**Solutions:**

1. **Check target pose is within workspace:**
   - Workspace reach: ~0.25-0.30 meters from base
   - Check pose in RViz

2. **Increase IK solver timeout:**
   - Edit `src/gem_cutter_moveit_config/config/kinematics.yaml`
   - Increase `kinematics_solver_timeout`:
     ```yaml
     kinematics_solver_timeout: 0.01  # Increase from 0.005
     ```

3. **Increase planning time in RViz:**
   - Motion Planning plugin → Planning tab
   - Increase "Planning Time" slider

4. **Check collision objects:**
   - Verify scene objects aren't blocking path
   - Check for self-collisions

5. **Try different planner:**
   - Motion Planning plugin → Planning tab
   - Try different OMPL planner (RRTConnect, RRT, etc.)

### Controllers Not Found

**Symptoms:**
- Error: "Controller not found"
- Trajectory execution fails
- No controllers listed

**Solutions:**

1. **Check controllers are loaded:**
   ```bash
   ros2 control list_controllers
   ```
   Should show:
   - `joint_state_broadcaster` (active)
   - `gem_cutter_controller` (active)

2. **Spawn controllers manually:**
   ```bash
   ros2 launch gem_cutter_moveit_config spawn_controllers.launch.py
   ```

3. **Check controller manager is running:**
   ```bash
   ros2 node list | grep controller_manager
   ```

4. **Rebuild workspace:**
   ```bash
   colcon build --symlink-install
   source install/setup.bash
   ```

### Gazebo Robot Doesn't Move

**Symptoms:**
- Robot model appears in Gazebo
- Joints don't move when commanded
- No motion execution

**Solutions:**

1. **Check ros2_control is configured:**
   - Verify `ros2_controllers.yaml` exists
   - Check controller manager is running

2. **Check controller manager:**
   ```bash
   ros2 control list_controllers
   ```

3. **Verify joint state publisher:**
   ```bash
   ros2 topic echo /joint_states
   ```
   Should show joint states updating

4. **Check Gazebo plugins:**
   - Verify `ros_gz_sim` bridge is running
   - Check clock bridge is active

---

## Hardware Issues

### ESP32 Not Responding (No ACKs)

**Symptoms:**
- Commands sent but no ACK messages
- Serial buffer overflow warnings
- Robot doesn't move
- "No ACKs received" warnings

**Solutions:**

1. **Upload updated firmware:**
   ```bash
   cd DoF-5_ros_arm
   pio run -t upload  # or use Arduino IDE
   ```
   Critical: Firmware must be updated to handle rapid commands

2. **Check serial connection:**
   ```bash
   ls -l /dev/ttyUSB*
   # Verify port exists and permissions
   ```

3. **Test ESP32 directly:**
   ```bash
   echo '{"cmd":"status"}' > /dev/ttyUSB0
   # Should receive JSON response
   ```

4. **Check serial port permissions:**
   ```bash
   sudo usermod -a -G dialout $USER
   # Log out and back in
   ```

5. **Check USB cable:**
   - Try different USB-to-Serial cable
   - Verify cable is data-capable (not power-only)

6. **Check ESP32 power:**
   - Ensure ESP32 is powered
   - Check power LED is on

7. **Verify baud rate:**
   - Must be 115200 on both sides
   - Check launch file: `baud_rate:=115200`

### Robot Moves Opposite to RViz

**Symptoms:**
- Physical robot moves opposite direction to RViz
- Joints move backwards

**Solutions:**

1. **Edit calibration file:**
   ```bash
   nano src/gem_cutter_hardware/config/joint_calibration.yaml
   ```

2. **Set reverse_direction for affected joints:**
   ```yaml
   joint2_shoulder_pitch:
     servo_offset: 90.0
     reverse_direction: true  # Set to true
   ```

3. **Rebuild and restart:**
   ```bash
   colcon build --packages-select gem_cutter_hardware
   source install/setup.bash
   ros2 launch gem_cutter_hardware moveit_hardware.launch.py serial_port:=/dev/ttyUSB0
   ```

**See [HARDWARE_SETUP.md](HARDWARE_SETUP.md) for detailed calibration.**

### Robot Doesn't Reach Same Pose as RViz

**Symptoms:**
- Robot moves but doesn't match RViz pose
- Offset between RViz and physical robot
- Joints at wrong angles

**Solutions:**

1. **Check servo_offset:**
   ```bash
   nano src/gem_cutter_hardware/config/joint_calibration.yaml
   ```

2. **Determine ESP32 center angle:**
   - Move joint to 0° in RViz
   - Check ESP32 servo angle
   - If ESP32 servo is at 90°: keep `servo_offset: 90.0`
   - If ESP32 servo is at 0°: set `servo_offset: 0.0`

3. **Fine-tune offset:**
   ```yaml
   joint1_base_yaw:
     servo_offset: 90.0  # Adjust ±5° as needed
     reverse_direction: false
   ```

4. **Test with multiple poses:**
   - Test home, pose1, pose2
   - Adjust offset until poses match

5. **Rebuild and restart**

### Unsmooth Trajectories / Large Steps

**Symptoms:**
- Robot moves in large steps
- Jerky motion
- Not smooth trajectories

**Solutions:**

1. **Upload updated ESP32 firmware:**
   - Critical for smooth motion
   - Firmware handles rapid commands better

2. **Check rate limiting:**
   - Commands should be rate-limited to ~50Hz
   - Check logs for rate limiting messages

3. **Reduce planning velocity:**
   - Edit `src/gem_cutter_moveit_config/config/joint_limits_hardware.yaml`
   ```yaml
   default_velocity_scaling_factor: 0.3  # Reduce from 0.5
   ```

4. **Check serial communication:**
   - Verify no buffer overflow warnings
   - Check serial cable quality

5. **Rebuild hardware package:**
   ```bash
   colcon build --packages-select gem_cutter_hardware
   source install/setup.bash
   ```

### Serial Buffer Overflow

**Symptoms:**
- Frequent "Serial buffer overflow" warnings
- ESP32 sending too much data
- Communication errors

**Solutions:**

1. **Upload updated ESP32 firmware:**
   - Firmware now sends ACK only (not status) after commands
   - Reduces serial traffic

2. **Check ESP32 isn't stuck:**
   - Verify ESP32 isn't in a loop sending status
   - Check firmware code

3. **Verify serial cable quality:**
   - Use quality USB-to-Serial cable
   - Check cable isn't damaged

4. **Check baud rate matches:**
   - Must be 115200 on both sides
   - Verify launch file: `baud_rate:=115200`

5. **Reduce status request frequency:**
   - Already optimized in code
   - Status requests every 1 second

### Joints Not Moving

**Symptoms:**
- Some joints don't move
- Only some servos respond
- Partial motion

**Solutions:**

1. **Verify joint mapping:**
   ```bash
   cat src/gem_cutter_hardware/config/joint_mapping.yaml
   ```
   Check ROS joints map to correct servo IDs

2. **Check servo connections:**
   - Verify servos connected to PCA9685
   - Check servo power connections
   - Verify servo signal wires

3. **Ensure outputs are enabled:**
   - Check logs for "Outputs enabled"
   - Verify ESP32 sends enable command

4. **Check power supply:**
   - Verify power supply current capacity (~2A minimum)
   - Check power connections to PCA9685

5. **Test servos individually:**
   - Use ESP32 test commands
   - Verify each servo works

### Calibration Not Applied

**Symptoms:**
- Changes to `joint_calibration.yaml` not taking effect
- Calibration ignored

**Solutions:**

1. **Rebuild hardware package:**
   ```bash
   colcon build --packages-select gem_cutter_hardware
   source install/setup.bash
   ```

2. **Restart launch file completely:**
   - Stop current launch
   - Start fresh launch

3. **Check YAML syntax:**
   - Verify valid YAML format
   - Check indentation (2 spaces)

4. **Verify file path:**
   - Check calibration file is being loaded
   - Check logs for calibration loading messages

---

## Gem Cutting Issues

### Service Not Found

**Symptoms:**
- Service `/execute_cut` not available
- "Service not found" error

**Solutions:**

1. **Check executor node is running:**
   ```bash
   ros2 node list | grep gem_cutter_executor
   ```

2. **Check service availability:**
   ```bash
   ros2 service list | grep execute_cut
   ```

3. **Check node logs:**
   ```bash
   ros2 topic echo /rosout | grep gem_cutter_executor
   ```

4. **Ensure launch file started executor:**
   - Check `sim_with_moveit.launch.py` includes executor
   - Wait 6 seconds after launch for executor to start

5. **Rebuild package:**
   ```bash
   colcon build --packages-select gem_cutter_moveit_config
   source install/setup.bash
   ```

### Planning Fails for Cutting

**Symptoms:**
- Cut execution fails with planning errors
- "No solution found" for cutting trajectory

**Solutions:**

1. **Ensure robot is in valid starting configuration:**
   - Move to home pose before cutting
   - Check starting pose is reachable

2. **Check gem position:**
   - Verify gem position matches expected (0.1, 0.11, 0.03)
   - Check scene spawner added gem correctly

3. **Verify MoveIt planning scene:**
   - Check planning scene is initialized
   - Verify collision objects are loaded

4. **Check for collisions:**
   - Verify no collision objects block path
   - Check for self-collisions

5. **Increase planning time:**
   - Edit executor code to increase planning time
   - Or reduce number of waypoints

### Visualization Not Appearing

**Symptoms:**
- Toolpath markers not visible in RViz
- No green line or red spheres

**Solutions:**

1. **Add MarkerArray display:**
   - RViz → Add → By display type → MarkerArray

2. **Configure topic:**
   - Set topic to `/toolpath_marker`
   - Set namespace to empty or `toolpath`

3. **Verify markers are published:**
   ```bash
   ros2 topic echo /toolpath_marker
   ```
   Should show MarkerArray messages

4. **Check RViz fixed frame:**
   - Set fixed frame to `world`
   - Markers use `world` frame

5. **Check marker visibility:**
   - Verify markers aren't hidden
   - Check marker scale isn't too small

---

## MoveIt Issues

### IK Solver Fails

**Symptoms:**
- Inverse kinematics fails
- "No IK solution found"
- Planning fails immediately

**Solutions:**

1. **Increase IK solver timeout:**
   - Edit `src/gem_cutter_moveit_config/config/kinematics.yaml`
   ```yaml
   kinematics_solver_timeout: 0.01  # Increase from 0.005
   ```

2. **Increase IK solver resolution:**
   ```yaml
   kinematics_solver_search_resolution: 0.01  # Increase from 0.005
   ```

3. **Check target pose is reachable:**
   - Verify pose is within workspace
   - Check joint limits aren't exceeded

4. **Try different seed state:**
   - Use different starting configuration
   - Try named poses (home, pose1, pose2)

### Collision Checking Issues

**Symptoms:**
- False collision detections
- Planning fails due to collisions
- Collisions detected incorrectly

**Solutions:**

1. **Check disabled collisions:**
   - Edit `src/gem_cutter_moveit_config/config/gem_cutter_arm.srdf`
   - Verify disabled collisions are correct

2. **Check collision objects:**
   - Verify scene objects are correct
   - Check collision geometries aren't too large

3. **Adjust collision checking:**
   - Motion Planning plugin → Planning tab
   - Adjust collision checking settings

---

## General Issues

### Workspace Not Sourced

**Symptoms:**
- Commands not found
- Packages not available
- Launch files fail

**Solutions:**

1. **Source workspace:**
   ```bash
   source install/setup.bash
   ```

2. **Add to .bashrc (optional):**
   ```bash
   echo "source ~/development/ros/gem_cutter_manipulator/install/setup.bash" >> ~/.bashrc
   ```

### Build Errors

**Symptoms:**
- Build fails
- Compilation errors
- Package not found

**Solutions:**

1. **Check dependencies:**
   ```bash
   rosdep install --from-paths src --ignore-src -r -y
   ```

2. **Clean build:**
   ```bash
   rm -rf build install log
   colcon build --symlink-install
   ```

3. **Check ROS2 version:**
   ```bash
   echo $ROS_DISTRO
   # Should be: jazzy
   ```

### Permission Denied

**Symptoms:**
- Permission denied errors
- Cannot access files
- Cannot execute scripts

**Solutions:**

1. **Check file permissions:**
   ```bash
   chmod +x scripts/*.py
   ```

2. **Check serial port permissions:**
   ```bash
   sudo usermod -a -G dialout $USER
   ```

3. **Check directory permissions:**
   ```bash
   ls -la
   # Verify read/write permissions
   ```

---

## Getting Help

### Check Logs

```bash
# ROS2 logs
ros2 topic echo /rosout

# Node-specific logs
ros2 node info /gem_cutter_executor

# Service logs
ros2 service info /execute_cut
```

### Debug Mode

```bash
# Launch with debug output
ros2 launch gem_cutter_moveit_config demo.launch.py --ros-args --log-level debug
```

### Useful Commands

```bash
# List all nodes
ros2 node list

# List all topics
ros2 topic list

# List all services
ros2 service list

# Check parameter values
ros2 param list
ros2 param get /node_name parameter_name

# Monitor topic
ros2 topic echo /topic_name

# Check node info
ros2 node info /node_name
```

---

## See Also

- **[README.md](README.md)** - Main documentation
- **[QUICK_START.md](QUICK_START.md)** - Quick start guide
- **[HARDWARE_SETUP.md](HARDWARE_SETUP.md)** - Hardware setup guide
- **[GEM_CUTTING.md](GEM_CUTTING.md)** - Gem cutting guide



