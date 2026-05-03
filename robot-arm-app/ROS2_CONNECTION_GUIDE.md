# Gem Cutting Manipulator - ROS 2 Connection Guide

## Overview
This guide connects your tablet app to your ROS 2 Jazzy system running Gazebo Harmony simulation through ROSbridge WebSocket.

---

## Prerequisites
- Ubuntu system with ROS 2 Jazzy installed
- Gazebo Harmony simulation running
- Tablet on the same network as Ubuntu machine
- Your 6DOF robot arm URDF/simulation configured in Gazebo

---

## Step 1: Install ROSbridge Server on Ubuntu

Open a terminal on your Ubuntu machine and run:

```bash
# Install rosbridge_server
sudo apt install ros-jazzy-rosbridge-server

# Source ROS 2 setup
source /opt/ros/jazzy/setup.bash
```

---

## Step 2: Launch ROS 2 Bridge Server

In a new Ubuntu terminal, run:

```bash
# Navigate to your ROS 2 workspace (if applicable)
cd ~/ros2_ws

# Source the workspace
source install/setup.bash

# Launch rosbridge_server
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```

You should see output like:
```
[INFO] Rosbridge WebSocket server started on port 9090
```

**Note:** ROSbridge listens on `ws://localhost:9090` by default

---

## Step 3: Get Your Ubuntu Machine's IP Address

On the Ubuntu terminal, run:

```bash
hostname -I
```

You'll see something like: `192.168.1.50 192.168.1.51`

Use the **first IP address** (usually starts with 192.168 or 10.0)

Example: `192.168.1.50`

---

## Step 4: Configure Connection in Your Tablet App

1. Open your Gem Cutting Manipulator app on your tablet
2. Go to the **Settings** tab (⚙️ icon)
3. Find **ROS WebSocket URL** field
4. Replace the default with:
   ```
   ws://192.168.1.50:9090
   ```
   (Replace `192.168.1.50` with YOUR Ubuntu IP from Step 3)

5. Toggle **Auto-Reconnect** to ON
6. Tap **Connect**

---

## Step 5: Verify Connection

- Look for the **Connection Status** badge at the top of Settings
- It should show **"Connected"** in blue
- The Status should change from "Disconnected" to "Connected"

---

## Step 6: Publish Your Robot State in Gazebo

In another Ubuntu terminal, ensure your robot is publishing joint states:

```bash
# If using ros2_control
ros2 service call /controller_manager/list_controllers

# Or launch your robot simulation
ros2 launch YOUR_ROBOT_PACKAGE YOUR_LAUNCH_FILE.launch.py
```

Your tablet app will automatically:
- Subscribe to `/joint_states` topics
- Display real-time 3D arm visualization
- Show hardware monitoring data
- Enable control of the manipulator

---

## Step 7: Test Communication

Once connected:

1. Go to **Dashboard** tab - you should see real-time joint angles
2. Go to **Control** tab - try moving sliders to send commands
3. Watch the 3D robot arm update in real-time
4. Go to **Simulation** tab - verify Gazebo sync
5. Go to **Hardware** tab - check servo and system status

---

## Troubleshooting

### Connection Fails
```bash
# Check if rosbridge is running
sudo netstat -tuln | grep 9090

# Restart rosbridge
# (Kill the terminal and relaunch with Step 2)
```

### Can't Find Ubuntu IP
```bash
# Use ifconfig to list all network interfaces
ifconfig

# Look for inet addr under eth0 or wlan0 (not 127.0.0.1)
```

### Wrong IP on Tablet
- Verify Ubuntu and tablet are on the **same WiFi network**
- Check if firewall is blocking port 9090:
  ```bash
  sudo ufw allow 9090/tcp
  ```

### Topics Not Showing Up
```bash
# List all available topics on Ubuntu
ros2 topic list

# Check if /joint_states is being published
ros2 topic echo /joint_states
```

---

## Advanced: Custom ROS Topics

If you need to subscribe to custom topics, edit `lib/ros-connection.ts` and add:

```typescript
// Add to the connection initialization
connection.subscribe({
  topic: '/your_custom_topic',
  type: 'sensor_msgs/msg/JointState', // or your message type
  throttle_rate: 50,
  queue_length: 1,
  callback: (message) => {
    // Handle your custom data
    console.log('[v0] Received data:', message);
  }
});
```

---

## Normal Workflow

Once everything is connected:

1. **Start Ubuntu Terminal 1:** Launch Gazebo with your robot
2. **Start Ubuntu Terminal 2:** Launch ROSbridge server
3. **Start Ubuntu Terminal 3:** Run any additional ROS nodes
4. **Open Tablet App:** Auto-connects to ROSbridge
5. **Use the App:** Real-time visualization and control

---

## Need Help?

If connection still fails:
- Check Ubuntu firewall: `sudo ufw status`
- Verify ports open: `netstat -tuln | grep LISTEN`
- Check ROS 2 logs: `sudo journalctl -u rosbridge -f`
- Ensure same network: Ping Ubuntu from tablet browser console
