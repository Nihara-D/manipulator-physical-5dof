# Executing Gem Cuts in RViz Simulation

Step-by-step guide to execute gem cutting operations in the RViz simulation.

## Prerequisites

1. **Workspace built and sourced:**
   ```bash
   cd ~/development/ros/gem_cutter_manipulator
   source install/setup.bash
   ```

2. **Service interface built:**
   ```bash
   colcon build --packages-select gem_cutter_moveit_config
   source install/setup.bash
   ```

## Step-by-Step Instructions

### Step 1: Launch the Simulation

Open a terminal and launch the simulator with MoveIt and gem cutting system:

```bash
cd ~/development/ros/gem_cutter_manipulator
source install/setup.bash
ros2 launch gem_cutter_gazebo sim_with_moveit.launch.py
```

**What this launches:**
- MoveIt planning system
- RViz with MoveIt MotionPlanning plugin
- Scene spawner (adds cutting wheel to planning scene)
- Gem cutter executor node (provides `/execute_cut` service)

**Wait for:**
- RViz window to open
- MoveIt to initialize (check terminal for "MoveGroup action server ready")
- Scene objects to appear (ground plane, cutting wheel)
- Executor node to start (check for "Gem Cutter Executor node started" in logs)

### Step 2: Set Up RViz Visualization (Optional but Recommended)

To see the toolpath visualization:

1. **In RViz, click "Add" button** (bottom left)
2. **Select "By display type"**
3. **Choose "MarkerArray"**
4. **Click "OK"**
5. **Configure the MarkerArray:**
   - **Topic**: `/toolpath_marker`
   - **Namespace**: Leave empty or set to `toolpath`
   - **Queue Size**: 10 (default)

Now you'll see:
- **Green line strip**: The complete cutting path
- **Red spheres**: Waypoint markers (every 10th point)

### Step 3: Execute a Cut

Open a **new terminal** and execute one of the following:

#### Option A: Using Service Call (Recommended)

**Round Brilliant Cut:**
```bash
source install/setup.bash
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'round_brilliant'}"
```

**Pear Cut:**
```bash
source install/setup.bash
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'pear'}"
```

**Marquise Cut:**
```bash
source install/setup.bash
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'marquise'}"
```

#### Option B: Using Test Script

```bash
source install/setup.bash

# Round Brilliant Cut
ros2 run gem_cutter_moveit_config test_cut.py round_brilliant

# Pear Cut
ros2 run gem_cutter_moveit_config test_cut.py pear

# Marquise Cut
ros2 run gem_cutter_moveit_config test_cutter_moveit_config test_cut.py marquise
```

### Step 4: Observe the Execution

**In RViz, you should see:**

1. **Toolpath Visualization** (if MarkerArray is added):
   - Green line showing the planned cutting path
   - Red spheres marking waypoints

2. **Robot Motion**:
   - Robot moves to safe start position above the gem
   - Robot executes the cutting trajectory
   - Robot moves to safe retreat position after cutting

3. **Terminal Output**:
   - Service call response showing success/failure
   - Executor node logs showing progress

## What Happens During Execution

1. **Service Call Received**: Executor receives cut type request
2. **Toolpath Generation**: Generator creates waypoint sequence (~80 waypoints)
3. **Visualization**: Toolpath markers published to `/toolpath_marker` topic
4. **Safe Approach**: Robot moves to safe position above gem (0.15, 0.11, 0.08)
5. **Cutting Execution**: Robot executes cutting trajectory using MoveIt planning
6. **Safe Retreat**: Robot moves back to safe position after cutting

## Troubleshooting

### Service Not Found

**Error**: `Service '/execute_cut' not found`

**Solutions:**
1. Check executor node is running:
   ```bash
   ros2 node list | grep gem_cutter_executor
   ```

2. Check service availability:
   ```bash
   ros2 service list | grep execute_cut
   ```

3. Wait longer: Executor starts 6 seconds after launch. Wait ~10 seconds total.

4. Check logs in launch terminal for errors.

### Planning Fails

**Error**: `Planning failed` or `No solution found`

**Solutions:**
1. Ensure robot is in a valid starting configuration
2. Check gem position matches expected location (0.1, 0.11, 0.03)
3. Try moving robot to home pose first:
   - In RViz Motion Planning plugin
   - Select "home" from named states
   - Click "Plan and Execute"
   - Then try cutting again

### Visualization Not Appearing

**Issue**: No green line or red spheres in RViz

**Solutions:**
1. Verify MarkerArray display is added
2. Check topic is set to `/toolpath_marker`
3. Verify markers are published:
   ```bash
   ros2 topic echo /toolpath_marker
   ```
4. Check RViz fixed frame is set to `world`

### Robot Doesn't Move

**Issue**: Service call succeeds but robot doesn't move

**Solutions:**
1. Check controllers are active:
   ```bash
   ros2 control list_controllers
   ```
   Should show `gem_cutter_controller` as active

2. Check joint states are publishing:
   ```bash
   ros2 topic echo /joint_states
   ```

3. Check MoveIt execution logs in terminal

## Example Session

**Terminal 1 (Launch):**
```bash
cd ~/development/ros/gem_cutter_manipulator
source install/setup.bash
ros2 launch gem_cutter_gazebo sim_with_moveit.launch.py
```

**Terminal 2 (Execute Cut):**
```bash
cd ~/development/ros/gem_cutter_manipulator
source install/setup.bash

# Wait for launch to complete, then:
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'round_brilliant'}"
```

**Expected Output:**
```
requester: making request: gem_cutter_moveit_config.srv.ExecuteCut_Request(cut_type='round_brilliant')

response:
gem_cutter_moveit_config.srv.ExecuteCut_Response(success=True, message='Cut execution succeeded')
```

## Advanced Usage

### Check Service Details

```bash
# Get service type
ros2 service type /execute_cut

# Get service interface
ros2 interface show gem_cutter_moveit_config/srv/ExecuteCut

# Monitor service calls
ros2 service echo /execute_cut
```

### Monitor Toolpath Topic

```bash
# View toolpath markers
ros2 topic echo /toolpath_marker

# Check topic info
ros2 topic info /toolpath_marker
```

### Check Executor Node Status

```bash
# List nodes
ros2 node list | grep gem_cutter_executor

# Get node info
ros2 node info /gem_cutter_executor

# Check node logs
ros2 topic echo /rosout | grep gem_cutter_executor
```

## Cut Type Reference

| Cut Type | Service Value | Description |
|----------|---------------|-------------|
| Round Brilliant | `'round_brilliant'` | Classic round diamond cut |
| Pear | `'pear'` | Teardrop-shaped cut |
| Marquise | `'marquise'` | Boat/eye-shaped cut |

## See Also

- **[GEM_CUTTING.md](GEM_CUTTING.md)** - Complete gem cutting system documentation
- **[QUICK_START.md](QUICK_START.md)** - Quick start guide
- **[TROUBLESHOOTING.md](TROUBLESHOOTING.md)** - Troubleshooting guide



