# Gem Cutting System - Complete Guide

This guide provides comprehensive documentation for the automated gemstone cutting system integrated into the gem cutter manipulator.

## Table of Contents

1. [Overview](#overview)
2. [Supported Cut Types](#supported-cut-types)
3. [System Architecture](#system-architecture)
4. [Quick Start](#quick-start)
5. [Service Interface](#service-interface)
6. [Cut Parameters](#cut-parameters)
7. [Visualization](#visualization)
8. [Implementation Details](#implementation-details)
9. [Customization](#customization)
10. [Troubleshooting](#troubleshooting)
11. [Future Enhancements](#future-enhancements)

---

## Overview

The gem cutting system allows you to execute predefined gemstone cutting patterns using MoveIt motion planning. The system generates cutting trajectories based on gemstone cut parameters and executes them smoothly using Cartesian path planning.

### Key Features

- ✅ **Three Cut Types**: Round Brilliant, Pear, and Marquise cuts
- ✅ **Automated Execution**: Single service call to execute complete cutting trajectory
- ✅ **MoveIt Integration**: Uses MoveIt for collision-aware motion planning
- ✅ **Visualization**: RViz markers show planned toolpath before execution
- ✅ **Safety Features**: Safe approach and retreat motions included
- ✅ **Continuous Execution**: Smooth trajectory execution without stopping

### System Components

1. **Toolpath Generator** (`toolpath_generator.py`): Generates cutting trajectories from gem parameters
2. **Gem Cutter Executor** (`gem_cutter_executor.py`): ROS2 node that provides service and executes trajectories
3. **Service Interface** (`ExecuteCut.srv`): ROS2 service definition
4. **Launch Integration**: Automatically starts with `sim_with_moveit.launch.py`

---

## Supported Cut Types

### 1. Round Brilliant Cut

The classic round diamond cut with circular cross-section.

**Parameters:**
- Pavilion angle: 40.6°
- Crown angle: 34.5°
- Table %: 55% (average of 53-58%)
- Depth %: 60.5% (average of 59-62%)
- Facet count: 57
- L/W ratio: 1.00

**Shape**: Circular cutting pattern with facets approximated by multiple depth layers

### 2. Pear Cut

Teardrop-shaped cut with rounded end and pointed end.

**Parameters:**
- Pavilion angle: 40.2°
- Crown angle: 34.0°
- Table %: 58% (average of 53-63%)
- Depth %: 61% (average of 58-64%)
- Facet count: 57
- L/W ratio: 1.6 (average of 1.45-1.75)

**Shape**: Teardrop cutting pattern using parametric equations

### 3. Marquise Cut

Boat/eye-shaped cut with pointed ends.

**Parameters:**
- Pavilion angle: 40.0°
- Crown angle: 34.25° (average of 33.5-35.0°)
- Table %: 59% (average of 53-65%)
- Depth %: 60.5% (average of 58-63%)
- Facet count: 57
- L/W ratio: 2.0 (average of 1.80-2.20)

**Shape**: Elliptical cutting pattern with pointed ends

---

## System Architecture

```
┌─────────────────────────────────────────┐
│         RViz / User Interface           │
└──────────────┬──────────────────────────┘
               │ Service Call
               ▼
┌─────────────────────────────────────────┐
│      gem_cutter_executor Node           │
│  - Service: /execute_cut                │
│  - Publisher: /toolpath_marker          │
└──────────────┬──────────────────────────┘
               │
       ┌───────┴────────┐
       │                 │
       ▼                 ▼
┌──────────────┐  ┌──────────────┐
│ Toolpath     │  │ MoveIt       │
│ Generator    │  │ Integration  │
└──────────────┘  └──────────────┘
       │                 │
       │                 │
       ▼                 ▼
┌─────────────────────────────────────────┐
│         Robot Execution                  │
└─────────────────────────────────────────┘
```

### Component Details

#### Toolpath Generator (`toolpath_generator.py`)

**Purpose**: Generates cutting trajectories from gem parameters

**Key Features**:
- Generates waypoint sequences representing cutting trajectories
- Supports configurable gem dimensions (radius, height)
- Includes safe approach and retreat poses
- Uses gem cut parameters (pavilion angle, crown angle, table %, depth %, L/W ratio)

**Location**: `src/gem_cutter_moveit_config/scripts/toolpath_generator.py`

#### Gem Cutter Executor (`gem_cutter_executor.py`)

**Purpose**: ROS2 node that provides service and executes trajectories

**Key Features**:
- ROS2 service interface (`/execute_cut`)
- MoveIt integration for motion planning and execution
- Toolpath visualization via RViz markers
- Safe approach and retreat motions
- Fallback mechanisms for different MoveIt2 API versions

**Location**: `src/gem_cutter_moveit_config/scripts/gem_cutter_executor.py`

#### Service Interface (`ExecuteCut.srv`)

**Service Name**: `/execute_cut`

**Service Type**: `gem_cutter_moveit_config/srv/ExecuteCut`

**Request**:
```
string cut_type  # "round_brilliant", "pear", or "marquise"
```

**Response**:
```
bool success
string message
```

**Location**: `src/gem_cutter_moveit_config/srv/ExecuteCut.srv`

---

## Quick Start

### 1. Launch the System

```bash
# Source workspace
source install/setup.bash

# Launch simulator with gem cutting system
ros2 launch gem_cutter_gazebo sim_with_moveit.launch.py
```

This will start:
- MoveIt planning system
- RViz with MoveIt MotionPlanning plugin
- Scene spawner (adds cutting wheel to planning scene)
- Gem cutter executor node (provides `/execute_cut` service)

### 2. Execute a Cut

**Using Service Call:**
```bash
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'round_brilliant'}"
```

**Using Test Script:**
```bash
ros2 run gem_cutter_moveit_config test_cut.py round_brilliant
ros2 run gem_cutter_moveit_config test_cut.py pear
ros2 run gem_cutter_moveit_config test_cut.py marquise
```

### 3. View Visualization

The system automatically publishes toolpath visualization markers to `/toolpath_marker` topic. To view in RViz:

1. Add a **MarkerArray** display
2. Set the topic to `/toolpath_marker`
3. The toolpath will appear as:
   - Green line strip showing the cutting path
   - Red spheres marking waypoints (every 10th point)

---

## Service Interface

### Service Details

**Service Name**: `/execute_cut`

**Service Type**: `gem_cutter_moveit_config/srv/ExecuteCut`

**Request Fields**:
- `cut_type` (string): One of `"round_brilliant"`, `"pear"`, or `"marquise"`

**Response Fields**:
- `success` (bool): True if execution succeeded, False otherwise
- `message` (string): Status message describing the result

### Example: Execute Round Brilliant Cut

```bash
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'round_brilliant'}"
```

### Example: Execute Pear Cut

```bash
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'pear'}"
```

### Example: Execute Marquise Cut

```bash
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'marquise'}"
```

### Using Python Script

You can create a Python script to call the service:

```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from gem_cutter_moveit_config.srv import ExecuteCut

def execute_cut(cut_type):
    rclpy.init()
    node = Node('cut_client')
    client = node.create_client(ExecuteCut, '/execute_cut')
    
    if not client.wait_for_service(timeout_sec=5.0):
        node.get_logger().error('Service not available')
        return False
    
    request = ExecuteCut.Request()
    request.cut_type = cut_type
    
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future)
    
    response = future.result()
    node.get_logger().info(f"Success: {response.success}, Message: {response.message}")
    
    rclpy.shutdown()
    return response.success

if __name__ == '__main__':
    import sys
    cut_type = sys.argv[1] if len(sys.argv) > 1 else 'round_brilliant'
    execute_cut(cut_type)
```

---

## Cut Parameters

### Parameter Definitions

#### Pavilion Angle
The angle of the lower portion of the gem (below the girdle). Measured from horizontal.

#### Crown Angle
The angle of the upper portion of the gem (above the girdle). Measured from horizontal.

#### Table %
The percentage of the gem's width occupied by the flat top surface (table).

#### Depth %
The percentage of the gem's width occupied by its total height (from table to culet).

#### Facet Count
The number of facets (flat surfaces) on the gem. More facets = more sparkle but harder to cut.

#### L/W Ratio
Length-to-width ratio. Determines the shape:
- 1.0 = Round/square
- >1.0 = Elongated (pear, marquise, oval)

### Parameter Tables

#### Round Brilliant Cut
| Parameter | Value |
|-----------|-------|
| Pavilion angle | 40.6° |
| Crown angle | 34.5° |
| Table % | 55% (average of 53-58%) |
| Depth % | 60.5% (average of 59-62%) |
| Facet count | 57 |
| L/W ratio | 1.00 |

#### Pear Cut
| Parameter | Value |
|-----------|-------|
| Pavilion angle | 40.2° |
| Crown angle | 34.0° |
| Table % | 58% (average of 53-63%) |
| Depth % | 61% (average of 58-64%) |
| Facet count | 57 |
| L/W ratio | 1.6 (average of 1.45-1.75) |

#### Marquise Cut
| Parameter | Value |
|-----------|-------|
| Pavilion angle | 40.0° |
| Crown angle | 34.25° (average of 33.5-35.0°) |
| Table % | 59% (average of 53-65%) |
| Depth % | 60.5% (average of 58-63%) |
| Facet count | 57 |
| L/W ratio | 2.0 (average of 1.80-2.20) |

---

## Visualization

### Toolpath Markers

The system publishes toolpath visualization markers to `/toolpath_marker` topic as `MarkerArray`:

- **Green line strip**: Shows the complete cutting path
- **Red spheres**: Mark waypoints (every 10th point)

### Setting Up RViz Visualization

1. **Add MarkerArray Display**:
   - In RViz, click "Add" → "By display type" → "MarkerArray"

2. **Configure Topic**:
   - Set topic to `/toolpath_marker`
   - Set namespace to empty or `toolpath`

3. **View Toolpath**:
   - The toolpath will appear automatically when a cut is executed
   - Green line shows the complete path
   - Red spheres show waypoint locations

### Marker Details

**Line Strip Marker**:
- Namespace: `toolpath`
- ID: 0
- Type: `LINE_STRIP`
- Color: Green (RGB: 0.0, 1.0, 0.0)
- Width: 2mm

**Waypoint Spheres**:
- Namespace: `toolpath_waypoints`
- IDs: 0, 10, 20, 30, ...
- Type: `SPHERE`
- Color: Red (RGB: 1.0, 0.0, 0.0)
- Size: 3mm diameter

---

## Implementation Details

### Toolpath Generation Algorithm

#### Round Brilliant Cut

1. **Depth Layers**: Divides gem into 8 depth layers
2. **Pavilion (Lower Half)**: 
   - Angle increases as depth increases
   - Radius decreases from top to bottom
3. **Crown (Upper Half)**:
   - Angle decreases as height increases
   - Radius decreases from bottom to top
4. **Circular Pattern**: Each layer uses circular waypoints around gem center

#### Pear Cut

1. **Depth Layers**: Divides gem into 8 depth layers
2. **Shape Parameterization**: Uses parametric equations for teardrop shape
3. **Rounded End**: Wider, rounded top portion
4. **Pointed End**: Narrower, pointed bottom portion
5. **Elliptical Cross-Section**: Varies with depth

#### Marquise Cut

1. **Depth Layers**: Divides gem into 8 depth layers
2. **Elliptical Pattern**: Uses elliptical cross-section
3. **Pointed Ends**: Both ends are pointed
4. **Elongated Shape**: Length-to-width ratio ~2.0

### MoveIt Integration

The executor uses multiple approaches for MoveIt integration:

1. **Primary**: MoveGroup action client (`/move_action`)
2. **Fallback**: Cartesian path service (`/compute_cartesian_path`)
3. **Sequential**: Waypoint-by-waypoint planning if services unavailable

**Note**: The exact MoveIt2 API may vary by version. The implementation includes fallback mechanisms, but you may need to adjust based on your MoveIt2 installation.

### Execution Flow

1. **Service Call Received**: Executor receives cut type request
2. **Toolpath Generation**: Generator creates waypoint sequence
3. **Visualization**: Toolpath markers published to RViz
4. **Safe Approach**: Robot moves to safe position above gem
5. **Cutting Execution**: Robot executes cutting trajectory
6. **Safe Retreat**: Robot moves to safe position after cutting

### Gem Position

The toolpath generator assumes the gem is positioned at:
- **X**: 0.1 m (from `spawn_scene.py` cutting wheel location)
- **Y**: 0.11 m
- **Z**: 0.03 m (on top of cutting wheel)

This matches the cutting wheel position in the scene spawner.

---

## Customization

### Adjust Gem Dimensions

Edit `toolpath_generator.py`:

```python
self.toolpath_generator = ToolpathGenerator(
    gem_radius=0.01,  # Change gem radius (meters)
    gem_height=0.02   # Change gem height (meters)
)
```

### Adjust Gem Position

Edit `toolpath_generator.py`:

```python
self.gem_center_x = 0.1   # X position (meters)
self.gem_center_y = 0.11  # Y position (meters)
self.gem_center_z = 0.03  # Z position (meters)
```

### Adjust Number of Waypoints

Edit `gem_cutter_executor.py`:

```python
waypoints = self.toolpath_generator.generate_cut(cut_type, num_points=80)
# Change 80 to desired number of waypoints
```

### Add New Cut Types

1. **Add Parameters** to `GemCutParameters` class in `toolpath_generator.py`:
   ```python
   NEW_CUT = {
       'pavilion_angle': math.radians(40.0),
       'crown_angle': math.radians(34.0),
       'table_percent': 0.55,
       'depth_percent': 0.60,
       'facet_count': 57,
       'lw_ratio': 1.2
   }
   ```

2. **Implement Generation Method**:
   ```python
   def generate_new_cut(self, num_points: int = 100) -> List[Pose]:
       # Implementation here
       pass
   ```

3. **Add Case** to `generate_cut()` method:
   ```python
   elif cut_type == "new_cut":
       return self.generate_new_cut(num_points)
   ```

4. **Rebuild**:
   ```bash
   colcon build --packages-select gem_cutter_moveit_config
   source install/setup.bash
   ```

### Modify Cut Parameters

Edit `toolpath_generator.py` to adjust parameters for existing cuts:

```python
ROUND_BRILLIANT = {
    'pavilion_angle': math.radians(40.6),  # Change angle
    'crown_angle': math.radians(34.5),     # Change angle
    'table_percent': 0.55,                  # Change percentage
    # ... etc
}
```

---

## Troubleshooting

### Service Not Found

**Symptoms**: Service `/execute_cut` not available

**Solutions**:
1. Check that the executor node is running:
   ```bash
   ros2 node list | grep gem_cutter_executor
   ```

2. Check service availability:
   ```bash
   ros2 service list | grep execute_cut
   ```

3. Check node logs:
   ```bash
   ros2 topic echo /rosout | grep gem_cutter_executor
   ```

4. Ensure launch file started executor:
   - Check `sim_with_moveit.launch.py` includes `gem_cutter_executor` node
   - Wait 6 seconds after launch for executor to start

### Planning Fails

**Symptoms**: Cut execution fails with planning errors

**Solutions**:
1. Ensure the robot is in a valid starting configuration
2. Check that the gem position matches the expected location (0.1, 0.11, 0.03)
3. Verify MoveIt planning scene is properly initialized
4. Check RViz for collision objects that might block the path
5. Increase planning time in executor code

### Trajectory Execution Issues

**Symptoms**: Planning succeeds but execution fails

**Solutions**:
1. Verify controllers are running:
   ```bash
   ros2 control list_controllers
   ```

2. Check joint state publisher is active
3. Ensure robot is not in a collision state
4. Check MoveIt execution logs

### Visualization Not Appearing

**Symptoms**: Toolpath markers not visible in RViz

**Solutions**:
1. Verify MarkerArray display is added:
   - Add → By display type → MarkerArray
2. Check topic is set to `/toolpath_marker`
3. Verify markers are being published:
   ```bash
   ros2 topic echo /toolpath_marker
   ```
4. Check RViz fixed frame matches marker frame (`world`)

### MoveIt API Compatibility Issues

**Symptoms**: Errors related to MoveIt API calls

**Solutions**:
1. Check MoveIt2 version:
   ```bash
   ros2 pkg list | grep moveit
   ```
2. Adjust executor code based on your MoveIt2 version
3. Check MoveIt2 documentation for API changes
4. Use fallback mechanisms already in code

---

## Future Enhancements

### Planned Features

1. **Interactive Markers**: Add RViz interactive markers for cut selection
2. **Real Facet Geometry**: Implement actual facet edge generation using polar geometry
3. **Gem Frame TF**: Use dynamic TF frame for gem position
4. **Progress Feedback**: Add action server for progress feedback during execution
5. **Parameter Tuning**: Make cut parameters configurable via ROS2 parameters
6. **More Cut Types**: Add oval, princess, emerald cuts
7. **Custom Trajectories**: Allow user-defined cutting paths
8. **Speed Control**: Configurable cutting speed
9. **Multi-Pass Cutting**: Support for rough and finish passes
10. **Collision Avoidance**: Enhanced collision checking for complex scenes

### Known Limitations

1. **MoveIt API Compatibility**: The MoveIt integration uses multiple fallback approaches. You may need to adjust based on your MoveIt2 version.

2. **Cartesian Path Planning**: Full Cartesian path planning requires MoveIt services. If unavailable, the system falls back to sequential waypoint planning.

3. **Gem Frame**: Currently uses "world" frame. Could be extended to use a "gem_frame" TF frame for more flexibility.

4. **Facet Geometry**: Current implementation approximates facets with depth layers. More realistic facet geometry could be added as a bonus feature.

---

## Files Reference

### Created Files

- `src/gem_cutter_moveit_config/scripts/toolpath_generator.py` - Toolpath generation module
- `src/gem_cutter_moveit_config/scripts/gem_cutter_executor.py` - Executor node
- `src/gem_cutter_moveit_config/scripts/test_cut.py` - Test script
- `src/gem_cutter_moveit_config/srv/ExecuteCut.srv` - Service interface

### Modified Files

- `src/gem_cutter_moveit_config/CMakeLists.txt` - Build configuration
- `src/gem_cutter_moveit_config/package.xml` - Package dependencies
- `src/gem_cutter_gazebo/launch/sim_with_moveit.launch.py` - Launch integration

---

## Building

After making changes, rebuild the package:

```bash
cd /path/to/gem_cutter_manipulator
colcon build --packages-select gem_cutter_moveit_config
source install/setup.bash
```

---

## See Also

- **[README.md](README.md)** - Main documentation
- **[QUICK_START.md](QUICK_START.md)** - Quick start guide
- **[HARDWARE_SETUP.md](HARDWARE_SETUP.md)** - Hardware setup guide



