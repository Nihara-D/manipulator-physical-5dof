# Gem Cutting System — Complete Guide

This guide provides comprehensive documentation for the automated gemstone cutting system integrated into the gem cutter manipulator, including the theoretical foundations used for toolpath generation.

## Table of Contents

1. [Overview](#overview)
2. [Theoretical Approach](#theoretical-approach)
3. [Supported Cut Types](#supported-cut-types)
4. [System Architecture](#system-architecture)
5. [Quick Start](#quick-start)
6. [Service Interface](#service-interface)
7. [Cut Parameters](#cut-parameters)
8. [Visualization](#visualization)
9. [Implementation Details](#implementation-details)
10. [Customization](#customization)
11. [Troubleshooting](#troubleshooting)
12. [Future Enhancements](#future-enhancements)

---

## Overview

The gem cutting system executes **complete gemstone cuts** by processing every individual facet of the gem.  A single service call triggers the full faceting sequence: the robot iterates through all 56–57 facets, pressing the gem against the fixed lap at the correct angle for each one, running continuously for many minutes before returning to the home position.

### Key Features

- ✅ **Full Facet-by-Facet Cutting**: Every facet is individually approached, ground, and retracted — not just one sweep
- ✅ **Three Cut Types**: Round Brilliant (57 facets), Pear (56 facets), and Marquise (57 facets)
- ✅ **Real Faceting Theory**: Mast angle + index rotation mapped to robot joint space
- ✅ **Long-Running Execution**: The service runs for many minutes processing all facets sequentially
- ✅ **MoveIt Integration**: Uses MoveIt for collision-aware Cartesian and point-to-point planning
- ✅ **Tier-Coloured Visualization**: RViz markers show pavilion (blue), crown (green), and table (yellow) paths
- ✅ **Robust Fallbacks**: Sequential waypoint execution if Cartesian planning fails

### System Components

1. **Toolpath Generator** (`toolpath_generator.py`): Converts facet definitions into ee_tool Cartesian poses
2. **Gem Cutter Executor** (`gem_cutter_executor.py`): ROS 2 node that provides the `/execute_cut` service and orchestrates motion
3. **Service Interface** (`ExecuteCut.srv`): Request/response definition
4. **Launch Integration**: Automatically starts with `sim_with_moveit.launch.py`

---

## Theoretical Approach

### How Real Gemstone Faceting Works

In traditional gemstone faceting the gem is mounted on a **dop** (a metal holder) which is attached to a **quill** on a **faceting mast**.  The quill can be rotated and locked at precise angles using an **index gear**.  Below the mast sits a **lap** — a flat, horizontal, spinning abrasive disc.

Two parameters fully determine which facet is being ground:

| Parameter | What it controls | Range |
|-----------|-----------------|-------|
| **Mast angle** | Tilt of the gem axis relative to vertical.  Sets the angle between the facet surface and the gem's equator (girdle). | 0° (table — flat on lap) to 90° (girdle — edge on lap) |
| **Index position** | Rotation of the gem around its own axis.  Selects *which* facet location around the circumference is being cut. | 0° – 360° (typically 96-tooth or 64-tooth gear) |

For each facet the faceter:
1. Sets the mast angle on the protractor.
2. Locks the index gear at the required position.
3. Lowers the gem onto the spinning lap.
4. Sweeps the gem laterally across the lap surface to grind the facet flat.
5. Lifts the gem off the lap.
6. Rotates the index gear to the next position.
7. Repeats until all facets are complete.

### Mapping to the Robot

Our 6-DOF manipulator reproduces this process with the gem fixed to the end effector (`ee_tool`) and a stationary cylinder representing the lap.

#### Coordinate System

| Axis | Direction | Robot meaning |
|------|-----------|---------------|
| World X | Lateral | Sweep direction during grinding |
| World Y | Approach | Base at Y=0 → lap at Y=−0.15 m |
| World Z | Vertical | Up (+Z) |

#### Facet Parameters → ee_tool Orientation (ZYX Euler)

The three Euler angles of the ee_tool pose map directly to faceting parameters:

```
yaw   = −π/2                (fixed approach direction toward −Y)
pitch = π/2 − mast_angle    (tilt gem axis from horizontal)
roll  = index_angle          (rotate gem around its own axis)
```

This mapping produces the correct ee_tool X-axis direction (the gem axis) for any mast angle:

```
gem_axis = (0, −sin(mast_angle), −cos(mast_angle))
```

At mast_angle = 0° the gem axis is perfectly vertical (table facet).  At ~40° it creates the pavilion-main angle.  At ~34° it creates the crown-main angle.

#### Index Rotation → Wrist Roll (joint5)

The `roll` component of the ee_tool orientation corresponds to the gem's rotation around its own axis.  In the robot's kinematic chain, this maps primarily to **joint5_wrist_roll** (which rotates around the ee_tool X axis).

By changing `roll` between facets, the robot exposes different circumferential positions of the gem to the lap — exactly like rotating the index gear on a real faceting machine.

#### Sweep Motion

For each facet the gem sweeps ±2.5 cm across the lap surface in the world X direction while maintaining constant mast angle, index, and contact height.  Multiple back-and-forth passes (3–5 per facet) grind the facet flat.

#### Contact Height

The gem centre is positioned 2 cm above the physical lap surface to stay outside MoveIt's collision-padding envelope (~1 cm).  This allows the Cartesian path planner to succeed while keeping the gem visually close to the lap.

### Facet Cutting Sequence

Facets are cut in the traditional order:

```
┌────────────────────────────────────────────────────┐
│ PAVILION (lower half of gem, cut first)            │
│   1. Pavilion mains   — primary shape (8 facets)   │
│   2. Lower girdle     — refine near girdle (16)    │
├────────────────────────────────────────────────────┤
│ CROWN (upper half of gem, cut second)              │
│   3. Crown mains      — primary shape (8 facets)   │
│   4. Star facets      — connect table to crown (8) │
│   5. Upper girdle     — refine near girdle (16)    │
├────────────────────────────────────────────────────┤
│ TABLE (flat top, cut last)                         │
│   6. Table            — single flat facet (1)      │
└────────────────────────────────────────────────────┘
                                    Total: 57 facets
```

### Motion Per Facet

```
    Hover (approach)          Hover (retract / next facet)
         │                              ▲
         ▼                              │
    Intermediate                   Intermediate
         │                              ▲
         ▼                              │
    Contact ──sweep→──sweep→──sweep→──Contact
              ←──────←──────←──────
              (multiple grinding passes)
```

Each facet's motion is:
1. **Point-to-point** move to hover above the lap at the correct mast angle + index.
2. **Cartesian path** lowering through an intermediate height to contact height.
3. **Cartesian sweep** back-and-forth across the lap (3–5 passes × 8 waypoints each).
4. **Cartesian lift** from contact back through intermediate to hover.
5. Transition to the next facet's hover position (point-to-point).

---

## Supported Cut Types

### 1. Round Brilliant Cut (57 facets)

The classic round diamond cut with 8-fold rotational symmetry.

**Parameters:**
- Pavilion angle: 40.6°
- Crown angle: 34.5°
- Table %: 55% (average of 53-58%)
- Depth %: 60.5% (average of 59-62%)
- L/W ratio: 1.00
- Lower/Upper girdle angle: 42.0°
- Star facet angle: 20.5°

### 2. Pear Cut (56 facets)

Teardrop-shaped cut with bilateral symmetry and a pointed end.

**Parameters:**
- Pavilion angle: 40.2°
- Crown angle: 34.0°
- Table %: 58% (average of 53-63%)
- Depth %: 61% (average of 58-64%)
- L/W ratio: 1.6 (average of 1.45-1.75)
- Keel angle: 45.2° (pointed-end facets)

### 3. Marquise Cut (57 facets)

Boat/eye-shaped cut with pointed ends and 2-fold symmetry.

**Parameters:**
- Pavilion angle: 40.0°
- Crown angle: 34.25° (average of 33.5-35.0°)
- Table %: 59% (average of 53-65%)
- Depth %: 60.5% (average of 58-63%)
- L/W ratio: 2.0 (average of 1.80-2.20)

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
│  - Iterates ALL facets sequentially     │
└──────────────┬──────────────────────────┘
               │
       ┌───────┴────────┐
       │                 │
       ▼                 ▼
┌──────────────┐  ┌──────────────┐
│ Toolpath     │  │ MoveIt       │
│ Generator    │  │ Integration  │
│              │  │              │
│ Facet defs → │  │ P2P moves +  │
│ ee_tool poses│  │ Cartesian    │
└──────────────┘  └──────────────┘
       │                 │
       ▼                 ▼
┌─────────────────────────────────────────┐
│         Robot Execution                  │
│  (57 facets × ~35 waypoints each)       │
└─────────────────────────────────────────┘
```

### Component Details

#### Toolpath Generator (`toolpath_generator.py`)

**Purpose**: Converts facet definitions (mast angle, index, sweep passes) into ee_tool Cartesian poses.

**Key classes**:
- `FacetDefinition` — name, mast angle, index angle, sweep passes, tier
- `FacetToolpath` — approach pose, sweep waypoints, retract pose
- `ToolpathGenerator` — builds facet sequences and computes poses

**Location**: `src/gem_cutter_moveit_config/scripts/toolpath_generator.py`

#### Gem Cutter Executor (`gem_cutter_executor.py`)

**Purpose**: ROS 2 service node that orchestrates the full cut.

**Execution flow per service call**:
1. Move to home.
2. Generate all facet toolpaths.
3. Publish full-path visualisation markers.
4. Move to safe start above the lap.
5. For each facet (57 total for round brilliant):
   - Point-to-point move to approach (hover) pose.
   - Cartesian path: lower → sweep → lift.
6. Move to safe retreat.
7. Move to home.

**Location**: `src/gem_cutter_moveit_config/scripts/gem_cutter_executor.py`

---

## Quick Start

### 1. Launch the System

```bash
source install/setup.bash
ros2 launch gem_cutter_gazebo sim_with_moveit.launch.py
```

This starts MoveIt, RViz, the scene spawner, and the executor node.

### 2. Execute a Cut

```bash
# Round Brilliant — processes all 57 facets
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'round_brilliant'}"

# Pear — processes all 56 facets
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'pear'}"

# Marquise — processes all 57 facets
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'marquise'}"
```

The service will run for **many minutes** as it processes each facet.  Monitor progress in the launch terminal.

### 3. View Visualization

Add a **MarkerArray** display in RViz with topic `/toolpath_marker` to see:
- Green line strip: complete cutting path
- Blue spheres: pavilion facet approach positions
- Green spheres: crown facet approach positions
- Yellow spheres: table facet approach position

---

## Service Interface

**Service Name**: `/execute_cut`

**Service Type**: `gem_cutter_moveit_config/srv/ExecuteCut`

**Request**:
```
string cut_type  # "round_brilliant", "pear", or "marquise"
```

**Response**:
```
bool success     # True if >50% of facets were completed
string message   # Human-readable status
```

**Location**: `src/gem_cutter_moveit_config/srv/ExecuteCut.srv`

---

## Cut Parameters

### Parameter Definitions

| Parameter | Description |
|-----------|-------------|
| Pavilion angle | Mast angle for the lower-half main facets (from girdle plane) |
| Crown angle | Mast angle for the upper-half main facets |
| Lower/Upper girdle angle | Steeper angle for girdle-adjacent facets |
| Star angle | Shallow angle for star facets connecting table to crown mains |
| Table % | Width of the flat table facet as a fraction of the gem width |
| Depth % | Total height as a fraction of the width |
| L/W ratio | Length-to-width ratio (1.0 = round, >1 = elongated) |

### Round Brilliant Cut
| Parameter | Value |
|-----------|-------|
| Pavilion angle | 40.6° |
| Crown angle | 34.5° |
| Lower girdle angle | 42.0° |
| Upper girdle angle | 42.0° |
| Star angle | 20.5° |
| Table % | 55% |
| Depth % | 60.5% |
| L/W ratio | 1.00 |

### Pear Cut
| Parameter | Value |
|-----------|-------|
| Pavilion angle | 40.2° |
| Crown angle | 34.0° |
| Lower girdle angle | 41.5° |
| Upper girdle angle | 41.5° |
| Star angle | 20.0° |
| Keel angle | 45.2° |
| Table % | 58% |
| Depth % | 61% |
| L/W ratio | 1.6 |

### Marquise Cut
| Parameter | Value |
|-----------|-------|
| Pavilion angle | 40.0° |
| Crown angle | 34.25° |
| Lower girdle angle | 41.0° |
| Upper girdle angle | 41.0° |
| Star angle | 19.5° |
| Table % | 59% |
| Depth % | 60.5% |
| L/W ratio | 2.0 |

---

## Visualization

### Toolpath Markers

Published to `/toolpath_marker` as `MarkerArray`:

| Marker | Type | Colour | What it shows |
|--------|------|--------|---------------|
| Line strip | `LINE_STRIP` | Green (semi-transparent) | Complete cutting path |
| Pavilion spheres | `SPHERE` | Blue | Approach poses for pavilion facets |
| Crown spheres | `SPHERE` | Green | Approach poses for crown facets |
| Table sphere | `SPHERE` | Yellow | Approach pose for table facet |

### Setting Up in RViz

1. Click **Add** → **By display type** → **MarkerArray**
2. Set topic to `/toolpath_marker`
3. The complete toolpath appears when a cut is triggered

---

## Implementation Details

### Pose Computation

For a facet at mast angle `A` and index `I`:

```python
# Gem axis direction in world frame
gem_axis = (0, -sin(A), -cos(A))

# ee_tool origin (behind the gem along the axis)
ee_pos = gem_centre - 0.033 * gem_axis

# ee_tool orientation (ZYX Euler)
yaw   = -π/2           # approach toward -Y
pitch = π/2 - A        # tilt from horizontal
roll  = I              # index rotation
```

### Sweep Geometry

Each facet's sweep consists of:
- **Half-width**: ±2.5 cm across the lap surface (X direction)
- **Points per sweep**: 8 waypoints per pass direction
- **Passes**: 3–5 back-and-forth sweeps per facet (configurable per tier)
- **Contact height**: 2 cm above physical lap surface (collision-safe)

### Waypoint Counts

| Cut Type | Facets | Avg waypoints/facet | Total waypoints |
|----------|--------|---------------------|-----------------|
| Round Brilliant | 57 | ~33 | ~1,850 |
| Pear | 56 | ~31 | ~1,750 |
| Marquise | 57 | ~33 | ~1,850 |

### Execution Flow

1. Service call received → `execute_full_cut()`.
2. Move to home (all joints zero).
3. Generate all `FacetToolpath` objects.
4. Publish full-path visualisation markers.
5. Move to safe start above lap.
6. **For each facet** (long-running loop):
   - Log facet name and tier.
   - Point-to-point move to facet approach (hover) pose.
   - Cartesian path: lower → sweep × N passes → lift.
   - On failure: fallback to sequential waypoint execution.
7. Move to safe retreat.
8. Move to home.
9. Return success/failure to the service caller.

### MoveIt Integration

| Method | Usage |
|--------|-------|
| MoveGroup action (`/move_action`) | Point-to-point moves (approach, home) |
| GetCartesianPath service (`/compute_cartesian_path`) | Sweep motions (lower + grind + lift) |
| FollowJointTrajectory action | Execute planned Cartesian trajectory |
| Sequential fallback | Waypoint-by-waypoint if Cartesian fails |

---

## Customization

### Adjust Gem Dimensions

```python
# In gem_cutter_executor.py
self.toolpath_generator = ToolpathGenerator(
    gem_radius=0.01,   # metres
    gem_height=0.02    # metres
)
```

### Adjust Sweep Parameters

```python
# In toolpath_generator.py __init__
self.sweep_half_width = 0.025             # ±2.5 cm
self.points_per_sweep = 8                 # waypoints per direction
self.gem_contact_clearance = 0.02         # height above lap
self.approach_height_above_contact = 0.04 # hover height
```

### Adjust Facet Sweep Passes

Edit the `sweep_passes` argument in the facet sequence builders:

```python
# More passes = longer grinding per facet
FacetDefinition(
    name="pavilion_main_1",
    mast_angle_deg=40.6,
    index_angle_deg=0.0,
    sweep_passes=6,     # increase from default 4
    tier="pavilion")
```

### Add New Cut Types

1. Add parameters to `GemCutParameters`:
   ```python
   OVAL = {
       'pavilion_angle': 40.0,
       'crown_angle': 33.5,
       # ...
   }
   ```

2. Implement a `_build_oval_sequence()` method.

3. Add the case in `generate_all_facets()`:
   ```python
   elif cut_type == "oval":
       facet_sequence = self._build_oval_sequence()
   ```

4. Rebuild:
   ```bash
   colcon build --packages-select gem_cutter_moveit_config
   source install/setup.bash
   ```

---

## Troubleshooting

### Service Not Found

```bash
ros2 node list | grep gem_cutter_executor
ros2 service list | grep execute_cut
```

Wait ~10 seconds after launch for the executor to initialise.

### Facets Skipped (Approach Fails)

The point-to-point planner could not find a collision-free path to the facet's hover position.

**Solutions:**
1. Ensure the scene is properly spawned (cutting wheel present).
2. Increase `planning_time` in `move_to_pose()`.
3. Reduce `gem_contact_clearance` if the hover position is unreachable.

### Cartesian Path Fraction Low

MoveIt could only plan a small portion of the sweep.

**Solutions:**
1. The executor automatically falls back to sequential execution.
2. Reduce `eef_step` for finer interpolation.
3. Increase `jump_threshold` to allow larger joint-space jumps.

### Robot Doesn't Move

```bash
ros2 control list_controllers      # should show gem_cutter_controller active
ros2 topic echo /joint_states      # should be publishing
```

### Collision Issues

If the gem or arm collides with the lap collision object:
- Increase `gem_contact_clearance` (default 0.02 m).
- The default gives ~5 mm clearance above MoveIt's collision padding.

---

## Future Enhancements

1. **ACM (Allowed Collision Matrix) updates** — programmatically allow gem↔lap collision for tighter contact
2. **Arc-sweep** — sweep in an arc around the lap centre (mimics rotating lap)
3. **Progress feedback** — ROS 2 action server with per-facet progress
4. **Dynamic facet parameters** — runtime-configurable via ROS 2 parameters
5. **Multi-pass rough/fine** — coarser grit for rough pass, finer for polish
6. **More cut types** — oval, princess, emerald, cushion
7. **Speed control** — configurable sweep velocity per tier

---

## Files Reference

### Core Files

- `src/gem_cutter_moveit_config/scripts/toolpath_generator.py` — Facet sequence + pose computation
- `src/gem_cutter_moveit_config/scripts/gem_cutter_executor.py` — ROS 2 service node
- `src/gem_cutter_moveit_config/scripts/test_cut.py` — CLI test client
- `src/gem_cutter_moveit_config/srv/ExecuteCut.srv` — Service interface

### Configuration

- `src/gem_cutter_moveit_config/config/joint_limits.yaml` — Joint velocity/acceleration limits
- `src/gem_cutter_moveit_config/config/gem_cutter_arm.srdf` — Planning group + collision pairs

---

## Building

```bash
cd ~/development/ros/gem_cutter_manipulator
colcon build --packages-select gem_cutter_moveit_config
source install/setup.bash
```

---

## See Also

- **[EXECUTING_CUTS.md](EXECUTING_CUTS.md)** — Step-by-step execution guide
- **[QUICK_START.md](QUICK_START.md)** — Quick start guide
- **[HARDWARE_SETUP.md](HARDWARE_SETUP.md)** — Hardware setup guide
