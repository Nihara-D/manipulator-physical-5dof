# Executing Gem Cuts in RViz Simulation

Step-by-step guide to execute **complete, facet-by-facet** gem cutting operations in the RViz simulation.  A single service call processes every facet of the gem (57 for a round brilliant) and runs for many minutes.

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
- Scene spawner (adds cutting wheel / lap to planning scene)
- Gem cutter executor node (provides `/execute_cut` service)

**Wait for:**
- RViz window to open
- MoveIt to initialise (look for "MoveGroup action server ready")
- Scene objects to appear (ground plane, cutting wheel)
- Executor node to start (look for "Gem Cutter Executor node started")

### Step 2: Set Up RViz Visualization (Recommended)

Add a **MarkerArray** display to see the full toolpath:

1. Click **Add** → **By display type** → **MarkerArray** → **OK**
2. Set the **Topic** to `/toolpath_marker`

You will see:
- **Green line strip**: complete cutting path for all facets
- **Blue spheres**: pavilion facet approach positions
- **Green spheres**: crown facet approach positions
- **Yellow sphere**: table facet approach position

### Step 3: Execute a Cut

Open a **new terminal**:

```bash
cd ~/development/ros/gem_cutter_manipulator
source install/setup.bash

# Round Brilliant — 57 facets, runs for many minutes
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'round_brilliant'}"

# Pear — 56 facets
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'pear'}"

# Marquise — 57 facets
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'marquise'}"
```

> **Note:** The service runs for a long time.  Monitor progress in the launch terminal — you will see per-facet logging like:
> ```
> Facet 12/57: pavilion_main_4 [pavilion]
>   Grinding facet pavilion_main_4 (38 waypoints)...
>   ✓ Facet pavilion_main_4 done [12/57 completed]
> ```

### Step 4: Observe the Execution

**In RViz you should see:**

1. **Toolpath Visualization** — the full cutting path appears immediately after the service is called.
2. **Robot Motion** — the arm:
   - Moves to home position.
   - Moves to safe start above the lap.
   - For **every facet**: approaches at the correct mast angle + index, lowers, sweeps back-and-forth, lifts, then transitions to the next facet.
   - After all facets: retreats to safe position and returns home.

3. **Terminal Output** — tier transitions (PAVILION → CROWN → TABLE), per-facet progress, and a final summary.

## What Happens During Execution

```
Service call received
  │
  ├─ Move to home (all joints zero)
  ├─ Generate 57 facet toolpaths (~1,850 waypoints)
  ├─ Publish full-path visualisation markers
  ├─ Move to safe start above the lap
  │
  ├─ For each facet (1 … 57):
  │     ├─ Point-to-point move to hover (approach) pose
  │     │    (correct mast angle + index rotation)
  │     └─ Cartesian path: lower → sweep × N passes → lift
  │
  ├─ Move to safe retreat
  └─ Move to home
```

Each facet's grinding motion sweeps the gem ±2.5 cm across the lap surface 3–5 times.

## Troubleshooting

### Service Not Found

```bash
ros2 node list | grep gem_cutter_executor
ros2 service list | grep execute_cut
```

Wait ~10 seconds after launch for the executor to initialise.

### Facets Are Skipped

If the approach planner cannot find a path to a specific facet's hover position, the facet is skipped and the next one is attempted.  Check the terminal for warnings.

**Solutions:**
1. Ensure the scene is properly spawned.
2. Increase planning time in the executor code.

### Cartesian Path Fraction Low

MoveIt may only plan a fraction of the sweep.  The executor automatically falls back to sequential waypoint execution.

### Robot Doesn't Move

```bash
ros2 control list_controllers      # should show gem_cutter_controller active
ros2 topic echo /joint_states      # should be publishing
```

### Visualization Not Appearing

1. Verify the **MarkerArray** display is added in RViz.
2. Confirm the topic is set to `/toolpath_marker`.
3. Confirm the fixed frame is `world`.

## Example Session

**Terminal 1 (Launch):**
```bash
cd ~/development/ros/gem_cutter_manipulator
source install/setup.bash
ros2 launch gem_cutter_gazebo sim_with_moveit.launch.py
```

**Terminal 2 (Execute Cut) — wait ~10 s after launch:**
```bash
cd ~/development/ros/gem_cutter_manipulator
source install/setup.bash
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'round_brilliant'}"
```

**Expected terminal output (launch window):**
```
[gem_cutter_executor] Generating facet sequence for 'round_brilliant' cut...
[gem_cutter_executor] Generated 57 facets  |  1854 total sweep waypoints
[gem_cutter_executor] Starting tier: PAVILION
[gem_cutter_executor] Facet 1/57: pavilion_main_1 [pavilion]
[gem_cutter_executor]   Approaching facet pavilion_main_1 (hover above lap)...
[gem_cutter_executor]   Grinding facet pavilion_main_1 (38 waypoints)...
[gem_cutter_executor]   ✓ Facet pavilion_main_1 done [1/57 completed]
... (continues for all 57 facets) ...
[gem_cutter_executor] CUT COMPLETE: round_brilliant
[gem_cutter_executor]   Facets completed: 57 / 57 (100.0 %)
```

## Cut Type Reference

| Cut Type | Service Value | Facets | Description |
|----------|---------------|--------|-------------|
| Round Brilliant | `'round_brilliant'` | 57 | Classic 8-fold symmetric diamond cut |
| Pear | `'pear'` | 56 | Teardrop with bilateral symmetry + keel facets |
| Marquise | `'marquise'` | 57 | Elongated boat shape with 2-fold symmetry |

## See Also

- **[GEM_CUTTING.md](GEM_CUTTING.md)** — Complete system documentation and theoretical approach
- **[QUICK_START.md](QUICK_START.md)** — Quick start guide
- **[TROUBLESHOOTING.md](TROUBLESHOOTING.md)** — Troubleshooting guide

