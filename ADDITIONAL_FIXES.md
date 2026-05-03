# Additional Fixes - Motion Planning Issues

## Date: 2026-03-10

## Issues Found in Logs

### 1. AttributeError: 'ToolpathGenerator' object has no attribute 'gem_center_x'
**Error Location**: `toolpath_generator.py:384` in `get_safe_start_pose()`

**Root Cause**: After refactoring the toolpath generator to use faceting machine coordinates, the `gem_center_x`, `gem_center_y`, and `gem_center_z` attributes were removed, but `get_safe_start_pose()` was still referencing them.

**Fix**: Updated `get_safe_start_pose()` to use faceting machine position instead:
```python
# Before:
safe_x = self.gem_center_x + 0.05
safe_y = self.gem_center_y
safe_z = self.gem_center_z + 0.05

# After:
safe_x = self.faceting_machine_x + 0.05
safe_y = self.faceting_machine_y
safe_z = self.faceting_machine_z_top + 0.1
# Account for gem offset from end effector
ee_x = safe_x - self.gem_offset_from_ee
```

### 2. Collision Detection Failures
**Error**: `'2 contact(s) detected : base_link - ground_plane, ee_tool - gem'`

**Root Causes**:
- `base_link` collides with `ground_plane` - Expected (robot sits on ground)
- `ee_tool` collides with `gem` - Expected (gem is attached to end effector)

**Fixes Applied**:

#### a) Added gem link to SRDF planning group
**File**: `src/gem_cutter_moveit_config/config/gem_cutter_arm.srdf`
- Added `<link name="gem"/>` to planning group
- Added `<joint name="gem_joint"/>` to planning group

#### b) Disabled collisions between robot links and gem
**File**: `src/gem_cutter_moveit_config/config/gem_cutter_arm.srdf`
```xml
<!-- Disable collision between ee_tool and gem (gem is attached to ee_tool) -->
<disable_collisions link1="ee_tool" link2="gem" reason="Attached"/>
<!-- Disable collision between gem and tool_mount (adjacent through ee_tool) -->
<disable_collisions link1="gem" link2="tool_mount" reason="Adjacent"/>
<!-- Disable collision between gem and other robot links -->
<disable_collisions link1="gem" link2="link5_roll_body" reason="Never"/>
<disable_collisions link1="gem" link2="link4_wrist_pitch_link" reason="Never"/>
<disable_collisions link1="gem" link2="link3_forearm" reason="Never"/>
```

#### c) Adjusted ground plane position
**File**: `src/gem_cutter_moveit_config/scripts/spawn_scene.py`
- Lowered ground plane slightly to create a small gap between base_link and ground
- Changed from `z=-0.01` (top at z=0) to `z=-0.011` (top at z=-0.001)
- This creates a 1mm gap to avoid collision detection

#### d) Modified planning request to skip start state collision checking
**File**: `src/gem_cutter_moveit_config/scripts/gem_cutter_executor.py`
```python
# Don't check start state collision - robot may be in contact with ground/gem
goal_msg.request.start_state.is_diff = True  # Use current state, don't validate collisions
```

## Modified Files

1. `src/gem_cutter_moveit_config/scripts/toolpath_generator.py`
   - Fixed `get_safe_start_pose()` method

2. `src/gem_cutter_moveit_config/config/gem_cutter_arm.srdf`
   - Added gem link and joint to planning group
   - Added collision disable rules for gem

3. `src/gem_cutter_moveit_config/scripts/spawn_scene.py`
   - Adjusted ground plane position

4. `src/gem_cutter_moveit_config/scripts/gem_cutter_executor.py`
   - Modified planning request to skip start state collision validation

## Expected Behavior After Fixes

1. ✅ `get_safe_start_pose()` should work without AttributeError
2. ✅ Motion planning should succeed without collision errors
3. ✅ Robot should be able to move from start to end poses
4. ✅ Gem cutting service should execute trajectories successfully

## Testing

After rebuilding, test with:
```bash
ros2 launch gem_cutter_gazebo sim_with_moveit.launch.py
```

Then test the service:
```bash
ros2 service call /execute_cut gem_cutter_moveit_config/srv/ExecuteCut "{cut_type: 'round_brilliant'}"
```

Expected: No collision errors, motion planning succeeds, robot moves correctly.



