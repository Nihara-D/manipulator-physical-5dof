#!/usr/bin/env python3
"""
Toolpath Generator for Gemstone Cutting

Generates cutting trajectories for different gemstone cut types:
- Round Brilliant Cut  (57 facets: 8 pavilion main, 8 pavilion halves, 16 lower girdle,
                                   8 star, 8 upper girdle, 8 crown main, table)
- Pear Cut             (56-58 facets, teardrop outline)
- Marquise Cut         (56-58 facets, boat/eye outline)

Each cut produces a flat list of end-effector Poses. The trajectory visits every
facet in sequence: approach → grind sweep → lift, so MoveIt Cartesian planning
can execute the full cut continuously.

Physical model
--------------
* The gem is mounted on the robot end-effector (ee_tool).
* The faceting machine is a FIXED cylinder at (0, -0.15, 0.03) in world frame.
  - radius  = 0.025 m
  - height  = 0.060 m   →   top surface at z = 0.060 m
* The gem offset along the ee_tool X-axis is 0.033 m.
* The robot moves the gem across the cylinder surface. The faceting machine does
  NOT move.

Coordinate convention
----------------------
* World Z is up.
* The cylinder top surface is the grinding plane (z = MACHINE_Z_TOP).
* Each facet is defined by:
  - a centre azimuth angle  θ  around the gem/cylinder axis
  - a tilt angle  α  (pavilion or crown) measured from the grinding plane normal
  - a radial distance from the cylinder axis
* The end-effector pose for each grinding point is computed so that the gem tip
  contacts the cylinder surface at the correct depth and angle.
"""

import math
from typing import List, Tuple
from geometry_msgs.msg import Pose, Point, Quaternion


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def quaternion_from_euler(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Convert Euler angles (ZYX / RPY) to a quaternion."""
    cy = math.cos(yaw   * 0.5); sy = math.sin(yaw   * 0.5)
    cp = math.cos(pitch * 0.5); sp = math.sin(pitch * 0.5)
    cr = math.cos(roll  * 0.5); sr = math.sin(roll  * 0.5)
    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


def make_pose(x: float, y: float, z: float,
              roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0) -> Pose:
    pose = Pose()
    pose.position = Point(x=x, y=y, z=z)
    pose.orientation = quaternion_from_euler(roll, pitch, yaw)
    return pose


# ---------------------------------------------------------------------------
# Faceting-machine constants (must match spawn_scene.py)
# ---------------------------------------------------------------------------

MACHINE_X      = 0.0
MACHINE_Y      = -0.15
MACHINE_Z_BASE = 0.03
MACHINE_HEIGHT = 0.06
MACHINE_RADIUS = 0.025
MACHINE_Z_TOP  = MACHINE_Z_BASE + MACHINE_HEIGHT / 2   # ≈ 0.060 m

# Distance from ee_tool origin to gem tip along the tool's X-axis (from URDF)
GEM_OFFSET = 0.033   # metres

# How far above the surface the tool lifts between facets
LIFT_HEIGHT = 0.015  # metres

# Points per facet sweep (the grinding stroke across one facet)
SWEEP_PTS = 12

# Points for approach / lift segments
APPROACH_PTS = 6


# ---------------------------------------------------------------------------
# Core geometry helpers
# ---------------------------------------------------------------------------

def _ee_pose_for_gem_contact(gem_cx: float, gem_cy: float, gem_cz: float,
                              facet_angle_rad: float, azimuth_rad: float) -> Pose:
    """
    Compute the end-effector Pose so that the gem tip contacts the grinding
    surface at (gem_cx, gem_cy, gem_cz) with the tool tilted at `facet_angle_rad`
    from vertical and pointing away from the machine axis along `azimuth_rad`.

    The ee_tool X-axis points from the flange toward the gem tip.
    The tool is yawed so that X-axis lies in the radial direction (outward from
    machine centre), then pitched down by `facet_angle_rad` so the gem presses
    against the flat top surface at the correct bevel angle.

    Parameters
    ----------
    gem_cx, gem_cy, gem_cz : desired gem-tip contact point in world frame
    facet_angle_rad        : bevel angle from the surface normal (0 = vertical,
                             90° = horizontal sweep)
    azimuth_rad            : angle around cylinder axis; 0 = +X direction

    Returns
    -------
    Pose of the end-effector (ee_tool origin)
    """
    # Yaw: tool X-axis points radially outward from machine centre
    yaw = azimuth_rad

    # Pitch: tilt the tool so the gem bites into the surface at the right angle.
    # When pitch = 0, tool X-axis is horizontal. We tilt downward.
    pitch = -(math.pi / 2.0 - facet_angle_rad)   # negative = nose down

    # Tool X-axis unit vector in world frame
    tx = math.cos(yaw) * math.cos(pitch)
    ty = math.sin(yaw) * math.cos(pitch)
    tz = -math.sin(pitch)

    # ee_tool origin = gem_tip - GEM_OFFSET * tool_x_direction
    ee_x = gem_cx - GEM_OFFSET * tx
    ee_y = gem_cy - GEM_OFFSET * ty
    ee_z = gem_cz - GEM_OFFSET * tz

    return make_pose(ee_x, ee_y, ee_z, roll=0.0, pitch=pitch, yaw=yaw)


def _lifted_pose(pose: Pose, lift: float = LIFT_HEIGHT) -> Pose:
    """Return a copy of `pose` raised by `lift` in world Z."""
    p = Pose()
    p.position.x = pose.position.x
    p.position.y = pose.position.y
    p.position.z = pose.position.z + lift
    p.orientation = pose.orientation
    return p


def _interpolate_poses(p0: Pose, p1: Pose, n: int) -> List[Pose]:
    """Linear interpolation between two poses (position + quaternion slerp)."""
    poses = []
    for i in range(n):
        t = i / max(n - 1, 1)
        x = p0.position.x + t * (p1.position.x - p0.position.x)
        y = p0.position.y + t * (p1.position.y - p0.position.y)
        z = p0.position.z + t * (p1.position.z - p0.position.z)
        # Simple linear blend for orientation (good enough for small angular steps)
        q0 = p0.orientation; q1 = p1.orientation
        qx = q0.x + t * (q1.x - q0.x)
        qy = q0.y + t * (q1.y - q0.y)
        qz = q0.z + t * (q1.z - q0.z)
        qw = q0.w + t * (q1.w - q0.w)
        norm = math.sqrt(qx**2 + qy**2 + qz**2 + qw**2)
        if norm > 1e-9:
            qx /= norm; qy /= norm; qz /= norm; qw /= norm
        p = Pose()
        p.position = Point(x=x, y=y, z=z)
        q = Quaternion(); q.x = qx; q.y = qy; q.z = qz; q.w = qw
        p.orientation = q
        poses.append(p)
    return poses


# ---------------------------------------------------------------------------
# Facet-sweep builder
# ---------------------------------------------------------------------------

def _facet_sweep(theta_start: float, theta_end: float,
                 radial_inner: float, radial_outer: float,
                 contact_z: float,
                 facet_angle_rad: float,
                 include_lift: bool = True) -> List[Pose]:
    """
    Build a smooth grinding sweep across a single facet.

    The sweep moves the gem tip from (theta_start, radial_outer) to
    (theta_end, radial_inner) — i.e., inward from the girdle toward the
    culet/table — while keeping contact_z constant on the grinding surface.

    A lift-approach and lift-retreat are prepended/appended so consecutive
    facet sweeps can be concatenated safely.
    """
    waypoints: List[Pose] = []

    # Build contact points along the sweep
    contact_poses: List[Pose] = []
    for i in range(SWEEP_PTS):
        t = i / max(SWEEP_PTS - 1, 1)
        theta = theta_start + t * (theta_end - theta_start)
        radial = radial_outer + t * (radial_inner - radial_outer)

        gem_cx = MACHINE_X + radial * math.cos(theta)
        gem_cy = MACHINE_Y + radial * math.sin(theta)
        gem_cz = contact_z

        p = _ee_pose_for_gem_contact(gem_cx, gem_cy, gem_cz,
                                     facet_angle_rad, theta)
        contact_poses.append(p)

    if not contact_poses:
        return []

    if include_lift:
        # Approach: descend from lifted start to first contact
        lifted_start = _lifted_pose(contact_poses[0])
        waypoints += _interpolate_poses(lifted_start, contact_poses[0], APPROACH_PTS)

    waypoints += contact_poses

    if include_lift:
        # Retreat: lift from last contact point
        lifted_end = _lifted_pose(contact_poses[-1])
        waypoints += _interpolate_poses(contact_poses[-1], lifted_end, APPROACH_PTS)

    return waypoints


# ---------------------------------------------------------------------------
# Round Brilliant Cut
# ---------------------------------------------------------------------------

def _round_brilliant_waypoints(gem_radius: float, gem_height: float) -> List[Pose]:
    """
    Generate the full toolpath for a Round Brilliant cut.

    Facet layout (57 facets):
      Pavilion (lower half):
        - 8 pavilion main facets  (large kite shapes, steep angle ~40.6°)
        - 8 lower girdle halves   (shallower, near girdle)
        - 16 pavilion half facets (between mains)
      Crown (upper half):
        - Table (1 flat octagon) — handled as a flat spiral grind
        - 8 star facets           (near table)
        - 8 upper girdle halves
        - 8 crown main facets (bezel facets, angle ~34.5°)

    We simplify slightly: each "facet" is represented as a radial sweep from
    girdle radius inward to table/culet, at the correct pavilion or crown angle.
    All 8 (or 16) symmetric facets are generated in sequence.
    """
    params = {
        'pavilion_angle': math.radians(40.6),
        'crown_angle':    math.radians(34.5),
        'table_pct':      0.55,
        'depth_pct':      0.605,
        'num_mains':      8,
    }

    R = gem_radius            # girdle radius
    H = gem_height            # total depth
    pav_angle  = params['pavilion_angle']
    crown_angle = params['crown_angle']
    n = params['num_mains']

    # Depths
    total_depth   = H * params['depth_pct']
    crown_depth   = total_depth * 0.35          # ~35% of depth is crown
    pavilion_depth = total_depth - crown_depth

    # Z references (gem tip = 0 in gem-local frame; map to world)
    # We define: girdle at MACHINE_Z_TOP (grinding contact)
    #            culet  BELOW the surface by pavilion_depth
    #            table  ABOVE the surface by crown_depth
    z_girdle   = MACHINE_Z_TOP
    z_culet    = MACHINE_Z_TOP - pavilion_depth   # deepest cut
    z_table    = MACHINE_Z_TOP + crown_depth      # top of gem

    table_R = R * params['table_pct']   # table radius

    waypoints: List[Pose] = []

    # ------------------------------------------------------------------
    # PAVILION: 8 main facets + 8 lower girdle + 8 upper pavilion halves
    # ------------------------------------------------------------------
    # Each main facet is centred at azimuth  k * 2π/n  and sweeps from
    # girdle radius R down to culet (radius ~0).
    # Lower girdle facets interleave between mains at half-angles.

    # 8 Pavilion main facets (steep kite, large area)
    for k in range(n):
        theta_c = k * 2.0 * math.pi / n          # centre azimuth
        half_span = math.pi / n * 0.9            # angular half-width of facet
        sweep = _facet_sweep(
            theta_start   = theta_c - half_span,
            theta_end     = theta_c + half_span,
            radial_inner  = 0.002,               # near culet
            radial_outer  = R * 0.95,
            contact_z     = z_girdle,
            facet_angle_rad = pav_angle,
        )
        waypoints += sweep

    # 16 Lower girdle half-facets (shallower, at girdle edge)
    lower_girdle_angle = math.radians(42.0)      # slightly steeper than pavilion
    for k in range(n * 2):
        theta_c = k * math.pi / n               # interleaved
        half_span = math.pi / n * 0.45
        sweep = _facet_sweep(
            theta_start   = theta_c - half_span,
            theta_end     = theta_c + half_span,
            radial_inner  = R * 0.55,
            radial_outer  = R * 0.98,
            contact_z     = z_girdle,
            facet_angle_rad = lower_girdle_angle,
        )
        waypoints += sweep

    # ------------------------------------------------------------------
    # CROWN: 8 bezel (main) facets + 8 star + 8 upper girdle halves + table
    # ------------------------------------------------------------------
    # Crown facets: the gem is flipped conceptually — same robot motion but
    # contact_z is now at z_table level and grind goes up from girdle.

    # 8 Crown main (bezel) facets
    for k in range(n):
        theta_c = k * 2.0 * math.pi / n
        half_span = math.pi / n * 0.9
        sweep = _facet_sweep(
            theta_start   = theta_c - half_span,
            theta_end     = theta_c + half_span,
            radial_inner  = table_R * 1.05,
            radial_outer  = R * 0.95,
            contact_z     = z_table,
            facet_angle_rad = crown_angle,
        )
        waypoints += sweep

    # 8 Star facets (near table edge)
    star_angle = math.radians(25.0)
    for k in range(n):
        theta_c = (k + 0.5) * 2.0 * math.pi / n
        half_span = math.pi / n * 0.7
        sweep = _facet_sweep(
            theta_start   = theta_c - half_span,
            theta_end     = theta_c + half_span,
            radial_inner  = table_R * 1.02,
            radial_outer  = R * 0.6,
            contact_z     = z_table,
            facet_angle_rad = star_angle,
        )
        waypoints += sweep

    # 16 Upper girdle half-facets
    upper_girdle_angle = math.radians(36.0)
    for k in range(n * 2):
        theta_c = k * math.pi / n
        half_span = math.pi / n * 0.45
        sweep = _facet_sweep(
            theta_start   = theta_c - half_span,
            theta_end     = theta_c + half_span,
            radial_inner  = R * 0.55,
            radial_outer  = R * 0.98,
            contact_z     = z_table,
            facet_angle_rad = upper_girdle_angle,
        )
        waypoints += sweep

    # Table (flat grind): spiral inward at z_table
    table_pts = 24
    for i in range(table_pts):
        t = i / max(table_pts - 1, 1)
        theta = t * 2.0 * math.pi * 3      # 3 full turns
        r = table_R * (1.0 - t * 0.9)
        gem_cx = MACHINE_X + r * math.cos(theta)
        gem_cy = MACHINE_Y + r * math.sin(theta)
        p = _ee_pose_for_gem_contact(gem_cx, gem_cy, z_table,
                                     math.radians(5.0), theta)
        waypoints.append(p)

    return waypoints


# ---------------------------------------------------------------------------
# Pear Cut
# ---------------------------------------------------------------------------

def _pear_outline(t: float, half_length: float, half_width: float
                  ) -> Tuple[float, float, float]:
    """
    Parametric pear / teardrop outline. t ∈ [0, 2π).
    Returns (local_x, local_y, outward_azimuth) in a frame centred on the gem.
    The pointed end is at +X, the rounded end at -X.
    """
    # Pear: blend circle (rounded half) with a cusp (pointed half)
    if t <= math.pi:
        # Rounded half: semi-ellipse
        lx = -half_length * math.cos(t)
        ly =  half_width  * math.sin(t)
    else:
        # Pointed half: narrowing toward +X
        s  = t - math.pi
        lx = half_length * math.cos(math.pi - s)
        ly = half_width  * math.sin(math.pi - s) * (1.0 - s / math.pi) ** 0.6

    azimuth = math.atan2(ly, lx)
    return lx, ly, azimuth


def _pear_waypoints(gem_radius: float, gem_height: float) -> List[Pose]:
    """Generate the full toolpath for a Pear cut."""
    lw_ratio     = 1.60
    pav_angle    = math.radians(40.2)
    crown_angle  = math.radians(34.0)
    table_pct    = 0.58
    depth_pct    = 0.61
    n_facets_half = 7                   # facets per symmetric half ≈ 14 total per zone

    R_minor = gem_radius                # half-width
    R_major = gem_radius * lw_ratio     # half-length
    H = gem_height

    total_depth    = H * depth_pct
    crown_depth    = total_depth * 0.35
    pavilion_depth = total_depth - crown_depth

    z_girdle = MACHINE_Z_TOP
    z_culet  = MACHINE_Z_TOP - pavilion_depth
    z_table  = MACHINE_Z_TOP + crown_depth

    waypoints: List[Pose] = []
    n_outline = n_facets_half * 2       # angular divisions around outline

    def outline_pt(k):
        t = k * 2.0 * math.pi / n_outline
        lx, ly, az = _pear_outline(t, R_major, R_minor)
        wx = MACHINE_X + lx
        wy = MACHINE_Y + ly
        return wx, wy, az

    # Pavilion: sweep each girdle segment inward to culet
    for k in range(n_outline):
        wx0, wy0, az0 = outline_pt(k)
        wx1, wy1, az1 = outline_pt((k + 1) % n_outline)

        contact_pts: List[Pose] = []
        for i in range(SWEEP_PTS):
            t  = i / max(SWEEP_PTS - 1, 1)
            # Interpolate along girdle edge AND move radially inward
            r_frac = 1.0 - t * 0.95       # from girdle to near-culet
            wx = MACHINE_X + (wx0 - MACHINE_X) * (1 - t) * r_frac + (wx1 - MACHINE_X) * t * r_frac
            wy = MACHINE_Y + (wy0 - MACHINE_Y) * (1 - t) * r_frac + (wy1 - MACHINE_Y) * t * r_frac
            az = az0 + t * (az1 - az0)
            p = _ee_pose_for_gem_contact(wx, wy, z_girdle, pav_angle, az)
            contact_pts.append(p)

        if contact_pts:
            waypoints += _interpolate_poses(_lifted_pose(contact_pts[0]),
                                            contact_pts[0], APPROACH_PTS)
            waypoints += contact_pts
            waypoints += _interpolate_poses(contact_pts[-1],
                                            _lifted_pose(contact_pts[-1]), APPROACH_PTS)

    # Crown: same outline, sweep from girdle toward table radius
    table_R_minor = R_minor * table_pct
    table_R_major = R_major * table_pct

    for k in range(n_outline):
        wx0, wy0, az0 = outline_pt(k)
        wx1, wy1, az1 = outline_pt((k + 1) % n_outline)

        contact_pts = []
        for i in range(SWEEP_PTS):
            t  = i / max(SWEEP_PTS - 1, 1)
            r_frac = 1.0 - t * 0.9
            wx = MACHINE_X + (wx0 - MACHINE_X) * (1 - t) * r_frac + (wx1 - MACHINE_X) * t * r_frac
            wy = MACHINE_Y + (wy0 - MACHINE_Y) * (1 - t) * r_frac + (wy1 - MACHINE_Y) * t * r_frac
            az = az0 + t * (az1 - az0)
            p = _ee_pose_for_gem_contact(wx, wy, z_table, crown_angle, az)
            contact_pts.append(p)

        if contact_pts:
            waypoints += _interpolate_poses(_lifted_pose(contact_pts[0]),
                                            contact_pts[0], APPROACH_PTS)
            waypoints += contact_pts
            waypoints += _interpolate_poses(contact_pts[-1],
                                            _lifted_pose(contact_pts[-1]), APPROACH_PTS)

    return waypoints


# ---------------------------------------------------------------------------
# Marquise Cut
# ---------------------------------------------------------------------------

def _marquise_outline(t: float, half_length: float, half_width: float
                      ) -> Tuple[float, float, float]:
    """
    Parametric marquise (boat/eye) outline. t ∈ [0, 2π).
    Two opposing points at ±half_length along X; widest at Y = ±half_width at X=0.
    Uses two circular arcs joined at the tips.
    """
    # Radius of the arcs
    R_arc = (half_length**2 + half_width**2) / (2.0 * half_width)
    theta_half = math.asin(half_length / R_arc)

    if t < math.pi:
        # Upper arc
        angle = -theta_half + t / math.pi * 2.0 * theta_half
        lx =  R_arc * math.sin(angle)
        ly =  R_arc * math.cos(angle) - (R_arc - half_width)
    else:
        # Lower arc (mirror)
        s  = t - math.pi
        angle = -theta_half + s / math.pi * 2.0 * theta_half
        lx =  R_arc * math.sin(angle)
        ly = -(R_arc * math.cos(angle) - (R_arc - half_width))

    azimuth = math.atan2(ly, lx)
    return lx, ly, azimuth


def _marquise_waypoints(gem_radius: float, gem_height: float) -> List[Pose]:
    """Generate the full toolpath for a Marquise cut."""
    lw_ratio      = 2.0
    pav_angle     = math.radians(40.0)
    crown_angle   = math.radians(34.25)
    table_pct     = 0.59
    depth_pct     = 0.605
    n_outline     = 16                  # facet divisions

    R_minor = gem_radius
    R_major = gem_radius * lw_ratio
    H = gem_height

    total_depth    = H * depth_pct
    crown_depth    = total_depth * 0.35
    pavilion_depth = total_depth - crown_depth

    z_girdle = MACHINE_Z_TOP
    z_table  = MACHINE_Z_TOP + crown_depth

    waypoints: List[Pose] = []

    def outline_pt(k):
        t = k * 2.0 * math.pi / n_outline
        lx, ly, az = _marquise_outline(t, R_major, R_minor)
        return MACHINE_X + lx, MACHINE_Y + ly, az

    for zone_z, zone_angle in [(z_girdle, pav_angle), (z_table, crown_angle)]:
        for k in range(n_outline):
            wx0, wy0, az0 = outline_pt(k)
            wx1, wy1, az1 = outline_pt((k + 1) % n_outline)

            contact_pts = []
            for i in range(SWEEP_PTS):
                t  = i / max(SWEEP_PTS - 1, 1)
                r_frac = 1.0 - t * 0.92
                wx = MACHINE_X + (wx0 - MACHINE_X) * (1 - t) * r_frac + (wx1 - MACHINE_X) * t * r_frac
                wy = MACHINE_Y + (wy0 - MACHINE_Y) * (1 - t) * r_frac + (wy1 - MACHINE_Y) * t * r_frac
                az = az0 + t * (az1 - az0)
                p = _ee_pose_for_gem_contact(wx, wy, zone_z, zone_angle, az)
                contact_pts.append(p)

            if contact_pts:
                waypoints += _interpolate_poses(_lifted_pose(contact_pts[0]),
                                                contact_pts[0], APPROACH_PTS)
                waypoints += contact_pts
                waypoints += _interpolate_poses(contact_pts[-1],
                                                _lifted_pose(contact_pts[-1]), APPROACH_PTS)

    return waypoints


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------

class ToolpathGenerator:
    """Public interface used by the executor node."""

    def __init__(self, gem_radius: float = 0.01, gem_height: float = 0.02):
        self.gem_radius = gem_radius
        self.gem_height = gem_height

    # ------------------------------------------------------------------
    # Individual cut generators (kept for backward compat)
    # ------------------------------------------------------------------

    def generate_round_brilliant_cut(self, num_points: int = 100) -> List[Pose]:
        """Generate Round Brilliant toolpath (num_points is a hint, ignored internally)."""
        return _round_brilliant_waypoints(self.gem_radius, self.gem_height)

    def generate_pear_cut(self, num_points: int = 120) -> List[Pose]:
        """Generate Pear cut toolpath."""
        return _pear_waypoints(self.gem_radius, self.gem_height)

    def generate_marquise_cut(self, num_points: int = 120) -> List[Pose]:
        """Generate Marquise cut toolpath."""
        return _marquise_waypoints(self.gem_radius, self.gem_height)

    def generate_cut(self, cut_type: str, num_points: int = 100) -> List[Pose]:
        """
        Generate toolpath for the specified cut type.

        Parameters
        ----------
        cut_type  : one of "round_brilliant", "pear", "marquise"
        num_points: ignored (kept for API compatibility)

        Returns
        -------
        List[Pose] — full facet-by-facet toolpath
        """
        if cut_type == "round_brilliant":
            return self.generate_round_brilliant_cut(num_points)
        elif cut_type == "pear":
            return self.generate_pear_cut(num_points)
        elif cut_type == "marquise":
            return self.generate_marquise_cut(num_points)
        else:
            raise ValueError(
                f"Unknown cut type: {cut_type!r}. "
                "Must be one of: round_brilliant, pear, marquise"
            )

    # ------------------------------------------------------------------
    # Safe approach / retreat poses
    # ------------------------------------------------------------------

    def get_safe_start_pose(self) -> Pose:
        """
        Safe approach position above the faceting machine.
        The tool is held level (pitch = π/2 → X-axis points down) so the gem
        tip is directly below the ee_tool origin.
        """
        ee_x = MACHINE_X
        ee_y = MACHINE_Y
        ee_z = MACHINE_Z_TOP + 0.12    # 12 cm above grinding surface
        return make_pose(ee_x, ee_y, ee_z, roll=0.0, pitch=math.pi / 2, yaw=0.0)

    def get_safe_retreat_pose(self) -> Pose:
        """Safe retreat pose (same as start)."""
        return self.get_safe_start_pose()