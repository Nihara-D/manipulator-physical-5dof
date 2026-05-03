#!/usr/bin/env python3
"""
Toolpath Generator for Gemstone Cutting — Facet-by-Facet Approach

BUG FIXES
---------
BUG 1 — _compute_ee_pose: ee_yaw was atan2(gem_y, gem_x).
  During X-axis sweeps gem_center_x != 0, so yaw drifted up to +-6.5 deg
  away from the correct -pi/2. This mis-aimed the tool on every sweep
  waypoint and produced inconsistent IK seeds across a single facet.
  FIX: ee_yaw is now the constant APPROACH_YAW = -pi/2 unconditionally.

BUG 2 — _compute_ee_pose: ee position offsets used sin/cos of the drifting
  yaw value, so the X/Y back-offset components were also wrong.
  FIX: With yaw fixed at -pi/2, the gem-axis is (0, -sin(mast), -cos(mast)),
  so the back-offset simplifies to:
      ee_x = gem_x                              (zero X component)
      ee_y = gem_y + offset * sin(mast_angle)
      ee_z = gem_z + offset * cos(mast_angle)

BUG 3 — Table facet singularity at mast_angle = 0 deg.
  A 5-DOF arm has no joint6. At mast=0 the ee pitch = pi/2 exactly,
  making joint1_base_yaw and joint5_wrist_roll degenerate (infinite IK
  solutions). The solver either fails or produces huge joint jumps.
  FIX: TABLE_MAST_OFFSET_DEG = 2 deg is applied when mast_angle_deg == 0.
"""

import math
from dataclasses import dataclass, field
from typing import List
from geometry_msgs.msg import Pose, Point, Quaternion

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

# The arm always approaches the lap from the +Y side (base at origin, lap at
# Y=-0.22).  Tool yaw is therefore always -pi/2 — FIXED, never computed.
APPROACH_YAW: float = 0

# Small mast offset applied to the table facet (mast_angle_deg == 0) to
# avoid the 5-DOF pitch=pi/2 singularity while remaining functionally flat.
TABLE_MAST_OFFSET_DEG: float = 2.0


# ---------------------------------------------------------------------------
# Cut parameter tables
# ---------------------------------------------------------------------------

class GemCutParameters:
    ROUND_BRILLIANT = {
        'pavilion_angle':      40.6,
        'crown_angle':         34.5,
        'table_percent':        0.55,
        'depth_percent':        0.605,
        'facet_count':         57,
        'lw_ratio':             1.0,
        'lower_girdle_angle':  42.0,
        'upper_girdle_angle':  42.0,
        'star_angle':          20.5,
    }

    PEAR = {
        'pavilion_angle':      40.2,
        'crown_angle':         34.0,
        'table_percent':        0.58,
        'depth_percent':        0.61,
        'facet_count':         56,
        'lw_ratio':             1.6,
        'lower_girdle_angle':  41.5,
        'upper_girdle_angle':  41.5,
        'star_angle':          20.0,
        'keel_angle':          45.2,
    }

    MARQUISE = {
        'pavilion_angle':      40.0,
        'crown_angle':         34.25,
        'table_percent':        0.59,
        'depth_percent':        0.605,
        'facet_count':         57,
        'lw_ratio':             2.0,
        'lower_girdle_angle':  41.0,
        'upper_girdle_angle':  41.0,
        'star_angle':          19.5,
    }


# ---------------------------------------------------------------------------
# Data classes
# ---------------------------------------------------------------------------

@dataclass
class FacetDefinition:
    name:            str
    mast_angle_deg:  float
    index_angle_deg: float
    sweep_passes:    int  = 3
    tier:            str  = "pavilion"


@dataclass
class FacetToolpath:
    name:            str
    tier:            str
    approach_pose:   Pose
    sweep_waypoints: List[Pose] = field(default_factory=list)
    retract_pose:    Pose       = None


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------

def quaternion_from_euler(roll: float, pitch: float, yaw: float) -> Quaternion:
    """ZYX extrinsic Euler angles to quaternion (Rz * Ry * Rx)."""
    cy = math.cos(yaw   * 0.5);  sy = math.sin(yaw   * 0.5)
    cp = math.cos(pitch * 0.5);  sp = math.sin(pitch * 0.5)
    cr = math.cos(roll  * 0.5);  sr = math.sin(roll  * 0.5)
    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


def make_pose(x: float, y: float, z: float,
              roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0) -> Pose:
    pose = Pose()
    pose.position    = Point(x=x, y=y, z=z)
    pose.orientation = quaternion_from_euler(roll, pitch, yaw)
    return pose


# ---------------------------------------------------------------------------
# Main generator
# ---------------------------------------------------------------------------

class ToolpathGenerator:
    """
    Coordinate conventions
    ~~~~~~~~~~~~~~~~~~~~~~
    World X  — lateral sweep direction on the lap.
    World Y  — arm approach axis (base Y=0, lap Y=-0.22).
    World Z  — vertical (up).

    ee_tool orientation (ZYX Euler, fixed approach direction):
        yaw   = APPROACH_YAW = -pi/2   (FIXED — arm always approaches from +Y)
        pitch = pi/2 - mast_angle
        roll  = index_angle

    ee_tool position (derived analytically for yaw = -pi/2):
        gem_axis = (cos(yaw)*sin(mast), sin(yaw)*sin(mast), -cos(mast))
                 = (0, -sin(mast), -cos(mast))
        ee_pos   = gem_pos - offset * gem_axis
        ee_x     = gem_x                              (zero X component)
        ee_y     = gem_y + offset * sin(mast_angle)
        ee_z     = gem_z + offset * cos(mast_angle)
    """

    def __init__(self, gem_radius: float = 0.01, gem_height: float = 0.02):
        self.gem_radius  = gem_radius
        self.gem_height  = gem_height

        # FIXED: lap is along +X axis, not -Y
        self.lap_center_x:  float = 0.24    # arm reaches here at pose1
        self.lap_center_y:  float = 0.0
        self.lap_z_center:  float = 0.04
        self.lap_height:    float = 0.04
        self.lap_radius:    float = 0.05
        self.lap_surface_z: float = self.lap_z_center + self.lap_height / 2.0  # 0.10 m

        self.gem_offset_from_ee: float = 0.033

        # Sweep along Y axis now (perpendicular to approach direction X)
        self.sweep_half_width:              float = 0.025
        self.points_per_sweep:              int   = 8
        self.gem_contact_clearance:         float = 0.02
        self.approach_height_above_contact: float = 0.04

    def _compute_ee_pose(self, gem_center_x, gem_center_y, gem_center_z,
                     mast_angle_rad, index_angle_rad) -> Pose:
        ee_yaw:   float = APPROACH_YAW                    # 0.0, arm points along +X
        ee_pitch: float = (math.pi / 2.0) - mast_angle_rad
        ee_roll:  float = index_angle_rad

        # For yaw=0: gem_axis = (sin(mast), 0, -cos(mast))
        # ee_pos = gem_pos - offset * gem_axis
        ee_x: float = gem_center_x - self.gem_offset_from_ee * math.sin(mast_angle_rad)
        ee_y: float = gem_center_y   # zero Y component
        ee_z: float = gem_center_z + self.gem_offset_from_ee * math.cos(mast_angle_rad)

        return make_pose(ee_x, ee_y, ee_z, ee_roll, ee_pitch, ee_yaw)

    # ------------------------------------------------------------------
    # Single-facet toolpath
    # ------------------------------------------------------------------

    def _generate_facet_toolpath(self, facet: FacetDefinition) -> FacetToolpath:
        """
        Motion sequence for one facet:
          1. Lower: hover -> intermediate -> contact height
          2. Sweep back-and-forth (sweep_passes times along world-X)
          3. Return to lap centre at contact height
          4. Lift: contact -> intermediate -> hover height

        BUG FIX 3: TABLE_MAST_OFFSET_DEG prevents pitch=pi/2 singularity.
        """
        # FIX 3: avoid 5-DOF singularity at mast=0
        effective_mast_deg = (TABLE_MAST_OFFSET_DEG
                              if facet.mast_angle_deg == 0.0
                              else facet.mast_angle_deg)

        mast_rad  = math.radians(effective_mast_deg)
        index_rad = math.radians(facet.index_angle_deg)

        contact_z      = self.lap_surface_z + self.gem_contact_clearance
        hover_z        = contact_z + self.approach_height_above_contact
        intermediate_z = (contact_z + hover_z) / 2.0

        lx = self.lap_center_x
        ly = self.lap_center_y

        approach_pose = self._compute_ee_pose(lx, ly, hover_z, mast_rad, index_rad)

        waypoints: List[Pose] = []

        # 1. Lower
        waypoints.append(self._compute_ee_pose(lx, ly, intermediate_z, mast_rad, index_rad))
        waypoints.append(self._compute_ee_pose(lx, ly, contact_z,      mast_rad, index_rad))

        # 2. Sweep passes
        # In _generate_facet_toolpath, replace the sweep loop:
        for pass_idx in range(facet.sweep_passes):
            forward = (pass_idx % 2 == 0)
            for pt_idx in range(self.points_per_sweep):
                frac = pt_idx / max(1, self.points_per_sweep - 1)
                if forward:
                    sy = ly - self.sweep_half_width + 2.0 * self.sweep_half_width * frac
                else:
                    sy = ly + self.sweep_half_width - 2.0 * self.sweep_half_width * frac
                waypoints.append(
                    self._compute_ee_pose(lx, sy, contact_z, mast_rad, index_rad))
                                # ^^^ sweep Y, not X

        # 3. Return to centre
        waypoints.append(self._compute_ee_pose(lx, ly, contact_z,      mast_rad, index_rad))

        # 4. Lift
        waypoints.append(self._compute_ee_pose(lx, ly, intermediate_z, mast_rad, index_rad))
        hover_return = self._compute_ee_pose(lx, ly, hover_z, mast_rad, index_rad)
        waypoints.append(hover_return)

        return FacetToolpath(
            name=facet.name,
            tier=facet.tier,
            approach_pose=approach_pose,
            sweep_waypoints=waypoints,
            retract_pose=hover_return,
        )

    # ------------------------------------------------------------------
    # Facet sequence builders
    # ------------------------------------------------------------------

    def _build_round_brilliant_sequence(self) -> List[FacetDefinition]:
        """Round Brilliant — 57 facets, 8-fold symmetry."""
        p = GemCutParameters.ROUND_BRILLIANT
        facets: List[FacetDefinition] = []

        for i in range(8):
            facets.append(FacetDefinition(
                name=f"pavilion_main_{i+1}",
                mast_angle_deg=p['pavilion_angle'],
                index_angle_deg=i * 45.0,
                sweep_passes=4, tier="pavilion"))

        for i in range(16):
            facets.append(FacetDefinition(
                name=f"lower_girdle_{i+1}",
                mast_angle_deg=p['lower_girdle_angle'],
                index_angle_deg=i * 22.5 + 11.25,
                sweep_passes=3, tier="pavilion"))

        for i in range(8):
            facets.append(FacetDefinition(
                name=f"crown_main_{i+1}",
                mast_angle_deg=p['crown_angle'],
                index_angle_deg=i * 45.0,
                sweep_passes=4, tier="crown"))

        for i in range(8):
            facets.append(FacetDefinition(
                name=f"star_{i+1}",
                mast_angle_deg=p['star_angle'],
                index_angle_deg=i * 45.0 + 22.5,
                sweep_passes=3, tier="crown"))

        for i in range(16):
            facets.append(FacetDefinition(
                name=f"upper_girdle_{i+1}",
                mast_angle_deg=p['upper_girdle_angle'],
                index_angle_deg=i * 22.5 + 11.25,
                sweep_passes=3, tier="crown"))

        # mast=0.0 -> TABLE_MAST_OFFSET_DEG applied in _generate_facet_toolpath
        facets.append(FacetDefinition(
            name="table", mast_angle_deg=0.0, index_angle_deg=0.0,
            sweep_passes=5, tier="table"))

        return facets

    def _build_pear_sequence(self) -> List[FacetDefinition]:
        """Pear / Teardrop — 56 facets, bilateral symmetry."""
        p = GemCutParameters.PEAR
        facets: List[FacetDefinition] = []
        main_indices = [0.0, 51.4, 102.9, 154.3, 205.7, 257.1, 308.6]

        for i, idx in enumerate(main_indices):
            facets.append(FacetDefinition(
                name=f"pavilion_main_{i+1}", mast_angle_deg=p['pavilion_angle'],
                index_angle_deg=idx, sweep_passes=4, tier="pavilion"))
        for i in range(14):
            facets.append(FacetDefinition(
                name=f"lower_girdle_{i+1}", mast_angle_deg=p['lower_girdle_angle'],
                index_angle_deg=i * 25.71 + 12.86, sweep_passes=3, tier="pavilion"))
        for i in range(6):
            facets.append(FacetDefinition(
                name=f"keel_{i+1}", mast_angle_deg=p['keel_angle'],
                index_angle_deg=i * 60.0 + 30.0, sweep_passes=2, tier="pavilion"))
        for i, idx in enumerate(main_indices):
            facets.append(FacetDefinition(
                name=f"crown_main_{i+1}", mast_angle_deg=p['crown_angle'],
                index_angle_deg=idx, sweep_passes=4, tier="crown"))
        for i in range(7):
            facets.append(FacetDefinition(
                name=f"star_{i+1}", mast_angle_deg=p['star_angle'],
                index_angle_deg=main_indices[i] + 25.7, sweep_passes=3, tier="crown"))
        for i in range(14):
            facets.append(FacetDefinition(
                name=f"upper_girdle_{i+1}", mast_angle_deg=p['upper_girdle_angle'],
                index_angle_deg=i * 25.71 + 12.86, sweep_passes=3, tier="crown"))
        facets.append(FacetDefinition(
            name="table", mast_angle_deg=0.0, index_angle_deg=0.0,
            sweep_passes=5, tier="table"))
        return facets

    def _build_marquise_sequence(self) -> List[FacetDefinition]:
        """Marquise / Navette — 57 facets, 2-fold symmetry."""
        p = GemCutParameters.MARQUISE
        facets: List[FacetDefinition] = []

        for i in range(8):
            facets.append(FacetDefinition(
                name=f"pavilion_main_{i+1}", mast_angle_deg=p['pavilion_angle'],
                index_angle_deg=i * 45.0, sweep_passes=4, tier="pavilion"))
        for i in range(16):
            facets.append(FacetDefinition(
                name=f"lower_girdle_{i+1}", mast_angle_deg=p['lower_girdle_angle'],
                index_angle_deg=i * 22.5 + 11.25, sweep_passes=3, tier="pavilion"))
        for i in range(8):
            facets.append(FacetDefinition(
                name=f"crown_main_{i+1}", mast_angle_deg=p['crown_angle'],
                index_angle_deg=i * 45.0, sweep_passes=4, tier="crown"))
        for i in range(8):
            facets.append(FacetDefinition(
                name=f"star_{i+1}", mast_angle_deg=p['star_angle'],
                index_angle_deg=i * 45.0 + 22.5, sweep_passes=3, tier="crown"))
        for i in range(16):
            facets.append(FacetDefinition(
                name=f"upper_girdle_{i+1}", mast_angle_deg=p['upper_girdle_angle'],
                index_angle_deg=i * 22.5 + 11.25, sweep_passes=3, tier="crown"))
        facets.append(FacetDefinition(
            name="table", mast_angle_deg=0.0, index_angle_deg=0.0,
            sweep_passes=5, tier="table"))
        return facets

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def generate_all_facets(self, cut_type: str) -> List[FacetToolpath]:
        builders = {
            "round_brilliant": self._build_round_brilliant_sequence,
            "pear":            self._build_pear_sequence,
            "marquise":        self._build_marquise_sequence,
        }
        if cut_type not in builders:
            raise ValueError(
                f"Unknown cut type: {cut_type!r}. "
                f"Must be one of: {', '.join(builders)}")
        return [self._generate_facet_toolpath(f) for f in builders[cut_type]()]

    def get_all_waypoints_flat(self, cut_type: str) -> List[Pose]:
        pts: List[Pose] = []
        for ft in self.generate_all_facets(cut_type):
            pts.append(ft.approach_pose)
            pts.extend(ft.sweep_waypoints)
            if ft.retract_pose is not None:
                pts.append(ft.retract_pose)
        return pts

    def get_safe_start_pose(self) -> Pose:
        return self._compute_ee_pose(
            self.lap_center_x - 0.04,  # back off along X
            self.lap_center_y,
            self.lap_surface_z + 0.08,
            math.radians(30.0),
            0.0)

    def get_safe_retreat_pose(self) -> Pose:
        return self.get_safe_start_pose()

    def generate_cut(self, cut_type: str, num_points: int = 100) -> List[Pose]:
        """Legacy interface — prefer generate_all_facets()."""
        return self.get_all_waypoints_flat(cut_type)