#!/usr/bin/env python3
"""
Toolpath Generator for Gemstone Cutting — Facet-by-Facet Approach

Generates cutting trajectories that simulate real-world faceting operations
on a fixed horizontal lap (cutting wheel).  The gem is mounted on the robot's
end effector and pressed against the lap at precise angles for every facet.

Theory of Operation
-------------------
In gemstone faceting two primary parameters control each cut:

  1. **Mast Angle** – Tilt of the gem axis from vertical.
     0° → gem axis vertical → table facet (flat on the lap).
     90° → gem axis horizontal → girdle facet (edge on the lap).
     Pavilion mains ≈ 40-41°; crown mains ≈ 34-35°.

  2. **Index Position** – Rotation of the gem around its own axis (0-360°).
     Selects *which* facet location around the circumference is being ground.
     For the round brilliant with 8-fold symmetry the indices are 0°, 45°,
     90° … 315° for the mains, with intermediate positions for girdle and
     star facets.

For every facet the robot:
  a) Positions the gem above the lap at the correct mast angle and index.
  b) Lowers the gem to simulated contact height.
  c) Sweeps the gem laterally across the lap (multiple grinding passes).
  d) Lifts the gem off the lap.
  e) Rotates (re-indexes) to the next facet position.

Supported cut types:
  - Round Brilliant  (57 facets)
  - Pear / Teardrop  (56 facets)
  - Marquise / Navette (57 facets)
"""

import math
from dataclasses import dataclass, field
from typing import List, Tuple
from geometry_msgs.msg import Pose, Point, Quaternion


# ---------------------------------------------------------------------------
# Cut parameter tables
# ---------------------------------------------------------------------------

class GemCutParameters:
    """Industry-standard parameters for each supported cut type.

    Angles are in **degrees** for readability; they are converted to radians
    inside the toolpath generator at point-of-use.

    *_girdle_angle and star_angle are derived empirically from GIA
    recommendations and common faceting diagrams.
    """

    ROUND_BRILLIANT = {
        'pavilion_angle': 40.6,           # GIA pavilion main angle (deg)
        'crown_angle': 34.5,              # GIA crown main / bezel angle (deg)
        'table_percent': 0.55,            # Average of 53-58 %
        'depth_percent': 0.605,           # Average of 59-62 %
        'facet_count': 57,
        'lw_ratio': 1.0,
        # Tier-specific cutting angles
        'lower_girdle_angle': 42.0,       # Slightly steeper than pavilion mains
        'upper_girdle_angle': 42.0,       # Steeper than crown mains
        'star_angle': 20.5,              # Shallow angle connecting table → crown mains
    }

    PEAR = {
        'pavilion_angle': 40.2,
        'crown_angle': 34.0,
        'table_percent': 0.58,            # Average of 53-63 %
        'depth_percent': 0.61,            # Average of 58-64 %
        'facet_count': 56,
        'lw_ratio': 1.6,                 # Average of 1.45-1.75
        'lower_girdle_angle': 41.5,
        'upper_girdle_angle': 41.5,
        'star_angle': 20.0,
        'keel_angle': 45.2,              # Extra-steep facets at the pointed end
    }

    MARQUISE = {
        'pavilion_angle': 40.0,
        'crown_angle': 34.25,            # Average of 33.5-35.0°
        'table_percent': 0.59,            # Average of 53-65 %
        'depth_percent': 0.605,           # Average of 58-63 %
        'facet_count': 57,
        'lw_ratio': 2.0,                 # Average of 1.80-2.20
        'lower_girdle_angle': 41.0,
        'upper_girdle_angle': 41.0,
        'star_angle': 19.5,
    }


# ---------------------------------------------------------------------------
# Data classes
# ---------------------------------------------------------------------------

@dataclass
class FacetDefinition:
    """Specification of a single facet to be cut.

    Attributes
    ----------
    name : str
        Human-readable label, e.g. ``"pavilion_main_3"``.
    mast_angle_deg : float
        Mast angle in degrees (0 = vertical / table, 90 = horizontal / girdle).
    index_angle_deg : float
        Gem-axis rotation in degrees (0-360).
    sweep_passes : int
        Number of back-and-forth grinding passes on the lap.
    tier : str
        ``"pavilion"``, ``"crown"``, or ``"table"`` — used for grouping and
        visualisation colours.
    """
    name: str
    mast_angle_deg: float
    index_angle_deg: float
    sweep_passes: int = 3
    tier: str = "pavilion"


@dataclass
class FacetToolpath:
    """Complete motion plan for cutting a single facet.

    Attributes
    ----------
    name : str
        Same label as the originating ``FacetDefinition``.
    tier : str
        ``"pavilion"`` / ``"crown"`` / ``"table"``.
    approach_pose : Pose
        Hover position above the lap at the correct mast angle + index.
        Reached via a point-to-point move.
    sweep_waypoints : list[Pose]
        Ordered waypoints for the Cartesian path: lower → sweep passes → lift.
    retract_pose : Pose | None
        Hover position to return to after the sweep (mirrors approach_pose).
    """
    name: str
    tier: str
    approach_pose: Pose
    sweep_waypoints: List[Pose] = field(default_factory=list)
    retract_pose: Pose = None


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------

def quaternion_from_euler(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Convert Euler angles (ZYX extrinsic convention) to a quaternion.

    Rotation order: Rz(yaw) · Ry(pitch) · Rx(roll).
    """
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


def make_pose(x: float, y: float, z: float,
              roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0) -> Pose:
    """Create a ``Pose`` message from position and ZYX Euler angles."""
    pose = Pose()
    pose.position = Point(x=x, y=y, z=z)
    pose.orientation = quaternion_from_euler(roll, pitch, yaw)
    return pose


# ---------------------------------------------------------------------------
# Main generator
# ---------------------------------------------------------------------------

class ToolpathGenerator:
    """Produces facet-by-facet toolpaths for the gem cutting robot.

    The gemstone sits on the end effector (``ee_tool``), extending 0.033 m
    along the ee_tool X axis.  The faceting machine / lap is a fixed
    horizontal cylinder in the world frame.

    Coordinate conventions
    ~~~~~~~~~~~~~~~~~~~~~~
    * World X — lateral (sweep direction during grinding).
    * World Y — arm approach axis.  Base is at Y = 0, lap at Y = −0.15.
    * World Z — vertical (up).

    The arm approaches the lap from the +Y side (``joint1_base_yaw ≈ −π/2``).

    Mapping facet parameters → ee_tool orientation (ZYX Euler)
    ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    * **yaw**   = −π/2   (fixed approach direction toward −Y)
    * **pitch** = π/2 − mast_angle   (tilt gem axis from horizontal)
    * **roll**  = index_angle   (rotate gem around its own axis)
    """

    def __init__(self, gem_radius: float = 0.01, gem_height: float = 0.02):
        """
        Args:
            gem_radius: Radius of the gemstone in metres (default 1 cm).
            gem_height: Height of the gemstone in metres (default 2 cm).
        """
        self.gem_radius = gem_radius
        self.gem_height = gem_height

        # ----- Lap (faceting machine) geometry -----
        # From spawn_scene.py: CYLINDER at (0, −0.15, 0.03), height 0.06 m, radius 0.05 m
        self.lap_center_x = 0.0
        self.lap_center_y = -0.15
        self.lap_z_center = 0.03              # Cylinder centre-of-mass z
        self.lap_height = 0.06
        self.lap_radius = 0.05
        # Top grinding surface of the lap
        self.lap_surface_z = self.lap_z_center + self.lap_height / 2  # 0.06 m

        # ----- Tool geometry -----
        # From URDF: gem_joint origin is (0.033, 0, 0) relative to ee_tool
        self.gem_offset_from_ee = 0.033       # metres along ee_tool X axis

        # ----- Fixed approach direction -----
        # Robot base at origin, arm extends toward −Y to reach the lap
        self.approach_yaw = -math.pi / 2

        # ----- Sweep / grinding parameters -----
        self.sweep_half_width = 0.025         # 2.5 cm each side → 5 cm total sweep
        self.points_per_sweep = 8             # Waypoints per single sweep direction
        # Height of gem centre above the lap surface during simulated contact.
        # Set above the MoveIt collision-padding envelope (≈ 1 cm) so the
        # Cartesian path planner does not reject the trajectory.
        self.gem_contact_clearance = 0.02     # 2 cm above physical lap surface
        # Distance the gem lifts between contact and approach hover
        self.approach_height_above_contact = 0.04  # 4 cm above contact height

    # ------------------------------------------------------------------
    # Pose computation
    # ------------------------------------------------------------------

    def _compute_ee_pose(self,
                         gem_center_x: float,
                         gem_center_y: float,
                         gem_center_z: float,
                         mast_angle_rad: float,
                         index_angle_rad: float) -> Pose:
        """Compute the ``ee_tool`` Cartesian pose for a given gem position and facet angles.

        The gem axis direction in the world frame (for an approach from +Y
        toward −Y) is::

            gem_axis = (0, −sin(mast_angle), −cos(mast_angle))

        The ``ee_tool`` origin sits *behind* the gem along this axis at a
        distance of ``gem_offset_from_ee``.

        ZYX Euler angles::

            yaw   = −π/2               (approach toward −Y)
            pitch = π/2 − mast_angle   (tilt from horizontal)
            roll  = index_angle        (gem rotation around its own axis)

        Args:
            gem_center_x/y/z: Gem centre in world frame (metres).
            mast_angle_rad:   Mast angle in radians.
            index_angle_rad:  Index rotation in radians.

        Returns:
            ``Pose`` message for the ee_tool.
        """
        # Gem axis direction (== ee_tool X axis in world frame)
        gem_axis_y = -math.sin(mast_angle_rad)
        gem_axis_z = -math.cos(mast_angle_rad)

        # ee_tool origin = gem_centre − offset · gem_axis_direction
        ee_x = gem_center_x  # gem_axis_x is always 0 for our approach
        ee_y = gem_center_y - self.gem_offset_from_ee * gem_axis_y
        ee_z = gem_center_z - self.gem_offset_from_ee * gem_axis_z

        ee_roll = index_angle_rad
        ee_pitch = (math.pi / 2.0) - mast_angle_rad
        ee_yaw = self.approach_yaw

        return make_pose(ee_x, ee_y, ee_z, ee_roll, ee_pitch, ee_yaw)

    # ------------------------------------------------------------------
    # Single-facet toolpath
    # ------------------------------------------------------------------

    def _generate_facet_toolpath(self, facet: FacetDefinition) -> FacetToolpath:
        """Build the full motion sequence for grinding one facet.

        Sequence produced inside ``sweep_waypoints``:
          1. Lower from intermediate height to contact height.
          2. Sweep back-and-forth across the lap (``sweep_passes`` times).
          3. Return to lap centre at contact height.
          4. Lift back to intermediate then hover height.

        ``approach_pose`` and ``retract_pose`` are at hover height so the
        executor can reach them with a point-to-point planner.
        """
        mast_rad = math.radians(facet.mast_angle_deg)
        index_rad = math.radians(facet.index_angle_deg)

        contact_z = self.lap_surface_z + self.gem_contact_clearance
        hover_z = contact_z + self.approach_height_above_contact
        intermediate_z = (contact_z + hover_z) / 2.0

        # -- Approach / retract pose (hover) --
        approach_pose = self._compute_ee_pose(
            self.lap_center_x, self.lap_center_y, hover_z,
            mast_rad, index_rad)

        waypoints: List[Pose] = []

        # 1. Lower: hover → intermediate → contact
        waypoints.append(self._compute_ee_pose(
            self.lap_center_x, self.lap_center_y, intermediate_z,
            mast_rad, index_rad))
        waypoints.append(self._compute_ee_pose(
            self.lap_center_x, self.lap_center_y, contact_z,
            mast_rad, index_rad))

        # 2. Sweep passes across the lap surface
        for pass_idx in range(facet.sweep_passes):
            forward = (pass_idx % 2 == 0)
            for point_idx in range(self.points_per_sweep):
                fraction = point_idx / max(1, self.points_per_sweep - 1)
                if forward:
                    sweep_offset = (
                        -self.sweep_half_width
                        + 2.0 * self.sweep_half_width * fraction
                    )
                else:
                    sweep_offset = (
                        self.sweep_half_width
                        - 2.0 * self.sweep_half_width * fraction
                    )
                waypoints.append(self._compute_ee_pose(
                    self.lap_center_x + sweep_offset,
                    self.lap_center_y,
                    contact_z,
                    mast_rad, index_rad))

        # 3. Return to centre at contact height
        waypoints.append(self._compute_ee_pose(
            self.lap_center_x, self.lap_center_y, contact_z,
            mast_rad, index_rad))

        # 4. Lift: contact → intermediate → hover
        waypoints.append(self._compute_ee_pose(
            self.lap_center_x, self.lap_center_y, intermediate_z,
            mast_rad, index_rad))
        hover_return = self._compute_ee_pose(
            self.lap_center_x, self.lap_center_y, hover_z,
            mast_rad, index_rad)
        waypoints.append(hover_return)

        return FacetToolpath(
            name=facet.name,
            tier=facet.tier,
            approach_pose=approach_pose,
            sweep_waypoints=waypoints,
            retract_pose=hover_return,
        )

    # ------------------------------------------------------------------
    # Facet sequence builders (one per cut type)
    # ------------------------------------------------------------------

    def _build_round_brilliant_sequence(self) -> List[FacetDefinition]:
        """Standard Round Brilliant — 57 facets, 8-fold symmetry.

        Cutting order follows traditional faceting practice:
          1. Pavilion mains       (8)  — primary pavilion shape
          2. Lower girdle facets  (16) — refine pavilion near girdle
          3. Crown mains / bezels (8)  — primary crown shape
          4. Star facets          (8)  — connect table edge to crown mains
          5. Upper girdle facets  (16) — refine crown near girdle
          6. Table                (1)  — flat top surface
        """
        params = GemCutParameters.ROUND_BRILLIANT
        facets: List[FacetDefinition] = []

        # --- Pavilion ---
        # Pavilion mains: 8 facets at 45° intervals
        for i in range(8):
            facets.append(FacetDefinition(
                name=f"pavilion_main_{i + 1}",
                mast_angle_deg=params['pavilion_angle'],
                index_angle_deg=i * 45.0,
                sweep_passes=4,
                tier="pavilion"))

        # Lower girdle: 16 facets between the mains
        for i in range(16):
            facets.append(FacetDefinition(
                name=f"lower_girdle_{i + 1}",
                mast_angle_deg=params['lower_girdle_angle'],
                index_angle_deg=i * 22.5 + 11.25,
                sweep_passes=3,
                tier="pavilion"))

        # --- Crown ---
        # Crown mains (bezels): 8 facets matching pavilion main positions
        for i in range(8):
            facets.append(FacetDefinition(
                name=f"crown_main_{i + 1}",
                mast_angle_deg=params['crown_angle'],
                index_angle_deg=i * 45.0,
                sweep_passes=4,
                tier="crown"))

        # Star facets: 8 shallow facets between crown mains
        for i in range(8):
            facets.append(FacetDefinition(
                name=f"star_{i + 1}",
                mast_angle_deg=params['star_angle'],
                index_angle_deg=i * 45.0 + 22.5,
                sweep_passes=3,
                tier="crown"))

        # Upper girdle: 16 facets between crown mains, near the girdle
        for i in range(16):
            facets.append(FacetDefinition(
                name=f"upper_girdle_{i + 1}",
                mast_angle_deg=params['upper_girdle_angle'],
                index_angle_deg=i * 22.5 + 11.25,
                sweep_passes=3,
                tier="crown"))

        # --- Table ---
        # Single flat facet at 0° mast angle (gem axis vertical on the lap)
        facets.append(FacetDefinition(
            name="table",
            mast_angle_deg=0.0,
            index_angle_deg=0.0,
            sweep_passes=5,
            tier="table"))

        return facets

    def _build_pear_sequence(self) -> List[FacetDefinition]:
        """Pear / Teardrop cut — 56 facets, bilateral symmetry.

        The rounded end is wider; the pointed end is narrower and receives
        additional "keel" facets.  Unlike the round brilliant's 8-fold
        symmetry the pear uses a modified 7-fold main distribution.
        """
        params = GemCutParameters.PEAR
        facets: List[FacetDefinition] = []

        # Pear-specific main-facet index positions (7-fold, not evenly spaced)
        pavilion_main_indices = [0.0, 51.4, 102.9, 154.3, 205.7, 257.1, 308.6]

        # Pavilion mains (7)
        for i, index_deg in enumerate(pavilion_main_indices):
            facets.append(FacetDefinition(
                name=f"pavilion_main_{i + 1}",
                mast_angle_deg=params['pavilion_angle'],
                index_angle_deg=index_deg,
                sweep_passes=4,
                tier="pavilion"))

        # Lower girdle (14)
        for i in range(14):
            facets.append(FacetDefinition(
                name=f"lower_girdle_{i + 1}",
                mast_angle_deg=params['lower_girdle_angle'],
                index_angle_deg=i * 25.71 + 12.86,
                sweep_passes=3,
                tier="pavilion"))

        # Keel facets at the pointed end — unique to pear cuts (6)
        for i in range(6):
            facets.append(FacetDefinition(
                name=f"keel_{i + 1}",
                mast_angle_deg=params['keel_angle'],
                index_angle_deg=i * 60.0 + 30.0,
                sweep_passes=2,
                tier="pavilion"))

        # Crown mains (7) — same index positions as pavilion mains
        for i, index_deg in enumerate(pavilion_main_indices):
            facets.append(FacetDefinition(
                name=f"crown_main_{i + 1}",
                mast_angle_deg=params['crown_angle'],
                index_angle_deg=index_deg,
                sweep_passes=4,
                tier="crown"))

        # Star facets (7) — between crown mains
        for i in range(7):
            facets.append(FacetDefinition(
                name=f"star_{i + 1}",
                mast_angle_deg=params['star_angle'],
                index_angle_deg=pavilion_main_indices[i] + 25.7,
                sweep_passes=3,
                tier="crown"))

        # Upper girdle (14)
        for i in range(14):
            facets.append(FacetDefinition(
                name=f"upper_girdle_{i + 1}",
                mast_angle_deg=params['upper_girdle_angle'],
                index_angle_deg=i * 25.71 + 12.86,
                sweep_passes=3,
                tier="crown"))

        # Table (1)
        facets.append(FacetDefinition(
            name="table",
            mast_angle_deg=0.0,
            index_angle_deg=0.0,
            sweep_passes=5,
            tier="table"))

        return facets

    def _build_marquise_sequence(self) -> List[FacetDefinition]:
        """Marquise / Navette cut — 57 facets, 2-fold rotational symmetry.

        Elongated shape with pointed ends (L/W ≈ 2.0).  Both ends are pointed,
        giving 180° rotational symmetry.  The standard brilliant-style facet
        layout is applied with 8-fold main positions.
        """
        params = GemCutParameters.MARQUISE
        facets: List[FacetDefinition] = []

        # Pavilion mains (8)
        for i in range(8):
            facets.append(FacetDefinition(
                name=f"pavilion_main_{i + 1}",
                mast_angle_deg=params['pavilion_angle'],
                index_angle_deg=i * 45.0,
                sweep_passes=4,
                tier="pavilion"))

        # Lower girdle (16)
        for i in range(16):
            facets.append(FacetDefinition(
                name=f"lower_girdle_{i + 1}",
                mast_angle_deg=params['lower_girdle_angle'],
                index_angle_deg=i * 22.5 + 11.25,
                sweep_passes=3,
                tier="pavilion"))

        # Crown mains (8)
        for i in range(8):
            facets.append(FacetDefinition(
                name=f"crown_main_{i + 1}",
                mast_angle_deg=params['crown_angle'],
                index_angle_deg=i * 45.0,
                sweep_passes=4,
                tier="crown"))

        # Star facets (8)
        for i in range(8):
            facets.append(FacetDefinition(
                name=f"star_{i + 1}",
                mast_angle_deg=params['star_angle'],
                index_angle_deg=i * 45.0 + 22.5,
                sweep_passes=3,
                tier="crown"))

        # Upper girdle (16)
        for i in range(16):
            facets.append(FacetDefinition(
                name=f"upper_girdle_{i + 1}",
                mast_angle_deg=params['upper_girdle_angle'],
                index_angle_deg=i * 22.5 + 11.25,
                sweep_passes=3,
                tier="crown"))

        # Table (1)
        facets.append(FacetDefinition(
            name="table",
            mast_angle_deg=0.0,
            index_angle_deg=0.0,
            sweep_passes=5,
            tier="table"))

        return facets

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def generate_all_facets(self, cut_type: str) -> List[FacetToolpath]:
        """Generate ordered toolpaths for *every* facet of the chosen cut.

        The executor should iterate through the returned list in order,
        executing one facet at a time (approach → sweep → next facet).

        Args:
            cut_type: ``"round_brilliant"``, ``"pear"``, or ``"marquise"``.

        Returns:
            List of ``FacetToolpath`` objects in cutting order.

        Raises:
            ValueError: If *cut_type* is not recognised.
        """
        if cut_type == "round_brilliant":
            facet_sequence = self._build_round_brilliant_sequence()
        elif cut_type == "pear":
            facet_sequence = self._build_pear_sequence()
        elif cut_type == "marquise":
            facet_sequence = self._build_marquise_sequence()
        else:
            raise ValueError(
                f"Unknown cut type: {cut_type}. "
                f"Must be one of: round_brilliant, pear, marquise"
            )

        return [self._generate_facet_toolpath(f) for f in facet_sequence]

    def get_all_waypoints_flat(self, cut_type: str) -> List[Pose]:
        """Return every waypoint as a single flat list (for visualisation).

        Combines approach poses and sweep waypoints for all facets into one
        ordered list that can be rendered as a continuous line-strip.
        """
        all_waypoints: List[Pose] = []
        for facet_tp in self.generate_all_facets(cut_type):
            all_waypoints.append(facet_tp.approach_pose)
            all_waypoints.extend(facet_tp.sweep_waypoints)
            if facet_tp.retract_pose is not None:
                all_waypoints.append(facet_tp.retract_pose)
        return all_waypoints

    def get_safe_start_pose(self) -> Pose:
        """A safe hover pose well above the lap for initial positioning.

        The ee_tool is tilted at 30° mast angle, 8 cm above the lap surface,
        and 3 cm closer to the base than the lap centre.
        """
        safe_height = self.lap_surface_z + 0.08
        safe_y_offset = 0.03  # shift toward the base (less negative Y)
        safe_mast_angle = math.radians(30.0)
        return self._compute_ee_pose(
            self.lap_center_x,
            self.lap_center_y + safe_y_offset,
            safe_height,
            safe_mast_angle,
            0.0)

    def get_safe_retreat_pose(self) -> Pose:
        """Safe retreat pose after cutting — identical to the start pose."""
        return self.get_safe_start_pose()

    # ------------------------------------------------------------------
    # Legacy / backward-compatible interface
    # ------------------------------------------------------------------

    def generate_cut(self, cut_type: str, num_points: int = 100) -> List[Pose]:
        """Legacy flat-waypoint interface kept for backward compatibility.

        Prefer ``generate_all_facets()`` for the facet-by-facet execution
        model used by the updated executor.
        """
        return self.get_all_waypoints_flat(cut_type)
