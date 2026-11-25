"""Core Full-Body PBIK solver for the GOH 70-bone standardized skeleton.

Implements Phase 1 (Core IK) of the GOH IK pipeline:
- Merges 33 IK-participating bones (out of 70) into 19 logical rigid-body nodes.
- Solves per-frame and multi-frame trajectories using Position-Based IK (PBIK)
  inspired by Unreal Engine 5 FRigUnit_PBIK, Final IK / Andy Nicholas Soft-IK,
  AAOS/OpenSim anatomical joint limits, and Casiez 2012 One-Euro smoothing.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import bpy
from mathutils import Matrix, Quaternion, Vector


# ---------------------------------------------------------------------------
# Logical Node Grouping Specification (33 bones -> 19 logical nodes)
# ---------------------------------------------------------------------------

LOGICAL_NODE_DEFS: List[dict] = [
    # Midline
    {"name": "Pelvis", "primary": "Pelvis", "parent": None, "bones": ["Pelvis"]},
    {"name": "M_Spine_1", "primary": "M_Spine_1", "parent": "Pelvis", "bones": ["M_Spine_1"]},
    {"name": "M_Spine_2", "primary": "M_Spine_2", "parent": "M_Spine_1", "bones": ["M_Spine_2"]},
    {"name": "M_Neck", "primary": "M_Neck", "parent": "M_Spine_2", "bones": ["M_Neck"]},
    {"name": "M_Head", "primary": "M_Head", "parent": "M_Neck", "bones": ["M_Head"]},
    # Left Arm
    {"name": "L_Clavicle", "primary": "L_Clavicle", "parent": "M_Spine_2", "bones": ["L_Clavicle"]},
    {
        "name": "L_Shoulder",
        "primary": "L_Shoulder",
        "parent": "L_Clavicle",
        "bones": ["L_Shoulder_Helper", "L_Shoulder_PreRot", "L_Shoulder"],
    },
    {
        "name": "L_Elbow",
        "primary": "L_Elbow",
        "parent": "L_Shoulder",
        "bones": ["L_Elbow_Helper", "L_Elbow"],
    },
    {
        "name": "L_Wrist",
        "primary": "L_Wrist",
        "parent": "L_Elbow",
        "bones": ["L_Wrist_Rot", "L_Wrist"],
    },
    # Right Arm
    {"name": "R_Clavicle", "primary": "R_Clavicle", "parent": "M_Spine_2", "bones": ["R_Clavicle"]},
    {
        "name": "R_Shoulder",
        "primary": "R_Shoulder",
        "parent": "R_Clavicle",
        "bones": ["R_Shoulder_Helper", "R_Shoulder_PreRot", "R_Shoulder"],
    },
    {
        "name": "R_Elbow",
        "primary": "R_Elbow",
        "parent": "R_Shoulder",
        "bones": ["R_Elbow_Helper", "R_Elbow"],
    },
    {
        "name": "R_Wrist",
        "primary": "R_Wrist",
        "parent": "R_Elbow",
        "bones": ["R_Wrist_Rot", "R_Wrist"],
    },
    # Left Leg
    {
        "name": "L_Thigh",
        "primary": "L_Thigh",
        "parent": "Pelvis",
        "bones": ["L_Thigh_Helper", "L_Thigh_PreRot", "L_Thigh"],
    },
    {
        "name": "L_Knee",
        "primary": "L_Knee",
        "parent": "L_Thigh",
        "bones": ["L_Knee_Helper", "L_Knee"],
    },
    {"name": "L_Foot", "primary": "L_Foot", "parent": "L_Knee", "bones": ["L_Foot"]},
    # Right Leg
    {
        "name": "R_Thigh",
        "primary": "R_Thigh",
        "parent": "Pelvis",
        "bones": ["R_Thigh_Helper", "R_Thigh_PreRot", "R_Thigh"],
    },
    {
        "name": "R_Knee",
        "primary": "R_Knee",
        "parent": "R_Thigh",
        "bones": ["R_Knee_Helper", "R_Knee"],
    },
    {"name": "R_Foot", "primary": "R_Foot", "parent": "R_Knee", "bones": ["R_Foot"]},
]


# ---------------------------------------------------------------------------
# Mature-Project Configuration & Parameters (UE5 PBIK + FinalIK + AAOS + 1-Euro)
# ---------------------------------------------------------------------------

@dataclass
class JointLimitSpec:
    """Anatomical joint limit in the node's local anatomical frame.

    Anatomical frame columns [e_flex, e_lat, e_twist]:
    - Rotation +theta around e_flex  : Anatomical Flexion
    - Rotation +phi   around e_lat   : Lateral tilt / Abduction-Adduction
    - Rotation +psi   around e_twist : Axial Twist around bone axis
    """

    kind: str  # "free", "swing_twist", "hinge"
    flex_pos_deg: float = 180.0
    flex_neg_deg: float = 180.0
    lat_pos_deg: float = 180.0
    lat_neg_deg: float = 180.0
    twist_min_deg: float = -180.0
    twist_max_deg: float = 180.0
    twist_scale: float = 1.0


@dataclass
class IKConfig:
    """Solver configuration grounded in Unreal PBIK, Final IK, AAOS, and 1-Euro Filter."""

    # --- Solver Working Mode ---
    ik_mode: str = "full_body"

    # --- Global PBIK Solver Settings (Unreal FRigUnit_PBIK defaults) ---
    iterations: int = 24  # UE5 PBIK default=20 (recommended 16~32 for multi-limb FBIK)
    max_angle_deg: float = 30.0  # UE5 PBIK MaxAngle default=30.0 deg/iter
    over_relaxation: float = 1.3  # UE5 PBIK OverRelaxation default=1.3
    mass_multiplier: float = 1.0  # UE5 PBIK MassMultiplier default=1.0
    stiffness_power: float = 2.0  # Maps [0,1] stiffness -> inverse mobility (1 - s)^p
    pose_retention_gain: float = 0.06  # Gentle rest-pose stabilization for Spine_1/Neck/Clavicle

    # --- Effector Priority & Hard Clamps (IK_Params.md) ---
    effector_pos_alpha: float = 1.0
    effector_rot_alpha: float = 0.85
    head_rot_alpha: float = 0.95
    pelvis_max_pos_offset_m: float = 0.03  # 3 cm hard clamp
    pelvis_max_rot_offset_deg: float = 5.0  # 5 deg hard clamp
    spine2_max_rot_offset_deg: float = 5.0  # 5 deg hard clamp

    # --- Soft-IK (Andy Nicholas Soft-IK exponential asymptote at D = chain_len) ---
    # S = 0.008 m (~0.8 cm before full lock -> ~2.9 mm cushion at d=D, asymptote at D)
    soft_ik_softness_m: float = 0.008

    # --- Preferred Angles (UE5 PBIK PreferredAngles for singularity prevention) ---
    elbow_preferred_flex_deg: float = 8.0
    knee_preferred_flex_deg: float = 4.0
    preferred_angle_gain: float = 0.15

    # --- Aim-IK Refinement Settings ("aim_ik" mode; zero input-animation scaling) ---
    aim_ik_iterations: int = 12  # Upper-limb IK iterations starting from joint_angle transfer
    aim_clavicle_assist: float = 0.45  # Clavicle pull ratio to close residual over-reach gap

    # --- Step 1-2 Spine/Pelvis Pre-Alignment for "full_body" mode (equal-weight 4-point fit) ---
    enable_pelvis_spine_prealign: bool = True
    prealign_spine_extra_flex_deg: float = 27.0  # Extra sagittal spine flexion allowed during prealign
    prealign_spine_extra_ext_deg: float = 18.0  # Extra sagittal spine extension allowed during prealign
    prealign_pelvis_extra_pitch_fwd_deg: float = 22.5  # Cooperative forward pelvis pitch allowed
    prealign_pelvis_extra_pitch_back_deg: float = 15.0  # Cooperative backward pelvis pitch allowed
    prealign_reg_weight: float = 0.002  # Small quadratic regularization on extra spine/pelvis bend

    # --- Warm Start & Offline One-Euro Temporal Smoothing (Casiez 2012) ---
    warm_start: bool = True
    fps: float = 30.0
    enable_temporal_smoothing: bool = True
    one_euro_min_cutoff_hz: float = 2.5
    one_euro_beta: float = 0.05
    one_euro_d_cutoff_hz: float = 1.0

    # --- Per-Node Stiffness [0.0, 1.0] (IK_Params.md + UE5 PBIK humanoid conventions) ---
    stiffness: Dict[str, float] = field(
        default_factory=lambda: {
            "Pelvis": 0.98,
            "M_Spine_1": 0.80,
            "M_Spine_2": 0.92,
            "M_Neck": 0.75,
            "M_Head": 0.50,
            "L_Clavicle": 0.85,
            "R_Clavicle": 0.85,
            "L_Shoulder": 0.45,
            "R_Shoulder": 0.45,
            "L_Elbow": 0.25,
            "R_Elbow": 0.25,
            "L_Wrist": 0.15,
            "R_Wrist": 0.15,
            "L_Thigh": 0.55,
            "R_Thigh": 0.55,
            "L_Knee": 0.30,
            "R_Knee": 0.30,
            "L_Foot": 0.20,
            "R_Foot": 0.20,
        }
    )


# ---------------------------------------------------------------------------
# Quaternion & Geometric Utilities
# ---------------------------------------------------------------------------

def quat_shortest(q: Quaternion) -> Quaternion:
    """Return normalized quaternion in the positive-w hemisphere."""
    qn = q.normalized()
    return -qn if qn.w < 0.0 else qn


def quat_angle_deg(q1: Quaternion, q2: Quaternion) -> float:
    """Shortest geodesic angle in degrees between two rotations (hemisphere-safe)."""
    a = quat_shortest(q1)
    b = quat_shortest(q2)
    if a.dot(b) < 0.0:
        b = -b
    return math.degrees(a.rotation_difference(b).angle)


def quat_slerp_short(q1: Quaternion, q2: Quaternion, t: float) -> Quaternion:
    """Hemisphere-aligned SLERP between q1 and q2."""
    a = q1.normalized()
    b = q2.normalized()
    if a.dot(b) < 0.0:
        b = -b
    return a.slerp(b, t).normalized()


def clamp_quat_angle(q: Quaternion, max_rad: float) -> Quaternion:
    """Clamp a unit rotation quaternion's geodesic angle from identity to max_rad."""
    qn = quat_shortest(q)
    ang = qn.angle
    if ang <= max_rad or ang < 1e-8:
        return qn
    return Quaternion(qn.axis, max_rad)


def _smoothstep(edge0: float, edge1: float, x: float) -> float:
    """C1 smoothstep ramp from 0.0 (x <= edge0) to 1.0 (x >= edge1)."""
    if edge1 <= edge0:
        return 1.0 if x >= edge1 else 0.0
    t = max(0.0, min(1.0, (x - edge0) / (edge1 - edge0)))
    return t * t * (3.0 - 2.0 * t)


def _compute_level_foot_pole_hint(pelvis_rot: Quaternion, foot_rot: Quaternion) -> Vector:
    """Estimate knee pole direction from foot Yaw around pelvis_up, stripping plantarflexion/roll."""
    up_local = Vector((0.0, 0.0, 1.0))
    fwd_local = Vector((0.0, -1.0, 0.0))
    pelvis_up = (pelvis_rot @ up_local).normalized()
    pelvis_fwd = (pelvis_rot @ fwd_local).normalized()

    foot_up = (foot_rot @ up_local).normalized()
    foot_fwd = (foot_rot @ fwd_local).normalized()
    if foot_up.dot(pelvis_up) > -0.999:
        q_unpitch = foot_up.rotation_difference(pelvis_up)
        foot_fwd_level = (q_unpitch @ foot_fwd).normalized()
    else:
        foot_fwd_level = pelvis_fwd

    foot_fwd_horiz = foot_fwd_level - pelvis_up * foot_fwd_level.dot(pelvis_up)
    if foot_fwd_horiz.length < 1e-4:
        return pelvis_fwd
    foot_fwd_horiz.normalize()

    q_yaw = clamp_quat_angle(pelvis_fwd.rotation_difference(foot_fwd_horiz), math.radians(60.0))
    return (quat_slerp_short(Quaternion((1.0, 0.0, 0.0, 0.0)), q_yaw, 0.65) @ pelvis_fwd).normalized()


def swing_twist_decompose(q: Quaternion, axis: Vector) -> Tuple[Quaternion, Quaternion]:
    """Decompose q = q_swing @ q_twist where q_twist rotates purely around unit `axis`."""
    qn = quat_shortest(q)
    ax = axis.normalized()
    v = Vector((qn.x, qn.y, qn.z))
    proj = ax * v.dot(ax)
    q_twist = Quaternion((qn.w, proj.x, proj.y, proj.z))
    if q_twist.magnitude < 1e-8:
        q_twist = Quaternion((1.0, 0.0, 0.0, 0.0))
    else:
        q_twist.normalize()
    q_swing = quat_shortest(qn @ q_twist.inverted())
    return q_swing, q_twist


def signed_twist_angle(q_twist: Quaternion, axis: Vector) -> float:
    """Return signed twist angle in radians in [-pi, pi] around unit `axis`."""
    qt = quat_shortest(q_twist)
    v = Vector((qt.x, qt.y, qt.z))
    s = v.dot(axis.normalized())
    return 2.0 * math.atan2(s, qt.w)


def project_joint_limit(q_rel: Quaternion, anat_basis: Matrix, spec: JointLimitSpec) -> Quaternion:
    """Clamp relative rotation `q_rel` (rest-world delta) against `spec` in `anat_basis`."""
    if spec.kind == "free":
        return quat_shortest(q_rel)

    q_b = anat_basis.to_quaternion().normalized()
    q_anat = quat_shortest(q_b.inverted() @ q_rel @ q_b)

    if spec.kind == "hinge":
        _, q_flex = swing_twist_decompose(q_anat, Vector((1.0, 0.0, 0.0)))
        ang = signed_twist_angle(q_flex, Vector((1.0, 0.0, 0.0)))
        ang_clamped = max(math.radians(-spec.flex_neg_deg), min(math.radians(spec.flex_pos_deg), ang))
        q_anat_clamped = Quaternion(Vector((1.0, 0.0, 0.0)), ang_clamped)
        return quat_shortest(q_b @ q_anat_clamped @ q_b.inverted())

    z_axis = Vector((0.0, 0.0, 1.0))
    q_swing, q_twist = swing_twist_decompose(q_anat, z_axis)

    tw_ang = signed_twist_angle(q_twist, z_axis) * spec.twist_scale
    tw_ang = max(math.radians(spec.twist_min_deg), min(math.radians(spec.twist_max_deg), tw_ang))
    q_twist_clamped = Quaternion(z_axis, tw_ang)

    sw_ang = q_swing.angle
    if sw_ang > 1e-6:
        ax = q_swing.axis
        cx, cy = ax.x, ax.y
        norm_xy = math.hypot(cx, cy)
        if norm_xy < 1e-6:
            q_swing_clamped = Quaternion((1.0, 0.0, 0.0, 0.0))
        else:
            ux = cx / norm_xy
            uy = cy / norm_xy
            lim_x = max(math.radians(spec.flex_pos_deg if ux >= 0.0 else spec.flex_neg_deg), 1e-4)
            lim_y = max(math.radians(spec.lat_pos_deg if uy >= 0.0 else spec.lat_neg_deg), 1e-4)
            max_sw = 1.0 / math.hypot(ux / lim_x, uy / lim_y)
            clamped_sw = min(sw_ang, max_sw)
            q_swing_clamped = Quaternion(Vector((ux, uy, 0.0)), clamped_sw)
    else:
        q_swing_clamped = Quaternion((1.0, 0.0, 0.0, 0.0))

    q_anat_clamped = (q_swing_clamped @ q_twist_clamped).normalized()
    return quat_shortest(q_b @ q_anat_clamped @ q_b.inverted())


def _orthonormal_basis_from_xz(x_hint: Vector, z_axis: Vector) -> Matrix:
    """Build right-handed 3x3 basis [e_x, e_y, e_z] where e_z = norm(z_axis)."""
    ez = z_axis.normalized()
    ex = x_hint - ez * x_hint.dot(ez)
    if ex.length < 1e-6:
        fallback = Vector((1.0, 0.0, 0.0)) if abs(ez.x) < 0.9 else Vector((0.0, 1.0, 0.0))
        ex = fallback - ez * fallback.dot(ez)
    ex.normalize()
    ey = ez.cross(ex).normalized()
    return Matrix((ex, ey, ez)).transposed()


# ---------------------------------------------------------------------------
# Logical Skeleton & Anatomical Frame Builder
# ---------------------------------------------------------------------------

@dataclass
class LogicalNode:
    """One logical rigid-body node in the PBIK tree."""

    index: int
    name: str
    primary_bone: str
    bones: List[str]
    parent_idx: Optional[int]
    children_idx: List[int]
    rest_head: Vector
    rest_tail: Vector
    rest_world_rot: Quaternion
    rest_offset_from_parent: Vector
    bone_length: float
    anat_basis: Matrix  # Columns: [e_flex, e_lat, e_twist] in rest-world coords
    limit: JointLimitSpec
    stiffness: float
    inv_rot_mass: float
    inv_pos_mass: float


class LogicalSkeleton:
    """Builds and stores the 19-node PBIK tree from any 70-bone GOH Armature."""

    def __init__(self, arm_obj: bpy.types.Object, cfg: Optional[IKConfig] = None):
        self.arm_obj = arm_obj
        self.cfg = cfg or IKConfig()
        self.nodes: List[LogicalNode] = []
        self.name_to_idx: Dict[str, int] = {}
        self.topo_order: List[int] = []
        self.rev_topo_order: List[int] = []
        self._build()

    def _build(self) -> None:
        bones = self.arm_obj.data.bones
        idx_map = {d["name"]: i for i, d in enumerate(LOGICAL_NODE_DEFS)}
        self.name_to_idx = idx_map

        heads: Dict[str, Vector] = {}
        tails: Dict[str, Vector] = {}
        rots: Dict[str, Quaternion] = {}
        for d in LOGICAL_NODE_DEFS:
            b = bones.get(d["primary"])
            if b is None:
                raise ValueError(f"Primary bone '{d['primary']}' missing from '{self.arm_obj.name}'.")
            heads[d["name"]] = b.head_local.copy()
            tails[d["name"]] = b.tail_local.copy()
            rots[d["name"]] = b.matrix_local.to_quaternion().normalized()

        children_map: Dict[int, List[int]] = {i: [] for i in range(len(LOGICAL_NODE_DEFS))}
        for i, d in enumerate(LOGICAL_NODE_DEFS):
            p_name = d["parent"]
            p_idx = idx_map[p_name] if p_name is not None else None
            if p_idx is not None:
                children_map[p_idx].append(i)

        for i, d in enumerate(LOGICAL_NODE_DEFS):
            name = d["name"]
            p_name = d["parent"]
            p_idx = idx_map[p_name] if p_name is not None else None
            h = heads[name]
            t = tails[name]
            offset_p = (h - heads[p_name]) if p_name is not None else Vector((0.0, 0.0, 0.0))
            stiff = float(self.cfg.stiffness.get(name, 0.5))
            mob = max((1.0 - stiff) ** self.cfg.stiffness_power, 1e-4) / max(self.cfg.mass_multiplier, 1e-4)

            anat_basis, limit = self._build_anat_frame_and_limit(name, h, t, heads)
            self.nodes.append(
                LogicalNode(
                    index=i,
                    name=name,
                    primary_bone=d["primary"],
                    bones=list(d["bones"]),
                    parent_idx=p_idx,
                    children_idx=children_map[i],
                    rest_head=h,
                    rest_tail=t,
                    rest_world_rot=rots[name],
                    rest_offset_from_parent=offset_p,
                    bone_length=(t - h).length,
                    anat_basis=anat_basis,
                    limit=limit,
                    stiffness=stiff,
                    inv_rot_mass=mob,
                    inv_pos_mass=mob,
                )
            )

        order: List[int] = []
        queue = [0]
        while queue:
            cur = queue.pop(0)
            order.append(cur)
            queue.extend(self.nodes[cur].children_idx)
        self.topo_order = order
        self.rev_topo_order = list(reversed(order))

        self.limb_triplets = [
            (
                "L_Wrist",
                idx_map["L_Shoulder"],
                idx_map["L_Elbow"],
                idx_map["L_Wrist"],
                (heads["L_Elbow"] - heads["L_Shoulder"]).length
                + (heads["L_Wrist"] - heads["L_Elbow"]).length,
            ),
            (
                "R_Wrist",
                idx_map["R_Shoulder"],
                idx_map["R_Elbow"],
                idx_map["R_Wrist"],
                (heads["R_Elbow"] - heads["R_Shoulder"]).length
                + (heads["R_Wrist"] - heads["R_Elbow"]).length,
            ),
            (
                "L_Foot",
                idx_map["L_Thigh"],
                idx_map["L_Knee"],
                idx_map["L_Foot"],
                (heads["L_Knee"] - heads["L_Thigh"]).length
                + (heads["L_Foot"] - heads["L_Knee"]).length,
            ),
            (
                "R_Foot",
                idx_map["R_Thigh"],
                idx_map["R_Knee"],
                idx_map["R_Foot"],
                (heads["R_Knee"] - heads["R_Thigh"]).length
                + (heads["R_Foot"] - heads["R_Knee"]).length,
            ),
        ]

    def _build_anat_frame_and_limit(
        self,
        name: str,
        head: Vector,
        tail: Vector,
        heads: Dict[str, Vector],
    ) -> Tuple[Matrix, JointLimitSpec]:
        """Construct right-handed [e_flex, e_lat, e_twist] and AAOS/IK_Params limits."""
        world_left = Vector((1.0, 0.0, 0.0))
        world_fwd = Vector((0.0, -1.0, 0.0))
        world_up = Vector((0.0, 0.0, 1.0))

        if name == "Pelvis":
            return _orthonormal_basis_from_xz(world_left, world_up), JointLimitSpec(kind="free")

        if name == "M_Spine_1":
            ez = (heads["M_Spine_2"] - head).normalized()
            return _orthonormal_basis_from_xz(world_left, ez), JointLimitSpec(
                kind="swing_twist",
                flex_pos_deg=36.0,
                flex_neg_deg=14.0,
                lat_pos_deg=14.0,
                lat_neg_deg=14.0,
                twist_min_deg=-18.0,
                twist_max_deg=18.0,
            )

        if name == "M_Spine_2":
            ez = (heads["M_Neck"] - head).normalized()
            return _orthonormal_basis_from_xz(world_left, ez), JointLimitSpec(
                kind="swing_twist",
                flex_pos_deg=44.0,
                flex_neg_deg=16.0,
                lat_pos_deg=16.0,
                lat_neg_deg=16.0,
                twist_min_deg=-22.0,
                twist_max_deg=22.0,
            )

        if name == "M_Neck":
            ez = (heads["M_Head"] - head).normalized()
            return _orthonormal_basis_from_xz(world_left, ez), JointLimitSpec(
                kind="swing_twist",
                flex_pos_deg=20.0,
                flex_neg_deg=24.0,
                lat_pos_deg=18.0,
                lat_neg_deg=18.0,
                twist_min_deg=-30.0,
                twist_max_deg=30.0,
                twist_scale=0.20,
            )

        if name == "M_Head":
            ez = (tail - head).normalized()
            return _orthonormal_basis_from_xz(world_left, ez), JointLimitSpec(
                kind="swing_twist",
                flex_pos_deg=30.0,
                flex_neg_deg=36.0,
                lat_pos_deg=27.0,
                lat_neg_deg=27.0,
                twist_min_deg=-55.0,
                twist_max_deg=55.0,
            )

        if name in ("L_Clavicle", "R_Clavicle"):
            is_left = name.startswith("L_")
            child_sh = "L_Shoulder" if is_left else "R_Shoulder"
            ez = (heads[child_sh] - head).normalized()
            e_flex_hint = ez.cross(world_up)
            return _orthonormal_basis_from_xz(e_flex_hint, ez), JointLimitSpec(
                kind="swing_twist",
                flex_pos_deg=30.0,
                flex_neg_deg=8.0,
                lat_pos_deg=20.0,
                lat_neg_deg=20.0,
                twist_min_deg=0.0,
                twist_max_deg=0.0,
            )

        if name in ("L_Shoulder", "R_Shoulder"):
            is_left = name.startswith("L_")
            child_el = "L_Elbow" if is_left else "R_Elbow"
            ez = (heads[child_el] - head).normalized()
            e_flex_hint = ez.cross(world_up)
            # Rest Pose is A-pose (~55 deg abducted from -Z):
            # Upward to overhead (175-180 deg from -Z) = 135 deg; downward adduction = 85 deg.
            # Horizontal adduction forward = 130 deg, extension backward = 55 deg.
            return _orthonormal_basis_from_xz(e_flex_hint, ez), JointLimitSpec(
                kind="swing_twist",
                flex_pos_deg=135.0,
                flex_neg_deg=85.0,
                lat_pos_deg=130.0 if is_left else 55.0,
                lat_neg_deg=55.0 if is_left else 130.0,
                twist_min_deg=-90.0 if is_left else -70.0,
                twist_max_deg=70.0 if is_left else 90.0,
            )

        if name in ("L_Elbow", "R_Elbow"):
            is_left = name.startswith("L_")
            child_wr = "L_Wrist" if is_left else "R_Wrist"
            ez = (heads[child_wr] - head).normalized()
            e_flex_hint = ez.cross(world_fwd)
            return _orthonormal_basis_from_xz(e_flex_hint, ez), JointLimitSpec(
                kind="hinge",
                flex_pos_deg=145.0,
                flex_neg_deg=0.0,
            )

        if name in ("L_Wrist", "R_Wrist"):
            is_left = name.startswith("L_")
            ez = (tail - head).normalized()
            e_flex_hint = ez.cross(world_up)
            return _orthonormal_basis_from_xz(e_flex_hint, ez), JointLimitSpec(
                kind="swing_twist",
                flex_pos_deg=75.0,
                flex_neg_deg=75.0,
                lat_pos_deg=20.0 if is_left else 35.0,
                lat_neg_deg=35.0 if is_left else 20.0,
                twist_min_deg=-85.0,
                twist_max_deg=85.0,
            )

        if name in ("L_Thigh", "R_Thigh"):
            is_left = name.startswith("L_")
            child_kn = "L_Knee" if is_left else "R_Knee"
            ez = (heads[child_kn] - head).normalized()
            return _orthonormal_basis_from_xz(-world_left, ez), JointLimitSpec(
                kind="swing_twist",
                flex_pos_deg=120.0,
                flex_neg_deg=25.0,
                lat_pos_deg=25.0 if is_left else 45.0,
                lat_neg_deg=45.0 if is_left else 25.0,
                twist_min_deg=-45.0,
                twist_max_deg=45.0,
            )

        if name in ("L_Knee", "R_Knee"):
            is_left = name.startswith("L_")
            child_ft = "L_Foot" if is_left else "R_Foot"
            ez = (heads[child_ft] - head).normalized()
            return _orthonormal_basis_from_xz(world_left, ez), JointLimitSpec(
                kind="hinge",
                flex_pos_deg=160.0,
                flex_neg_deg=0.0,
            )

        if name in ("L_Foot", "R_Foot"):
            is_left = name.startswith("L_")
            return _orthonormal_basis_from_xz(world_left, -world_up), JointLimitSpec(
                kind="swing_twist",
                flex_pos_deg=50.0,
                flex_neg_deg=20.0,
                lat_pos_deg=20.0 if is_left else 30.0,
                lat_neg_deg=30.0 if is_left else 20.0,
                twist_min_deg=-15.0,
                twist_max_deg=15.0,
            )

        raise ValueError(f"Unhandled logical node '{name}'.")


# ---------------------------------------------------------------------------
# Input Frame & Output Diagnostics Dataclasses
# ---------------------------------------------------------------------------

@dataclass
class IKFrameInput:
    """World-space absolute targets for one frame (Rest Pose orientation = I)."""

    pelvis_pos: Vector
    pelvis_rot: Quaternion
    spine2_rot: Quaternion
    head_rot: Quaternion
    l_wrist_pos: Vector
    l_wrist_rot: Quaternion
    r_wrist_pos: Vector
    r_wrist_rot: Quaternion
    l_foot_pos: Vector
    l_foot_rot: Quaternion
    r_foot_pos: Vector
    r_foot_rot: Quaternion

    # Optional bone presence flags and raw joint landmarks for "joint_angle" mode
    has_pelvis: bool = True
    has_legs: bool = True
    has_spine2: bool = True
    has_head: bool = True
    has_l_arm: bool = True
    has_r_arm: bool = True
    has_l_wrist_rot: bool = True
    has_r_wrist_rot: bool = True
    l_clavicle_rot: Optional[Quaternion] = None
    r_clavicle_rot: Optional[Quaternion] = None
    l_shoulder_pos: Optional[Vector] = None
    l_elbow_pos: Optional[Vector] = None
    r_shoulder_pos: Optional[Vector] = None
    r_elbow_pos: Optional[Vector] = None
    l_thigh_pos: Optional[Vector] = None
    l_knee_pos: Optional[Vector] = None
    r_thigh_pos: Optional[Vector] = None
    r_knee_pos: Optional[Vector] = None

    # Optional hand offsets in upper-chest (ik_updown / M_Spine_2) local frame for "aim_ik" mode
    l_wrist_chest_offset: Optional[Vector] = None
    r_wrist_chest_offset: Optional[Vector] = None


@dataclass
class IKFrameResult:
    """Solved logical node world states and quantitative error diagnostics."""

    positions: List[Vector]
    rotations: List[Quaternion]
    metrics: Dict[str, float]


# ---------------------------------------------------------------------------
# Casiez (2012) One-Euro Filter (Offline Zero-Phase Forward-Backward)
# ---------------------------------------------------------------------------

def _smoothing_alpha(cutoff_hz: float, dt: float) -> float:
    tau = 1.0 / (2.0 * math.pi * max(cutoff_hz, 1e-4))
    return 1.0 / (1.0 + tau / max(dt, 1e-6))


def _one_euro_pass_quats(
    quats: List[Quaternion],
    dt: float,
    min_cutoff: float,
    beta: float,
    d_cutoff: float,
) -> List[Quaternion]:
    if len(quats) <= 1:
        return [q.copy() for q in quats]

    out = [quat_shortest(quats[0])]
    prev_q = out[0].copy()
    prev_speed = 0.0
    a_d = _smoothing_alpha(d_cutoff, dt)

    for i in range(1, len(quats)):
        q_cur = quats[i].normalized()
        if q_cur.dot(prev_q) < 0.0:
            q_cur = -q_cur
        ang = prev_q.rotation_difference(q_cur).angle
        raw_speed = ang / max(dt, 1e-6)
        speed = a_d * raw_speed + (1.0 - a_d) * prev_speed
        cutoff = min_cutoff + beta * abs(speed)
        a = _smoothing_alpha(cutoff, dt)
        q_filt = prev_q.slerp(q_cur, a).normalized()
        out.append(q_filt)
        prev_q = q_filt
        prev_speed = speed
    return out


def smooth_quaternion_sequence_zero_phase(
    quats: List[Quaternion],
    fps: float,
    min_cutoff: float,
    beta: float,
    d_cutoff: float,
) -> List[Quaternion]:
    if len(quats) <= 2:
        return [q.copy() for q in quats]
    dt = 1.0 / max(fps, 1.0)
    fwd = _one_euro_pass_quats(quats, dt, min_cutoff, beta, d_cutoff)
    bwd = _one_euro_pass_quats(list(reversed(fwd)), dt, min_cutoff, beta, d_cutoff)
    return list(reversed(bwd))


def _one_euro_pass_vectors(
    vecs: List[Vector],
    dt: float,
    min_cutoff: float,
    beta: float,
    d_cutoff: float,
) -> List[Vector]:
    if len(vecs) <= 1:
        return [v.copy() for v in vecs]
    out = [vecs[0].copy()]
    prev_v = out[0].copy()
    prev_speed = 0.0
    a_d = _smoothing_alpha(d_cutoff, dt)
    for i in range(1, len(vecs)):
        v_cur = vecs[i]
        raw_speed = (v_cur - prev_v).length / max(dt, 1e-6)
        speed = a_d * raw_speed + (1.0 - a_d) * prev_speed
        cutoff = min_cutoff + beta * abs(speed)
        a = _smoothing_alpha(cutoff, dt)
        v_filt = prev_v.lerp(v_cur, a)
        out.append(v_filt)
        prev_v = v_filt
        prev_speed = speed
    return out


def smooth_vector_sequence_zero_phase(
    vecs: List[Vector],
    fps: float,
    min_cutoff: float,
    beta: float,
    d_cutoff: float,
) -> List[Vector]:
    if len(vecs) <= 2:
        return [v.copy() for v in vecs]
    dt = 1.0 / max(fps, 1.0)
    fwd = _one_euro_pass_vectors(vecs, dt, min_cutoff, beta, d_cutoff)
    bwd = _one_euro_pass_vectors(list(reversed(fwd)), dt, min_cutoff, beta, d_cutoff)
    return list(reversed(bwd))


# ---------------------------------------------------------------------------
# Working Mode Registry
# ---------------------------------------------------------------------------

IK_MODE_FULL_BODY = "full_body"
IK_MODE_JOINT_ANGLE = "joint_angle"
IK_MODE_AIM_IK = "aim_ik"
SUPPORTED_IK_MODES: Tuple[str, ...] = (
    IK_MODE_FULL_BODY,
    IK_MODE_JOINT_ANGLE,
    IK_MODE_AIM_IK,
)


def validate_ik_mode(ik_mode: str) -> str:
    """Validate and normalize an IK solver working mode identifier."""
    if not isinstance(ik_mode, str):
        raise TypeError(f"ik_mode must be a str, got {type(ik_mode).__name__}.")
    mode = ik_mode.strip().lower()
    if mode not in SUPPORTED_IK_MODES:
        raise NotImplementedError(
            f"Unsupported ik_mode '{ik_mode}'. Supported modes: {SUPPORTED_IK_MODES}"
        )
    return mode


# ---------------------------------------------------------------------------
# Core PBIK Solver
# ---------------------------------------------------------------------------

class CorePBIKSolver:
    """Position-Based Full-Body IK solver operating on LogicalSkeleton."""

    def __init__(
        self,
        skel: LogicalSkeleton,
        cfg: Optional[IKConfig] = None,
        ik_mode: Optional[str] = None,
    ):
        self.skel = skel
        self.cfg = cfg or skel.cfg
        self.ik_mode = validate_ik_mode(ik_mode if ik_mode is not None else self.cfg.ik_mode)
        self.nodes = skel.nodes
        self.idx = skel.name_to_idx

    def rest_frame_input(self) -> IKFrameInput:
        ident = Quaternion((1.0, 0.0, 0.0, 0.0))
        return IKFrameInput(
            pelvis_pos=self.nodes[self.idx["Pelvis"]].rest_head.copy(),
            pelvis_rot=ident.copy(),
            spine2_rot=ident.copy(),
            head_rot=ident.copy(),
            l_wrist_pos=self.nodes[self.idx["L_Wrist"]].rest_head.copy(),
            l_wrist_rot=ident.copy(),
            r_wrist_pos=self.nodes[self.idx["R_Wrist"]].rest_head.copy(),
            r_wrist_rot=ident.copy(),
            l_foot_pos=self.nodes[self.idx["L_Foot"]].rest_head.copy(),
            l_foot_rot=ident.copy(),
            r_foot_pos=self.nodes[self.idx["R_Foot"]].rest_head.copy(),
            r_foot_rot=ident.copy(),
        )

    def _soft_ik_target(
        self,
        root_pos: Vector,
        target_pos: Vector,
        chain_len: float,
        rest_dist: float,
    ) -> Vector:
        """Andy Nicholas Soft-IK: smooth exponential approach to asymptote chain_len."""
        diff = target_pos - root_pos
        d = diff.length
        if d < 1e-6:
            return target_pos.copy()

        # Soft zone begins S meters before chain_len (capped so rest standing leg isn't shortened)
        s = min(self.cfg.soft_ik_softness_m, max(0.002, chain_len - rest_dist + 0.004))
        d_soft = chain_len - s
        if d <= d_soft:
            return target_pos.copy()

        excess = d - d_soft
        new_d = d_soft + s * (1.0 - math.exp(-excess / s))
        return root_pos + diff * (new_d / d)

    def _clamp_pelvis_and_spine2(
        self,
        pos: List[Vector],
        rot: List[Quaternion],
        inp: IKFrameInput,
    ) -> None:
        p_idx = self.idx["Pelvis"]
        dp = pos[p_idx] - inp.pelvis_pos
        if dp.length > self.cfg.pelvis_max_pos_offset_m:
            pos[p_idx] = inp.pelvis_pos + dp.normalized() * self.cfg.pelvis_max_pos_offset_m

        max_p_rad = math.radians(self.cfg.pelvis_max_rot_offset_deg)
        rel_p = quat_shortest(inp.pelvis_rot).rotation_difference(quat_shortest(rot[p_idx]))
        rot[p_idx] = (clamp_quat_angle(rel_p, max_p_rad) @ inp.pelvis_rot).normalized()

        s2_idx = self.idx["M_Spine_2"]
        max_s2_rad = math.radians(self.cfg.spine2_max_rot_offset_deg)
        rel_s2 = quat_shortest(inp.spine2_rot).rotation_difference(quat_shortest(rot[s2_idx]))
        rot[s2_idx] = (clamp_quat_angle(rel_s2, max_s2_rad) @ inp.spine2_rot).normalized()

    def _align_hinge_limb_triplet(
        self,
        root_i: int,
        mid_i: int,
        end_i: int,
        target_pos: Vector,
        pos: List[Vector],
        rot: List[Quaternion],
        max_ang_rad: float,
        pole_hint: Optional[Vector] = None,
    ) -> None:
        """Align a 2-bone limb (Shoulder->Elbow->Wrist or Thigh->Knee->Foot) with 1-DOF hinge.

        Uses exact Two-Bone IK geometry (preserving any Rest Pose carrying/valgus angle):
        1. Solve exact hinge flexion angle around `e_flex` via Law of Cosines for distance `d`.
        2. Swing `root` by shortest arc so `cur_end - pos[root]` aligns with `target_pos - pos[root]`.
        3. Gently bias pole twist around the chord `target - root` toward anatomical pole
           when well-conditioned, without disturbing `end` position.
        4. Enforce anatomical joint limits on `root` and `mid`.
        """
        r_node = self.nodes[root_i]
        m_node = self.nodes[mid_i]
        e_node = self.nodes[end_i]

        u_rest = m_node.rest_offset_from_parent
        l_rest = e_node.rest_offset_from_parent
        l1 = u_rest.length
        l2 = l_rest.length
        to_tgt = target_pos - pos[root_i]
        d_raw = to_tgt.length
        if d_raw < 1e-5 or l1 < 1e-5 or l2 < 1e-5:
            return

        # Compute actual rest triangle distance & effective segment lengths in hinge plane
        # Wait: Law of Cosines on exact triangle side lengths l1, l2 gives exact chord length!
        d = max(abs(l1 - l2) + 1e-4, min(l1 + l2 - 1e-5, d_raw))
        u_tgt = to_tgt / d_raw

        # Current hinge axis in root's rest frame (m_node.anat_basis.col[0])
        e_flex_rest = m_node.anat_basis.col[0].normalized()
        e_lat_rest = m_node.anat_basis.col[1].normalized()

        # Project u_rest and l_rest perpendicular to e_flex_rest for exact planar bend angle
        u_perp = u_rest - e_flex_rest * u_rest.dot(e_flex_rest)
        l_perp = l_rest - e_flex_rest * l_rest.dot(e_flex_rest)
        l1_p = u_perp.length
        l2_p = l_perp.length
        # Axial offset along e_flex_rest (e.g., tiny valgus at rest) reduces available planar reach slightly
        axial_off = (u_rest + l_rest).dot(e_flex_rest)
        d_plane_sq = max(1e-6, d * d - axial_off * axial_off)
        d_plane = math.sqrt(d_plane_sq)
        d_plane = max(abs(l1_p - l2_p) + 1e-4, min(l1_p + l2_p - 1e-5, d_plane))

        # Interior angle between u_perp and l_perp at target distance d_plane
        # At flex=0 relative to straight, u_perp and l_perp are collinear: |u_perp + l_perp|^2 = l1_p^2 + l2_p^2 + 2 l1_p l2_p cos(bend)
        cos_bend = max(-1.0, min(1.0, (d_plane_sq - l1_p * l1_p - l2_p * l2_p) / max(2.0 * l1_p * l2_p, 1e-8)))
        desired_total_bend = math.acos(cos_bend)  # >= 0 in anatomical +e_flex direction

        # Measure existing rest bend between u_perp and l_perp around e_flex_rest
        u_pn = u_perp.normalized()
        l_pn = l_perp.normalized()
        rest_bend = math.atan2(
            e_flex_rest.dot(u_pn.cross(l_pn)),
            max(-1.0, min(1.0, u_pn.dot(l_pn))),
        )
        # Desired relative hinge delta from Rest Pose
        rel_hinge_rad = desired_total_bend - rest_bend
        rel_hinge_rad = max(
            math.radians(-m_node.limit.flex_neg_deg),
            min(math.radians(m_node.limit.flex_pos_deg), rel_hinge_rad),
        )

        # 1. Set mid hinge relative to current root rotation
        q_hinge_local = Quaternion(e_flex_rest, rel_hinge_rad)
        rot_mid_cand = (rot[root_i] @ q_hinge_local).normalized()

        # Vector from root to end after hinge bend (in root-rotated space)
        v_end_local = u_rest + (q_hinge_local @ l_rest)
        v_end_world = (rot[root_i] @ v_end_local).normalized()

        # 2. Shortest-arc swing of root so end lands directly on target ray `u_tgt`!
        q_swing = clamp_quat_angle(v_end_world.rotation_difference(u_tgt), max_ang_rad)
        rot_root_cand = (q_swing @ rot[root_i]).normalized()

        # 3. Gentle twist around `u_tgt` toward anatomical pole (only when well-conditioned)
        #    Anatomical poles: Elbow -> outward-back-down; Knee -> forward (-Y) or foot-aligned pole_hint
        is_arm = "Shoulder" in r_node.name
        is_left = r_node.name.startswith("L_")
        if pole_hint is not None and pole_hint.length > 1e-4:
            anat_pole = pole_hint.normalized()
        elif is_arm:
            anat_pole = Vector((0.45 if is_left else -0.45, 0.80, -0.40)).normalized()
        else:
            anat_pole = Vector((0.10 if is_left else -0.10, -1.0, 0.0)).normalized()

        pole_tgt_perp = anat_pole - u_tgt * anat_pole.dot(u_tgt)
        cur_pole_world = (rot_root_cand @ e_lat_rest).normalized()
        pole_cur_perp = cur_pole_world - u_tgt * cur_pole_world.dot(u_tgt)
        tgt_len = pole_tgt_perp.length
        cur_len = pole_cur_perp.length
        pole_weight = 0.25 * _smoothstep(0.10, 0.35, tgt_len) * _smoothstep(0.08, 0.25, cur_len)
        if pole_weight > 1e-4:
            pole_tgt_perp /= tgt_len
            pole_cur_perp /= cur_len
            q_pole_twist = pole_cur_perp.rotation_difference(pole_tgt_perp)
            # Keep twist pull gentle so we don't fight Warm Start or hit twist walls abruptly
            q_pole_twist = clamp_quat_angle(q_pole_twist, max_ang_rad * 0.35)
            rot_root_cand = (
                quat_slerp_short(Quaternion((1.0, 0.0, 0.0, 0.0)), q_pole_twist, pole_weight)
                @ rot_root_cand
            ).normalized()

        # Apply root rotation & enforce root's anatomical limit
        rot[root_i] = quat_slerp_short(rot[root_i], rot_root_cand, 0.90)
        if r_node.parent_idx is not None:
            pr = rot[r_node.parent_idx]
            q_rel_r = (pr.inverted() @ rot[root_i]).normalized()
            rot[root_i] = (pr @ project_joint_limit(q_rel_r, r_node.anat_basis, r_node.limit)).normalized()

        # Re-apply exact hinge rotation on mid_i relative to clamped root
        rot[mid_i] = (rot[root_i] @ q_hinge_local).normalized()
        q_rel_m = (rot[root_i].inverted() @ rot[mid_i]).normalized()
        rot[mid_i] = (rot[root_i] @ project_joint_limit(q_rel_m, m_node.anat_basis, m_node.limit)).normalized()

    def _propagate_fk_positions(self, pos: List[Vector], rot: List[Quaternion]) -> None:
        for i in self.skel.topo_order:
            node = self.nodes[i]
            if node.parent_idx is not None:
                p = node.parent_idx
                pos[i] = pos[p] + (rot[p] @ node.rest_offset_from_parent)

    def _enforce_all_joint_limits(self, rot: List[Quaternion]) -> None:
        for i in self.skel.topo_order:
            node = self.nodes[i]
            if node.parent_idx is None:
                continue
            p_rot = rot[node.parent_idx]
            q_rel = (p_rot.inverted() @ rot[i]).normalized()
            q_clamped = project_joint_limit(q_rel, node.anat_basis, node.limit)
            rot[i] = (p_rot @ q_clamped).normalized()

    def _prealign_pelvis_and_spine(
        self,
        inp: IKFrameInput,
    ) -> Tuple[IKFrameInput, Dict[str, float]]:
        """Step 1-2 pre-alignment for full_body IK using equal-weight 4-point rigid translation + sagittal bend.

        1. Runs joint_angle FK under candidate extra sagittal spine flexion/extension and cooperative
           pelvis pitch (zero arbitrary roll; head world target preserved).
        2. Computes the exact closed-form equal-weight translation t* bringing the 4 target-skeleton
           effectors (L/R_Wrist, L/R_Foot) closest to the unscaled source 4-point positions.
        3. Returns an updated IKFrameInput whose Pelvis/Spine_2 serve as the new anchor for Step 3 IK.
        """
        if not (
            self.cfg.enable_pelvis_spine_prealign
            and inp.has_pelvis
            and inp.has_legs
            and inp.has_l_arm
            and inp.has_r_arm
            and inp.l_thigh_pos is not None
            and inp.r_thigh_pos is not None
            and inp.l_shoulder_pos is not None
            and inp.r_shoulder_pos is not None
        ):
            return inp, {}

        pv_i = self.idx["Pelvis"]
        s2_i = self.idx["M_Spine_2"]
        lw_i, rw_i = self.idx["L_Wrist"], self.idx["R_Wrist"]
        lf_i, rf_i = self.idx["L_Foot"], self.idx["R_Foot"]
        e_flex_sp = self.nodes[s2_i].anat_basis.col[0].normalized()
        pv_flex_ax = (inp.pelvis_rot @ e_flex_sp).normalized()
        sp_flex_ax = (inp.spine2_rot @ e_flex_sp).normalized()
        p_src = (inp.l_wrist_pos, inp.r_wrist_pos, inp.l_foot_pos, inp.r_foot_pos)
        reg_w = self.cfg.prealign_reg_weight

        def _eval(sp_deg: float, pv_deg: float):
            sp_rad = math.radians(sp_deg)
            pv_rad = math.radians(pv_deg)
            q_pv_extra = Quaternion(pv_flex_ax, pv_rad)
            q_sp_extra = Quaternion(sp_flex_ax, sp_rad)
            new_pv_rot = quat_shortest(q_pv_extra @ inp.pelvis_rot)
            new_sp2_rot = quat_shortest(q_sp_extra @ inp.spine2_rot)

            inp_mod = IKFrameInput(
                pelvis_pos=inp.pelvis_pos,
                pelvis_rot=new_pv_rot,
                spine2_rot=new_sp2_rot,
                head_rot=inp.head_rot,
                l_wrist_pos=inp.l_wrist_pos,
                l_wrist_rot=inp.l_wrist_rot,
                r_wrist_pos=inp.r_wrist_pos,
                r_wrist_rot=inp.r_wrist_rot,
                l_foot_pos=inp.l_foot_pos,
                l_foot_rot=inp.l_foot_rot,
                r_foot_pos=inp.r_foot_pos,
                r_foot_rot=inp.r_foot_rot,
                has_pelvis=inp.has_pelvis,
                has_legs=inp.has_legs,
                has_spine2=inp.has_spine2,
                has_head=inp.has_head,
                has_l_arm=inp.has_l_arm,
                has_r_arm=inp.has_r_arm,
                has_l_wrist_rot=inp.has_l_wrist_rot,
                has_r_wrist_rot=inp.has_r_wrist_rot,
                l_clavicle_rot=quat_shortest(q_sp_extra @ inp.l_clavicle_rot) if inp.l_clavicle_rot is not None else None,
                r_clavicle_rot=quat_shortest(q_sp_extra @ inp.r_clavicle_rot) if inp.r_clavicle_rot is not None else None,
                l_shoulder_pos=inp.pelvis_pos + (q_sp_extra @ (inp.l_shoulder_pos - inp.pelvis_pos)),
                l_elbow_pos=(
                    inp.pelvis_pos + (q_sp_extra @ (inp.l_elbow_pos - inp.pelvis_pos))
                    if inp.l_elbow_pos is not None
                    else None
                ),
                r_shoulder_pos=inp.pelvis_pos + (q_sp_extra @ (inp.r_shoulder_pos - inp.pelvis_pos)),
                r_elbow_pos=(
                    inp.pelvis_pos + (q_sp_extra @ (inp.r_elbow_pos - inp.pelvis_pos))
                    if inp.r_elbow_pos is not None
                    else None
                ),
                l_thigh_pos=inp.pelvis_pos + (q_pv_extra @ (inp.l_thigh_pos - inp.pelvis_pos)),
                l_knee_pos=(
                    inp.pelvis_pos + (q_pv_extra @ (inp.l_knee_pos - inp.pelvis_pos))
                    if inp.l_knee_pos is not None
                    else None
                ),
                r_thigh_pos=inp.pelvis_pos + (q_pv_extra @ (inp.r_thigh_pos - inp.pelvis_pos)),
                r_knee_pos=(
                    inp.pelvis_pos + (q_pv_extra @ (inp.r_knee_pos - inp.pelvis_pos))
                    if inp.r_knee_pos is not None
                    else None
                ),
            )
            res_ja = self._solve_frame_joint_angle(inp_mod)
            p_fk = (
                res_ja.positions[lw_i],
                res_ja.positions[rw_i],
                res_ja.positions[lf_i],
                res_ja.positions[rf_i],
            )
            t_opt = Vector((0.0, 0.0, 0.0))
            for pf, ps in zip(p_fk, p_src):
                t_opt += (ps - pf) * 0.25
            loss = sum((pf + t_opt - ps).length ** 2 for pf, ps in zip(p_fk, p_src))
            loss += reg_w * (sp_rad * sp_rad + pv_rad * pv_rad)
            return loss, t_opt, inp_mod, res_ja

        sp_min = -abs(self.cfg.prealign_spine_extra_ext_deg)
        sp_max = abs(self.cfg.prealign_spine_extra_flex_deg)
        pv_min = -abs(self.cfg.prealign_pelvis_extra_pitch_back_deg)
        pv_max = abs(self.cfg.prealign_pelvis_extra_pitch_fwd_deg)

        # Coarse 5x5 grid followed by continuous coordinate refinement
        sp_grid = [sp_min + (sp_max - sp_min) * k / 4.0 for k in range(5)]
        pv_grid = [pv_min + (pv_max - pv_min) * k / 4.0 for k in range(5)]
        best_sp, best_pv = 0.0, 0.0
        best_eval = _eval(0.0, 0.0)
        for sp_c in sp_grid:
            for pv_c in pv_grid:
                cand = _eval(sp_c, pv_c)
                if cand[0] < best_eval[0]:
                    best_eval = cand
                    best_sp, best_pv = sp_c, pv_c

        for step in (6.0, 3.0, 1.0, 0.35):
            for ds in (-step, 0.0, step):
                sc = max(sp_min, min(sp_max, best_sp + ds))
                cand = _eval(sc, best_pv)
                if cand[0] < best_eval[0]:
                    best_eval = cand
                    best_sp = sc
            for dp in (-step, 0.0, step):
                pc = max(pv_min, min(pv_max, best_pv + dp))
                cand = _eval(best_sp, pc)
                if cand[0] < best_eval[0]:
                    best_eval = cand
                    best_pv = pc

        _loss, t_opt, inp_mod, rj = best_eval
        new_pv_pos = rj.positions[pv_i] + t_opt
        new_pv_rot = inp_mod.pelvis_rot
        new_sp2_rot = rj.rotations[s2_i]

        inp_aligned = IKFrameInput(
            pelvis_pos=new_pv_pos,
            pelvis_rot=new_pv_rot,
            spine2_rot=new_sp2_rot,
            head_rot=inp.head_rot,
            l_wrist_pos=inp.l_wrist_pos,
            l_wrist_rot=inp.l_wrist_rot,
            r_wrist_pos=inp.r_wrist_pos,
            r_wrist_rot=inp.r_wrist_rot,
            l_foot_pos=inp.l_foot_pos,
            l_foot_rot=inp.l_foot_rot,
            r_foot_pos=inp.r_foot_pos,
            r_foot_rot=inp.r_foot_rot,
            has_pelvis=inp.has_pelvis,
            has_legs=inp.has_legs,
            has_spine2=inp.has_spine2,
            has_head=inp.has_head,
            has_l_arm=inp.has_l_arm,
            has_r_arm=inp.has_r_arm,
            has_l_wrist_rot=inp.has_l_wrist_rot,
            has_r_wrist_rot=inp.has_r_wrist_rot,
            l_clavicle_rot=inp_mod.l_clavicle_rot,
            r_clavicle_rot=inp_mod.r_clavicle_rot,
            l_shoulder_pos=inp_mod.l_shoulder_pos,
            l_elbow_pos=inp_mod.l_elbow_pos,
            r_shoulder_pos=inp_mod.r_shoulder_pos,
            r_elbow_pos=inp_mod.r_elbow_pos,
            l_thigh_pos=inp_mod.l_thigh_pos,
            l_knee_pos=inp_mod.l_knee_pos,
            r_thigh_pos=inp_mod.r_thigh_pos,
            r_knee_pos=inp_mod.r_knee_pos,
            l_wrist_chest_offset=inp.l_wrist_chest_offset,
            r_wrist_chest_offset=inp.r_wrist_chest_offset,
        )
        diags = {
            "pelvis_prealign_shift_mm": (new_pv_pos - inp.pelvis_pos).length * 1000.0,
            "pelvis_prealign_pitch_deg": best_pv,
            "spine_prealign_flex_deg": best_sp,
        }
        return inp_aligned, diags

    def solve_frame(
        self,
        inp: IKFrameInput,
        prev_state: Optional[Tuple[List[Vector], List[Quaternion]]] = None,
        ik_mode: Optional[str] = None,
    ) -> IKFrameResult:
        """Solve a single frame using the selected working mode (default: ``self.ik_mode``)."""
        mode = validate_ik_mode(ik_mode if ik_mode is not None else self.ik_mode)
        if mode == IK_MODE_FULL_BODY:
            inp_use, diags = self._prealign_pelvis_and_spine(inp)
            res = self._solve_frame_full_body(inp_use, prev_state=prev_state)
            res.metrics.update(diags)
            return res
        if mode == IK_MODE_JOINT_ANGLE:
            return self._solve_frame_joint_angle(inp, prev_state=prev_state)
        if mode == IK_MODE_AIM_IK:
            return self._solve_frame_aim_ik(inp, prev_state=prev_state)
        raise NotImplementedError(f"Unsupported ik_mode '{mode}'.")

    def _solve_frame_full_body(
        self,
        inp: IKFrameInput,
        prev_state: Optional[Tuple[List[Vector], List[Quaternion]]] = None,
    ) -> IKFrameResult:
        n = len(self.nodes)
        max_ang_rad = math.radians(self.cfg.max_angle_deg)

        if prev_state is not None and self.cfg.warm_start:
            pos = [p.copy() for p in prev_state[0]]
            rot = [q.copy() for q in prev_state[1]]
            p_idx = self.idx["Pelvis"]
            dq = inp.pelvis_rot @ rot[p_idx].inverted()
            pivot = pos[p_idx].copy()
            for i in range(n):
                pos[i] = inp.pelvis_pos + (dq @ (pos[i] - pivot))
                rot[i] = (dq @ rot[i]).normalized()
            s2_idx = self.idx["M_Spine_2"]
            rot[s2_idx] = quat_slerp_short(rot[s2_idx], inp.spine2_rot, 0.5)
            self._propagate_fk_positions(pos, rot)
        else:
            p0 = self.nodes[0].rest_head
            pos = [inp.pelvis_pos + (inp.pelvis_rot @ (nd.rest_head - p0)) for nd in self.nodes]
            rot = [inp.pelvis_rot.copy() for _ in self.nodes]
            rot[self.idx["M_Spine_2"]] = inp.spine2_rot.copy()
            rot[self.idx["M_Head"]] = inp.head_rot.copy()
            self._propagate_fk_positions(pos, rot)

        raw_pos_targets = {
            "L_Wrist": inp.l_wrist_pos,
            "R_Wrist": inp.r_wrist_pos,
            "L_Foot": inp.l_foot_pos,
            "R_Foot": inp.r_foot_pos,
        }
        rot_targets = {
            "L_Wrist": (inp.l_wrist_rot, self.cfg.effector_rot_alpha),
            "R_Wrist": (inp.r_wrist_rot, self.cfg.effector_rot_alpha),
            "L_Foot": (inp.l_foot_rot, self.cfg.effector_rot_alpha),
            "R_Foot": (inp.r_foot_rot, self.cfg.effector_rot_alpha),
            "M_Head": (inp.head_rot, self.cfg.head_rot_alpha),
        }

        p_idx = self.idx["Pelvis"]
        s2_idx = self.idx["M_Spine_2"]

        # Precompute rest distances for Soft-IK
        rest_limb_dists = {
            name: (self.nodes[end_i].rest_head - self.nodes[root_i].rest_head).length
            for name, root_i, _mid_i, end_i, _clen in self.skel.limb_triplets
        }

        # Precompute pitch-stripped horizontal-yaw knee pole hints from Pelvis & Foot
        foot_pole_hints = {
            "L_Foot": _compute_level_foot_pole_hint(inp.pelvis_rot, inp.l_foot_rot),
            "R_Foot": _compute_level_foot_pole_hint(inp.pelvis_rot, inp.r_foot_rot),
        }

        for _it in range(self.cfg.iterations):
            # 1. Soft-IK modulated limb targets using current shoulder/hip pivot
            eff_pos: Dict[int, Vector] = {}
            eff_pos_by_name: Dict[str, Vector] = {}
            for limb_name, root_i, _mid_i, end_i, chain_len in self.skel.limb_triplets:
                mod_t = self._soft_ik_target(
                    pos[root_i],
                    raw_pos_targets[limb_name],
                    chain_len,
                    rest_limb_dists[limb_name],
                )
                eff_pos[end_i] = mod_t
                eff_pos_by_name[limb_name] = mod_t

            # 2. Limb Triplet Analytical Hinge-Plane + Twist Solve
            for limb_name, root_i, mid_i, end_i, _chain_len in self.skel.limb_triplets:
                self._align_hinge_limb_triplet(
                    root_i,
                    mid_i,
                    end_i,
                    eff_pos_by_name[limb_name],
                    pos,
                    rot,
                    max_ang_rad,
                    pole_hint=foot_pole_hints.get(limb_name),
                )
            self._propagate_fk_positions(pos, rot)

            # 3. Full-Body Bottom-Up Pull toward RAW targets (so Clavicle, Spine_1/2, Pelvis
            #    feel overextension beyond limb length and contribute natural reach!)
            for limb_name, _root_i, _mid_i, end_i, _chain_len in self.skel.limb_triplets:
                pos[end_i] = pos[end_i].lerp(raw_pos_targets[limb_name], self.cfg.effector_pos_alpha)

            # Anchor Pelvis & M_Spine_2 gently toward input (allow up to 3cm/5deg when limbs pull!)
            pos[p_idx] = pos[p_idx].lerp(inp.pelvis_pos, 0.25)
            rot[p_idx] = quat_slerp_short(rot[p_idx], inp.pelvis_rot, 0.25)
            rot[s2_idx] = quat_slerp_short(rot[s2_idx], inp.spine2_rot, 0.30)

            for c_idx in self.skel.rev_topo_order:
                c_node = self.nodes[c_idx]
                p_idx_node = c_node.parent_idx
                if p_idx_node is None:
                    continue
                p_node = self.nodes[p_idx_node]

                r_vec = c_node.rest_offset_from_parent
                if r_vec.length > 1e-4 and p_node.limit.kind != "hinge":
                    cur_vec = rot[p_idx_node] @ r_vec
                    tgt_vec = pos[c_idx] - pos[p_idx_node]
                    if tgt_vec.length > 1e-5 and cur_vec.length > 1e-5:
                        q_aim = clamp_quat_angle(cur_vec.rotation_difference(tgt_vec), max_ang_rad * 0.5)
                        w_sum = p_node.inv_rot_mass + c_node.inv_pos_mass
                        rot_share = min(0.80, max(0.08, p_node.inv_rot_mass / max(w_sum, 1e-6)))
                        # Boost Clavicle aim when wrist is pulling past shoulder reach
                        if "Clavicle" in p_node.name:
                            rot_share = max(rot_share, 0.35)
                        rot[p_idx_node] = (
                            quat_slerp_short(Quaternion((1.0, 0.0, 0.0, 0.0)), q_aim, rot_share)
                            @ rot[p_idx_node]
                        ).normalized()

                socket = pos[p_idx_node] + (rot[p_idx_node] @ r_vec)
                gap = pos[c_idx] - socket
                w_p = p_node.inv_pos_mass
                w_c = c_node.inv_pos_mass * (0.15 if c_idx in eff_pos else 1.0)
                w_sum_pos = max(w_p + w_c, 1e-6)
                corr = gap * self.cfg.over_relaxation
                pos[p_idx_node] = pos[p_idx_node] + corr * (w_p / w_sum_pos)
                pos[c_idx] = pos[c_idx] - corr * (w_c / w_sum_pos)

            # 4. Head & Spine_1/Neck/Clavicle gentle pose retention
            for r_name in ("M_Spine_1", "M_Neck", "L_Clavicle", "R_Clavicle"):
                ri = self.idx[r_name]
                pi = self.nodes[ri].parent_idx
                rot[ri] = quat_slerp_short(
                    rot[ri],
                    rot[pi],
                    self.cfg.pose_retention_gain * self.nodes[ri].stiffness,
                )

            # Head orientation alignment (40:60 sharing between Neck and Head)
            hd_i = self.idx["M_Head"]
            nk_i = self.idx["M_Neck"]
            rot[hd_i] = quat_slerp_short(rot[hd_i], inp.head_rot, self.cfg.head_rot_alpha)
            q_hd_gap = quat_shortest(inp.head_rot @ rot[hd_i].inverted())
            rot[nk_i] = (quat_slerp_short(Quaternion((1, 0, 0, 0)), q_hd_gap, 0.40) @ rot[nk_i]).normalized()

            # 5. Twist-Only Rotational Coupling for Wrist (forearm->Shoulder) and Foot (shin->Thigh)!
            #    Does NOT break end-effector position because twist is around the bone axis!
            for end_name, root_name, mid_name in (
                ("L_Wrist", "L_Shoulder", "L_Elbow"),
                ("R_Wrist", "R_Shoulder", "R_Elbow"),
                ("L_Foot", "L_Thigh", "L_Knee"),
                ("R_Foot", "R_Thigh", "R_Knee"),
            ):
                ei = self.idx[end_name]
                ri = self.idx[root_name]
                mi = self.idx[mid_name]
                e_node = self.nodes[ei]
                q_tgt = rot_targets[end_name][0]
                # Clamp target orientation relative to current shin/forearm
                q_rel_tgt = (rot[mi].inverted() @ q_tgt).normalized()
                q_rel_clamped = project_joint_limit(q_rel_tgt, e_node.anat_basis, e_node.limit)
                q_achieved = (rot[mi] @ q_rel_clamped).normalized()
                rot[ei] = q_achieved
                # Residual rotation after end-effector limit -> project onto root twist axis (attenuated in deep bend
                # so plantarflexion/dorsiflexion twist does not orbit the shin/forearm away from the pole plane).
                q_res = quat_shortest(q_tgt @ q_achieved.inverted())
                if q_res.angle > 1e-4:
                    u_upper = (pos[mi] - pos[ri]).normalized()
                    u_lower = (pos[ei] - pos[mi]).normalized()
                    bend_align = max(0.20, 0.5 * (1.0 + u_upper.dot(u_lower))) if (u_upper.length > 0.5 and u_lower.length > 0.5) else 1.0
                    twist_ax_world = (rot[ri] @ self.nodes[ri].anat_basis.col[2]).normalized()
                    _, q_tw = swing_twist_decompose(q_res, twist_ax_world)
                    q_tw = clamp_quat_angle(q_tw, max_ang_rad * 0.5)
                    rot[ri] = (quat_slerp_short(Quaternion((1, 0, 0, 0)), q_tw, 0.45 * bend_align) @ rot[ri]).normalized()

            # 6. Enforce Hard Clamps, Anatomical Limits, and Re-Align Limbs + FK Positions
            self._clamp_pelvis_and_spine2(pos, rot, inp)
            self._enforce_all_joint_limits(rot)
            self._clamp_pelvis_and_spine2(pos, rot, inp)
            self._propagate_fk_positions(pos, rot)

        # Final clean limb polish + effector orientation clamp (guarantees exact Position > Rotation!)
        for limb_name, root_i, mid_i, end_i, chain_len in self.skel.limb_triplets:
            mod_t = self._soft_ik_target(
                pos[root_i],
                raw_pos_targets[limb_name],
                chain_len,
                rest_limb_dists[limb_name],
            )
            self._align_hinge_limb_triplet(
                root_i,
                mid_i,
                end_i,
                mod_t,
                pos,
                rot,
                max_ang_rad,
                pole_hint=foot_pole_hints.get(limb_name),
            )
        self._propagate_fk_positions(pos, rot)

        for t_name, (q_tgt, _r_alpha) in rot_targets.items():
            ti = self.idx[t_name]
            t_node = self.nodes[ti]
            p_rot = rot[t_node.parent_idx]
            q_rel_tgt = (p_rot.inverted() @ q_tgt).normalized()
            q_clamped = project_joint_limit(q_rel_tgt, t_node.anat_basis, t_node.limit)
            rot[ti] = (p_rot @ q_clamped).normalized()

        metrics = self._compute_frame_metrics(pos, rot, inp)
        return IKFrameResult(positions=pos, rotations=rot, metrics=metrics)

    def _compute_frame_metrics(
        self,
        pos: List[Vector],
        rot: List[Quaternion],
        inp: IKFrameInput,
    ) -> Dict[str, float]:
        lw_i = self.idx["L_Wrist"]
        rw_i = self.idx["R_Wrist"]
        lf_i = self.idx["L_Foot"]
        rf_i = self.idx["R_Foot"]
        hd_i = self.idx["M_Head"]
        pv_i = self.idx["Pelvis"]
        s2_i = self.idx["M_Spine_2"]

        return {
            "l_wrist_pos_err_mm": (pos[lw_i] - inp.l_wrist_pos).length * 1000.0,
            "r_wrist_pos_err_mm": (pos[rw_i] - inp.r_wrist_pos).length * 1000.0,
            "l_foot_pos_err_mm": (pos[lf_i] - inp.l_foot_pos).length * 1000.0,
            "r_foot_pos_err_mm": (pos[rf_i] - inp.r_foot_pos).length * 1000.0,
            "l_wrist_rot_err_deg": quat_angle_deg(rot[lw_i], inp.l_wrist_rot),
            "r_wrist_rot_err_deg": quat_angle_deg(rot[rw_i], inp.r_wrist_rot),
            "l_foot_rot_err_deg": quat_angle_deg(rot[lf_i], inp.l_foot_rot),
            "r_foot_rot_err_deg": quat_angle_deg(rot[rf_i], inp.r_foot_rot),
            "head_rot_err_deg": quat_angle_deg(rot[hd_i], inp.head_rot),
            "pelvis_pos_offset_mm": (pos[pv_i] - inp.pelvis_pos).length * 1000.0,
            "pelvis_rot_offset_deg": quat_angle_deg(rot[pv_i], inp.pelvis_rot),
            "spine2_rot_offset_deg": quat_angle_deg(rot[s2_i], inp.spine2_rot),
        }

    def solve_sequence(
        self,
        frames: List[IKFrameInput],
        ik_mode: Optional[str] = None,
    ) -> List[IKFrameResult]:
        """Solve a frame sequence using the selected working mode (default: ``self.ik_mode``)."""
        mode = validate_ik_mode(ik_mode if ik_mode is not None else self.ik_mode)
        if mode == IK_MODE_FULL_BODY:
            return self._solve_sequence_full_body(frames)
        if mode == IK_MODE_JOINT_ANGLE:
            return self._solve_sequence_joint_angle(frames)
        if mode == IK_MODE_AIM_IK:
            return self._solve_sequence_aim_ik(frames)
        raise NotImplementedError(f"Unsupported ik_mode '{mode}'.")

    def _solve_limb_joint_angles(
        self,
        root_i: int,
        mid_i: int,
        end_i: int,
        src_root_pos: Optional[Vector],
        src_mid_pos: Optional[Vector],
        src_end_pos: Vector,
        q_end_tgt: Optional[Quaternion],
        rot: List[Quaternion],
        prev_rot: Optional[List[Quaternion]],
    ) -> None:
        """Align a 3-joint limb by anatomical upper direction, single-axis hinge angle, bend plane, and end rot."""
        r_node = self.nodes[root_i]
        m_node = self.nodes[mid_i]
        e_node = self.nodes[end_i]

        u_rest_1 = m_node.rest_offset_from_parent.normalized()
        u_rest_2 = e_node.rest_offset_from_parent.normalized()
        e_flex_rest = m_node.anat_basis.col[0].normalized()

        # Rest bend angle in anatomical flexion plane perpendicular to e_flex_rest
        u1_p = (u_rest_1 - e_flex_rest * u_rest_1.dot(e_flex_rest)).normalized()
        u2_p = (u_rest_2 - e_flex_rest * u_rest_2.dot(e_flex_rest)).normalized()
        rest_bend = math.atan2(
            e_flex_rest.dot(u1_p.cross(u2_p)),
            max(-1.0, min(1.0, u1_p.dot(u2_p))),
        )

        if src_root_pos is None or src_mid_pos is None:
            # Fallback when caller did not supply intermediate joint landmarks
            p_root = Vector((0.0, 0.0, 0.0))
            pos_tmp = [n.rest_head.copy() for n in self.nodes]
            self._propagate_fk_positions(pos_tmp, rot)
            p_root = pos_tmp[root_i]
            self._align_hinge_limb_triplet(
                root_i,
                mid_i,
                end_i,
                src_end_pos,
                pos_tmp,
                rot,
                math.radians(180.0),
                pole_hint=None,
            )
            if q_end_tgt is None:
                rot[end_i] = rot[mid_i].copy()
            else:
                q_rel_e = (rot[mid_i].inverted() @ q_end_tgt).normalized()
                rot[end_i] = (rot[mid_i] @ project_joint_limit(q_rel_e, e_node.anat_basis, e_node.limit)).normalized()
            return

        v1 = src_mid_pos - src_root_pos
        v2 = src_end_pos - src_mid_pos
        if v1.length < 1e-6 or v2.length < 1e-6:
            return
        u_up = v1.normalized()
        u_lo = v2.normalized()

        # 1. Single-axis anatomical hinge flexion angle
        desired_total_bend = math.acos(max(-1.0, min(1.0, u_up.dot(u_lo))))
        rel_hinge = desired_total_bend - rest_bend
        rel_hinge = max(
            math.radians(-m_node.limit.flex_neg_deg),
            min(math.radians(m_node.limit.flex_pos_deg), rel_hinge),
        )
        q_hinge_local = Quaternion(e_flex_rest, rel_hinge)

        # 2. Swing root bone so upper limb aligns u_up, then twist around u_up to match bend plane
        q_swing = u_rest_1.rotation_difference(u_up)
        rot_root_cand = q_swing.normalized()
        v_lo_cur = (rot_root_cand @ (q_hinge_local @ u_rest_2)).normalized()

        n_tgt = u_up.cross(u_lo)
        n_cur = u_up.cross(v_lo_cur)
        if n_tgt.length > 0.04 and n_cur.length > 0.04:
            q_plane = n_cur.normalized().rotation_difference(n_tgt.normalized())
            rot_root_cand = (q_plane @ rot_root_cand).normalized()
        elif prev_rot is not None:
            # Near full extension: preserve previous axial twist around u_up
            e_lat_rest = r_node.anat_basis.col[1].normalized()
            prev_lat = prev_rot[root_i] @ e_lat_rest
            cur_lat = rot_root_cand @ e_lat_rest
            prev_perp = prev_lat - u_up * prev_lat.dot(u_up)
            cur_perp = cur_lat - u_up * cur_lat.dot(u_up)
            if prev_perp.length > 0.15 and cur_perp.length > 0.15:
                q_cont = cur_perp.normalized().rotation_difference(prev_perp.normalized())
                rot_root_cand = (q_cont @ rot_root_cand).normalized()

        # Clamp root relative to its parent (Clavicle or Pelvis)
        pr_r = rot[r_node.parent_idx]
        q_rel_r = (pr_r.inverted() @ rot_root_cand).normalized()
        rot[root_i] = (pr_r @ project_joint_limit(q_rel_r, r_node.anat_basis, r_node.limit)).normalized()

        # Apply single-axis hinge to mid bone
        rot_mid = (rot[root_i] @ q_hinge_local).normalized()
        q_rel_m = (rot[root_i].inverted() @ rot_mid).normalized()
        rot[mid_i] = (rot[root_i] @ project_joint_limit(q_rel_m, m_node.anat_basis, m_node.limit)).normalized()

        # Align distal bone (Wrist / Foot), coupling residual axial twist onto root if target rot provided
        if q_end_tgt is None:
            rot[end_i] = rot[mid_i].copy()
            return

        q_rel_e = (rot[mid_i].inverted() @ q_end_tgt).normalized()
        q_clamped_e = project_joint_limit(q_rel_e, e_node.anat_basis, e_node.limit)
        q_achieved = (rot[mid_i] @ q_clamped_e).normalized()
        q_res = quat_shortest(q_end_tgt @ q_achieved.inverted())
        if q_res.angle > 1e-4:
            twist_ax = (rot[root_i] @ r_node.anat_basis.col[2]).normalized()
            _, q_tw = swing_twist_decompose(q_res, twist_ax)
            rot_root_tw = (q_tw @ rot[root_i]).normalized()
            q_rel_r2 = (pr_r.inverted() @ rot_root_tw).normalized()
            rot[root_i] = (pr_r @ project_joint_limit(q_rel_r2, r_node.anat_basis, r_node.limit)).normalized()
            rot_mid = (rot[root_i] @ q_hinge_local).normalized()
            q_rel_m2 = (rot[root_i].inverted() @ rot_mid).normalized()
            rot[mid_i] = (rot[root_i] @ project_joint_limit(q_rel_m2, m_node.anat_basis, m_node.limit)).normalized()
            q_rel_e = (rot[mid_i].inverted() @ q_end_tgt).normalized()
            q_clamped_e = project_joint_limit(q_rel_e, e_node.anat_basis, e_node.limit)

        rot[end_i] = (rot[mid_i] @ q_clamped_e).normalized()

    def _solve_frame_joint_angle(
        self,
        inp: IKFrameInput,
        prev_state: Optional[Tuple[List[Vector], List[Quaternion]]] = None,
    ) -> IKFrameResult:
        """Pure joint-angle retargeting mode (no position IK; ankle-midpoint or Root anchoring)."""
        ident = Quaternion((1.0, 0.0, 0.0, 0.0))
        n = len(self.nodes)
        pos = [nd.rest_head.copy() for nd in self.nodes]
        rot = [ident.copy() for _ in range(n)]
        prev_rot = prev_state[1] if prev_state is not None else None

        # 1. Pelvis rotation (or Rest Pose I for upper-body-only overlays)
        p_idx = self.idx["Pelvis"]
        if inp.has_pelvis:
            rot[p_idx] = quat_shortest(inp.pelvis_rot)

        # 2. Spine (M_Spine_1 : M_Spine_2 = 0.45 : 0.55 split of total spine delta)
        s1_idx = self.idx["M_Spine_1"]
        s2_idx = self.idx["M_Spine_2"]
        if inp.has_spine2:
            s1_node = self.nodes[s1_idx]
            s2_node = self.nodes[s2_idx]
            q_sp_tot = (rot[p_idx].inverted() @ quat_shortest(inp.spine2_rot)).normalized()
            q_s1 = project_joint_limit(quat_slerp_short(ident, q_sp_tot, 0.45), s1_node.anat_basis, s1_node.limit)
            rot[s1_idx] = (rot[p_idx] @ q_s1).normalized()
            q_s2_rem = (rot[s1_idx].inverted() @ quat_shortest(inp.spine2_rot)).normalized()
            q_s2 = project_joint_limit(q_s2_rem, s2_node.anat_basis, s2_node.limit)
            rot[s2_idx] = (rot[s1_idx] @ q_s2).normalized()
        else:
            rot[s1_idx] = rot[p_idx].copy()
            rot[s2_idx] = rot[p_idx].copy()

        # 3. Neck & Head (M_Neck : M_Head = 0.40 : 0.60 split; M_Neck twist_scale=0.20)
        nk_idx = self.idx["M_Neck"]
        hd_idx = self.idx["M_Head"]
        if inp.has_head:
            nk_node = self.nodes[nk_idx]
            hd_node = self.nodes[hd_idx]
            q_nh_tot = (rot[s2_idx].inverted() @ quat_shortest(inp.head_rot)).normalized()
            q_nk = project_joint_limit(quat_slerp_short(ident, q_nh_tot, 0.40), nk_node.anat_basis, nk_node.limit)
            rot[nk_idx] = (rot[s2_idx] @ q_nk).normalized()
            q_hd_rem = (rot[nk_idx].inverted() @ quat_shortest(inp.head_rot)).normalized()
            q_hd = project_joint_limit(q_hd_rem, hd_node.anat_basis, hd_node.limit)
            rot[hd_idx] = (rot[nk_idx] @ q_hd).normalized()
        else:
            rot[nk_idx] = rot[s2_idx].copy()
            rot[hd_idx] = rot[s2_idx].copy()

        # 4. Clavicles & Arms (L / R)
        for side, has_arm, has_wr_rot, cl_rot_in, sh_pos, elb_pos, wri_pos, wri_rot in (
            (
                "L",
                inp.has_l_arm,
                inp.has_l_wrist_rot,
                inp.l_clavicle_rot,
                inp.l_shoulder_pos,
                inp.l_elbow_pos,
                inp.l_wrist_pos,
                inp.l_wrist_rot,
            ),
            (
                "R",
                inp.has_r_arm,
                inp.has_r_wrist_rot,
                inp.r_clavicle_rot,
                inp.r_shoulder_pos,
                inp.r_elbow_pos,
                inp.r_wrist_pos,
                inp.r_wrist_rot,
            ),
        ):
            cl_i = self.idx[f"{side}_Clavicle"]
            sh_i = self.idx[f"{side}_Shoulder"]
            el_i = self.idx[f"{side}_Elbow"]
            wr_i = self.idx[f"{side}_Wrist"]
            if not has_arm:
                rot[cl_i] = rot[s2_idx].copy()
                rot[sh_i] = rot[s2_idx].copy()
                rot[el_i] = rot[s2_idx].copy()
                rot[wr_i] = rot[s2_idx].copy()
                continue

            if cl_rot_in is not None:
                cl_node = self.nodes[cl_i]
                q_cl_rel = (rot[s2_idx].inverted() @ quat_shortest(cl_rot_in)).normalized()
                rot[cl_i] = (rot[s2_idx] @ project_joint_limit(q_cl_rel, cl_node.anat_basis, cl_node.limit)).normalized()
            else:
                rot[cl_i] = rot[s2_idx].copy()

            self._solve_limb_joint_angles(
                sh_i,
                el_i,
                wr_i,
                sh_pos,
                elb_pos,
                wri_pos,
                quat_shortest(wri_rot) if has_wr_rot else None,
                rot,
                prev_rot,
            )

        # 5. Legs (L / R) - keep Rest Pose when source animation has no legs
        for side, th_pos, kn_pos, ft_pos, ft_rot in (
            ("L", inp.l_thigh_pos, inp.l_knee_pos, inp.l_foot_pos, inp.l_foot_rot),
            ("R", inp.r_thigh_pos, inp.r_knee_pos, inp.r_foot_pos, inp.r_foot_rot),
        ):
            th_i = self.idx[f"{side}_Thigh"]
            kn_i = self.idx[f"{side}_Knee"]
            ft_i = self.idx[f"{side}_Foot"]
            if not inp.has_legs:
                rot[th_i] = rot[p_idx].copy()
                rot[kn_i] = rot[p_idx].copy()
                rot[ft_i] = rot[p_idx].copy()
                continue

            self._solve_limb_joint_angles(
                th_i, kn_i, ft_i, th_pos, kn_pos, ft_pos, quat_shortest(ft_rot), rot, prev_rot
            )

        # 6. FK & Root Translation: align FK ankle midpoint to source ankle midpoint if legs exist;
        #    otherwise keep Pelvis pinned at Rest Pose (Root constant).
        self._propagate_fk_positions(pos, rot)
        if inp.has_legs:
            lf_i = self.idx["L_Foot"]
            rf_i = self.idx["R_Foot"]
            fk_ankle_mid = 0.5 * (pos[lf_i] + pos[rf_i])
            tgt_ankle_mid = 0.5 * (inp.l_foot_pos + inp.r_foot_pos)
            shift = tgt_ankle_mid - fk_ankle_mid
            for i in range(n):
                pos[i] = pos[i] + shift

        metrics = self._compute_frame_metrics(pos, rot, inp)
        return IKFrameResult(positions=pos, rotations=rot, metrics=metrics)

    def _extract_elbow_pole(self, pos: List[Vector], rot: List[Quaternion], side: str) -> Vector:
        """Extract anatomical elbow pole direction from the current arm pose."""
        sh_i = self.idx[f"{side}_Shoulder"]
        el_i = self.idx[f"{side}_Elbow"]
        wr_i = self.idx[f"{side}_Wrist"]
        chord = pos[wr_i] - pos[sh_i]
        if chord.length > 1e-4:
            u_ch = chord.normalized()
            el_vec = pos[el_i] - pos[sh_i]
            perp = el_vec - u_ch * el_vec.dot(u_ch)
            if perp.length > 0.02:
                return perp.normalized()
        return (rot[sh_i] @ self.nodes[el_i].anat_basis.col[1]).normalized()

    def _attach_aim_metrics(
        self,
        metrics: Dict[str, float],
        pos: List[Vector],
        aim_targets: Dict[str, Optional[Vector]],
    ) -> None:
        if aim_targets["L_Wrist"] is not None:
            metrics["l_aim_pos_err_mm"] = (pos[self.idx["L_Wrist"]] - aim_targets["L_Wrist"]).length * 1000.0
        if aim_targets["R_Wrist"] is not None:
            metrics["r_aim_pos_err_mm"] = (pos[self.idx["R_Wrist"]] - aim_targets["R_Wrist"]).length * 1000.0

    def _refine_arms_aim_ik(
        self,
        pos: List[Vector],
        rot: List[Quaternion],
        inp: IKFrameInput,
        arm_pole_hints: Optional[Dict[str, Optional[Vector]]] = None,
    ) -> Dict[str, Optional[Vector]]:
        """Refine Clavicle->Shoulder->Elbow->Wrist from a joint_angle pose to chest-relative aim targets.

        Locks lower body, Pelvis, M_Spine_1/2, M_Neck/Head, and clavicle heads; reconstructs wrist
        positions from ``0.5 * (L_Clavicle.head + R_Clavicle.head) + rot[M_Spine_2] @ offset``;
        and solves upper-limb IK while preserving joint_angle elbow planes and wrist orientations.
        """
        s2_idx = self.idx["M_Spine_2"]
        l_cl_idx = self.idx["L_Clavicle"]
        r_cl_idx = self.idx["R_Clavicle"]
        target_clav_mid = 0.5 * (pos[l_cl_idx] + pos[r_cl_idx])
        max_ang_rad = math.radians(self.cfg.max_angle_deg)
        aim_targets: Dict[str, Optional[Vector]] = {"L_Wrist": None, "R_Wrist": None}

        for side, has_arm, has_wr_rot, off_chest, q_wr_tgt_raw in (
            ("L", inp.has_l_arm, inp.has_l_wrist_rot, inp.l_wrist_chest_offset, inp.l_wrist_rot),
            ("R", inp.has_r_arm, inp.has_r_wrist_rot, inp.r_wrist_chest_offset, inp.r_wrist_rot),
        ):
            if not has_arm or off_chest is None:
                continue

            wr_name = f"{side}_Wrist"
            cl_i = self.idx[f"{side}_Clavicle"]
            sh_i = self.idx[f"{side}_Shoulder"]
            el_i = self.idx[f"{side}_Elbow"]
            wr_i = self.idx[wr_name]
            cl_node = self.nodes[cl_i]
            sh_node = self.nodes[sh_i]
            el_node = self.nodes[el_i]
            wr_node = self.nodes[wr_i]

            raw_tgt = target_clav_mid + (rot[s2_idx] @ off_chest)
            aim_targets[wr_name] = raw_tgt

            arm_chain_len = (
                (el_node.rest_head - sh_node.rest_head).length
                + (wr_node.rest_head - el_node.rest_head).length
            )
            rest_arm_dist = (wr_node.rest_head - sh_node.rest_head).length
            q_wr_tgt = quat_shortest(q_wr_tgt_raw)

            pole_hint = arm_pole_hints.get(side) if arm_pole_hints is not None else None
            if pole_hint is None:
                pole_hint = self._extract_elbow_pole(pos, rot, side)

            eff_tgt = raw_tgt
            n_iters = max(1, self.cfg.aim_ik_iterations)
            for _it in range(n_iters):
                pos[sh_i] = pos[cl_i] + (rot[cl_i] @ sh_node.rest_offset_from_parent)
                eff_tgt = self._soft_ik_target(pos[sh_i], raw_tgt, arm_chain_len, rest_arm_dist)
                self._align_hinge_limb_triplet(
                    sh_i,
                    el_i,
                    wr_i,
                    eff_tgt,
                    pos,
                    rot,
                    max_ang_rad,
                    pole_hint=pole_hint,
                )
                pos[el_i] = pos[sh_i] + (rot[sh_i] @ el_node.rest_offset_from_parent)
                pos[wr_i] = pos[el_i] + (rot[el_i] @ wr_node.rest_offset_from_parent)

                # Protract/retract clavicle only when residual reach error remains beyond elbow/shoulder reach
                gap = raw_tgt - pos[wr_i]
                if gap.length > 1e-4 and self.cfg.aim_clavicle_assist > 0.0:
                    r_cl = sh_node.rest_offset_from_parent
                    cur_cl_vec = rot[cl_i] @ r_cl
                    tgt_cl_vec = (pos[sh_i] + gap * self.cfg.aim_clavicle_assist) - pos[cl_i]
                    if cur_cl_vec.length > 1e-5 and tgt_cl_vec.length > 1e-5:
                        q_aim_cl = clamp_quat_angle(
                            cur_cl_vec.rotation_difference(tgt_cl_vec),
                            max_ang_rad * 0.35,
                        )
                        rot_cl_cand = (q_aim_cl @ rot[cl_i]).normalized()
                        q_rel_cl = (rot[s2_idx].inverted() @ rot_cl_cand).normalized()
                        rot[cl_i] = (
                            rot[s2_idx] @ project_joint_limit(q_rel_cl, cl_node.anat_basis, cl_node.limit)
                        ).normalized()
                        pos[sh_i] = pos[cl_i] + (rot[cl_i] @ r_cl)

                if has_wr_rot:
                    q_rel_wr = (rot[el_i].inverted() @ q_wr_tgt).normalized()
                    q_wr_clamped = project_joint_limit(q_rel_wr, wr_node.anat_basis, wr_node.limit)
                    q_achieved = (rot[el_i] @ q_wr_clamped).normalized()
                    rot[wr_i] = q_achieved
                    q_res = quat_shortest(q_wr_tgt @ q_achieved.inverted())
                    if q_res.angle > 1e-4:
                        twist_ax = (rot[sh_i] @ sh_node.anat_basis.col[2]).normalized()
                        _, q_tw = swing_twist_decompose(q_res, twist_ax)
                        q_tw = clamp_quat_angle(q_tw, max_ang_rad * 0.5)
                        rot_sh_cand = (quat_slerp_short(Quaternion((1, 0, 0, 0)), q_tw, 0.45) @ rot[sh_i]).normalized()
                        q_rel_sh = (rot[cl_i].inverted() @ rot_sh_cand).normalized()
                        rot[sh_i] = (
                            rot[cl_i] @ project_joint_limit(q_rel_sh, sh_node.anat_basis, sh_node.limit)
                        ).normalized()
                else:
                    rot[wr_i] = rot[el_i].copy()

            # Final clean hinge polish + wrist clamp so wrist position does not drift from axial twist
            pos[sh_i] = pos[cl_i] + (rot[cl_i] @ sh_node.rest_offset_from_parent)
            eff_tgt = self._soft_ik_target(pos[sh_i], raw_tgt, arm_chain_len, rest_arm_dist)
            self._align_hinge_limb_triplet(
                sh_i,
                el_i,
                wr_i,
                eff_tgt,
                pos,
                rot,
                max_ang_rad,
                pole_hint=pole_hint,
            )
            pos[el_i] = pos[sh_i] + (rot[sh_i] @ el_node.rest_offset_from_parent)
            pos[wr_i] = pos[el_i] + (rot[el_i] @ wr_node.rest_offset_from_parent)
            if has_wr_rot:
                q_rel_wr = (rot[el_i].inverted() @ q_wr_tgt).normalized()
                q_wr_clamped = project_joint_limit(q_rel_wr, wr_node.anat_basis, wr_node.limit)
                rot[wr_i] = (rot[el_i] @ q_wr_clamped).normalized()
            else:
                rot[wr_i] = rot[el_i].copy()

        return aim_targets

    def _solve_frame_aim_ik(
        self,
        inp: IKFrameInput,
        prev_state: Optional[Tuple[List[Vector], List[Quaternion]]] = None,
    ) -> IKFrameResult:
        """Aiming-animation hybrid mode: joint_angle transfer + chest-relative hand position IK."""
        res_ja = self._solve_frame_joint_angle(inp, prev_state=prev_state)
        pos = [p.copy() for p in res_ja.positions]
        rot = [q.copy() for q in res_ja.rotations]
        aim_targets = self._refine_arms_aim_ik(pos, rot, inp)
        metrics = self._compute_frame_metrics(pos, rot, inp)
        self._attach_aim_metrics(metrics, pos, aim_targets)
        return IKFrameResult(positions=pos, rotations=rot, metrics=metrics)

    def _solve_sequence_aim_ik(self, frames: List[IKFrameInput]) -> List[IKFrameResult]:
        """Solve aiming sequence: joint_angle + chest-relative arm IK, plus smoothed polish pass."""
        results: List[IKFrameResult] = []
        arm_poles_per_frame: List[Dict[str, Optional[Vector]]] = []
        prev_state: Optional[Tuple[List[Vector], List[Quaternion]]] = None
        for inp in frames:
            res_ja = self._solve_frame_joint_angle(inp, prev_state=prev_state)
            poles: Dict[str, Optional[Vector]] = {
                side: self._extract_elbow_pole(res_ja.positions, res_ja.rotations, side)
                for side in ("L", "R")
            }
            arm_poles_per_frame.append(poles)

            pos = [p.copy() for p in res_ja.positions]
            rot = [q.copy() for q in res_ja.rotations]
            aim_targets = self._refine_arms_aim_ik(pos, rot, inp, arm_pole_hints=poles)
            metrics = self._compute_frame_metrics(pos, rot, inp)
            self._attach_aim_metrics(metrics, pos, aim_targets)
            res = IKFrameResult(positions=pos, rotations=rot, metrics=metrics)
            results.append(res)
            prev_state = (res.positions, res.rotations)

        if not self.cfg.enable_temporal_smoothing or len(results) <= 2:
            return results

        n = len(self.nodes)
        smoothed_rots = [[r.copy() for r in res.rotations] for res in results]
        for node_i in range(n):
            if node_i in (
                self.idx["Pelvis"],
                self.idx["M_Spine_2"],
                self.idx["L_Wrist"],
                self.idx["R_Wrist"],
                self.idx["L_Foot"],
                self.idx["R_Foot"],
            ):
                continue
            seq = [results[f].rotations[node_i] for f in range(len(results))]
            sm = smooth_quaternion_sequence_zero_phase(
                seq,
                fps=self.cfg.fps,
                min_cutoff=self.cfg.one_euro_min_cutoff_hz,
                beta=self.cfg.one_euro_beta,
                d_cutoff=self.cfg.one_euro_d_cutoff_hz,
            )
            for f in range(len(results)):
                smoothed_rots[f][node_i] = sm[f]

        lf_i = self.idx["L_Foot"]
        rf_i = self.idx["R_Foot"]
        polished: List[IKFrameResult] = []
        for f, inp in enumerate(frames):
            rot_f = smoothed_rots[f]
            self._enforce_all_joint_limits(rot_f)
            pos_f = [nd.rest_head.copy() for nd in self.nodes]
            self._propagate_fk_positions(pos_f, rot_f)
            if inp.has_legs:
                fk_ankle_mid = 0.5 * (pos_f[lf_i] + pos_f[rf_i])
                tgt_ankle_mid = 0.5 * (inp.l_foot_pos + inp.r_foot_pos)
                shift = tgt_ankle_mid - fk_ankle_mid
                for i in range(n):
                    pos_f[i] = pos_f[i] + shift
            aim_targets = self._refine_arms_aim_ik(
                pos_f,
                rot_f,
                inp,
                arm_pole_hints=arm_poles_per_frame[f],
            )
            metrics = self._compute_frame_metrics(pos_f, rot_f, inp)
            self._attach_aim_metrics(metrics, pos_f, aim_targets)
            polished.append(IKFrameResult(positions=pos_f, rotations=rot_f, metrics=metrics))
        return polished

    def _solve_sequence_joint_angle(self, frames: List[IKFrameInput]) -> List[IKFrameResult]:
        """Solve a full sequence in pure joint-angle mode with optional zero-phase smoothing."""
        results: List[IKFrameResult] = []
        prev_state: Optional[Tuple[List[Vector], List[Quaternion]]] = None
        for inp in frames:
            res = self._solve_frame_joint_angle(inp, prev_state=prev_state)
            results.append(res)
            prev_state = (res.positions, res.rotations)

        if not self.cfg.enable_temporal_smoothing or len(results) <= 2:
            return results

        n = len(self.nodes)
        smoothed: List[IKFrameResult] = []
        smoothed_rots = [[r.copy() for r in res.rotations] for res in results]
        for node_i in range(n):
            if node_i in (
                self.idx["Pelvis"],
                self.idx["L_Wrist"],
                self.idx["R_Wrist"],
                self.idx["L_Foot"],
                self.idx["R_Foot"],
            ):
                continue
            seq = [results[f].rotations[node_i] for f in range(len(results))]
            sm = smooth_quaternion_sequence_zero_phase(
                seq,
                fps=self.cfg.fps,
                min_cutoff=self.cfg.one_euro_min_cutoff_hz,
                beta=self.cfg.one_euro_beta,
                d_cutoff=self.cfg.one_euro_d_cutoff_hz,
            )
            for f in range(len(results)):
                smoothed_rots[f][node_i] = sm[f]

        lf_i = self.idx["L_Foot"]
        rf_i = self.idx["R_Foot"]
        for f, inp in enumerate(frames):
            rot_f = smoothed_rots[f]
            self._enforce_all_joint_limits(rot_f)
            pos_f = [nd.rest_head.copy() for nd in self.nodes]
            self._propagate_fk_positions(pos_f, rot_f)
            if inp.has_legs:
                fk_ankle_mid = 0.5 * (pos_f[lf_i] + pos_f[rf_i])
                tgt_ankle_mid = 0.5 * (inp.l_foot_pos + inp.r_foot_pos)
                shift = tgt_ankle_mid - fk_ankle_mid
                for i in range(n):
                    pos_f[i] = pos_f[i] + shift
            smoothed.append(
                IKFrameResult(
                    positions=pos_f,
                    rotations=rot_f,
                    metrics=self._compute_frame_metrics(pos_f, rot_f, inp),
                )
            )
        return smoothed

    def _solve_sequence_full_body(self, frames: List[IKFrameInput]) -> List[IKFrameResult]:
        # Step 1-2: Pre-align Pelvis & Spine anchor per frame (when 4-limb landmarks are available),
        # then smoothly filter the pre-aligned anchor trajectory before running Step 3 full_body IK.
        aligned_frames: List[IKFrameInput] = []
        pre_diags: List[Dict[str, float]] = []
        any_prealigned = False
        for inp in frames:
            inp_al, dg = self._prealign_pelvis_and_spine(inp)
            aligned_frames.append(inp_al)
            pre_diags.append(dg)
            if dg:
                any_prealigned = True

        if any_prealigned and self.cfg.enable_temporal_smoothing and len(aligned_frames) > 2:
            pv_pos_sm = smooth_vector_sequence_zero_phase(
                [f.pelvis_pos for f in aligned_frames],
                fps=self.cfg.fps,
                min_cutoff=self.cfg.one_euro_min_cutoff_hz,
                beta=self.cfg.one_euro_beta,
                d_cutoff=self.cfg.one_euro_d_cutoff_hz,
            )
            pv_rot_sm = smooth_quaternion_sequence_zero_phase(
                [f.pelvis_rot for f in aligned_frames],
                fps=self.cfg.fps,
                min_cutoff=self.cfg.one_euro_min_cutoff_hz,
                beta=self.cfg.one_euro_beta,
                d_cutoff=self.cfg.one_euro_d_cutoff_hz,
            )
            sp2_rot_sm = smooth_quaternion_sequence_zero_phase(
                [f.spine2_rot for f in aligned_frames],
                fps=self.cfg.fps,
                min_cutoff=self.cfg.one_euro_min_cutoff_hz,
                beta=self.cfg.one_euro_beta,
                d_cutoff=self.cfg.one_euro_d_cutoff_hz,
            )
            for idx, (orig, al) in enumerate(zip(frames, aligned_frames)):
                if pre_diags[idx]:
                    al.pelvis_pos = pv_pos_sm[idx]
                    al.pelvis_rot = pv_rot_sm[idx]
                    al.spine2_rot = sp2_rot_sm[idx]
                    pre_diags[idx]["pelvis_prealign_shift_mm"] = (
                        al.pelvis_pos - orig.pelvis_pos
                    ).length * 1000.0

        results: List[IKFrameResult] = []
        prev_state: Optional[Tuple[List[Vector], List[Quaternion]]] = None
        for inp, dg in zip(aligned_frames, pre_diags):
            res = self._solve_frame_full_body(inp, prev_state=prev_state)
            res.metrics.update(dg)
            results.append(res)
            prev_state = (res.positions, res.rotations)

        if not self.cfg.enable_temporal_smoothing or len(results) <= 2:
            return results

        n = len(self.nodes)
        smoothed_world_rots: List[List[Quaternion]] = [
            [r.copy() for r in res.rotations] for res in results
        ]
        for node_i in range(n):
            if node_i in (
                self.idx["Pelvis"],
                self.idx["M_Spine_2"],
                self.idx["L_Wrist"],
                self.idx["R_Wrist"],
                self.idx["L_Foot"],
                self.idx["R_Foot"],
            ):
                continue
            seq = [results[f].rotations[node_i] for f in range(len(results))]
            sm = smooth_quaternion_sequence_zero_phase(
                seq,
                fps=self.cfg.fps,
                min_cutoff=self.cfg.one_euro_min_cutoff_hz,
                beta=self.cfg.one_euro_beta,
                d_cutoff=self.cfg.one_euro_d_cutoff_hz,
            )
            for f in range(len(results)):
                smoothed_world_rots[f][node_i] = sm[f]

        # Polish pass (10 iterations) starting from smoothed trajectory to keep exact contacts
        orig_iters = self.cfg.iterations
        orig_warm = self.cfg.warm_start
        self.cfg.iterations = 10
        self.cfg.warm_start = True
        polished: List[IKFrameResult] = []
        try:
            for f, (inp, dg) in enumerate(zip(aligned_frames, pre_diags)):
                pos_f = [p.copy() for p in results[f].positions]
                rot_f = smoothed_world_rots[f]
                self._enforce_all_joint_limits(rot_f)
                self._clamp_pelvis_and_spine2(pos_f, rot_f, inp)
                self._propagate_fk_positions(pos_f, rot_f)
                res_p = self._solve_frame_full_body(inp, prev_state=(pos_f, rot_f))
                res_p.metrics.update(dg)
                polished.append(res_p)
        finally:
            self.cfg.iterations = orig_iters
            self.cfg.warm_start = orig_warm

        return polished


# ---------------------------------------------------------------------------
# Blender Pose Preview / Keyframe Baking (Phase 1 Direct Node Mapping)
# ---------------------------------------------------------------------------

def apply_logical_result_to_pose(
    skel: LogicalSkeleton,
    res: IKFrameResult,
    frame_idx: Optional[int] = None,
) -> None:
    """Apply solved logical node transforms onto Blender PoseBones for Phase 1 testing."""
    arm_obj = skel.arm_obj
    pbones = arm_obj.pose.bones

    ident = Quaternion((1.0, 0.0, 0.0, 0.0))
    zero_v = Vector((0.0, 0.0, 0.0))
    for pb in pbones:
        pb.rotation_mode = "QUATERNION"
        pb.location = zero_v
        pb.rotation_quaternion = ident

    def set_bone_world_delta(bname: str, q_world_delta: Quaternion, p_world_delta: Quaternion) -> None:
        pb = pbones.get(bname)
        if pb is None:
            return
        b = pb.bone
        q_rest = b.matrix_local.to_quaternion().normalized()
        if b.parent is not None:
            pq_rest = b.parent.matrix_local.to_quaternion().normalized()
            q_parent_world = (p_world_delta @ pq_rest).normalized()
            q_node_world = (q_world_delta @ q_rest).normalized()
            q_rest_rel = (pq_rest.inverted() @ q_rest).normalized()
            q_cur_rel = (q_parent_world.inverted() @ q_node_world).normalized()
            pb.rotation_quaternion = (q_rest_rel.inverted() @ q_cur_rel).normalized()
        else:
            pb.rotation_quaternion = (q_rest.inverted() @ q_world_delta @ q_rest).normalized()

    pv_node = skel.nodes[skel.name_to_idx["Pelvis"]]
    pv_pb = pbones["Pelvis"]
    pv_rest_mat = pv_pb.bone.matrix_local
    pv_pos_delta = res.positions[pv_node.index] - pv_node.rest_head
    pv_pb.location = pv_rest_mat.to_3x3().inverted() @ pv_pos_delta
    pv_q_rest = pv_rest_mat.to_quaternion().normalized()
    pv_pb.rotation_quaternion = (pv_q_rest.inverted() @ res.rotations[pv_node.index] @ pv_q_rest).normalized()

    phase1_target_bone = {
        "M_Spine_1": "M_Spine_1",
        "M_Spine_2": "M_Spine_2",
        "M_Neck": "M_Neck",
        "M_Head": "M_Head",
        "L_Clavicle": "L_Clavicle",
        "R_Clavicle": "R_Clavicle",
        "L_Shoulder": "L_Shoulder_PreRot",
        "R_Shoulder": "R_Shoulder_PreRot",
        "L_Elbow": "L_Elbow",
        "R_Elbow": "R_Elbow",
        "L_Wrist": "L_Wrist",
        "R_Wrist": "R_Wrist",
        "L_Thigh": "L_Thigh_PreRot",
        "R_Thigh": "R_Thigh_PreRot",
        "L_Knee": "L_Knee",
        "R_Knee": "R_Knee",
        "L_Foot": "L_Foot",
        "R_Foot": "R_Foot",
    }

    for node in skel.nodes:
        if node.parent_idx is None:
            continue
        bname = phase1_target_bone[node.name]
        p_rot = res.rotations[node.parent_idx]
        set_bone_world_delta(bname, res.rotations[node.index], p_rot)

    if frame_idx is not None:
        pv_pb.keyframe_insert(data_path="location", frame=frame_idx)
        pv_pb.keyframe_insert(data_path="rotation_quaternion", frame=frame_idx)
        for bname in phase1_target_bone.values():
            pb = pbones.get(bname)
            if pb is not None:
                pb.keyframe_insert(data_path="rotation_quaternion", frame=frame_idx)
