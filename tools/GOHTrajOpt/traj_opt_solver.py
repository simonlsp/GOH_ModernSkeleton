"""Pure NumPy + SciPy Spatiotemporal Trajectory Optimization IK Solver for GOH 70-Bone Skeletons.

Zero ``bpy`` / ``mathutils`` dependency: can run standalone in Conda (e.g. ``MMP_env``)
for batch offline solving or inside Blender when ``scipy`` is available.

Pipeline:
1. Stage 0 (Outlier-Only Cleaning): Hampel/MAD spike detection on positions and
   geodesic midpoint spike detection on orientations; fixes isolated glitches
   without softening crisp intentional motion.
2. Stage 1 (Whole-Limb Plane & Comfort Prior): Extracts continuous limb bend-plane
   normals ``n_limb(t)`` from source 3-joint triangles (bridged across near-straight
   singularities) and builds an anatomically clamped ``joint_angle`` warm seed.
3. Stage 2 (Global Sparse Trajectory Optimization): Jointly optimizes the 28-DOF/frame
   core body chain (Pelvis 6-DOF, Spine1/2 3+3, L/R Clavicle 2+2, L/R Shoulder 3+3,
   L/R Elbow 1+1, L/R Thigh 3+3, L/R Knee 1+1) across all T frames simultaneously using
   ``scipy.optimize.least_squares(..., method='trf', jac_sparsity=...)`` with exact
   AAOS box bounds, smooth elliptical cone barriers, Pseudo-Huber end-effector position
   losses, limb-plane alignment, anatomical comfort priors, and 2nd-order temporal
   smoothness.
4. Stage 3 (Decoupled Distal Orientation Solve): Solves Wrist, Foot, Neck, and Head
   orientations relative to their solved parents with anatomical comfort priors and
   temporal acceleration regularization, strictly preserving ``Position > Rotation``.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix


# ---------------------------------------------------------------------------
# Pure NumPy Quaternion & Rotation Helpers (wxyz convention internally)
# ---------------------------------------------------------------------------

def q_norm(q: np.ndarray) -> np.ndarray:
    """Normalize quaternion(s) (..., 4) in wxyz order and keep w >= 0 hemisphere."""
    n = np.linalg.norm(q, axis=-1, keepdims=True)
    out = np.where(n > 1e-12, q / np.maximum(n, 1e-12), np.array([1.0, 0.0, 0.0, 0.0]))
    neg = out[..., :1] < 0.0
    return np.where(neg, -out, out)


def q_conj(q: np.ndarray) -> np.ndarray:
    out = q.copy()
    out[..., 1:] = -out[..., 1:]
    return out


def q_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Hamilton product for (..., 4) wxyz quaternions."""
    aw, ax, ay, az = a[..., 0], a[..., 1], a[..., 2], a[..., 3]
    bw, bx, by, bz = b[..., 0], b[..., 1], b[..., 2], b[..., 3]
    return np.stack(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ],
        axis=-1,
    )


def q_rotvec_vec(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotate vector(s) v (..., 3) by unit quaternion(s) q (..., 4) wxyz."""
    qv = q[..., 1:4]
    qw = q[..., 0:1]
    t = 2.0 * np.cross(qv, v)
    return v + qw * t + np.cross(qv, t)


def q_to_mat3(q: np.ndarray) -> np.ndarray:
    """Convert unit wxyz quaternion(s) (..., 4) to rotation matrix (..., 3, 3)."""
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    m = np.empty(q.shape[:-1] + (3, 3), dtype=np.float64)
    m[..., 0, 0] = 1.0 - 2.0 * (yy + zz)
    m[..., 0, 1] = 2.0 * (xy - wz)
    m[..., 0, 2] = 2.0 * (xz + wy)
    m[..., 1, 0] = 2.0 * (xy + wz)
    m[..., 1, 1] = 1.0 - 2.0 * (xx + zz)
    m[..., 1, 2] = 2.0 * (yz - wx)
    m[..., 2, 0] = 2.0 * (xz - wy)
    m[..., 2, 1] = 2.0 * (yz + wx)
    m[..., 2, 2] = 1.0 - 2.0 * (xx + yy)
    return m


def mat3_to_q(m: np.ndarray) -> np.ndarray:
    """Convert 3x3 rotation matrix to wxyz quaternion (single or batch)."""
    if m.ndim == 2:
        return mat3_to_q(m[None, ...])[0]
    t = m.shape[0]
    out = np.empty((t, 4), dtype=np.float64)
    for i in range(t):
        r = m[i]
        tr = r[0, 0] + r[1, 1] + r[2, 2]
        if tr > 0.0:
            s = math.sqrt(tr + 1.0) * 2.0
            w = 0.25 * s
            x = (r[2, 1] - r[1, 2]) / s
            y = (r[0, 2] - r[2, 0]) / s
            z = (r[1, 0] - r[0, 1]) / s
        elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
            s = math.sqrt(max(1e-12, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) * 2.0
            w = (r[2, 1] - r[1, 2]) / s
            x = 0.25 * s
            y = (r[0, 1] + r[1, 0]) / s
            z = (r[0, 2] + r[2, 0]) / s
        elif r[1, 1] > r[2, 2]:
            s = math.sqrt(max(1e-12, 1.0 + r[1, 1] - r[0, 0] - r[2, 2])) * 2.0
            w = (r[0, 2] - r[2, 0]) / s
            x = (r[0, 1] + r[1, 0]) / s
            y = 0.25 * s
            z = (r[1, 2] + r[2, 1]) / s
        else:
            s = math.sqrt(max(1e-12, 1.0 + r[2, 2] - r[0, 0] - r[1, 1])) * 2.0
            w = (r[1, 0] - r[0, 1]) / s
            x = (r[0, 2] + r[2, 0]) / s
            y = (r[1, 2] + r[2, 1]) / s
            z = 0.25 * s
        out[i] = (w, x, y, z)
    return q_norm(out)


def rotvec_to_q(rv: np.ndarray) -> np.ndarray:
    """Exponential map from rotation vector(s) (..., 3) to wxyz quaternion(s)."""
    ang = np.linalg.norm(rv, axis=-1, keepdims=True)
    half = 0.5 * ang
    # Taylor safe sinc(x) = sin(x)/x
    small = ang < 1e-6
    scale = np.where(small, 0.5 - (ang * ang) / 48.0, np.sin(half) / np.maximum(ang, 1e-12))
    w = np.cos(half)
    xyz = rv * scale
    return np.concatenate([w, xyz], axis=-1)


def q_to_rotvec(q: np.ndarray) -> np.ndarray:
    """Logarithm map from wxyz quaternion(s) (..., 4) to rotation vector(s) (..., 3)."""
    qn = q_norm(q)
    v = qn[..., 1:4]
    vn = np.linalg.norm(v, axis=-1, keepdims=True)
    ang = 2.0 * np.arctan2(vn, np.clip(qn[..., 0:1], -1.0, 1.0))
    small = vn < 1e-7
    scale = np.where(small, 2.0, ang / np.maximum(vn, 1e-12))
    return v * scale


def q_slerp(q1: np.ndarray, q2: np.ndarray, t: float) -> np.ndarray:
    a = q_norm(q1)
    b = q_norm(q2)
    if float(np.dot(a, b)) < 0.0:
        b = -b
    dot = float(np.clip(np.dot(a, b), -1.0, 1.0))
    if dot > 0.9995:
        return q_norm(a * (1.0 - t) + b * t)
    theta0 = math.acos(dot)
    theta = theta0 * t
    sin0 = math.sin(theta0)
    s1 = math.cos(theta) - dot * math.sin(theta) / sin0
    s2 = math.sin(theta) / sin0
    return q_norm(a * s1 + b * s2)


def q_angle_deg(q1: np.ndarray, q2: np.ndarray) -> float:
    a = q_norm(q1)
    b = q_norm(q2)
    d = abs(float(np.clip(np.dot(a, b), -1.0, 1.0)))
    return math.degrees(2.0 * math.acos(d))


def q_from_two_vecs(u: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Shortest-arc wxyz quaternion rotating unit vector u to unit vector v."""
    un = u / max(float(np.linalg.norm(u)), 1e-12)
    vn = v / max(float(np.linalg.norm(v)), 1e-12)
    d = float(np.clip(np.dot(un, vn), -1.0, 1.0))
    if d > 0.999999:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    if d < -0.999999:
        ax = np.cross(un, np.array([1.0, 0.0, 0.0]))
        if np.linalg.norm(ax) < 1e-4:
            ax = np.cross(un, np.array([0.0, 1.0, 0.0]))
        ax /= np.linalg.norm(ax)
        return np.array([0.0, ax[0], ax[1], ax[2]], dtype=np.float64)
    cr = np.cross(un, vn)
    return q_norm(np.array([1.0 + d, cr[0], cr[1], cr[2]], dtype=np.float64))


def swing_twist_z(q: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Decompose q = q_swing @ q_twist where q_twist is around local Z=(0,0,1)."""
    qn = q_norm(q)
    q_tw = np.array([qn[0], 0.0, 0.0, qn[3]], dtype=np.float64)
    if np.linalg.norm(q_tw) < 1e-8:
        q_tw = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    else:
        q_tw = q_norm(q_tw)
    q_sw = q_norm(q_mul(qn, q_conj(q_tw)))
    return q_sw, q_tw


def anat_params_to_local_q_batch(
    a_flex: np.ndarray,
    a_lat: np.ndarray,
    a_twist: np.ndarray,
    basis_mat: np.ndarray,
) -> np.ndarray:
    """Convert anatomical [flex, lat, twist] (T,) arrays to parent-to-child rest-world delta q (T, 4) wxyz.

    In anatomical frame: ``q_anat = q_swing(a_flex, a_lat, 0) @ q_twist(0, 0, a_twist)``.
    Then conjugated back into rest-world space via ``q_rel = q_b @ q_anat @ q_b^{-1}``.
    """
    t = a_flex.shape[0]
    zeros = np.zeros(t, dtype=np.float64)
    rv_sw = np.stack([a_flex, a_lat, zeros], axis=-1)
    rv_tw = np.stack([zeros, zeros, a_twist], axis=-1)
    q_sw = rotvec_to_q(rv_sw)
    q_tw = rotvec_to_q(rv_tw)
    q_anat = q_mul(q_sw, q_tw)
    q_b = mat3_to_q(basis_mat)
    q_b_inv = q_conj(q_b)
    return q_mul(q_b[None, :], q_mul(q_anat, q_b_inv[None, :]))


def local_q_to_anat_params(q_rel: np.ndarray, basis_mat: np.ndarray, limit: dict) -> Tuple[float, float, float]:
    """Extract clamped (a_flex, a_lat, a_twist) in radians from rest-world delta quaternion q_rel."""
    q_b = mat3_to_q(basis_mat)
    q_anat = q_norm(q_mul(q_conj(q_b), q_mul(q_norm(q_rel), q_b)))
    kind = limit["kind"]
    if kind == "hinge":
        # Project onto e_flex=(1,0,0)
        q_fx = np.array([q_anat[0], q_anat[1], 0.0, 0.0], dtype=np.float64)
        if np.linalg.norm(q_fx) < 1e-8:
            ang = 0.0
        else:
            q_fx = q_norm(q_fx)
            ang = 2.0 * math.atan2(float(q_fx[1]), float(q_fx[0]))
        lo = math.radians(-limit["flex_neg_deg"])
        hi = math.radians(limit["flex_pos_deg"])
        return max(lo, min(hi, ang)), 0.0, 0.0

    q_sw, q_tw = swing_twist_z(q_anat)
    tw_ang = 2.0 * math.atan2(float(q_tw[3]), float(q_tw[0])) * float(limit.get("twist_scale", 1.0))
    tw_lo = math.radians(limit["twist_min_deg"])
    tw_hi = math.radians(limit["twist_max_deg"])
    tw_ang = max(tw_lo, min(tw_hi, tw_ang))

    rv_sw = q_to_rotvec(q_sw)
    ax, ay = float(rv_sw[0]), float(rv_sw[1])
    norm_xy = math.hypot(ax, ay)
    if norm_xy > 1e-6:
        ux, uy = ax / norm_xy, ay / norm_xy
        lim_x = math.radians(limit["flex_pos_deg"] if ux >= 0.0 else limit["flex_neg_deg"])
        lim_y = math.radians(limit["lat_pos_deg"] if uy >= 0.0 else limit["lat_neg_deg"])
        max_sw = 1.0 / math.hypot(ux / max(lim_x, 1e-4), uy / max(lim_y, 1e-4))
        if norm_xy > max_sw:
            scale = max_sw / norm_xy
            ax *= scale
            ay *= scale
    return ax, ay, tw_ang


def project_limit_q(q_rel: np.ndarray, basis_mat: np.ndarray, limit: dict) -> np.ndarray:
    """Exact elliptical-cone + twist projection matching goh_ik_core.project_joint_limit."""
    if limit["kind"] == "free":
        return q_norm(q_rel)
    af, al, at = local_q_to_anat_params(q_rel, basis_mat, limit)
    return anat_params_to_local_q_batch(
        np.array([af]), np.array([al]), np.array([at]), basis_mat
    )[0]


# ---------------------------------------------------------------------------
# Skeleton Spec Container & Configuration
# ---------------------------------------------------------------------------

@dataclass
class PureLogicalSkeleton:
    """Pure-NumPy representation of the 19 logical nodes loaded from skel_specs.json."""

    nodes: List[dict]
    name_to_idx: Dict[str, int]
    topo_order: List[int]
    rest_heads: np.ndarray  # (19, 3)
    rest_offsets: np.ndarray  # (19, 3)
    anat_bases: np.ndarray  # (19, 3, 3)
    limits: List[dict]

    @classmethod
    def from_spec_dict(cls, spec: dict) -> "PureLogicalSkeleton":
        nodes = spec["nodes"]
        name_to_idx = {d["name"]: d["index"] for d in nodes}
        rest_heads = np.array([d["rest_head"] for d in nodes], dtype=np.float64)
        rest_offsets = np.array([d["rest_offset_from_parent"] for d in nodes], dtype=np.float64)
        # Stored as columns [col0, col1, col2] -> transpose to get 3x3 matrix with those columns
        anat_bases = np.array(
            [np.column_stack(d["anat_basis_cols"]) for d in nodes],
            dtype=np.float64,
        )
        limits = [d["limit"] for d in nodes]
        return cls(
            nodes=nodes,
            name_to_idx=name_to_idx,
            topo_order=list(spec["topo_order"]),
            rest_heads=rest_heads,
            rest_offsets=rest_offsets,
            anat_bases=anat_bases,
            limits=limits,
        )


MODE_FULL_BODY = "full_body"
MODE_JOINT_ANGLE = "joint_angle"
SUPPORTED_MODES = (MODE_FULL_BODY, MODE_JOINT_ANGLE)


@dataclass
class TrajOptConfig:
    """Configuration for Spatiotemporal Trajectory Optimization IK."""

    mode: str = MODE_FULL_BODY
    fps: float = 30.0

    # Stage 0: Outlier-only spike cleaning (does NOT soften clean motion)
    enable_spike_cleaning: bool = True
    pos_spike_abs_m: float = 0.025  # Minimum 2nd-diff deviation to be considered a glitch (2.5 cm)
    pos_spike_mad_mult: float = 4.0  # Must also exceed 4.0 * local window MAD
    rot_spike_abs_deg: float = 20.0  # Minimum geodesic midpoint deviation (deg) to fix
    rot_spike_mad_mult: float = 4.0

    # Stage 1: Whole-limb plane reasoning
    limb_plane_min_sin: float = 0.08
    limb_plane_full_sin: float = 0.30
    limb_plane_bridge_smooth_passes: int = 3

    # Stage 2: Global TRF Trajectory Optimization weights & bounds
    max_nfev: int = 80
    ftol: float = 1e-5
    xtol: float = 1e-5

    # Position tracking & smooth ground clearance (softplus, no hard step)
    w_wrist_pos: float = 14.0
    w_foot_pos: float = 16.0
    pos_huber_delta_m: float = 0.05  # Quadratic up to ~5 cm, robust linear saturation beyond
    w_floor_ankle: float = 50.0
    floor_ankle_tau_m: float = 0.006
    w_floor_knee: float = 24.0
    knee_min_z_m: float = 0.045  # Anatomical knee/patella radius clearance above ground
    floor_knee_tau_m: float = 0.010

    # Whole-limb 3D frame alignment (bend-plane normal + orthogonal pole vector)
    w_limb_plane: float = 1.8
    w_limb_pole: float = 2.2

    # Pelvis & Spine anchor (soft trust region so cross-body-size interactions can yield smoothly)
    pelvis_max_shift_m: float = 0.35
    pelvis_max_rot_deg: float = 35.0
    w_pelvis_pos_xy: float = 2.0
    w_pelvis_pos_z: float = 1.4
    w_pelvis_rot: float = 2.2
    w_spine2_world_rot: float = 2.5

    # Distal foot/wrist residual twist coupling inside core optimization
    w_distal_rot_couple: float = 0.45

    # Anatomical comfort & source joint-angle soft prior (smooth continuous potentials)
    w_ja_spine: float = 0.50
    w_ja_clavicle: float = 0.65
    w_ja_shoulder: float = 0.35
    w_ja_thigh: float = 0.45
    w_ja_hinge: float = 0.20
    w_comfort_zone: float = 0.45  # Smooth quartic comfort energy (negligible mid-ROM, strong near edge)
    w_cone_barrier: float = 3.5  # Smooth C-inf softplus barrier near elliptical swing limit
    preferred_elbow_deg: float = 6.0
    preferred_knee_deg: float = 4.0
    w_preferred_hinge: float = 0.45

    # Temporal continuity (Velocity & 2nd-order Acceleration / Jerk suppression)
    w_vel_pelvis_pos: float = 1.2
    w_acc_pelvis_pos: float = 4.5
    w_vel_rot: float = 0.55
    w_acc_rot: float = 2.6

    # Stage 3: Distal orientation smoothing (Wrist, Foot, Neck, Head)
    distal_comfort_pull: float = 0.08
    distal_acc_weight: float = 1.8

    # ------------------------------------------------------------------
    # "joint_angle" mode settings (rotation transfer + post-align + 3A)
    # ------------------------------------------------------------------
    # Step 1: Pure rotational trajectory optimization (no world pos / floor)
    ja_w_limb_dir_upper: float = 4.5
    ja_w_limb_dir_lower: float = 4.5
    ja_w_limb_plane: float = 1.6
    ja_w_limb_pole: float = 2.0
    ja_w_hinge_angle: float = 3.0
    ja_w_pelvis_rot: float = 6.0
    ja_w_spine2_world_rot: float = 5.0
    ja_w_clavicle: float = 3.0
    ja_w_distal_rot_couple: float = 0.65
    ja_pelvis_max_rot_deg: float = 15.0

    # Step 2: Post-rotation Pelvis alignment (2a ankle-mid XY, 2b same-side lower-ankle Z)
    ja_z_blend_band_m: float = 0.015

    # Step 3 (Plan 3A): Upper body locked, Pelvis + Legs (14 DOF) floor & Z-switch polish
    ja_step3_w_pelvis_xy: float = 12.0
    ja_step3_w_pelvis_z: float = 8.0
    ja_step3_w_pelvis_rot: float = 25.0
    ja_step3_w_leg_pose: float = 14.0
    ja_step3_w_floor_ankle: float = 80.0
    ja_step3_w_floor_knee: float = 40.0
    ja_step3_w_vel_pelvis_xy: float = 1.0
    ja_step3_w_acc_pelvis_xy: float = 4.0
    ja_step3_w_vel_pelvis_z: float = 3.0
    ja_step3_w_acc_pelvis_z: float = 14.0
    ja_step3_w_vel_leg: float = 1.0
    ja_step3_w_acc_leg: float = 5.0
    ja_step3_pelvis_max_shift_xy_m: float = 0.08
    ja_step3_pelvis_max_shift_z_m: float = 0.25
    ja_step3_pelvis_max_rot_deg: float = 8.0


# ---------------------------------------------------------------------------
# Stage 0: Outlier-Only Spike Cleaning
# ---------------------------------------------------------------------------

def clean_position_spikes(pos: np.ndarray, abs_thresh: float, mad_mult: float) -> Tuple[np.ndarray, int]:
    """Replace ONLY isolated outlier position spikes detected via 2nd-difference Hampel check."""
    out = pos.copy()
    t = out.shape[0]
    if t < 5:
        return out, 0

    # 2nd difference deviation from linear midpoint: d[i] = p[i] - 0.5*(p[i-1] + p[i+1])
    d = np.zeros(t, dtype=np.float64)
    d[1:-1] = np.linalg.norm(out[1:-1] - 0.5 * (out[:-2] + out[2:]), axis=1)

    fixed = 0
    for i in range(1, t - 1):
        lo = max(1, i - 3)
        hi = min(t - 1, i + 4)
        win = np.delete(d[lo:hi], i - lo)
        med = float(np.median(win))
        mad = float(np.median(np.abs(win - med))) * 1.4826
        thresh = max(abs_thresh, med + mad_mult * max(mad, 1e-4))
        if d[i] > thresh and d[i - 1] <= thresh and d[i + 1] <= thresh:
            out[i] = 0.5 * (out[i - 1] + out[i + 1])
            fixed += 1
    return out, fixed


def clean_quaternion_spikes(quats: np.ndarray, abs_deg: float, mad_mult: float) -> Tuple[np.ndarray, int]:
    """Replace ONLY isolated geodesic orientation spikes without smoothing valid fast turns."""
    out = q_norm(quats)
    t = out.shape[0]
    if t < 5:
        return out, 0

    d_deg = np.zeros(t, dtype=np.float64)
    for i in range(1, t - 1):
        q_mid = q_slerp(out[i - 1], out[i + 1], 0.5)
        d_deg[i] = q_angle_deg(out[i], q_mid)

    fixed = 0
    for i in range(1, t - 1):
        lo = max(1, i - 3)
        hi = min(t - 1, i + 4)
        win = np.delete(d_deg[lo:hi], i - lo)
        med = float(np.median(win))
        mad = float(np.median(np.abs(win - med))) * 1.4826
        thresh = max(abs_deg, med + mad_mult * max(mad, 0.5))
        if d_deg[i] > thresh and d_deg[i - 1] <= thresh and d_deg[i + 1] <= thresh:
            out[i] = q_slerp(out[i - 1], out[i + 1], 0.5)
            fixed += 1
    return out, fixed


# ---------------------------------------------------------------------------
# Stage 1: Whole-Limb Plane Reasoning & Joint-Angle Seed Extraction
# ---------------------------------------------------------------------------

def _smoothstep(edge0: float, edge1: float, x: float) -> float:
    if edge1 <= edge0:
        return 1.0 if x >= edge1 else 0.0
    u = max(0.0, min(1.0, (x - edge0) / (edge1 - edge0)))
    return u * u * (3.0 - 2.0 * u)


def _bridge_unit_vectors(vecs: np.ndarray, conf: np.ndarray, fallback: np.ndarray, smooth_passes: int) -> np.ndarray:
    """Bridge unit vectors across low-confidence gaps with sign continuity and mild weak-zone smoothing."""
    t = vecs.shape[0]
    out = vecs.copy()
    fb = fallback / max(float(np.linalg.norm(fallback)), 1e-8)
    for i in range(t):
        if conf[i] <= 0.05 or np.linalg.norm(out[i]) < 1e-6:
            out[i] = fb
        else:
            out[i] = out[i] / np.linalg.norm(out[i])

    if np.any(conf > 0.25):
        fwd = out.copy()
        last_v = out[int(np.argmax(conf > 0.25))].copy()
        for i in range(t):
            if conf[i] >= 0.35:
                if float(np.dot(fwd[i], last_v)) < -0.5 and conf[i] < 0.7:
                    fwd[i] = -fwd[i]
                last_v = fwd[i]
            else:
                fwd[i] = last_v

        bwd = out.copy()
        last_v = out[t - 1 - int(np.argmax((conf > 0.25)[::-1]))].copy()
        for i in range(t - 1, -1, -1):
            if conf[i] >= 0.35:
                if float(np.dot(bwd[i], last_v)) < -0.5 and conf[i] < 0.7:
                    bwd[i] = -bwd[i]
                last_v = bwd[i]
            else:
                bwd[i] = last_v

        for i in range(t):
            if conf[i] < 0.35:
                avg = fwd[i] + bwd[i]
                nrm = float(np.linalg.norm(avg))
                out[i] = avg / nrm if nrm > 1e-6 else fwd[i]

    for _ in range(smooth_passes):
        nxt = out.copy()
        for i in range(1, t - 1):
            w_self = 0.25 + 0.75 * conf[i]
            avg = w_self * out[i] + 0.5 * (1.0 - w_self) * (out[i - 1] + out[i + 1])
            nrm = float(np.linalg.norm(avg))
            if nrm > 1e-6:
                nxt[i] = avg / nrm
        out = nxt
    return out


def extract_continuous_limb_frames(
    p_root: np.ndarray,
    p_mid: np.ndarray,
    p_end: np.ndarray,
    fallback_normal: np.ndarray,
    fallback_pole: np.ndarray,
    cfg: TrajOptConfig,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Extract continuous bend-plane normals (T, 3), orthogonal pole vectors (T, 3), and confidences (T,)."""
    t = p_root.shape[0]
    v1 = p_mid - p_root
    v2 = p_end - p_mid
    chord = p_end - p_root
    l1 = np.linalg.norm(v1, axis=1)
    l2 = np.linalg.norm(v2, axis=1)
    ch_n = np.linalg.norm(chord, axis=1, keepdims=True)
    u_ch = chord / np.maximum(ch_n, 1e-8)

    cr = np.cross(v1, v2)
    cr_norm = np.linalg.norm(cr, axis=1)
    sin_ang = cr_norm / np.maximum(l1 * l2, 1e-8)

    v1_perp = v1 - u_ch * np.sum(v1 * u_ch, axis=1, keepdims=True)
    v1p_norm = np.linalg.norm(v1_perp, axis=1)

    conf = np.zeros(t, dtype=np.float64)
    raw_n = np.zeros((t, 3), dtype=np.float64)
    raw_p = np.zeros((t, 3), dtype=np.float64)
    for i in range(t):
        c = _smoothstep(cfg.limb_plane_min_sin, cfg.limb_plane_full_sin, float(sin_ang[i]))
        conf[i] = c
        if cr_norm[i] > 1e-6 and v1p_norm[i] > 1e-5 and c > 0.05:
            raw_n[i] = cr[i] / cr_norm[i]
            raw_p[i] = v1_perp[i] / v1p_norm[i]

    normals = _bridge_unit_vectors(raw_n, conf, fallback_normal, cfg.limb_plane_bridge_smooth_passes)
    poles = _bridge_unit_vectors(raw_p, conf, fallback_pole, cfg.limb_plane_bridge_smooth_passes)
    return normals, poles, conf


# ---------------------------------------------------------------------------
# Pure NumPy Source Extraction from GOHAnim
# ---------------------------------------------------------------------------

def extract_source_arrays_from_anm(
    anm: Any,
    skel: PureLogicalSkeleton,
    cfg: TrajOptConfig,
) -> Dict[str, Any]:
    """Extract and spike-clean all GOHAnim source trajectories into pure NumPy arrays."""
    from GOHAnimReader.goh_anim import quat_conj_xyzw, quat_mul_xyzw, quat_rotate_vec_xyzw
    from GOHAnimReader.ik_adapter import GOHToIKAdapter

    class _AdapterNode:
        def __init__(self, d: dict):
            self.rest_head = np.array(d["rest_head"], dtype=np.float64)

    class _AdapterSkel:
        def __init__(self, sk: PureLogicalSkeleton):
            self.nodes = [_AdapterNode(d) for d in sk.nodes]
            self.name_to_idx = sk.name_to_idx

    ad = GOHToIKAdapter(anm, target_skel=_AdapterSkel(skel))
    n_frames = anm.FrameCount

    def xyzw_to_wxyz(arr: np.ndarray) -> np.ndarray:
        return q_norm(np.concatenate([arr[..., 3:4], arr[..., 0:3]], axis=-1))

    ident_seq = np.tile(np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64), (n_frames, 1))
    pelvis_rot = (
        xyzw_to_wxyz(ad._delta_quat_seq(ad.bones["pelvis"], ad.rest_ref.pelvis_rot_xyzw))
        if ad.has_pelvis
        else ident_seq.copy()
    )
    spine2_rot = (
        xyzw_to_wxyz(ad._delta_quat_seq(ad.bones["spine2"], ad.rest_ref.spine2_rot_xyzw, apply_upper_fix=True))
        if ad.has_spine2
        else ident_seq.copy()
    )
    head_rot = (
        xyzw_to_wxyz(ad._delta_quat_seq(ad.bones["head"], ad.rest_ref.head_rot_xyzw, apply_upper_fix=True))
        if ad.has_head
        else ident_seq.copy()
    )

    l_clav_xyzw = ad._compute_clavicle_rot_seq(
        "l", np.concatenate([spine2_rot[:, 1:4], spine2_rot[:, 0:1]], axis=-1)
    )
    r_clav_xyzw = ad._compute_clavicle_rot_seq(
        "r", np.concatenate([spine2_rot[:, 1:4], spine2_rot[:, 0:1]], axis=-1)
    )
    l_clav_rot = xyzw_to_wxyz(l_clav_xyzw) if l_clav_xyzw is not None else spine2_rot.copy()
    r_clav_rot = xyzw_to_wxyz(r_clav_xyzw) if r_clav_xyzw is not None else spine2_rot.copy()

    def _pos(key: str, upper_fix: bool = False) -> np.ndarray:
        b = ad.bones[key]
        if not b:
            return np.zeros((n_frames, 3), dtype=np.float64)
        raw = ad._upper_gpos(b) if upper_fix else anm.get_global_pos(b).astype(np.float64)
        return raw * ad.extra_scale

    l_sh = _pos("l_shoulder", True)
    l_el = _pos("l_elbow", True)
    l_wr = _pos("l_wrist", True)
    r_sh = _pos("r_shoulder", True)
    r_el = _pos("r_elbow", True)
    r_wr = _pos("r_wrist", True)
    l_th = _pos("l_thigh")
    l_kn = _pos("l_knee")
    l_ft = _pos("l_foot")
    r_th = _pos("r_thigh")
    r_kn = _pos("r_knee")
    r_ft = _pos("r_foot")

    l_wr_rot = (
        xyzw_to_wxyz(ad._delta_quat_seq(ad.bones["l_wrist"], ad.rest_ref.l_wrist_rot_xyzw, apply_upper_fix=True))
        if ad.has_l_arm
        else ident_seq.copy()
    )
    r_wr_rot = (
        xyzw_to_wxyz(ad._delta_quat_seq(ad.bones["r_wrist"], ad.rest_ref.r_wrist_rot_xyzw, apply_upper_fix=True))
        if ad.has_r_arm
        else ident_seq.copy()
    )
    l_ft_rot = (
        xyzw_to_wxyz(ad._delta_quat_seq(ad.bones["l_foot"], ad.rest_ref.l_foot_rot_xyzw))
        if ad.has_legs
        else ident_seq.copy()
    )
    r_ft_rot = (
        xyzw_to_wxyz(ad._delta_quat_seq(ad.bones["r_foot"], ad.rest_ref.r_foot_rot_xyzw))
        if ad.has_legs
        else ident_seq.copy()
    )

    # Clean isolated spikes BEFORE computing min_fz / pelvis_pos[0] anchor so glitches
    # never corrupt ground height or XY origin alignment.
    spike_counts: Dict[str, int] = {}
    if cfg.enable_spike_cleaning:
        for nm, arr in (
            ("l_wr", l_wr), ("r_wr", r_wr), ("l_ft", l_ft), ("r_ft", r_ft),
            ("l_el", l_el), ("r_el", r_el), ("l_kn", l_kn), ("r_kn", r_kn),
            ("l_sh", l_sh), ("r_sh", r_sh), ("l_th", l_th), ("r_th", r_th),
        ):
            cleaned, cnt = clean_position_spikes(arr, cfg.pos_spike_abs_m, cfg.pos_spike_mad_mult)
            arr[:] = cleaned
            if nm not in ("l_sh", "r_sh", "l_th", "r_th"):
                spike_counts[nm] = cnt
        for nm, qarr in (
            ("pelvis_rot", pelvis_rot), ("spine2_rot", spine2_rot), ("head_rot", head_rot),
            ("l_wr_rot", l_wr_rot), ("r_wr_rot", r_wr_rot),
            ("l_ft_rot", l_ft_rot), ("r_ft_rot", r_ft_rot),
        ):
            cleaned_q, cnt = clean_quaternion_spikes(qarr, cfg.rot_spike_abs_deg, cfg.rot_spike_mad_mult)
            qarr[:] = cleaned_q
            spike_counts[nm] = cnt

    if ad.has_legs:
        hip_mid = 0.5 * (l_th + r_th)
        pelvis_pos = hip_mid + q_rotvec_vec(pelvis_rot, np.broadcast_to(ad.pelvis_from_hip_offset, hip_mid.shape))
        if cfg.enable_spike_cleaning:
            cleaned_pv, pv_cnt = clean_position_spikes(pelvis_pos, cfg.pos_spike_abs_m, cfg.pos_spike_mad_mult)
            pelvis_pos[:] = cleaned_pv
            spike_counts["pelvis_pos"] = pv_cnt
        xy_shift = np.array([pelvis_pos[0, 0], pelvis_pos[0, 1], 0.0], dtype=np.float64)
        min_fz = float(min(np.min(l_ft[:, 2]), np.min(r_ft[:, 2])))
        shift = np.array([xy_shift[0], xy_shift[1], -(ad.ref_ankle_z - min_fz)], dtype=np.float64)
        for arr in (pelvis_pos, l_sh, l_el, l_wr, r_sh, r_el, r_wr, l_th, l_kn, l_ft, r_th, r_kn, r_ft):
            arr -= shift
    else:
        pelvis_pos = np.broadcast_to(ad._ref_pelvis_head, (n_frames, 3)).copy()
        if cfg.enable_spike_cleaning:
            spike_counts["pelvis_pos"] = 0

    # Reorder spike_counts keys cleanly
    if cfg.enable_spike_cleaning:
        ordered_keys = (
            "pelvis_pos", "l_wr", "r_wr", "l_ft", "r_ft", "l_el", "r_el", "l_kn", "r_kn",
            "pelvis_rot", "spine2_rot", "head_rot", "l_wr_rot", "r_wr_rot", "l_ft_rot", "r_ft_rot",
        )
        spike_counts = {k: spike_counts.get(k, 0) for k in ordered_keys}

    l_fcurl = ad._extract_finger_curl_seq("l")
    r_fcurl = ad._extract_finger_curl_seq("r")
    l_toe = ad._extract_toe_deg_seq("l")
    r_toe = ad._extract_toe_deg_seq("r")

    return {
        "n_frames": n_frames,
        "ref_ankle_z": float(ad.ref_ankle_z),
        "has_pelvis": ad.has_pelvis,
        "has_legs": ad.has_legs,
        "has_spine2": ad.has_spine2,
        "has_head": ad.has_head,
        "has_l_arm": ad.has_l_arm,
        "has_r_arm": ad.has_r_arm,
        "has_l_wrist_rot": ad.has_l_wrist_rot,
        "has_r_wrist_rot": ad.has_r_wrist_rot,
        "pelvis_pos": pelvis_pos,
        "pelvis_rot": pelvis_rot,
        "spine2_rot": spine2_rot,
        "head_rot": head_rot,
        "l_clav_rot": l_clav_rot,
        "r_clav_rot": r_clav_rot,
        "l_sh": l_sh, "l_el": l_el, "l_wr": l_wr, "l_wr_rot": l_wr_rot,
        "r_sh": r_sh, "r_el": r_el, "r_wr": r_wr, "r_wr_rot": r_wr_rot,
        "l_th": l_th, "l_kn": l_kn, "l_ft": l_ft, "l_ft_rot": l_ft_rot,
        "r_th": r_th, "r_kn": r_kn, "r_ft": r_ft, "r_ft_rot": r_ft_rot,
        "l_toe_deg": l_toe, "r_toe_deg": r_toe,
        "l_fingers_curl": l_fcurl, "r_fingers_curl": r_fcurl,
        "l_thumb_curl": l_fcurl * 0.85, "r_thumb_curl": r_fcurl * 0.85,
        "spike_counts": spike_counts,
    }


# ---------------------------------------------------------------------------
# Joint-Angle Seed Builder & Vectorized 28-DOF Core FK
# ---------------------------------------------------------------------------

# 28 DOFs per frame in core position + limb-plane optimization:
#  [0:3]   pelvis_pos_delta (world meters relative to source pelvis_pos)
#  [3:6]   pelvis_rot_rv    (world delta rotvec applied on top of source pelvis_rot)
#  [6:9]   M_Spine_1        (flex, lat, twist)
#  [9:12]  M_Spine_2        (flex, lat, twist)
#  [12:14] L_Clavicle       (flex, lat)
#  [14:16] R_Clavicle       (flex, lat)
#  [16:19] L_Shoulder       (flex, lat, twist)
#  [19]    L_Elbow          (flex)
#  [20:23] R_Shoulder       (flex, lat, twist)
#  [23]    R_Elbow          (flex)
#  [24:27] L_Thigh          (flex, lat, twist)
#  [27]    L_Knee           (flex)
#  [28:31] R_Thigh          (flex, lat, twist)
#  [31]    R_Knee           (flex)
# Total: 32 DOFs per frame!
N_DOF = 32


def _solve_limb_ja_seed(
    skel: PureLogicalSkeleton,
    root_i: int,
    mid_i: int,
    end_i: int,
    p_root_src: np.ndarray,
    p_mid_src: np.ndarray,
    p_end_src: np.ndarray,
    q_parent_world: np.ndarray,
    limb_planes: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray]:
    """Extract anatomically clamped (T, 3) root params and (T,) hinge flex seed."""
    t = p_root_src.shape[0]
    u_rest_1 = skel.rest_offsets[mid_i]
    u_rest_1 = u_rest_1 / np.linalg.norm(u_rest_1)
    u_rest_2 = skel.rest_offsets[end_i]
    u_rest_2 = u_rest_2 / np.linalg.norm(u_rest_2)
    e_flex_rest = skel.anat_bases[mid_i][:, 0]
    e_flex_rest = e_flex_rest / np.linalg.norm(e_flex_rest)

    u1_p = u_rest_1 - e_flex_rest * float(np.dot(u_rest_1, e_flex_rest))
    u1_p /= np.linalg.norm(u1_p)
    u2_p = u_rest_2 - e_flex_rest * float(np.dot(u_rest_2, e_flex_rest))
    u2_p /= np.linalg.norm(u2_p)
    rest_bend = math.atan2(
        float(np.dot(e_flex_rest, np.cross(u1_p, u2_p))),
        float(np.clip(np.dot(u1_p, u2_p), -1.0, 1.0)),
    )

    root_params = np.zeros((t, 3), dtype=np.float64)
    mid_flex = np.zeros(t, dtype=np.float64)
    lim_r = skel.limits[root_i]
    lim_m = skel.limits[mid_i]
    m_lo = math.radians(-lim_m["flex_neg_deg"])
    m_hi = math.radians(lim_m["flex_pos_deg"])

    for i in range(t):
        v1 = p_mid_src[i] - p_root_src[i]
        v2 = p_end_src[i] - p_mid_src[i]
        if np.linalg.norm(v1) < 1e-5 or np.linalg.norm(v2) < 1e-5:
            continue
        u_up = v1 / np.linalg.norm(v1)
        u_lo = v2 / np.linalg.norm(v2)
        desired_bend = math.acos(float(np.clip(np.dot(u_up, u_lo), -1.0, 1.0)))
        rel_hinge = max(m_lo, min(m_hi, desired_bend - rest_bend))
        mid_flex[i] = rel_hinge

        q_hinge = rotvec_to_q(e_flex_rest * rel_hinge)
        q_sw = q_from_two_vecs(u_rest_1, u_up)
        v_lo_cur = q_rotvec_vec(q_sw, q_rotvec_vec(q_hinge, u_rest_2))
        v_lo_cur /= max(float(np.linalg.norm(v_lo_cur)), 1e-8)

        n_tgt = limb_planes[i]
        n_cur = np.cross(u_up, v_lo_cur)
        if np.linalg.norm(n_cur) > 0.04 and np.linalg.norm(n_tgt) > 0.04:
            n_cur /= np.linalg.norm(n_cur)
            n_tgt_u = n_tgt / np.linalg.norm(n_tgt)
            q_plane = q_from_two_vecs(n_cur, n_tgt_u)
            q_root_w = q_norm(q_mul(q_plane, q_sw))
        else:
            q_root_w = q_sw

        q_rel = q_norm(q_mul(q_conj(q_parent_world[i]), q_root_w))
        af, al, at = local_q_to_anat_params(q_rel, skel.anat_bases[root_i], lim_r)
        root_params[i] = (af, al, at)

    return root_params, mid_flex


def compute_ja_seed_and_planes(
    src: Dict[str, Any],
    skel: PureLogicalSkeleton,
    cfg: TrajOptConfig,
) -> Dict[str, Any]:
    """Compute Stage 1 continuous limb planes and initial 32-DOF joint_angle seed."""
    t = src["n_frames"]
    idx = skel.name_to_idx

    # Continuous limb frames (bend-plane normal + orthogonal pole vector) from source 3-joint triangles
    n_l_arm, u_l_arm, c_l_arm = extract_continuous_limb_frames(
        src["l_sh"], src["l_el"], src["l_wr"], np.array([0.0, 0.5, 0.86]), np.array([0.45, 0.80, -0.40]), cfg
    )
    n_r_arm, u_r_arm, c_r_arm = extract_continuous_limb_frames(
        src["r_sh"], src["r_el"], src["r_wr"], np.array([0.0, -0.5, -0.86]), np.array([-0.45, 0.80, -0.40]), cfg
    )
    n_l_leg, u_l_leg, c_l_leg = extract_continuous_limb_frames(
        src["l_th"], src["l_kn"], src["l_ft"], np.array([1.0, 0.0, 0.0]), np.array([0.10, -1.0, 0.0]), cfg
    )
    n_r_leg, u_r_leg, c_r_leg = extract_continuous_limb_frames(
        src["r_th"], src["r_kn"], src["r_ft"], np.array([1.0, 0.0, 0.0]), np.array([-0.10, -1.0, 0.0]), cfg
    )

    x0 = np.zeros((t, N_DOF), dtype=np.float64)

    # Spine1 : Spine2 = 0.45 : 0.55 split
    sp1_p = np.zeros((t, 3), dtype=np.float64)
    sp2_p = np.zeros((t, 3), dtype=np.float64)
    q_pv = src["pelvis_rot"]
    q_s1 = np.zeros((t, 4), dtype=np.float64)
    q_s2 = np.zeros((t, 4), dtype=np.float64)
    s1_i, s2_i = idx["M_Spine_1"], idx["M_Spine_2"]

    for i in range(t):
        q_tot = q_norm(q_mul(q_conj(q_pv[i]), src["spine2_rot"][i]))
        q_half = q_slerp(np.array([1.0, 0.0, 0.0, 0.0]), q_tot, 0.45)
        a1 = local_q_to_anat_params(q_half, skel.anat_bases[s1_i], skel.limits[s1_i])
        sp1_p[i] = a1
        q_s1_rel = anat_params_to_local_q_batch(
            np.array([a1[0]]), np.array([a1[1]]), np.array([a1[2]]), skel.anat_bases[s1_i]
        )[0]
        q_s1[i] = q_norm(q_mul(q_pv[i], q_s1_rel))
        q_rem = q_norm(q_mul(q_conj(q_s1[i]), src["spine2_rot"][i]))
        a2 = local_q_to_anat_params(q_rem, skel.anat_bases[s2_i], skel.limits[s2_i])
        sp2_p[i] = a2
        q_s2_rel = anat_params_to_local_q_batch(
            np.array([a2[0]]), np.array([a2[1]]), np.array([a2[2]]), skel.anat_bases[s2_i]
        )[0]
        q_s2[i] = q_norm(q_mul(q_s1[i], q_s2_rel))

    x0[:, 6:9] = sp1_p
    x0[:, 9:12] = sp2_p

    # Clavicles
    l_cl_i, r_cl_i = idx["L_Clavicle"], idx["R_Clavicle"]
    l_cl_p = np.zeros((t, 2), dtype=np.float64)
    r_cl_p = np.zeros((t, 2), dtype=np.float64)
    q_l_cl = np.zeros((t, 4), dtype=np.float64)
    q_r_cl = np.zeros((t, 4), dtype=np.float64)
    for i in range(t):
        al = local_q_to_anat_params(
            q_norm(q_mul(q_conj(q_s2[i]), src["l_clav_rot"][i])),
            skel.anat_bases[l_cl_i],
            skel.limits[l_cl_i],
        )
        l_cl_p[i] = (al[0], al[1])
        q_l_cl[i] = q_norm(q_mul(q_s2[i], anat_params_to_local_q_batch(
            np.array([al[0]]), np.array([al[1]]), np.array([0.0]), skel.anat_bases[l_cl_i]
        )[0]))

        ar = local_q_to_anat_params(
            q_norm(q_mul(q_conj(q_s2[i]), src["r_clav_rot"][i])),
            skel.anat_bases[r_cl_i],
            skel.limits[r_cl_i],
        )
        r_cl_p[i] = (ar[0], ar[1])
        q_r_cl[i] = q_norm(q_mul(q_s2[i], anat_params_to_local_q_batch(
            np.array([ar[0]]), np.array([ar[1]]), np.array([0.0]), skel.anat_bases[r_cl_i]
        )[0]))

    x0[:, 12:14] = l_cl_p
    x0[:, 14:16] = r_cl_p

    # Limbs
    l_sh_p, l_el_a = _solve_limb_ja_seed(
        skel, idx["L_Shoulder"], idx["L_Elbow"], idx["L_Wrist"],
        src["l_sh"], src["l_el"], src["l_wr"], q_l_cl, n_l_arm
    )
    r_sh_p, r_el_a = _solve_limb_ja_seed(
        skel, idx["R_Shoulder"], idx["R_Elbow"], idx["R_Wrist"],
        src["r_sh"], src["r_el"], src["r_wr"], q_r_cl, n_r_arm
    )
    l_th_p, l_kn_a = _solve_limb_ja_seed(
        skel, idx["L_Thigh"], idx["L_Knee"], idx["L_Foot"],
        src["l_th"], src["l_kn"], src["l_ft"], q_pv, n_l_leg
    )
    r_th_p, r_kn_a = _solve_limb_ja_seed(
        skel, idx["R_Thigh"], idx["R_Knee"], idx["R_Foot"],
        src["r_th"], src["r_kn"], src["r_ft"], q_pv, n_r_leg
    )

    x0[:, 16:19] = l_sh_p
    x0[:, 19] = l_el_a
    x0[:, 20:23] = r_sh_p
    x0[:, 23] = r_el_a
    x0[:, 24:27] = l_th_p
    x0[:, 27] = l_kn_a
    x0[:, 28:31] = r_th_p
    x0[:, 31] = r_kn_a

    # Enforce preferred minimum hinge bend in seed
    x0[:, 19] = np.maximum(x0[:, 19], math.radians(cfg.preferred_elbow_deg))
    x0[:, 23] = np.maximum(x0[:, 23], math.radians(cfg.preferred_elbow_deg))
    x0[:, 27] = np.maximum(x0[:, 27], math.radians(cfg.preferred_knee_deg))
    x0[:, 31] = np.maximum(x0[:, 31], math.radians(cfg.preferred_knee_deg))

    return {
        "x_ja": x0,
        "planes": {
            "L_Arm": (n_l_arm, u_l_arm, c_l_arm),
            "R_Arm": (n_r_arm, u_r_arm, c_r_arm),
            "L_Leg": (n_l_leg, u_l_leg, c_l_leg),
            "R_Leg": (n_r_leg, u_r_leg, c_r_leg),
        },
    }


def forward_kinematics_core_batch(
    X: np.ndarray,
    src: Dict[str, Any],
    skel: PureLogicalSkeleton,
) -> Dict[str, np.ndarray]:
    """Vectorized batch FK across all T frames for the 32-DOF core body parameterization."""
    t = X.shape[0]
    idx = skel.name_to_idx
    offs = skel.rest_offsets
    bases = skel.anat_bases

    p_pv = src["pelvis_pos"] + X[:, 0:3]
    q_pv = q_mul(rotvec_to_q(X[:, 3:6]), src["pelvis_rot"])

    s1_i, s2_i = idx["M_Spine_1"], idx["M_Spine_2"]
    q_s1_rel = anat_params_to_local_q_batch(X[:, 6], X[:, 7], X[:, 8], bases[s1_i])
    q_s1 = q_mul(q_pv, q_s1_rel)
    p_s1 = p_pv + q_rotvec_vec(q_pv, np.broadcast_to(offs[s1_i], (t, 3)))

    q_s2_rel = anat_params_to_local_q_batch(X[:, 9], X[:, 10], X[:, 11], bases[s2_i])
    q_s2 = q_mul(q_s1, q_s2_rel)
    p_s2 = p_s1 + q_rotvec_vec(q_s1, np.broadcast_to(offs[s2_i], (t, 3)))

    zeros = np.zeros(t, dtype=np.float64)

    # Arms
    l_cl_i, l_sh_i, l_el_i, l_wr_i = idx["L_Clavicle"], idx["L_Shoulder"], idx["L_Elbow"], idx["L_Wrist"]
    q_l_cl = q_mul(q_s2, anat_params_to_local_q_batch(X[:, 12], X[:, 13], zeros, bases[l_cl_i]))
    p_l_cl = p_s2 + q_rotvec_vec(q_s2, np.broadcast_to(offs[l_cl_i], (t, 3)))

    q_l_sh = q_mul(q_l_cl, anat_params_to_local_q_batch(X[:, 16], X[:, 17], X[:, 18], bases[l_sh_i]))
    p_l_sh = p_l_cl + q_rotvec_vec(q_l_cl, np.broadcast_to(offs[l_sh_i], (t, 3)))

    q_l_el = q_mul(q_l_sh, anat_params_to_local_q_batch(X[:, 19], zeros, zeros, bases[l_el_i]))
    p_l_el = p_l_sh + q_rotvec_vec(q_l_sh, np.broadcast_to(offs[l_el_i], (t, 3)))
    p_l_wr = p_l_el + q_rotvec_vec(q_l_el, np.broadcast_to(offs[l_wr_i], (t, 3)))

    r_cl_i, r_sh_i, r_el_i, r_wr_i = idx["R_Clavicle"], idx["R_Shoulder"], idx["R_Elbow"], idx["R_Wrist"]
    q_r_cl = q_mul(q_s2, anat_params_to_local_q_batch(X[:, 14], X[:, 15], zeros, bases[r_cl_i]))
    p_r_cl = p_s2 + q_rotvec_vec(q_s2, np.broadcast_to(offs[r_cl_i], (t, 3)))

    q_r_sh = q_mul(q_r_cl, anat_params_to_local_q_batch(X[:, 20], X[:, 21], X[:, 22], bases[r_sh_i]))
    p_r_sh = p_r_cl + q_rotvec_vec(q_r_cl, np.broadcast_to(offs[r_sh_i], (t, 3)))

    q_r_el = q_mul(q_r_sh, anat_params_to_local_q_batch(X[:, 23], zeros, zeros, bases[r_el_i]))
    p_r_el = p_r_sh + q_rotvec_vec(q_r_sh, np.broadcast_to(offs[r_el_i], (t, 3)))
    p_r_wr = p_r_el + q_rotvec_vec(q_r_el, np.broadcast_to(offs[r_wr_i], (t, 3)))

    # Legs
    l_th_i, l_kn_i, l_ft_i = idx["L_Thigh"], idx["L_Knee"], idx["L_Foot"]
    q_l_th = q_mul(q_pv, anat_params_to_local_q_batch(X[:, 24], X[:, 25], X[:, 26], bases[l_th_i]))
    p_l_th = p_pv + q_rotvec_vec(q_pv, np.broadcast_to(offs[l_th_i], (t, 3)))

    q_l_kn = q_mul(q_l_th, anat_params_to_local_q_batch(X[:, 27], zeros, zeros, bases[l_kn_i]))
    p_l_kn = p_l_th + q_rotvec_vec(q_l_th, np.broadcast_to(offs[l_kn_i], (t, 3)))
    p_l_ft = p_l_kn + q_rotvec_vec(q_l_kn, np.broadcast_to(offs[l_ft_i], (t, 3)))

    r_th_i, r_kn_i, r_ft_i = idx["R_Thigh"], idx["R_Knee"], idx["R_Foot"]
    q_r_th = q_mul(q_pv, anat_params_to_local_q_batch(X[:, 28], X[:, 29], X[:, 30], bases[r_th_i]))
    p_r_th = p_pv + q_rotvec_vec(q_pv, np.broadcast_to(offs[r_th_i], (t, 3)))

    q_r_kn = q_mul(q_r_th, anat_params_to_local_q_batch(X[:, 31], zeros, zeros, bases[r_kn_i]))
    p_r_kn = p_r_th + q_rotvec_vec(q_r_th, np.broadcast_to(offs[r_kn_i], (t, 3)))
    p_r_ft = p_r_kn + q_rotvec_vec(q_r_kn, np.broadcast_to(offs[r_ft_i], (t, 3)))

    return {
        "p_pv": p_pv, "q_pv": q_pv,
        "p_s1": p_s1, "q_s1": q_s1,
        "p_s2": p_s2, "q_s2": q_s2,
        "p_l_cl": p_l_cl, "q_l_cl": q_l_cl,
        "p_r_cl": p_r_cl, "q_r_cl": q_r_cl,
        "p_l_sh": p_l_sh, "q_l_sh": q_l_sh,
        "p_l_el": p_l_el, "q_l_el": q_l_el,
        "p_l_wr": p_l_wr,
        "p_r_sh": p_r_sh, "q_r_sh": q_r_sh,
        "p_r_el": p_r_el, "q_r_el": q_r_el,
        "p_r_wr": p_r_wr,
        "p_l_th": p_l_th, "q_l_th": q_l_th,
        "p_l_kn": p_l_kn, "q_l_kn": q_l_kn,
        "p_l_ft": p_l_ft,
        "p_r_th": p_r_th, "q_r_th": q_r_th,
        "p_r_kn": p_r_kn, "q_r_kn": q_r_kn,
        "p_r_ft": p_r_ft,
    }


def _pseudo_huber_vec(err: np.ndarray, delta: float) -> np.ndarray:
    """Transform (T, 3) vector residual so squared norm equals 2*delta*(sqrt(delta^2 + ||err||^2) - delta)."""
    n2 = np.sum(err * err, axis=-1, keepdims=True)
    n = np.sqrt(np.maximum(n2, 1e-16))
    ph = 2.0 * delta * (np.sqrt(delta * delta + n2) - delta)
    scale = np.sqrt(np.maximum(ph, 0.0)) / np.maximum(n, 1e-12)
    return np.where(n > 1e-10, err * scale, err)


def _softplus(x: np.ndarray, tau: float) -> np.ndarray:
    """Overflow-safe C-infinity smooth approximation of max(0, x)."""
    u = x / max(tau, 1e-6)
    return np.maximum(x, 0.0) + tau * np.log1p(np.exp(-np.abs(u)))


def _limb_frame_residual(
    p_root: np.ndarray,
    p_mid: np.ndarray,
    p_end: np.ndarray,
    tgt_normal: np.ndarray,
    tgt_pole: np.ndarray,
    conf: np.ndarray,
    w_plane: float,
    w_pole: float,
) -> np.ndarray:
    """Constrain both limb bend-plane normal and orthogonal knee/elbow pole vector."""
    v1 = p_mid - p_root
    v2 = p_end - p_mid
    chord = p_end - p_root
    ch_n = np.linalg.norm(chord, axis=-1, keepdims=True)
    u_ch = chord / np.maximum(ch_n, 1e-8)

    cr = np.cross(v1, v2)
    cr_n = np.linalg.norm(cr, axis=-1, keepdims=True)
    n_sol = cr / np.maximum(cr_n, 1e-8)

    v1_perp = v1 - u_ch * np.sum(v1 * u_ch, axis=-1, keepdims=True)
    v1p_n = np.linalg.norm(v1_perp, axis=-1, keepdims=True)
    u_pole_sol = v1_perp / np.maximum(v1p_n, 1e-8)

    valid_n = (cr_n[:, 0] > 1e-5).astype(np.float64) * conf
    valid_p = (v1p_n[:, 0] > 1e-4).astype(np.float64) * conf
    res_n = w_plane * (n_sol - tgt_normal) * valid_n[:, None]
    res_p = w_pole * (u_pole_sol - tgt_pole) * valid_p[:, None]
    return np.hstack([res_n, res_p])


def _build_bounds(t: int, skel: PureLogicalSkeleton, cfg: TrajOptConfig) -> Tuple[np.ndarray, np.ndarray]:
    idx = skel.name_to_idx
    lb_1 = np.zeros(N_DOF, dtype=np.float64)
    ub_1 = np.zeros(N_DOF, dtype=np.float64)

    lb_1[0:3] = -cfg.pelvis_max_shift_m
    ub_1[0:3] = cfg.pelvis_max_shift_m
    pv_r = math.radians(cfg.pelvis_max_rot_deg)
    lb_1[3:6] = -pv_r
    ub_1[3:6] = pv_r

    def set_st(col_start: int, node_name: str, with_twist: bool = True):
        lim = skel.limits[idx[node_name]]
        lb_1[col_start] = math.radians(-lim["flex_neg_deg"])
        ub_1[col_start] = math.radians(lim["flex_pos_deg"])
        lb_1[col_start + 1] = math.radians(-lim["lat_neg_deg"])
        ub_1[col_start + 1] = math.radians(lim["lat_pos_deg"])
        if with_twist:
            lb_1[col_start + 2] = math.radians(lim["twist_min_deg"])
            ub_1[col_start + 2] = math.radians(lim["twist_max_deg"])

    set_st(6, "M_Spine_1", True)
    set_st(9, "M_Spine_2", True)
    set_st(12, "L_Clavicle", False)
    set_st(14, "R_Clavicle", False)
    set_st(16, "L_Shoulder", True)
    set_st(20, "R_Shoulder", True)
    set_st(24, "L_Thigh", True)
    set_st(28, "R_Thigh", True)

    for col, node_name in ((19, "L_Elbow"), (23, "R_Elbow"), (27, "L_Knee"), (31, "R_Knee")):
        lim = skel.limits[idx[node_name]]
        lb_1[col] = math.radians(-lim["flex_neg_deg"])
        ub_1[col] = math.radians(lim["flex_pos_deg"])

    return np.tile(lb_1, t), np.tile(ub_1, t)


# ---------------------------------------------------------------------------
# Main Spatiotemporal Solver
# ---------------------------------------------------------------------------

def _build_cone_specs(
    skel: PureLogicalSkeleton,
    node_entries: Sequence[Tuple[int, str, bool]] = (
        (6, "M_Spine_1", True), (9, "M_Spine_2", True),
        (12, "L_Clavicle", False), (14, "R_Clavicle", False),
        (16, "L_Shoulder", True), (20, "R_Shoulder", True),
        (24, "L_Thigh", True), (28, "R_Thigh", True),
    ),
) -> List[Tuple[int, bool, float, float, float, float, float, float]]:
    """Precompute swing cone & twist limits for smooth continuous comfort + barrier potentials."""
    idx = skel.name_to_idx
    specs = []
    for col0, nname, has_tw in node_entries:
        lim = skel.limits[idx[nname]]
        specs.append((
            col0,
            has_tw,
            math.radians(lim["flex_pos_deg"]),
            math.radians(lim["flex_neg_deg"]),
            math.radians(lim["lat_pos_deg"]),
            math.radians(lim["lat_neg_deg"]),
            math.radians(lim["twist_min_deg"]),
            math.radians(lim["twist_max_deg"]),
        ))
    return specs


def _cone_comfort_cols(
    X: np.ndarray,
    cone_specs: Sequence[Tuple[int, bool, float, float, float, float, float, float]],
    w_comfort_zone: float,
    w_cone_barrier: float,
) -> np.ndarray:
    """Compute smooth quartic comfort + C-inf softplus cone barrier residuals."""
    comf_cols = []
    for c0, has_tw, fp, fn, lp, ln, tw_lo, tw_hi in cone_specs:
        fx = X[:, c0]
        ly = X[:, c0 + 1]
        lx = 0.5 * (fp + fn) + 0.5 * (fp - fn) * np.tanh(fx / 0.08)
        ly_lim = 0.5 * (lp + ln) + 0.5 * (lp - ln) * np.tanh(ly / 0.08)
        ux = fx / np.maximum(lx, 1e-4)
        uy = ly / np.maximum(ly_lim, 1e-4)
        rad = np.sqrt(ux * ux + uy * uy + 1e-8)
        comf_cols.append(w_comfort_zone * rad * ux)
        comf_cols.append(w_comfort_zone * rad * uy)
        comf_cols.append(w_cone_barrier * _softplus(rad - 0.94, 0.04))
        if has_tw:
            tw = X[:, c0 + 2]
            tw_mid = 0.5 * (tw_hi + tw_lo)
            tw_half = max(0.5 * (tw_hi - tw_lo), 1e-4)
            utw = (tw - tw_mid) / tw_half
            comf_cols.append(w_comfort_zone * utw * np.abs(utw))
    return np.column_stack(comf_cols)


def _build_block_tridiag_sparsity(t: int, n_dof: int, m_f: int) -> Any:
    """Build exact block-diagonal + temporal velocity/acceleration sparsity pattern."""
    n_vel = max(0, t - 1) * n_dof
    n_acc = max(0, t - 2) * n_dof
    total_rows = t * m_f + n_vel + n_acc
    S = lil_matrix((total_rows, t * n_dof), dtype=np.int8)
    for i in range(t):
        S[i * m_f : (i + 1) * m_f, i * n_dof : (i + 1) * n_dof] = 1
    row_off = t * m_f
    for i in range(max(0, t - 1)):
        for d in range(n_dof):
            S[row_off + i * n_dof + d, i * n_dof + d] = 1
            S[row_off + i * n_dof + d, (i + 1) * n_dof + d] = 1
    row_off += n_vel
    for i in range(max(0, t - 2)):
        for d in range(n_dof):
            S[row_off + i * n_dof + d, i * n_dof + d] = 1
            S[row_off + i * n_dof + d, (i + 1) * n_dof + d] = 1
            S[row_off + i * n_dof + d, (i + 2) * n_dof + d] = 1
    return S.tocsc()


def _finalize_distal_and_fk(
    fk_sol: Dict[str, np.ndarray],
    src: Dict[str, Any],
    skel: PureLogicalSkeleton,
    cfg: TrajOptConfig,
) -> Tuple[np.ndarray, np.ndarray, List[Tuple[float, int, str]]]:
    """Run Stage 3 decoupled distal solves, enforce exact limits, and compute 19-node FK."""
    t = src["n_frames"]
    idx = skel.name_to_idx

    q_nodes = np.zeros((t, len(skel.nodes), 4), dtype=np.float64)
    q_nodes[:, idx["Pelvis"]] = fk_sol["q_pv"]
    q_nodes[:, idx["M_Spine_1"]] = fk_sol["q_s1"]
    q_nodes[:, idx["M_Spine_2"]] = fk_sol["q_s2"]
    q_nodes[:, idx["L_Clavicle"]] = fk_sol["q_l_cl"]
    q_nodes[:, idx["R_Clavicle"]] = fk_sol["q_r_cl"]
    q_nodes[:, idx["L_Shoulder"]] = fk_sol["q_l_sh"]
    q_nodes[:, idx["L_Elbow"]] = fk_sol["q_l_el"]
    q_nodes[:, idx["R_Shoulder"]] = fk_sol["q_r_sh"]
    q_nodes[:, idx["R_Elbow"]] = fk_sol["q_r_el"]
    q_nodes[:, idx["L_Thigh"]] = fk_sol["q_l_th"]
    q_nodes[:, idx["L_Knee"]] = fk_sol["q_l_kn"]
    q_nodes[:, idx["R_Thigh"]] = fk_sol["q_r_th"]
    q_nodes[:, idx["R_Knee"]] = fk_sol["q_r_kn"]

    def solve_distal_chain_pair(
        parent_q: np.ndarray,
        tgt_q: np.ndarray,
        child_idx: int,
    ) -> np.ndarray:
        """Clamp target orientation in anatomical space and apply light comfort + temporal smoothing."""
        basis = skel.anat_bases[child_idx]
        lim = skel.limits[child_idx]
        params = np.zeros((t, 3), dtype=np.float64)
        for i in range(t):
            q_rel = q_norm(q_mul(q_conj(parent_q[i]), tgt_q[i]))
            params[i] = local_q_to_anat_params(q_rel, basis, lim)
        params = params * (1.0 - cfg.distal_comfort_pull)
        if t >= 3 and cfg.distal_acc_weight > 0.0:
            lam = cfg.distal_acc_weight * 0.25
            d2 = np.zeros((t - 2, t), dtype=np.float64)
            for r in range(t - 2):
                d2[r, r] = 1.0
                d2[r, r + 1] = -2.0
                d2[r, r + 2] = 1.0
            A = np.eye(t, dtype=np.float64) + lam * (d2.T @ d2)
            params = np.linalg.solve(A, params)
        out_q = np.zeros((t, 4), dtype=np.float64)
        for i in range(t):
            q_cl = project_limit_q(
                anat_params_to_local_q_batch(
                    np.array([params[i, 0]]), np.array([params[i, 1]]), np.array([params[i, 2]]), basis
                )[0],
                basis,
                lim,
            )
            out_q[i] = q_norm(q_mul(parent_q[i], q_cl))
        return out_q

    nk_i, hd_i = idx["M_Neck"], idx["M_Head"]
    if src["has_head"]:
        q_nk_tgt = np.zeros((t, 4), dtype=np.float64)
        for i in range(t):
            q_nh = q_norm(q_mul(q_conj(fk_sol["q_s2"][i]), src["head_rot"][i]))
            q_nk_tgt[i] = q_norm(q_mul(fk_sol["q_s2"][i], q_slerp(np.array([1.0, 0.0, 0.0, 0.0]), q_nh, 0.40)))
        q_nodes[:, nk_i] = solve_distal_chain_pair(fk_sol["q_s2"], q_nk_tgt, nk_i)
        q_nodes[:, hd_i] = solve_distal_chain_pair(q_nodes[:, nk_i], src["head_rot"], hd_i)
    else:
        q_nodes[:, nk_i] = fk_sol["q_s2"]
        q_nodes[:, hd_i] = fk_sol["q_s2"]

    for has_arm, has_rot, el_key, wr_key, tgt_key in (
        (src["has_l_arm"], src["has_l_wrist_rot"], "q_l_el", "L_Wrist", "l_wr_rot"),
        (src["has_r_arm"], src["has_r_wrist_rot"], "q_r_el", "R_Wrist", "r_wr_rot"),
    ):
        wi = idx[wr_key]
        if has_arm and has_rot:
            q_nodes[:, wi] = solve_distal_chain_pair(fk_sol[el_key], src[tgt_key], wi)
        else:
            q_nodes[:, wi] = fk_sol[el_key]

    for kn_key, ft_key, tgt_key in (
        ("q_l_kn", "L_Foot", "l_ft_rot"),
        ("q_r_kn", "R_Foot", "r_ft_rot"),
    ):
        fi_idx = idx[ft_key]
        if src["has_legs"]:
            q_nodes[:, fi_idx] = solve_distal_chain_pair(fk_sol[kn_key], src[tgt_key], fi_idx)
        else:
            q_nodes[:, fi_idx] = fk_sol["q_pv"]

    pos_nodes = np.zeros((t, len(skel.nodes), 3), dtype=np.float64)
    pos_nodes[:, idx["Pelvis"]] = fk_sol["p_pv"]
    for ni in skel.topo_order:
        nd = skel.nodes[ni]
        pi = nd["parent_idx"]
        if pi is None:
            continue
        lim = skel.limits[ni]
        basis = skel.anat_bases[ni]
        for i in range(t):
            q_rel = q_norm(q_mul(q_conj(q_nodes[i, pi]), q_nodes[i, ni]))
            q_cl = project_limit_q(q_rel, basis, lim)
            q_nodes[i, ni] = q_norm(q_mul(q_nodes[i, pi], q_cl))
            pos_nodes[i, ni] = pos_nodes[i, pi] + q_rotvec_vec(q_nodes[i, pi], skel.rest_offsets[ni])

    jumps: List[Tuple[float, int, str]] = []
    for i in range(1, t):
        for ni, nd in enumerate(skel.nodes):
            ang = q_angle_deg(q_nodes[i - 1, ni], q_nodes[i, ni])
            jumps.append((ang, i, nd["name"]))
    jumps.sort(reverse=True)
    return pos_nodes, q_nodes, jumps


def _solve_joint_angle_traj_opt(
    src: Dict[str, Any],
    skel: PureLogicalSkeleton,
    cfg: TrajOptConfig,
    t0: float,
) -> Dict[str, Any]:
    """3-step spatiotemporal rotation-transfer solver (no 4-limb world pos in Step 1).

    Step 1: Pure rotational trajectory optimization (zero Pelvis shift, no floor constraints).
    Step 2: Post-rotation Pelvis shift (2a ankle-midpoint XY, 2b same-side lower-ankle Z
            with smooth L/R blend and outlier cleaning).
    Step 3 (Plan 3A): Lock upper body; optimize 14-DOF (Pelvis + Thighs + Knees) for
            smooth floor clearance and L/R Z-switch smoothing without altering pose.
    """
    t = src["n_frames"]
    idx = skel.name_to_idx
    seed_info = compute_ja_seed_and_planes(src, skel, cfg)
    x_ja = seed_info["x_ja"]
    planes = seed_info["planes"]

    lb_full, ub_full = _build_bounds(t, skel, cfg)
    lb_1 = lb_full[:N_DOF].copy()
    ub_1 = ub_full[:N_DOF].copy()
    pv_r = math.radians(cfg.ja_pelvis_max_rot_deg)
    lb_1[3:6] = -pv_r
    ub_1[3:6] = pv_r

    # Select active rotational DOFs (never include Pelvis XYZ [0:3] in Step 1;
    # keep missing limbs/pelvis fixed at Rest Pose 0 for half-body overlay clips).
    active_cols: List[int] = []
    if src["has_pelvis"]:
        active_cols.extend([3, 4, 5])
    if src["has_spine2"]:
        active_cols.extend(range(6, 12))
    if src["has_l_arm"]:
        active_cols.extend([12, 13, 16, 17, 18, 19])
    if src["has_r_arm"]:
        active_cols.extend([14, 15, 20, 21, 22, 23])
    if src["has_legs"]:
        active_cols.extend(range(24, 32))
    active_arr = np.asarray(active_cols, dtype=np.int64)
    n_act = len(active_cols)

    if n_act == 0:
        X_step1 = np.zeros((t, N_DOF), dtype=np.float64)
        res1_nfev, res1_cost, res1_success = 0, 0.0, True
    else:
        lb_act = np.tile(lb_1[active_arr], t)
        ub_act = np.tile(ub_1[active_arr], t)
        x0_act = np.clip(x_ja[:, active_arr].ravel(), lb_act + 1e-6, ub_act - 1e-6)

        def _unit_dir(p0: np.ndarray, p1: np.ndarray) -> np.ndarray:
            v = p1 - p0
            return v / np.maximum(np.linalg.norm(v, axis=1, keepdims=True), 1e-8)

        u_l_up_src = _unit_dir(src["l_sh"], src["l_el"])
        u_l_lo_src = _unit_dir(src["l_el"], src["l_wr"])
        u_r_up_src = _unit_dir(src["r_sh"], src["r_el"])
        u_r_lo_src = _unit_dir(src["r_el"], src["r_wr"])
        u_l_th_src = _unit_dir(src["l_th"], src["l_kn"])
        u_l_shn_src = _unit_dir(src["l_kn"], src["l_ft"])
        u_r_th_src = _unit_dir(src["r_th"], src["r_kn"])
        u_r_shn_src = _unit_dir(src["r_kn"], src["r_ft"])

        len_l_up = max(float(np.linalg.norm(skel.rest_offsets[idx["L_Elbow"]])), 1e-6)
        len_l_lo = max(float(np.linalg.norm(skel.rest_offsets[idx["L_Wrist"]])), 1e-6)
        len_r_up = max(float(np.linalg.norm(skel.rest_offsets[idx["R_Elbow"]])), 1e-6)
        len_r_lo = max(float(np.linalg.norm(skel.rest_offsets[idx["R_Wrist"]])), 1e-6)
        len_l_th = max(float(np.linalg.norm(skel.rest_offsets[idx["L_Knee"]])), 1e-6)
        len_l_shn = max(float(np.linalg.norm(skel.rest_offsets[idx["L_Foot"]])), 1e-6)
        len_r_th = max(float(np.linalg.norm(skel.rest_offsets[idx["R_Knee"]])), 1e-6)
        len_r_shn = max(float(np.linalg.norm(skel.rest_offsets[idx["R_Foot"]])), 1e-6)

        n_l_arm, u_l_arm, c_l_arm = planes["L_Arm"]
        n_r_arm, u_r_arm, c_r_arm = planes["R_Arm"]
        n_l_leg, u_l_leg, c_l_leg = planes["L_Leg"]
        n_r_leg, u_r_leg, c_r_leg = planes["R_Leg"]

        cone_entries: List[Tuple[int, str, bool]] = []
        if src["has_spine2"]:
            cone_entries.extend([(6, "M_Spine_1", True), (9, "M_Spine_2", True)])
        if src["has_l_arm"]:
            cone_entries.extend([(12, "L_Clavicle", False), (16, "L_Shoulder", True)])
        if src["has_r_arm"]:
            cone_entries.extend([(14, "R_Clavicle", False), (20, "R_Shoulder", True)])
        if src["has_legs"]:
            cone_entries.extend([(24, "L_Thigh", True), (28, "R_Thigh", True)])
        cone_specs_ja = _build_cone_specs(skel, cone_entries) if cone_entries else []

        # Precompute distal basis quaternions & twist bounds for smooth axial twist coupling
        def _distal_couple_meta(node_name: str) -> Tuple[np.ndarray, float, float, float]:
            ni = idx[node_name]
            lim = skel.limits[ni]
            return (
                mat3_to_q(skel.anat_bases[ni]),
                math.radians(lim["twist_min_deg"]),
                math.radians(lim["twist_max_deg"]),
                float(lim.get("twist_scale", 1.0)),
            )

        l_wr_meta = _distal_couple_meta("L_Wrist")
        r_wr_meta = _distal_couple_meta("R_Wrist")
        l_ft_meta = _distal_couple_meta("L_Foot")
        r_ft_meta = _distal_couple_meta("R_Foot")

        def _distal_excess(
            q_parent: np.ndarray,
            tgt_q: np.ndarray,
            u_up: np.ndarray,
            u_lo: np.ndarray,
            meta: Tuple[np.ndarray, float, float, float],
        ) -> np.ndarray:
            q_b, tw_lo, tw_hi, tw_scale = meta
            q_rel = q_norm(q_mul(q_conj(q_parent), tgt_q))
            q_anat = q_norm(q_mul(q_conj(q_b[None, :]), q_mul(q_rel, q_b[None, :])))
            tw_rad = 2.0 * np.arctan2(q_anat[:, 3], q_anat[:, 0]) * tw_scale
            excess = _softplus(tw_rad - tw_hi, 0.04) - _softplus(tw_lo - tw_rad, 0.04)
            bend_align = np.maximum(0.20, 0.5 * (1.0 + np.sum(u_up * u_lo, axis=1)))
            return cfg.ja_w_distal_rot_couple * bend_align * excess

        vel_w_act = np.full(n_act, cfg.w_vel_rot, dtype=np.float64)
        acc_w_act = np.full(n_act, cfg.w_acc_rot, dtype=np.float64)
        for j, col in enumerate(active_cols):
            if 3 <= col <= 5:
                acc_w_act[j] *= 1.4
            elif 6 <= col <= 11:
                acc_w_act[j] *= 1.2

        pref_el = math.radians(cfg.preferred_elbow_deg)
        pref_kn = math.radians(cfg.preferred_knee_deg)

        def residuals_step1(z_flat: np.ndarray) -> np.ndarray:
            Z = z_flat.reshape(t, n_act)
            X = np.zeros((t, N_DOF), dtype=np.float64)
            X[:, active_arr] = Z
            fk = forward_kinematics_core_batch(X, src, skel)
            parts: List[np.ndarray] = []
            frame_blocks: List[np.ndarray] = []

            if src["has_pelvis"]:
                frame_blocks.append(cfg.ja_w_pelvis_rot * X[:, 3:6])
            if src["has_spine2"]:
                q_s2_err = q_mul(fk["q_s2"], q_conj(src["spine2_rot"]))
                frame_blocks.append(cfg.ja_w_spine2_world_rot * q_to_rotvec(q_s2_err))
                frame_blocks.append(cfg.w_ja_spine * (X[:, 6:12] - x_ja[:, 6:12]))

            if src["has_l_arm"]:
                u_up = (fk["p_l_el"] - fk["p_l_sh"]) / len_l_up
                u_lo = (fk["p_l_wr"] - fk["p_l_el"]) / len_l_lo
                frame_blocks.append(cfg.ja_w_clavicle * (X[:, 12:14] - x_ja[:, 12:14]))
                frame_blocks.append(cfg.ja_w_limb_dir_upper * (u_up - u_l_up_src))
                frame_blocks.append(cfg.ja_w_limb_dir_lower * (u_lo - u_l_lo_src))
                frame_blocks.append(cfg.ja_w_hinge_angle * (X[:, 19:20] - x_ja[:, 19:20]))
                frame_blocks.append(cfg.w_ja_shoulder * (X[:, 16:19] - x_ja[:, 16:19]))
                frame_blocks.append(_limb_frame_residual(
                    fk["p_l_sh"], fk["p_l_el"], fk["p_l_wr"],
                    n_l_arm, u_l_arm, c_l_arm, cfg.ja_w_limb_plane, cfg.ja_w_limb_pole
                ))
                frame_blocks.append((0.5 * cfg.w_preferred_hinge) * _softplus(pref_el - X[:, 19:20], 0.04))
                if src["has_l_wrist_rot"] and cfg.ja_w_distal_rot_couple > 0.0:
                    frame_blocks.append(_distal_excess(fk["q_l_el"], src["l_wr_rot"], u_up, u_lo, l_wr_meta)[:, None])

            if src["has_r_arm"]:
                u_up = (fk["p_r_el"] - fk["p_r_sh"]) / len_r_up
                u_lo = (fk["p_r_wr"] - fk["p_r_el"]) / len_r_lo
                frame_blocks.append(cfg.ja_w_clavicle * (X[:, 14:16] - x_ja[:, 14:16]))
                frame_blocks.append(cfg.ja_w_limb_dir_upper * (u_up - u_r_up_src))
                frame_blocks.append(cfg.ja_w_limb_dir_lower * (u_lo - u_r_lo_src))
                frame_blocks.append(cfg.ja_w_hinge_angle * (X[:, 23:24] - x_ja[:, 23:24]))
                frame_blocks.append(cfg.w_ja_shoulder * (X[:, 20:23] - x_ja[:, 20:23]))
                frame_blocks.append(_limb_frame_residual(
                    fk["p_r_sh"], fk["p_r_el"], fk["p_r_wr"],
                    n_r_arm, u_r_arm, c_r_arm, cfg.ja_w_limb_plane, cfg.ja_w_limb_pole
                ))
                frame_blocks.append((0.5 * cfg.w_preferred_hinge) * _softplus(pref_el - X[:, 23:24], 0.04))
                if src["has_r_wrist_rot"] and cfg.ja_w_distal_rot_couple > 0.0:
                    frame_blocks.append(_distal_excess(fk["q_r_el"], src["r_wr_rot"], u_up, u_lo, r_wr_meta)[:, None])

            if src["has_legs"]:
                u_l_up = (fk["p_l_kn"] - fk["p_l_th"]) / len_l_th
                u_l_lo = (fk["p_l_ft"] - fk["p_l_kn"]) / len_l_shn
                u_r_up = (fk["p_r_kn"] - fk["p_r_th"]) / len_r_th
                u_r_lo = (fk["p_r_ft"] - fk["p_r_kn"]) / len_r_shn
                frame_blocks.append(cfg.ja_w_limb_dir_upper * (u_l_up - u_l_th_src))
                frame_blocks.append(cfg.ja_w_limb_dir_lower * (u_l_lo - u_l_shn_src))
                frame_blocks.append(cfg.ja_w_hinge_angle * (X[:, 27:28] - x_ja[:, 27:28]))
                frame_blocks.append(cfg.w_ja_thigh * (X[:, 24:27] - x_ja[:, 24:27]))
                frame_blocks.append(_limb_frame_residual(
                    fk["p_l_th"], fk["p_l_kn"], fk["p_l_ft"],
                    n_l_leg, u_l_leg, c_l_leg, cfg.ja_w_limb_plane, cfg.ja_w_limb_pole
                ))
                frame_blocks.append(cfg.ja_w_limb_dir_upper * (u_r_up - u_r_th_src))
                frame_blocks.append(cfg.ja_w_limb_dir_lower * (u_r_lo - u_r_shn_src))
                frame_blocks.append(cfg.ja_w_hinge_angle * (X[:, 31:32] - x_ja[:, 31:32]))
                frame_blocks.append(cfg.w_ja_thigh * (X[:, 28:31] - x_ja[:, 28:31]))
                frame_blocks.append(_limb_frame_residual(
                    fk["p_r_th"], fk["p_r_kn"], fk["p_r_ft"],
                    n_r_leg, u_r_leg, c_r_leg, cfg.ja_w_limb_plane, cfg.ja_w_limb_pole
                ))
                frame_blocks.append((0.5 * cfg.w_preferred_hinge) * _softplus(pref_kn - X[:, 27:28], 0.04))
                frame_blocks.append((0.5 * cfg.w_preferred_hinge) * _softplus(pref_kn - X[:, 31:32], 0.04))
                if cfg.ja_w_distal_rot_couple > 0.0:
                    frame_blocks.append(_distal_excess(fk["q_l_kn"], src["l_ft_rot"], u_l_up, u_l_lo, l_ft_meta)[:, None])
                    frame_blocks.append(_distal_excess(fk["q_r_kn"], src["r_ft_rot"], u_r_up, u_r_lo, r_ft_meta)[:, None])

            if cone_specs_ja:
                frame_blocks.append(_cone_comfort_cols(X, cone_specs_ja, cfg.w_comfort_zone, cfg.w_cone_barrier))

            per_frame = np.hstack(frame_blocks)
            parts.append(per_frame.ravel())
            if t >= 2:
                parts.append((np.diff(Z, axis=0) * vel_w_act[None, :]).ravel())
            if t >= 3:
                d2 = Z[2:] - 2.0 * Z[1:-1] + Z[:-2]
                parts.append((d2 * acc_w_act[None, :]).ravel())
            return np.concatenate(parts)

        r0_1 = residuals_step1(x0_act)
        m_f1 = (r0_1.shape[0] - max(0, t - 1) * n_act - max(0, t - 2) * n_act) // t
        S1 = _build_block_tridiag_sparsity(t, n_act, m_f1)
        res1 = least_squares(
            residuals_step1,
            x0_act,
            bounds=(lb_act, ub_act),
            method="trf",
            jac_sparsity=S1,
            max_nfev=cfg.max_nfev,
            ftol=cfg.ftol,
            xtol=cfg.xtol,
            verbose=0,
        )
        X_step1 = np.zeros((t, N_DOF), dtype=np.float64)
        X_step1[:, active_arr] = res1.x.reshape(t, n_act)
        res1_nfev, res1_cost, res1_success = int(res1.nfev), float(res1.cost), bool(res1.success)

    # Step 2 + Step 3 only apply when full-body Pelvis + Legs exist;
    # half-body overlays stay anchored at Rest Pose with zero lower-body drift.
    if not (src["has_legs"] and src["has_pelvis"]):
        fk_final = forward_kinematics_core_batch(X_step1, src, skel)
        pos_nodes, q_nodes, jumps = _finalize_distal_and_fk(fk_final, src, skel, cfg)
        elapsed_s = time.perf_counter() - t0
        metrics = {
            "mode": cfg.mode,
            "elapsed_s": round(elapsed_s, 3),
            "step1_nfev": res1_nfev,
            "step1_cost": round(res1_cost, 4),
            "step1_success": res1_success,
            "step3_nfev": 0,
            "step3_cost": 0.0,
            "step3_success": True,
            "n_frames": t,
            "half_body_rest_locked": True,
            "spike_counts": src["spike_counts"],
            "max_jump_deg": round(jumps[0][0], 2) if jumps else 0.0,
            "top_jumps": [
                {"frame": fi, "node": nm, "jump_deg": round(ang, 2)}
                for ang, fi, nm in jumps[:5]
            ],
        }
        return {
            "pos_nodes": pos_nodes,
            "q_nodes_wxyz": q_nodes,
            "extras": {
                "l_toe_deg": src["l_toe_deg"],
                "r_toe_deg": src["r_toe_deg"],
                "l_thumb_curl": src["l_thumb_curl"],
                "l_fingers_curl": src["l_fingers_curl"],
                "r_thumb_curl": src["r_thumb_curl"],
                "r_fingers_curl": src["r_fingers_curl"],
            },
            "metrics": metrics,
        }

    # --- Step 2: Post-rotation Pelvis shift ---
    fk1 = forward_kinematics_core_batch(X_step1, src, skel)

    # 2a: Ankle-midpoint XY alignment (with outlier spike cleaning on source midpoint)
    src_ankle_mid_xy = 0.5 * (src["l_ft"][:, :2] + src["r_ft"][:, :2])
    if cfg.enable_spike_cleaning:
        mid_3d = np.column_stack([src_ankle_mid_xy, np.zeros(t, dtype=np.float64)])
        mid_3d_cl, mid_xy_cnt = clean_position_spikes(mid_3d, cfg.pos_spike_abs_m, cfg.pos_spike_mad_mult)
        src_ankle_mid_xy = mid_3d_cl[:, :2]
        src["spike_counts"]["ankle_mid_xy"] = mid_xy_cnt
    fk_ankle_mid_xy = 0.5 * (fk1["p_l_ft"][:, :2] + fk1["p_r_ft"][:, :2])
    shift_xy = src_ankle_mid_xy - fk_ankle_mid_xy

    # 2b: Same-side lower-ankle Z alignment with smooth L/R blend when feet are nearly level
    src_l_z = src["l_ft"][:, 2]
    src_r_z = src["r_ft"][:, 2]
    band = max(cfg.ja_z_blend_band_m, 1e-4)
    w_l = np.array([_smoothstep(-band, band, float(src_r_z[i] - src_l_z[i])) for i in range(t)], dtype=np.float64)
    w_r = 1.0 - w_l
    src_low_z = w_l * src_l_z + w_r * src_r_z
    if cfg.enable_spike_cleaning:
        low_3d = np.column_stack([np.zeros((t, 2), dtype=np.float64), src_low_z])
        low_3d_cl, low_z_cnt = clean_position_spikes(low_3d, cfg.pos_spike_abs_m, cfg.pos_spike_mad_mult)
        src_low_z = low_3d_cl[:, 2]
        src["spike_counts"]["lowest_ankle_z"] = low_z_cnt
    fk_same_side_z = w_l * fk1["p_l_ft"][:, 2] + w_r * fk1["p_r_ft"][:, 2]
    shift_z = src_low_z - fk_same_side_z

    X_step2 = X_step1.copy()
    X_step2[:, 0:2] = shift_xy
    X_step2[:, 2] = shift_z

    # --- Step 3 (Plan 3A): Upper body locked; optimize 14-DOF (Pelvis + Legs) ---
    # 14 DOFs: [0:3]=pv_pos, [3:6]=pv_rot, [6:9]=L_Thigh, [9]=L_Knee, [10:13]=R_Thigh, [13]=R_Knee
    step3_cols = np.array([0, 1, 2, 3, 4, 5, 24, 25, 26, 27, 28, 29, 30, 31], dtype=np.int64)
    n_s3 = len(step3_cols)
    lb_s3 = np.empty((t, n_s3), dtype=np.float64)
    ub_s3 = np.empty((t, n_s3), dtype=np.float64)
    lb_s3[:, 0:2] = X_step2[:, 0:2] - cfg.ja_step3_pelvis_max_shift_xy_m
    ub_s3[:, 0:2] = X_step2[:, 0:2] + cfg.ja_step3_pelvis_max_shift_xy_m
    lb_s3[:, 2] = X_step2[:, 2] - cfg.ja_step3_pelvis_max_shift_z_m
    ub_s3[:, 2] = X_step2[:, 2] + cfg.ja_step3_pelvis_max_shift_z_m
    s3_pv_r = math.radians(cfg.ja_step3_pelvis_max_rot_deg)
    lb_s3[:, 3:6] = np.maximum(-pv_r, X_step1[:, 3:6] - s3_pv_r)
    ub_s3[:, 3:6] = np.minimum(pv_r, X_step1[:, 3:6] + s3_pv_r)
    lb_s3[:, 6:14] = lb_full[:N_DOF][step3_cols[6:14]][None, :]
    ub_s3[:, 6:14] = ub_full[:N_DOF][step3_cols[6:14]][None, :]

    lb_s3_flat = lb_s3.ravel()
    ub_s3_flat = ub_s3.ravel()
    x0_s3 = np.clip(X_step2[:, step3_cols].ravel(), lb_s3_flat + 1e-6, ub_s3_flat - 1e-6)

    cone_specs_legs = _build_cone_specs(skel, [(24, "L_Thigh", True), (28, "R_Thigh", True)])
    vel_w_s3 = np.array(
        [cfg.ja_step3_w_vel_pelvis_xy, cfg.ja_step3_w_vel_pelvis_xy, cfg.ja_step3_w_vel_pelvis_z]
        + [cfg.ja_step3_w_vel_leg] * 11,
        dtype=np.float64,
    )
    acc_w_s3 = np.array(
        [cfg.ja_step3_w_acc_pelvis_xy, cfg.ja_step3_w_acc_pelvis_xy, cfg.ja_step3_w_acc_pelvis_z]
        + [cfg.ja_step3_w_acc_leg] * 11,
        dtype=np.float64,
    )

    def residuals_step3(y_flat: np.ndarray) -> np.ndarray:
        Y = y_flat.reshape(t, n_s3)
        X = X_step1.copy()
        X[:, step3_cols] = Y
        fk = forward_kinematics_core_batch(X, src, skel)
        parts: List[np.ndarray] = []
        frame_blocks: List[np.ndarray] = [
            cfg.ja_step3_w_pelvis_xy * (Y[:, 0:2] - X_step2[:, 0:2]),
            cfg.ja_step3_w_pelvis_z * (Y[:, 2:3] - X_step2[:, 2:3]),
            cfg.ja_step3_w_pelvis_rot * (Y[:, 3:6] - X_step1[:, 3:6]),
            cfg.ja_step3_w_leg_pose * (Y[:, 6:14] - X_step1[:, 24:32]),
            np.column_stack([
                cfg.ja_step3_w_floor_ankle * _softplus((src["ref_ankle_z"] - fk["p_l_ft"][:, 2]) - 0.003, 0.0025),
                cfg.ja_step3_w_floor_ankle * _softplus((src["ref_ankle_z"] - fk["p_r_ft"][:, 2]) - 0.003, 0.0025),
                cfg.ja_step3_w_floor_knee * _softplus((cfg.knee_min_z_m - fk["p_l_kn"][:, 2]) - 0.003, 0.004),
                cfg.ja_step3_w_floor_knee * _softplus((cfg.knee_min_z_m - fk["p_r_kn"][:, 2]) - 0.003, 0.004),
            ]),
            _cone_comfort_cols(X, cone_specs_legs, cfg.w_comfort_zone, cfg.w_cone_barrier),
        ]
        per_frame = np.hstack(frame_blocks)
        parts.append(per_frame.ravel())
        if t >= 2:
            parts.append((np.diff(Y, axis=0) * vel_w_s3[None, :]).ravel())
        if t >= 3:
            d2 = Y[2:] - 2.0 * Y[1:-1] + Y[:-2]
            parts.append((d2 * acc_w_s3[None, :]).ravel())
        return np.concatenate(parts)

    r0_3 = residuals_step3(x0_s3)
    m_f3 = (r0_3.shape[0] - max(0, t - 1) * n_s3 - max(0, t - 2) * n_s3) // t
    S3 = _build_block_tridiag_sparsity(t, n_s3, m_f3)
    res3 = least_squares(
        residuals_step3,
        x0_s3,
        bounds=(lb_s3_flat, ub_s3_flat),
        method="trf",
        jac_sparsity=S3,
        max_nfev=cfg.max_nfev,
        ftol=cfg.ftol,
        xtol=cfg.xtol,
        verbose=0,
    )
    X_sol = X_step1.copy()
    X_sol[:, step3_cols] = res3.x.reshape(t, n_s3)

    fk_sol = forward_kinematics_core_batch(X_sol, src, skel)
    pos_nodes, q_nodes, jumps = _finalize_distal_and_fk(fk_sol, src, skel, cfg)
    elapsed_s = time.perf_counter() - t0

    # Diagnostics comparing against Step 1 / Step 2 / Source directions
    out_ankle_mid_xy = 0.5 * (pos_nodes[:, idx["L_Foot"], :2] + pos_nodes[:, idx["R_Foot"], :2])
    ankle_mid_xy_err_mm = np.linalg.norm(out_ankle_mid_xy - src_ankle_mid_xy, axis=1) * 1000.0
    step3_leg_delta_deg = float(np.degrees(np.max(np.abs(X_sol[:, 24:32] - X_step1[:, 24:32]))))
    step3_pv_z_delta_mm = float(np.max(np.abs(X_sol[:, 2] - X_step2[:, 2])) * 1000.0)

    def _mean_dir_err_deg(p0_out: np.ndarray, p1_out: np.ndarray, p0_src: np.ndarray, p1_src: np.ndarray) -> float:
        u_o = (p1_out - p0_out) / np.maximum(np.linalg.norm(p1_out - p0_out, axis=1, keepdims=True), 1e-8)
        u_s = (p1_src - p0_src) / np.maximum(np.linalg.norm(p1_src - p0_src, axis=1, keepdims=True), 1e-8)
        dots = np.clip(np.sum(u_o * u_s, axis=1), -1.0, 1.0)
        return float(np.mean(np.degrees(np.arccos(dots))))

    dir_errs = [
        _mean_dir_err_deg(pos_nodes[:, idx["L_Shoulder"]], pos_nodes[:, idx["L_Elbow"]], src["l_sh"], src["l_el"]),
        _mean_dir_err_deg(pos_nodes[:, idx["L_Elbow"]], pos_nodes[:, idx["L_Wrist"]], src["l_el"], src["l_wr"]),
        _mean_dir_err_deg(pos_nodes[:, idx["R_Shoulder"]], pos_nodes[:, idx["R_Elbow"]], src["r_sh"], src["r_el"]),
        _mean_dir_err_deg(pos_nodes[:, idx["R_Elbow"]], pos_nodes[:, idx["R_Wrist"]], src["r_el"], src["r_wr"]),
        _mean_dir_err_deg(pos_nodes[:, idx["L_Thigh"]], pos_nodes[:, idx["L_Knee"]], src["l_th"], src["l_kn"]),
        _mean_dir_err_deg(pos_nodes[:, idx["L_Knee"]], pos_nodes[:, idx["L_Foot"]], src["l_kn"], src["l_ft"]),
        _mean_dir_err_deg(pos_nodes[:, idx["R_Thigh"]], pos_nodes[:, idx["R_Knee"]], src["r_th"], src["r_kn"]),
        _mean_dir_err_deg(pos_nodes[:, idx["R_Knee"]], pos_nodes[:, idx["R_Foot"]], src["r_kn"], src["r_ft"]),
    ]

    metrics = {
        "mode": cfg.mode,
        "elapsed_s": round(elapsed_s, 3),
        "step1_nfev": res1_nfev,
        "step1_cost": round(res1_cost, 4),
        "step1_success": res1_success,
        "step3_nfev": int(res3.nfev),
        "step3_cost": round(float(res3.cost), 4),
        "step3_success": bool(res3.success),
        "n_frames": t,
        "spike_counts": src["spike_counts"],
        "max_ankle_mid_xy_err_mm": round(float(np.max(ankle_mid_xy_err_mm)), 3),
        "mean_ankle_mid_xy_err_mm": round(float(np.mean(ankle_mid_xy_err_mm)), 3),
        "ref_ankle_z_m": round(float(src["ref_ankle_z"]), 4),
        "min_l_foot_z_m": round(float(np.min(pos_nodes[:, idx["L_Foot"], 2])), 4),
        "min_r_foot_z_m": round(float(np.min(pos_nodes[:, idx["R_Foot"], 2])), 4),
        "min_l_knee_z_m": round(float(np.min(pos_nodes[:, idx["L_Knee"], 2])), 4),
        "min_r_knee_z_m": round(float(np.min(pos_nodes[:, idx["R_Knee"], 2])), 4),
        "max_step3_leg_delta_deg": round(step3_leg_delta_deg, 3),
        "max_step3_pelvis_z_delta_mm": round(step3_pv_z_delta_mm, 3),
        "mean_limb_dir_err_deg": round(float(np.mean(dir_errs)), 3),
        "max_jump_deg": round(jumps[0][0], 2) if jumps else 0.0,
        "top_jumps": [
            {"frame": fi, "node": nm, "jump_deg": round(ang, 2)}
            for ang, fi, nm in jumps[:5]
        ],
    }

    return {
        "pos_nodes": pos_nodes,
        "q_nodes_wxyz": q_nodes,
        "extras": {
            "l_toe_deg": src["l_toe_deg"],
            "r_toe_deg": src["r_toe_deg"],
            "l_thumb_curl": src["l_thumb_curl"],
            "l_fingers_curl": src["l_fingers_curl"],
            "r_thumb_curl": src["r_thumb_curl"],
            "r_fingers_curl": src["r_fingers_curl"],
        },
        "metrics": metrics,
    }


def solve_trajectory_opt(
    anm: Any,
    skel: PureLogicalSkeleton,
    cfg: Optional[TrajOptConfig] = None,
) -> Dict[str, Any]:
    """Solve full-sequence IK on a pure-NumPy GOH skeleton using Spatiotemporal TRF Optimization."""
    t0 = time.perf_counter()
    cfg = cfg or TrajOptConfig()
    if cfg.mode not in SUPPORTED_MODES:
        raise ValueError(f"Unsupported GOHTrajOpt mode '{cfg.mode}'; expected one of {SUPPORTED_MODES}.")
    src = extract_source_arrays_from_anm(anm, skel, cfg)
    if cfg.mode == MODE_JOINT_ANGLE:
        return _solve_joint_angle_traj_opt(src, skel, cfg, t0)

    t = src["n_frames"]
    seed_info = compute_ja_seed_and_planes(src, skel, cfg)
    x_ja = seed_info["x_ja"]
    planes = seed_info["planes"]

    # Clamp initial seed strictly inside bounds (start directly from source joint_angle pose)
    lb, ub = _build_bounds(t, skel, cfg)
    x0_2d = np.clip(x_ja.ravel(), lb + 1e-6, ub - 1e-6).reshape(t, N_DOF)

    cone_specs = _build_cone_specs(skel)

    n_l_arm, u_l_arm, c_l_arm = planes["L_Arm"]
    n_r_arm, u_r_arm, c_r_arm = planes["R_Arm"]
    n_l_leg, u_l_leg, c_l_leg = planes["L_Leg"]
    n_r_leg, u_r_leg, c_r_leg = planes["R_Leg"]

    # Rotation velocity/acc weight vector per DOF (indices 3..31)
    rot_vel_w = np.ones(N_DOF - 3, dtype=np.float64) * cfg.w_vel_rot
    rot_acc_w = np.ones(N_DOF - 3, dtype=np.float64) * cfg.w_acc_rot
    # Stronger temporal smoothness on Pelvis rot, Spine, and Limb roots
    rot_acc_w[0:3] *= 1.4  # Pelvis rot
    rot_acc_w[3:9] *= 1.2  # Spine1/2

    ja_weights = np.zeros(N_DOF, dtype=np.float64)
    ja_weights[6:12] = cfg.w_ja_spine
    ja_weights[12:16] = cfg.w_ja_clavicle
    ja_weights[16:19] = cfg.w_ja_shoulder
    ja_weights[19] = cfg.w_ja_hinge
    ja_weights[20:23] = cfg.w_ja_shoulder
    ja_weights[23] = cfg.w_ja_hinge
    ja_weights[24:27] = cfg.w_ja_thigh
    ja_weights[27] = cfg.w_ja_hinge
    ja_weights[28:31] = cfg.w_ja_thigh
    ja_weights[31] = cfg.w_ja_hinge

    pref_el = math.radians(cfg.preferred_elbow_deg)
    pref_kn = math.radians(cfg.preferred_knee_deg)

    def residuals(x_flat: np.ndarray) -> np.ndarray:
        X = x_flat.reshape(t, N_DOF)
        fk = forward_kinematics_core_batch(X, src, skel)
        parts: List[np.ndarray] = []

        # 1. Per-frame blocks (each row corresponds strictly to frame i!)
        frame_blocks: List[np.ndarray] = []

        # End-effector positions (Pseudo-Huber) & full 3D limb frames (plane normal + pole vector)
        if src["has_l_arm"]:
            frame_blocks.append(_pseudo_huber_vec(cfg.w_wrist_pos * (fk["p_l_wr"] - src["l_wr"]), cfg.w_wrist_pos * cfg.pos_huber_delta_m))
            frame_blocks.append(_limb_frame_residual(
                fk["p_l_sh"], fk["p_l_el"], fk["p_l_wr"],
                n_l_arm, u_l_arm, c_l_arm, cfg.w_limb_plane, cfg.w_limb_pole
            ))
        if src["has_r_arm"]:
            frame_blocks.append(_pseudo_huber_vec(cfg.w_wrist_pos * (fk["p_r_wr"] - src["r_wr"]), cfg.w_wrist_pos * cfg.pos_huber_delta_m))
            frame_blocks.append(_limb_frame_residual(
                fk["p_r_sh"], fk["p_r_el"], fk["p_r_wr"],
                n_r_arm, u_r_arm, c_r_arm, cfg.w_limb_plane, cfg.w_limb_pole
            ))
        if src["has_legs"]:
            frame_blocks.append(_pseudo_huber_vec(cfg.w_foot_pos * (fk["p_l_ft"] - src["l_ft"]), cfg.w_foot_pos * cfg.pos_huber_delta_m))
            frame_blocks.append(_pseudo_huber_vec(cfg.w_foot_pos * (fk["p_r_ft"] - src["r_ft"]), cfg.w_foot_pos * cfg.pos_huber_delta_m))
            frame_blocks.append(_limb_frame_residual(
                fk["p_l_th"], fk["p_l_kn"], fk["p_l_ft"],
                n_l_leg, u_l_leg, c_l_leg, cfg.w_limb_plane, cfg.w_limb_pole
            ))
            frame_blocks.append(_limb_frame_residual(
                fk["p_r_th"], fk["p_r_kn"], fk["p_r_ft"],
                n_r_leg, u_r_leg, c_r_leg, cfg.w_limb_plane, cfg.w_limb_pole
            ))
            # Smooth C-infinity softplus ground clearance for ankles AND knees
            frame_blocks.append(np.column_stack([
                cfg.w_floor_ankle * _softplus(src["ref_ankle_z"] - fk["p_l_ft"][:, 2], cfg.floor_ankle_tau_m),
                cfg.w_floor_ankle * _softplus(src["ref_ankle_z"] - fk["p_r_ft"][:, 2], cfg.floor_ankle_tau_m),
                cfg.w_floor_knee * _softplus(cfg.knee_min_z_m - fk["p_l_kn"][:, 2], cfg.floor_knee_tau_m),
                cfg.w_floor_knee * _softplus(cfg.knee_min_z_m - fk["p_r_kn"][:, 2], cfg.floor_knee_tau_m),
            ]))

        # Pelvis anchor & Spine2 world rot anchor
        pv_pos_r = np.column_stack([
            cfg.w_pelvis_pos_xy * X[:, 0],
            cfg.w_pelvis_pos_xy * X[:, 1],
            cfg.w_pelvis_pos_z * X[:, 2],
        ])
        frame_blocks.append(pv_pos_r)
        frame_blocks.append(cfg.w_pelvis_rot * X[:, 3:6])

        if src["has_spine2"]:
            q_s2_err = q_mul(fk["q_s2"], q_conj(src["spine2_rot"]))
            frame_blocks.append(cfg.w_spine2_world_rot * q_to_rotvec(q_s2_err))

        # Anatomical soft JA prior
        frame_blocks.append((X - x_ja) * ja_weights[None, :])

        # Smooth continuous weighted comfort potential + C-inf cone barrier (no hard piecewise branches)
        frame_blocks.append(_cone_comfort_cols(X, cone_specs, cfg.w_comfort_zone, cfg.w_cone_barrier))

        # Smooth C-inf hinge minimum-bend cushion
        pref_hinge = np.column_stack([
            cfg.w_preferred_hinge * _softplus(pref_el - X[:, 19], 0.04),
            cfg.w_preferred_hinge * _softplus(pref_el - X[:, 23], 0.04),
            cfg.w_preferred_hinge * _softplus(pref_kn - X[:, 27], 0.04),
            cfg.w_preferred_hinge * _softplus(pref_kn - X[:, 31], 0.04),
        ])
        frame_blocks.append(pref_hinge)

        per_frame = np.hstack(frame_blocks)  # (T, M_f)
        m_f = per_frame.shape[1]
        parts.append(per_frame.ravel())

        # 2. Temporal velocity (T-1, N_DOF)
        if t >= 2:
            d1 = np.diff(X, axis=0)
            vel_w = np.concatenate([np.full(3, cfg.w_vel_pelvis_pos), rot_vel_w])
            parts.append((d1 * vel_w[None, :]).ravel())

        # 3. Temporal acceleration (T-2, N_DOF)
        if t >= 3:
            d2 = X[2:] - 2.0 * X[1:-1] + X[:-2]
            acc_w = np.concatenate([np.full(3, cfg.w_acc_pelvis_pos), rot_acc_w])
            parts.append((d2 * acc_w[None, :]).ravel())

        return np.concatenate(parts)

    # Build exact sparsity pattern matching residuals()
    r0 = residuals(x0_2d.ravel())
    n_vel = max(0, t - 1) * N_DOF
    n_acc = max(0, t - 2) * N_DOF
    m_f = (r0.shape[0] - n_vel - n_acc) // t

    opt_res = least_squares(
        residuals,
        x0_2d.ravel(),
        bounds=(lb, ub),
        method="trf",
        jac_sparsity=_build_block_tridiag_sparsity(t, N_DOF, m_f),
        max_nfev=cfg.max_nfev,
        ftol=cfg.ftol,
        xtol=cfg.xtol,
        verbose=0,
    )

    X_sol = opt_res.x.reshape(t, N_DOF)
    fk_sol = forward_kinematics_core_batch(X_sol, src, skel)
    pos_nodes, q_nodes, jumps = _finalize_distal_and_fk(fk_sol, src, skel, cfg)

    elapsed_s = time.perf_counter() - t0
    idx = skel.name_to_idx

    # Compute comprehensive diagnostics
    l_wr_err = np.linalg.norm(pos_nodes[:, idx["L_Wrist"]] - src["l_wr"], axis=1) * 1000.0
    r_wr_err = np.linalg.norm(pos_nodes[:, idx["R_Wrist"]] - src["r_wr"], axis=1) * 1000.0
    l_ft_err = np.linalg.norm(pos_nodes[:, idx["L_Foot"]] - src["l_ft"], axis=1) * 1000.0
    r_ft_err = np.linalg.norm(pos_nodes[:, idx["R_Foot"]] - src["r_ft"], axis=1) * 1000.0
    pv_shift_mm = np.linalg.norm(pos_nodes[:, idx["Pelvis"]] - src["pelvis_pos"], axis=1) * 1000.0

    metrics = {
        "elapsed_s": round(elapsed_s, 3),
        "nfev": int(opt_res.nfev),
        "cost": round(float(opt_res.cost), 4),
        "success": bool(opt_res.success),
        "n_frames": t,
        "spike_counts": src["spike_counts"],
        "max_l_wrist_err_mm": round(float(np.max(l_wr_err)), 3),
        "mean_l_wrist_err_mm": round(float(np.mean(l_wr_err)), 3),
        "max_r_wrist_err_mm": round(float(np.max(r_wr_err)), 3),
        "mean_r_wrist_err_mm": round(float(np.mean(r_wr_err)), 3),
        "max_l_foot_err_mm": round(float(np.max(l_ft_err)), 3),
        "mean_l_foot_err_mm": round(float(np.mean(l_ft_err)), 3),
        "max_r_foot_err_mm": round(float(np.max(r_ft_err)), 3),
        "mean_r_foot_err_mm": round(float(np.mean(r_ft_err)), 3),
        "max_pelvis_shift_mm": round(float(np.max(pv_shift_mm)), 3),
        "max_jump_deg": round(jumps[0][0], 2) if jumps else 0.0,
        "top_jumps": [
            {"frame": fi, "node": nm, "jump_deg": round(ang, 2)}
            for ang, fi, nm in jumps[:5]
        ],
    }

    return {
        "pos_nodes": pos_nodes,  # (T, 19, 3)
        "q_nodes_wxyz": q_nodes,  # (T, 19, 4)
        "extras": {
            "l_toe_deg": src["l_toe_deg"],
            "r_toe_deg": src["r_toe_deg"],
            "l_thumb_curl": src["l_thumb_curl"],
            "l_fingers_curl": src["l_fingers_curl"],
            "r_thumb_curl": src["r_thumb_curl"],
            "r_fingers_curl": src["r_fingers_curl"],
        },
        "metrics": metrics,
    }
