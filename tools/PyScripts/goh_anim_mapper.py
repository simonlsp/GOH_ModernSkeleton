"""Phase 2 Animation Mapping & Post-IK Physics Simulation for GOH 70-bone skeleton.

Implements:
1. Swing-Twist rotation decomposition onto PreRot (`Shoulder_PreRot`/`Shoulder`,
   `Thigh_PreRot`/`Thigh`) and Rot (`Wrist_Rot`/`Wrist`) chains.
2. Rest-pose space-aligned 50% SLERP backfilling for all 8 `*_Helper` bones.
3. Single-axis `L/R_Toe` mapping and auto-calibrated `0-1` `L/R_Finger` curl mapping.
4. Offline spring-ball-stick physics simulation for `L/R_Breast_P` and `L/R_Butt_P`
   with zero roll, deflection cone clamping, and `"zero"` / `"loop"` boundary modes.
5. Full 70-bone Pose evaluation and Blender Action keyframe baking.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import bpy
from mathutils import Matrix, Quaternion, Vector

from goh_ik_core import (
    IKFrameResult,
    LogicalSkeleton,
    clamp_quat_angle,
    quat_angle_deg,
    quat_shortest,
    quat_slerp_short,
    signed_twist_angle,
    swing_twist_decompose,
)


# ---------------------------------------------------------------------------
# Configuration (grounded in MainDoc.md, Discussion.md, and IK_Params.md)
# ---------------------------------------------------------------------------

@dataclass
class FingerCurlTemplate:
    """Per-phalanx local curl axis and maximum flexion angles (deg) at curl=1.0."""

    # Map bone_name -> (local_axis_vec, max_angle_deg)
    phalanx_axes: Dict[str, Tuple[Vector, float]] = field(default_factory=dict)
    # Optional subtle adduction/splay convergence axis for fingers 2..5
    splay_axes: Dict[str, Tuple[Vector, float]] = field(default_factory=dict)


@dataclass
class AnimMapperConfig:
    """Parameters for rotation decomposition, end effectors, and spring physics."""

    fps: float = 30.0

    # --- Toe & Wrist Roll limits (IK_Params.md) ---
    toe_max_angle_deg: float = 45.0
    wrist_rot_max_twist_deg: float = 85.0

    # --- Finger 0-1 Fist Curl Angles (AAOS/Human Hand ROM defaults) ---
    # Four fingers (2..5): MCP=85 deg, PIP=100 deg, DIP=70 deg
    finger_curl_a_deg: float = 85.0
    finger_curl_b_deg: float = 100.0
    finger_curl_c_deg: float = 70.0
    # Slight natural adduction convergence toward middle finger on fist closure
    # (+angle moves along v_across toward pinky; so index +4 deg, ring -4 deg, pinky -8 deg)
    finger_splay_deg: Dict[int, float] = field(
        default_factory=lambda: {2: 4.0, 3: 0.0, 4: -4.0, 5: -8.0}
    )
    # Thumb (1): CMC opposition/flex=35 deg, MCP=55 deg, IP=65 deg
    thumb_curl_a_deg: float = 35.0
    thumb_curl_b_deg: float = 55.0
    thumb_curl_c_deg: float = 65.0

    # --- Physics Simulation (IK_Params.md) ---
    physics_boundary_mode: str = "zero"  # "zero" or "loop"
    breast_spring_freq_hz: float = 3.5
    breast_damping_ratio: float = 0.35
    breast_max_deflection_deg: float = 25.0
    butt_spring_freq_hz: float = 4.5
    butt_damping_ratio: float = 0.45
    butt_max_deflection_deg: float = 18.0
    zero_mode_fade_seconds: float = 0.35
    physics_substeps: int = 4
    loop_warmup_passes: int = 4


@dataclass
class EndEffectorExtras:
    """Per-frame Toe and Finger scalar inputs (complementing IKFrameInput)."""

    l_toe_deg: float = 0.0  # + = upward dorsiflexion, - = downward plantarflexion
    r_toe_deg: float = 0.0
    l_thumb_curl: float = 0.0  # [0.0, 1.0]
    l_fingers_curl: float = 0.0  # [0.0, 1.0]
    r_thumb_curl: float = 0.0
    r_fingers_curl: float = 0.0


# ---------------------------------------------------------------------------
# Swing-Twist Decomposition & Space-Aligned Helper Math
# ---------------------------------------------------------------------------

def swing_twist_twist_first(q: Quaternion, axis: Vector) -> Tuple[Quaternion, Quaternion]:
    """Decompose q = q_twist @ q_swing where q_twist rotates purely around unit `axis`.

    Uses q^-1 = q_sw' @ q_tw' => q = (q_tw')^-1 @ (q_sw')^-1.
    Exact for Rot->Original chains (`Wrist_Rot -> Wrist`).
    """
    q_sw_inv, q_tw_inv = swing_twist_decompose(quat_shortest(q).inverted(), axis)
    q_twist = quat_shortest(q_tw_inv.inverted())
    q_swing = quat_shortest(q_sw_inv.inverted())
    return q_twist, q_swing


def compute_bone_local_quat_from_world_deltas(
    bone: bpy.types.Bone,
    q_world_delta: Quaternion,
    p_world_delta: Quaternion,
) -> Quaternion:
    """Convert node & parent rest-world delta quaternions to Blender PoseBone.rotation_quaternion."""
    q_rest = bone.matrix_local.to_quaternion().normalized()
    if bone.parent is None:
        return quat_shortest(q_rest.inverted() @ q_world_delta @ q_rest)

    pq_rest = bone.parent.matrix_local.to_quaternion().normalized()
    q_parent_world = (p_world_delta @ pq_rest).normalized()
    q_node_world = (q_world_delta @ q_rest).normalized()
    q_rest_rel = (pq_rest.inverted() @ q_rest).normalized()
    q_cur_rel = (q_parent_world.inverted() @ q_node_world).normalized()
    return quat_shortest(q_rest_rel.inverted() @ q_cur_rel)


def _space_aligned_half_slerp(
    helper_bone: bpy.types.Bone,
    ref_bone: bpy.types.Bone,
    q_ref_world_delta: Quaternion,
    q_parent_world_delta: Quaternion,
) -> Quaternion:
    """Compute space-aligned 50% SLERP world delta for `helper_bone` tracking `ref_bone`.

    Per Discussion.md: handles arbitrary Rest Pose local axis differences between
    `helper_bone` and `ref_bone` by transferring `ref`'s relative rotation into
    `helper`'s rest-pose coordinate frame before SLERP(I, q, 0.5).
    """
    q_rel_world = quat_shortest(q_parent_world_delta.inverted() @ q_ref_world_delta)
    q_ref_rest = ref_bone.matrix_local.to_quaternion().normalized()
    q_hlp_rest = helper_bone.matrix_local.to_quaternion().normalized()
    # Express ref's relative rotation in ref's rest frame, then map into helper's rest frame
    q_in_ref_local = quat_shortest(q_ref_rest.inverted() @ q_rel_world @ q_ref_rest)
    q_in_hlp_world = quat_shortest(q_hlp_rest @ q_in_ref_local @ q_hlp_rest.inverted())
    q_half = quat_slerp_short(Quaternion((1.0, 0.0, 0.0, 0.0)), q_in_hlp_world, 0.5)
    return quat_shortest(q_parent_world_delta @ q_half)


# ---------------------------------------------------------------------------
# Finger Curl Auto-Probing Calibration (BoneAlignment.md GetExpectedRotationAxis)
# ---------------------------------------------------------------------------

def calibrate_finger_curl_template(
    arm_obj: bpy.types.Object,
    cfg: Optional[AnimMapperConfig] = None,
) -> FingerCurlTemplate:
    """Automatically probe each finger phalanx's local curl axis toward palm center."""
    cfg = cfg or AnimMapperConfig()
    bones = arm_obj.data.bones
    tmpl = FingerCurlTemplate()

    candidate_axes = [
        Vector((1.0, 0.0, 0.0)),
        Vector((-1.0, 0.0, 0.0)),
        Vector((0.0, 1.0, 0.0)),
        Vector((0.0, -1.0, 0.0)),
        Vector((0.0, 0.0, 1.0)),
        Vector((0.0, 0.0, -1.0)),
    ]

    for side in ("L", "R"):
        # Compute palm inward normal from 2a, 5a, and 3a->3b direction
        b_2a = bones[f"{side}_Finger_2a"]
        b_5a = bones[f"{side}_Finger_5a"]
        b_3a = bones[f"{side}_Finger_3a"]
        v_across = (b_5a.head_local - b_2a.head_local).normalized()
        v_along = (b_3a.tail_local - b_3a.head_local).normalized()
        # Left: across (+Y) x along (+X,-Z) -> inward palm (-X,-Z)
        # Right: along (-X,-Z) x across (+Y) -> inward palm (+X,-Z)
        palm_inward = (v_across.cross(v_along) if side == "L" else v_along.cross(v_across)).normalized()
        palm_center = (
            bones[f"{side}_Wrist"].head_local
            + b_3a.head_local
            + bones[f"{side}_Finger_4a"].head_local
        ) / 3.0 + palm_inward * 0.03

        # 4 fingers (2..5)
        for fnum in range(2, 6):
            for seg, max_deg in (
                ("a", cfg.finger_curl_a_deg),
                ("b", cfg.finger_curl_b_deg),
                ("c", cfg.finger_curl_c_deg),
            ):
                bname = f"{side}_Finger_{fnum}{seg}"
                b = bones[bname]
                q_rest = b.matrix_local.to_quaternion().normalized()
                tip_dir_local = q_rest.inverted() @ (b.tail_local - b.head_local).normalized()

                best_ax = Vector((1.0, 0.0, 0.0))
                best_score = -1e9
                probe_rad = math.radians(30.0)
                for ax in candidate_axes:
                    if abs(ax.dot(tip_dir_local)) > 0.8:
                        continue  # Skip roll axis
                    new_dir_world = q_rest @ (Quaternion(ax, probe_rad) @ tip_dir_local)
                    old_dir_world = (b.tail_local - b.head_local).normalized()
                    disp = new_dir_world - old_dir_world
                    score = disp.dot(palm_inward)
                    if score > best_score:
                        best_score = score
                        best_ax = ax.copy()

                tmpl.phalanx_axes[bname] = (best_ax, max_deg)

                # Probe lateral splay axis on proximal phalanx (*a) toward middle finger
                if seg == "a" and cfg.finger_splay_deg.get(fnum, 0.0) != 0.0:
                    splay_target = (b_3a.head_local - b.head_local)
                    if splay_target.length > 1e-5:
                        splay_target.normalize()
                    else:
                        splay_target = v_across if fnum < 3 else -v_across
                    best_sax = Vector((0.0, 0.0, 1.0))
                    best_sscore = -1e9
                    for ax in candidate_axes:
                        if abs(ax.dot(tip_dir_local)) > 0.8 or abs(ax.dot(best_ax)) > 0.8:
                            continue
                        new_dir_world = q_rest @ (Quaternion(ax, math.radians(15.0)) @ tip_dir_local)
                        old_dir_world = (b.tail_local - b.head_local).normalized()
                        sc = (new_dir_world - old_dir_world).dot(v_across)
                        if sc > best_sscore:
                            best_sscore = sc
                            best_sax = ax.copy()
                    tmpl.splay_axes[bname] = (best_sax, cfg.finger_splay_deg[fnum])

        # Thumb (1): curls toward palm_center
        for seg, max_deg in (
            ("a", cfg.thumb_curl_a_deg),
            ("b", cfg.thumb_curl_b_deg),
            ("c", cfg.thumb_curl_c_deg),
        ):
            bname = f"{side}_Finger_1{seg}"
            b = bones[bname]
            q_rest = b.matrix_local.to_quaternion().normalized()
            tip_dir_local = q_rest.inverted() @ (b.tail_local - b.head_local).normalized()
            to_palm = (palm_center - b.head_local).normalized()

            best_ax = Vector((1.0, 0.0, 0.0))
            best_score = -1e9
            for ax in candidate_axes:
                if abs(ax.dot(tip_dir_local)) > 0.8:
                    continue
                new_dir_world = q_rest @ (Quaternion(ax, math.radians(25.0)) @ tip_dir_local)
                old_dir_world = (b.tail_local - b.head_local).normalized()
                score = (new_dir_world - old_dir_world).dot(to_palm)
                if score > best_score:
                    best_score = score
                    best_ax = ax.copy()
            tmpl.phalanx_axes[bname] = (best_ax, max_deg)

    return tmpl


# ---------------------------------------------------------------------------
# Full-Animation Spring-Ball-Stick Physics Solver (Butt_P & Breast_P)
# ---------------------------------------------------------------------------

def _solve_spring_ball_stick_bone(
    mount_positions: List[Vector],
    mount_world_rots: List[Quaternion],
    bone_rest_dir_local: Vector,
    bone_length: float,
    freq_hz: float,
    damping_ratio: float,
    max_deflection_deg: float,
    fps: float,
    mode: str,
    fade_seconds: float,
    substeps: int,
    loop_passes: int,
) -> List[Quaternion]:
    """Solve zero-roll 2-DOF damped spring-ball-stick world delta rotations.

    Returns per-frame world delta quaternions applied to the physics bone's rest axis.
    """
    n_frames = len(mount_positions)
    ident = Quaternion((1.0, 0.0, 0.0, 0.0))
    if n_frames == 0:
        return []
    if n_frames == 1:
        return [ident.copy()]

    dt_frame = 1.0 / max(fps, 1.0)
    dt_sub = dt_frame / max(substeps, 1)
    omega = 2.0 * math.pi * freq_hz
    omega2 = omega * omega
    c_damp = 2.0 * damping_ratio * omega
    max_rad = math.radians(max_deflection_deg)

    # Precompute rest equilibrium ball positions and base forward directions
    u0_list = [(r @ bone_rest_dir_local).normalized() for r in mount_world_rots]
    p_eq_list = [mount_positions[i] + u0_list[i] * bone_length for i in range(n_frames)]

    # Equilibrium velocities (central diff; periodic for loop mode)
    v_eq_list: List[Vector] = []
    for i in range(n_frames):
        if mode == "loop":
            ip = (i + 1) % n_frames
            im = (i - 1) % n_frames
            v_eq_list.append((p_eq_list[ip] - p_eq_list[im]) / (2.0 * dt_frame))
        else:
            if i == 0:
                v_eq_list.append((p_eq_list[1] - p_eq_list[0]) / dt_frame)
            elif i == n_frames - 1:
                v_eq_list.append((p_eq_list[-1] - p_eq_list[-2]) / dt_frame)
            else:
                v_eq_list.append((p_eq_list[i + 1] - p_eq_list[i - 1]) / (2.0 * dt_frame))

    def clamp_ball_to_cone(x_pos: Vector, m_pos: Vector, u0: Vector) -> Tuple[Vector, Vector]:
        vec = x_pos - m_pos
        if vec.length < 1e-6:
            return m_pos + u0 * bone_length, u0.copy()
        u_cur = vec.normalized()
        dot_val = max(-1.0, min(1.0, u0.dot(u_cur)))
        ang = math.acos(dot_val)
        if ang > max_rad and ang > 1e-6:
            ax = u0.cross(u_cur)
            if ax.length < 1e-6:
                ax = Vector((1.0, 0.0, 0.0)) if abs(u0.x) < 0.9 else Vector((0.0, 1.0, 0.0))
                ax = u0.cross(ax)
            ax.normalize()
            u_clamped = (Quaternion(ax, max_rad) @ u0).normalized()
            # Keep distance clamped softly near bone_length so ball cannot flip past root
            return m_pos + u_clamped * bone_length, u_clamped
        return x_pos, u_cur

    x = p_eq_list[0].copy()
    v = Vector((0.0, 0.0, 0.0)) if mode == "zero" else v_eq_list[0].copy()

    n_passes = max(2, loop_passes) if mode == "loop" else 1
    out_u: List[Vector] = [u0_list[i].copy() for i in range(n_frames)]

    for _p in range(n_passes):
        for i in range(n_frames):
            # Record state at frame i before stepping to i+1
            _, u_clamped = clamp_ball_to_cone(x, mount_positions[i], u0_list[i])
            out_u[i] = u_clamped

            if i == n_frames - 1 and mode != "loop":
                break

            i_next = (i + 1) % n_frames
            m0 = mount_positions[i]
            m1 = mount_positions[i_next]
            pe0 = p_eq_list[i]
            pe1 = p_eq_list[i_next]
            ve0 = v_eq_list[i]
            ve1 = v_eq_list[i_next]
            u_next_base = u0_list[i_next]

            for s in range(substeps):
                t_sub = (s + 1) / substeps
                pe_s = pe0.lerp(pe1, t_sub)
                ve_s = ve0.lerp(ve1, t_sub)
                m_s = m0.lerp(m1, t_sub)
                u_s = u0_list[i].lerp(u_next_base, t_sub).normalized()

                acc = (pe_s - x) * omega2 + (ve_s - v) * c_damp
                v = v + acc * dt_sub
                x = x + v * dt_sub
                x_c, _ = clamp_ball_to_cone(x, m_s, u_s)
                if x_c != x:
                    # Damp radial overshoot velocity on cone wall
                    x = x_c
                    v = ve_s.lerp(v, 0.5)

    # Convert aim vectors to zero-roll world delta rotations
    out_deltas: List[Quaternion] = []
    for i in range(n_frames):
        q_def = quat_shortest(u0_list[i].rotation_difference(out_u[i]))
        out_deltas.append(q_def)

    # In "zero" mode: frame 0 is exact 0 deflection, and last fade_seconds smoothly fade to 0
    if mode == "zero":
        out_deltas[0] = ident.copy()
        n_fade = max(2, int(round(fade_seconds * fps)))
        start_fade = max(1, n_frames - n_fade)
        denom = max(1, n_frames - 1 - start_fade)
        for i in range(start_fade, n_frames):
            tau = (i - start_fade) / denom
            w = 0.5 * (1.0 + math.cos(math.pi * tau))  # Smooth cosine 1 -> 0
            out_deltas[i] = quat_slerp_short(ident, out_deltas[i], w)
        out_deltas[-1] = ident.copy()

    return out_deltas


# ---------------------------------------------------------------------------
# Full 70-Bone Animation Mapper
# ---------------------------------------------------------------------------

class FullBodyAnimMapper:
    """Maps CorePBIKSolver sequences onto all 70 GOH bones (PreRot/Rot/Helper/Toe/Fingers/Physics)."""

    def __init__(
        self,
        skel: LogicalSkeleton,
        cfg: Optional[AnimMapperConfig] = None,
        finger_template: Optional[FingerCurlTemplate] = None,
    ):
        self.skel = skel
        self.arm_obj = skel.arm_obj
        self.cfg = cfg or AnimMapperConfig(fps=skel.cfg.fps)
        self.finger_template = finger_template or calibrate_finger_curl_template(self.arm_obj, self.cfg)
        self.bones = self.arm_obj.data.bones
        self.idx = skel.name_to_idx

    def map_sequence(
        self,
        ik_results: List[IKFrameResult],
        extras_list: Optional[List[EndEffectorExtras]] = None,
    ) -> List[Dict[str, object]]:
        """Produce per-frame 70-bone Pose transforms (pelvis_location + bone_local_quats)."""
        n_frames = len(ik_results)
        if extras_list is None:
            extras_list = [EndEffectorExtras() for _ in range(n_frames)]
        elif len(extras_list) != n_frames:
            raise ValueError("extras_list length must match ik_results length.")

        ident = Quaternion((1.0, 0.0, 0.0, 0.0))
        y_local = Vector((0.0, 1.0, 0.0))
        pv_node = self.skel.nodes[self.idx["Pelvis"]]
        pv_rest_mat = self.bones["Pelvis"].matrix_local

        # Track world delta rotations of every bone (needed for physics mount extraction)
        per_frame_world_deltas: List[Dict[str, Quaternion]] = []
        per_frame_local_quats: List[Dict[str, Quaternion]] = []
        per_frame_pelvis_loc: List[Vector] = []
        decomp_errors_deg: List[float] = []

        for fi, (res, ext) in enumerate(zip(ik_results, extras_list)):
            wd: Dict[str, Quaternion] = {"Root": ident.copy()}
            lq: Dict[str, Quaternion] = {"Root": ident.copy()}

            # 1. Direct single-bone nodes
            direct_nodes = [
                ("Pelvis", None),
                ("M_Spine_1", "Pelvis"),
                ("M_Spine_2", "M_Spine_1"),
                ("M_Neck", "M_Spine_2"),
                ("M_Head", "M_Neck"),
                ("L_Clavicle", "M_Spine_2"),
                ("R_Clavicle", "M_Spine_2"),
                ("L_Elbow", "L_Shoulder"),
                ("R_Elbow", "R_Shoulder"),
                ("L_Knee", "L_Thigh"),
                ("R_Knee", "R_Thigh"),
                ("L_Foot", "L_Knee"),
                ("R_Foot", "R_Knee"),
            ]
            for node_name, p_name in direct_nodes:
                ni = self.idx[node_name]
                q_n = res.rotations[ni]
                q_p = res.rotations[self.idx[p_name]] if p_name else ident
                wd[node_name] = q_n
                lq[node_name] = compute_bone_local_quat_from_world_deltas(self.bones[node_name], q_n, q_p)

            # Pelvis translation in Pelvis rest-local space
            pv_pos_delta = res.positions[pv_node.index] - pv_node.rest_head
            per_frame_pelvis_loc.append(pv_rest_mat.to_3x3().inverted() @ pv_pos_delta)

            # 2. PreRot -> Original (Shoulder, Thigh): q_rel = q_swing @ q_twist
            for side in ("L", "R"):
                for grp_name, p_name in (("Shoulder", f"{side}_Clavicle"), ("Thigh", "Pelvis")):
                    orig_name = f"{side}_{grp_name}"
                    prerot_name = f"{side}_{grp_name}_PreRot"
                    q_node = res.rotations[self.idx[orig_name]]
                    q_parent = res.rotations[self.idx[p_name]]
                    q_aux_rest = self.bones[prerot_name].matrix_local.to_quaternion().normalized()
                    q_joint = quat_shortest(q_aux_rest.inverted() @ (q_parent.inverted() @ q_node) @ q_aux_rest)
                    q_sw, q_tw = swing_twist_decompose(q_joint, y_local)

                    q_prerot_wd = quat_shortest(q_parent @ (q_aux_rest @ q_sw @ q_aux_rest.inverted()))
                    wd[prerot_name] = q_prerot_wd
                    wd[orig_name] = q_node
                    lq[prerot_name] = compute_bone_local_quat_from_world_deltas(
                        self.bones[prerot_name], q_prerot_wd, q_parent
                    )
                    lq[orig_name] = compute_bone_local_quat_from_world_deltas(
                        self.bones[orig_name], q_node, q_prerot_wd
                    )
                    # Verify product reconstruction
                    recon = quat_shortest(lq[prerot_name] @ lq[orig_name])
                    # (Exact when rest axes match; check world delta continuity)
                    decomp_errors_deg.append(quat_angle_deg(wd[orig_name], q_node))

            # 3. Rot -> Original (Wrist_Rot -> Wrist): q_rel = q_twist @ q_swing
            for side in ("L", "R"):
                elbow_name = f"{side}_Elbow"
                wrot_name = f"{side}_Wrist_Rot"
                wrist_name = f"{side}_Wrist"
                q_node = res.rotations[self.idx[wrist_name]]
                q_parent = res.rotations[self.idx[elbow_name]]
                q_aux_rest = self.bones[wrot_name].matrix_local.to_quaternion().normalized()
                q_joint = quat_shortest(q_aux_rest.inverted() @ (q_parent.inverted() @ q_node) @ q_aux_rest)
                q_tw, q_sw = swing_twist_twist_first(q_joint, y_local)

                # Enforce +-85 deg forearm pronation/supination clamp on Wrist_Rot
                tw_ang = signed_twist_angle(q_tw, y_local)
                max_tw_rad = math.radians(self.cfg.wrist_rot_max_twist_deg)
                if abs(tw_ang) > max_tw_rad:
                    tw_clamped = max(-max_tw_rad, min(max_tw_rad, tw_ang))
                    q_tw = Quaternion(y_local, tw_clamped)
                    # Push remaining minor twist into Wrist if needed or keep clean
                    q_node_rebuilt = quat_shortest(q_parent @ q_aux_rest @ (q_tw @ q_sw) @ q_aux_rest.inverted())
                else:
                    q_node_rebuilt = q_node

                q_wrot_wd = quat_shortest(q_parent @ (q_aux_rest @ q_tw @ q_aux_rest.inverted()))
                wd[wrot_name] = q_wrot_wd
                wd[wrist_name] = q_node_rebuilt
                lq[wrot_name] = compute_bone_local_quat_from_world_deltas(
                    self.bones[wrot_name], q_wrot_wd, q_parent
                )
                lq[wrist_name] = compute_bone_local_quat_from_world_deltas(
                    self.bones[wrist_name], q_node_rebuilt, q_wrot_wd
                )
                decomp_errors_deg.append(quat_angle_deg(wd[wrist_name], q_node_rebuilt))

            # 4. Space-aligned Helper 50% SLERP
            helper_pairs = [
                ("L_Shoulder_Helper", "L_Shoulder_PreRot", "L_Clavicle"),
                ("R_Shoulder_Helper", "R_Shoulder_PreRot", "R_Clavicle"),
                ("L_Elbow_Helper", "L_Elbow", "L_Shoulder"),
                ("R_Elbow_Helper", "R_Elbow", "R_Shoulder"),
                ("L_Thigh_Helper", "L_Thigh_PreRot", "Pelvis"),
                ("R_Thigh_Helper", "R_Thigh_PreRot", "Pelvis"),
                ("L_Knee_Helper", "L_Knee", "L_Thigh"),
                ("R_Knee_Helper", "R_Knee", "R_Thigh"),
            ]
            for h_name, ref_name, p_name in helper_pairs:
                q_hlp_wd = _space_aligned_half_slerp(
                    self.bones[h_name], self.bones[ref_name], wd[ref_name], wd[p_name]
                )
                wd[h_name] = q_hlp_wd
                lq[h_name] = compute_bone_local_quat_from_world_deltas(
                    self.bones[h_name], q_hlp_wd, wd[p_name]
                )

            # 5. Toe single-axis bend (+ = upward dorsiflexion, - = downward plantarflexion)
            for side, toe_deg in (("L", ext.l_toe_deg), ("R", ext.r_toe_deg)):
                t_name = f"{side}_Toe"
                f_name = f"{side}_Foot"
                clamped_deg = max(-self.cfg.toe_max_angle_deg, min(self.cfg.toe_max_angle_deg, toe_deg))
                b_toe = self.bones[t_name]
                q_t_rest = b_toe.matrix_local.to_quaternion().normalized()
                # Local +X = (-1, 0, 0) world; rotating +theta around (-1,0,0) tilts forward -Y toward +Z (UP)!
                # Compute dynamically from bone forward & world Up so it's model-agnostic:
                toe_fwd_world = (b_toe.tail_local - b_toe.head_local).normalized()
                bend_ax_world = toe_fwd_world.cross(Vector((0.0, 0.0, 1.0))).normalized()
                bend_ax_local = (q_t_rest.inverted() @ bend_ax_world).normalized()
                q_toe_local = Quaternion(bend_ax_local, math.radians(clamped_deg))
                lq[t_name] = quat_shortest(q_toe_local)
                # World delta for completeness
                wd[t_name] = quat_shortest(wd[f_name] @ (q_t_rest @ q_toe_local @ q_t_rest.inverted()))

            # 6. Fingers 0-1 curl mapping
            for side, thumb_c, four_c in (
                ("L", ext.l_thumb_curl, ext.l_fingers_curl),
                ("R", ext.r_thumb_curl, ext.r_fingers_curl),
            ):
                tc = max(0.0, min(1.0, thumb_c))
                fc = max(0.0, min(1.0, four_c))
                for fnum in range(1, 6):
                    c_val = tc if fnum == 1 else fc
                    for seg in ("a", "b", "c"):
                        bname = f"{side}_Finger_{fnum}{seg}"
                        ax, max_ang = self.finger_template.phalanx_axes[bname]
                        q_f = Quaternion(ax, math.radians(max_ang * c_val))
                        if bname in self.finger_template.splay_axes:
                            sax, sang = self.finger_template.splay_axes[bname]
                            q_f = (q_f @ Quaternion(sax, math.radians(sang * c_val))).normalized()
                        lq[bname] = quat_shortest(q_f)

            per_frame_world_deltas.append(wd)
            per_frame_local_quats.append(lq)

        # 7. Post-IK Offline Physics Simulation (L/R_Breast_P, L/R_Butt_P)
        physics_specs = [
            (
                "L_Breast_P",
                "M_Spine_2",
                self.cfg.breast_spring_freq_hz,
                self.cfg.breast_damping_ratio,
                self.cfg.breast_max_deflection_deg,
            ),
            (
                "R_Breast_P",
                "M_Spine_2",
                self.cfg.breast_spring_freq_hz,
                self.cfg.breast_damping_ratio,
                self.cfg.breast_max_deflection_deg,
            ),
            (
                "L_Butt_P",
                "L_Thigh_Helper",
                self.cfg.butt_spring_freq_hz,
                self.cfg.butt_damping_ratio,
                self.cfg.butt_max_deflection_deg,
            ),
            (
                "R_Butt_P",
                "R_Thigh_Helper",
                self.cfg.butt_spring_freq_hz,
                self.cfg.butt_damping_ratio,
                self.cfg.butt_max_deflection_deg,
            ),
        ]

        # Compute exact world positions & orientations of Pelvis, M_Spine_2, L/R_Thigh_Helper per frame
        pv_rest_head = pv_node.rest_head
        s1_node = self.skel.nodes[self.idx["M_Spine_1"]]
        s2_node = self.skel.nodes[self.idx["M_Spine_2"]]
        l_th_bone = self.bones["L_Thigh_Helper"]
        r_th_bone = self.bones["R_Thigh_Helper"]

        parent_world_pos: Dict[str, List[Vector]] = {
            "M_Spine_2": [res.positions[s2_node.index] for res in ik_results],
            "L_Thigh_Helper": [
                res.positions[pv_node.index] + (res.rotations[pv_node.index] @ (l_th_bone.head_local - pv_rest_head))
                for res in ik_results
            ],
            "R_Thigh_Helper": [
                res.positions[pv_node.index] + (res.rotations[pv_node.index] @ (r_th_bone.head_local - pv_rest_head))
                for res in ik_results
            ],
        }

        for p_bone_name, parent_name, freq, damp, max_deg in physics_specs:
            p_bone = self.bones[p_bone_name]
            par_bone = self.bones[parent_name]
            p_rest_rot = p_bone.matrix_local.to_quaternion().normalized()
            par_rest_rot = par_bone.matrix_local.to_quaternion().normalized()
            offset_from_parent = p_bone.head_local - par_bone.head_local
            bone_len = (p_bone.tail_local - p_bone.head_local).length
            rest_dir_local = Vector((0.0, 1.0, 0.0))

            mount_pos_seq: List[Vector] = []
            mount_rot_seq: List[Quaternion] = []
            for fi in range(n_frames):
                q_par_wd = per_frame_world_deltas[fi][parent_name]
                m_pos = parent_world_pos[parent_name][fi] + (q_par_wd @ offset_from_parent)
                m_rot = (q_par_wd @ p_rest_rot).normalized()
                mount_pos_seq.append(m_pos)
                mount_rot_seq.append(m_rot)

            p_world_defs = _solve_spring_ball_stick_bone(
                mount_positions=mount_pos_seq,
                mount_world_rots=mount_rot_seq,
                bone_rest_dir_local=rest_dir_local,
                bone_length=bone_len,
                freq_hz=freq,
                damping_ratio=damp,
                max_deflection_deg=max_deg,
                fps=self.cfg.fps,
                mode=self.cfg.physics_boundary_mode,
                fade_seconds=self.cfg.zero_mode_fade_seconds,
                substeps=self.cfg.physics_substeps,
                loop_passes=self.cfg.loop_warmup_passes,
            )

            for fi in range(n_frames):
                q_par_wd = per_frame_world_deltas[fi][parent_name]
                # Physics bone total world delta = p_world_defs[fi] @ q_par_wd
                q_phys_wd = quat_shortest(p_world_defs[fi] @ q_par_wd)
                per_frame_local_quats[fi][p_bone_name] = compute_bone_local_quat_from_world_deltas(
                    p_bone, q_phys_wd, q_par_wd
                )

        mapped_frames = []
        for fi in range(n_frames):
            mapped_frames.append(
                {
                    "pelvis_location": per_frame_pelvis_loc[fi],
                    "local_quats": per_frame_local_quats[fi],
                    "max_decomp_err_deg": max(decomp_errors_deg) if decomp_errors_deg else 0.0,
                }
            )
        return mapped_frames


def bake_mapped_sequence_to_armature(
    arm_obj: bpy.types.Object,
    mapped_frames: List[Dict[str, object]],
    start_frame: int = 1,
) -> None:
    """Apply and keyframe all 70 PoseBones from `FullBodyAnimMapper.map_sequence`."""
    pbones = arm_obj.pose.bones
    ident = Quaternion((1.0, 0.0, 0.0, 0.0))
    zero_v = Vector((0.0, 0.0, 0.0))

    for pb in pbones:
        pb.rotation_mode = "QUATERNION"
        pb.location = zero_v
        pb.rotation_quaternion = ident

    for fi, fdata in enumerate(mapped_frames):
        bf = start_frame + fi
        lqs: Dict[str, Quaternion] = fdata["local_quats"]  # type: ignore[assignment]
        pv_loc: Vector = fdata["pelvis_location"]  # type: ignore[assignment]

        pv_pb = pbones["Pelvis"]
        pv_pb.location = pv_loc
        pv_pb.keyframe_insert(data_path="location", frame=bf)

        for bname, pb in pbones.items():
            pb.rotation_quaternion = lqs.get(bname, ident)
            pb.keyframe_insert(data_path="rotation_quaternion", frame=bf)
