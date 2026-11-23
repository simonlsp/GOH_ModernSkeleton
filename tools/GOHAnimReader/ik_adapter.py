"""Adapter converting GOHAnim (.anm) trajectories into CorePBIKSolver & FullBodyAnimMapper inputs."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np

from .goh_anim import (
    COORD_SPACE_BLENDER,
    GOHAnim,
    quat_conj_xyzw,
    quat_mul_xyzw,
    quat_normalize_xyzw,
)

# Candidate bone names ordered by priority (supports standard and GAN_ prefixed skeletons)
ANM_BONE_ALIASES: dict[str, tuple[str, ...]] = {
    "pelvis": ("body", "gan_body"),
    "spine2": ("ik_updown", "gan_ik_updown"),
    "head": ("head", "gan_head"),
    "l_wrist": ("hand_rot1l", "hand3l", "left_hand", "gan_hand_rot1l", "gan_hand3l", "gan_left_hand"),
    "r_wrist": ("hand_rot1r", "hand3r", "right_hand", "gan_hand_rot1r", "gan_hand3r", "gan_right_hand"),
    "l_foot": ("foot3l", "gan_foot3l"),
    "r_foot": ("foot3r", "gan_foot3r"),
    "l_toe": ("bone07", "gan_bone07"),
    "r_toe": ("bone05", "gan_bone05"),
    "l_thigh": ("foot1l", "gan_foot1l"),
    "r_thigh": ("foot1r", "gan_foot1r"),
    "l_knee": ("foot2l", "gan_foot2l"),
    "r_knee": ("foot2r", "gan_foot2r"),
    "l_shoulder": ("hand1l", "gan_hand1l"),
    "r_shoulder": ("hand1r", "gan_hand1r"),
    "l_thumb": ("palm1l", "gan_palm1l"),
    "r_thumb": ("palm1r", "gan_palm1r"),
    "l_finger_knuckle": ("palm2l", "gan_palm2l"),
    "r_finger_knuckle": ("palm2r", "gan_palm2r"),
    "l_finger_curl": ("palm3l", "gan_palm3l"),
    "r_finger_curl": ("palm3r", "gan_palm3r"),
}


def _mat3_to_quat_xyzw(m: np.ndarray) -> np.ndarray:
    """Convert right-handed 3x3 rotation matrix (columns = basis vectors) to xyzw quaternion."""
    trace = float(m[0, 0] + m[1, 1] + m[2, 2])
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (m[2, 1] - m[1, 2]) / s
        qy = (m[0, 2] - m[2, 0]) / s
        qz = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        qw = (m[2, 1] - m[1, 2]) / s
        qx = 0.25 * s
        qy = (m[0, 1] + m[1, 0]) / s
        qz = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        qw = (m[0, 2] - m[2, 0]) / s
        qx = (m[0, 1] + m[1, 0]) / s
        qy = 0.25 * s
        qz = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        qw = (m[1, 0] - m[0, 1]) / s
        qx = (m[0, 2] + m[2, 0]) / s
        qy = (m[1, 2] + m[2, 1]) / s
        qz = 0.25 * s
    q = np.array([qx, qy, qz, qw], dtype=np.float64)
    return quat_normalize_xyzw(q)


def _basis_cols_to_quat_xyzw(col_x: np.ndarray, col_y: np.ndarray, col_z: np.ndarray) -> np.ndarray:
    m = np.column_stack([col_x, col_y, col_z]).astype(np.float64)
    if np.linalg.det(m) < 0.0:
        raise ValueError(f"Reference basis must be right-handed (det=+1), got det={np.linalg.det(m):.4f}")
    return _mat3_to_quat_xyzw(m)


@dataclass
class GOHRestReference:
    """World-space reference rotations (xyzw) of GOH .anm bones when posed in Blender Rest Pose.

    Blender world axes: Front = -Y = (0,-1,0), Left = +X = (1,0,0), Up = +Z = (0,0,1).
    """

    pelvis_rot_xyzw: np.ndarray
    spine2_rot_xyzw: np.ndarray
    head_rot_xyzw: np.ndarray
    l_foot_rot_xyzw: np.ndarray
    r_foot_rot_xyzw: np.ndarray
    l_wrist_rot_xyzw: np.ndarray
    r_wrist_rot_xyzw: np.ndarray

    @classmethod
    def for_arm_directions(
        cls,
        l_arm_dir_blender: np.ndarray | None = None,
        r_arm_dir_blender: np.ndarray | None = None,
    ) -> "GOHRestReference":
        """Build Rest Pose reference orientations calibrated to target arm Rest A-Pose vectors."""
        front = np.array([0.0, -1.0, 0.0], dtype=np.float64)
        left = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        right = -left
        up = np.array([0.0, 0.0, 1.0], dtype=np.float64)

        # Empirically verified local bone axes in human.mdl / anim_idle_02.anm:
        # body:      X=Up,    Y=Right, Z=Front
        # ik_updown: X=Front, Y=Up,    Z=Right
        # head:      X=Front, Y=Left,  Z=Up
        # foot3l:    X=Front, Y=Right, Z=Down  (mirrored local Y/Z in human.mdl)
        # foot3r:    X=Front, Y=Left,  Z=Up
        q_pelvis = _basis_cols_to_quat_xyzw(up, right, front)
        q_spine2 = _basis_cols_to_quat_xyzw(front, up, right)
        q_head = _basis_cols_to_quat_xyzw(front, left, up)
        q_l_foot = _basis_cols_to_quat_xyzw(front, right, -up)
        q_r_foot = _basis_cols_to_quat_xyzw(front, left, up)

        # Default ~55 deg A-Pose matching GOH_Ref_Skeleton_V2.blend if no armature vector is supplied
        if l_arm_dir_blender is None:
            l_arm_dir = np.array([math.sin(math.radians(55.0)), 0.0, -math.cos(math.radians(55.0))], dtype=np.float64)
        else:
            l_arm_dir = np.asarray(l_arm_dir_blender, dtype=np.float64)
        l_arm_dir /= np.linalg.norm(l_arm_dir)

        if r_arm_dir_blender is None:
            r_arm_dir = np.array([-l_arm_dir[0], l_arm_dir[1], l_arm_dir[2]], dtype=np.float64)
        else:
            r_arm_dir = np.asarray(r_arm_dir_blender, dtype=np.float64)
        r_arm_dir /= np.linalg.norm(r_arm_dir)

        # hand_rot1l: -Y = fingers (along l_arm_dir), -X = thumb/front, +Z = back of left hand
        y_l = -l_arm_dir
        x_l = -front - y_l * float(np.dot(-front, y_l))
        x_l /= np.linalg.norm(x_l)
        z_l = np.cross(x_l, y_l)
        q_l_wrist = _basis_cols_to_quat_xyzw(x_l, y_l, z_l)

        # hand_rot1r: -Y = fingers (along r_arm_dir), -X = thumb/front, -Z = back of right hand (+Z = palm)
        y_r = -r_arm_dir
        x_r = -front - y_r * float(np.dot(-front, y_r))
        x_r /= np.linalg.norm(x_r)
        z_r = np.cross(x_r, y_r)
        q_r_wrist = _basis_cols_to_quat_xyzw(x_r, y_r, z_r)

        return cls(
            pelvis_rot_xyzw=q_pelvis,
            spine2_rot_xyzw=q_spine2,
            head_rot_xyzw=q_head,
            l_foot_rot_xyzw=q_l_foot,
            r_foot_rot_xyzw=q_r_foot,
            l_wrist_rot_xyzw=q_l_wrist,
            r_wrist_rot_xyzw=q_r_wrist,
        )


def _xyzw_to_wxyz_tuple(q_xyzw: np.ndarray) -> tuple[float, float, float, float]:
    """Convert xyzw array to Blender mathutils.Quaternion (w, x, y, z) tuple."""
    qn = quat_normalize_xyzw(np.asarray(q_xyzw, dtype=np.float64))
    if qn[3] < 0.0:
        qn = -qn
    return (float(qn[3]), float(qn[0]), float(qn[1]), float(qn[2]))


class GOHToIKAdapter:
    """Convert a full-body GOHAnim sequence into per-frame CorePBIKSolver & FullBodyAnimMapper inputs."""

    def __init__(
        self,
        anm: GOHAnim,
        target_skel: Any = None,
        scale_m_per_unit: float | None = None,
        anchor_mode: str = "pelvis_xy_ground_z",
        sole_offset_m: float = 0.05,
    ):
        if anm.coord_space != COORD_SPACE_BLENDER:
            raise ValueError("GOHToIKAdapter requires GOHAnim loaded with coord_space='blender'.")
        if not anm.has_full_body():
            raise ValueError(
                f"Animation '{anm.filepath}' does not contain full-body bones (body + both legs); "
                "upper-body overlay clips cannot drive full-body IK directly."
            )

        self.anm = anm
        self.bones = {key: self._resolve_alias(key) for key in ANM_BONE_ALIASES}

        # Reference orientations in Blender Rest Pose
        l_arm_dir = None
        r_arm_dir = None
        ref_pelvis_head = np.array([0.0, -0.0317, 1.173777], dtype=np.float64)
        ref_hip_mid = np.array([0.0, -0.0205, 1.0923], dtype=np.float64)
        ref_l_foot_z = 0.1395
        ref_r_foot_z = 0.1395
        ref_leg_len = 0.955767
        if target_skel is not None:
            l_arm_dir = np.array(
                target_skel.nodes[target_skel.name_to_idx["L_Wrist"]].rest_head
                - target_skel.nodes[target_skel.name_to_idx["L_Shoulder"]].rest_head,
                dtype=np.float64,
            )
            r_arm_dir = np.array(
                target_skel.nodes[target_skel.name_to_idx["R_Wrist"]].rest_head
                - target_skel.nodes[target_skel.name_to_idx["R_Shoulder"]].rest_head,
                dtype=np.float64,
            )
            ref_pelvis_head = np.array(target_skel.nodes[target_skel.name_to_idx["Pelvis"]].rest_head, dtype=np.float64)
            l_th = np.array(target_skel.nodes[target_skel.name_to_idx["L_Thigh"]].rest_head, dtype=np.float64)
            r_th = np.array(target_skel.nodes[target_skel.name_to_idx["R_Thigh"]].rest_head, dtype=np.float64)
            l_kn = np.array(target_skel.nodes[target_skel.name_to_idx["L_Knee"]].rest_head, dtype=np.float64)
            r_kn = np.array(target_skel.nodes[target_skel.name_to_idx["R_Knee"]].rest_head, dtype=np.float64)
            l_ft = np.array(target_skel.nodes[target_skel.name_to_idx["L_Foot"]].rest_head, dtype=np.float64)
            r_ft = np.array(target_skel.nodes[target_skel.name_to_idx["R_Foot"]].rest_head, dtype=np.float64)
            ref_hip_mid = 0.5 * (l_th + r_th)
            ref_l_foot_z = float(l_ft[2])
            ref_r_foot_z = float(r_ft[2])
            ref_leg_len = 0.5 * (
                float(np.linalg.norm(l_kn - l_th) + np.linalg.norm(l_ft - l_kn))
                + float(np.linalg.norm(r_kn - r_th) + np.linalg.norm(r_ft - r_kn))
            )

        self.rest_ref = GOHRestReference.for_arm_directions(l_arm_dir, r_arm_dir)
        self.ref_ankle_z = 0.5 * (ref_l_foot_z + ref_r_foot_z)
        self.pelvis_from_hip_offset = ref_pelvis_head - ref_hip_mid

        # Compute post-scale multiplier from anatomical leg length (invariant to crouch/run pose)
        if scale_m_per_unit is not None:
            self.extra_scale = float(scale_m_per_unit) / max(anm.scale_m_per_unit, 1e-9)
        else:
            l_th_p = anm.get_global_pos(self.bones["l_thigh"])
            l_kn_p = anm.get_global_pos(self.bones["l_knee"])
            l_ft_p = anm.get_global_pos(self.bones["l_foot"])
            r_th_p = anm.get_global_pos(self.bones["r_thigh"])
            r_kn_p = anm.get_global_pos(self.bones["r_knee"])
            r_ft_p = anm.get_global_pos(self.bones["r_foot"])
            anm_leg_len = 0.5 * (
                float(np.median(np.linalg.norm(l_kn_p - l_th_p, axis=-1) + np.linalg.norm(l_ft_p - l_kn_p, axis=-1)))
                + float(np.median(np.linalg.norm(r_kn_p - r_th_p, axis=-1) + np.linalg.norm(r_ft_p - r_kn_p, axis=-1)))
            )
            self.extra_scale = ref_leg_len / max(anm_leg_len, 0.2)

        self.anchor_mode = anchor_mode
        self.sole_offset_m = float(sole_offset_m)

    def _resolve_alias(self, key: str) -> str | None:
        for cand in ANM_BONE_ALIASES[key]:
            if self.anm.is_bone_exist(cand):
                return cand
        return None

    def _delta_quat_seq(self, anm_bone: str, ref_rot_xyzw: np.ndarray) -> np.ndarray:
        """Compute input_quat(t) = q_world_anm(t) * inv(q_rest_ref) in xyzw."""
        grot = self.anm.get_global_rot(anm_bone).astype(np.float64)
        ref_inv = np.broadcast_to(quat_conj_xyzw(ref_rot_xyzw), grot.shape)
        return quat_normalize_xyzw(quat_mul_xyzw(grot, ref_inv))

    def _extract_toe_deg_seq(self, side: str) -> np.ndarray:
        """Extract vertical toe bend angle (deg) from bone07/bone05 if present, else zeros."""
        toe_bone = self.bones[f"{side}_toe"]
        if toe_bone is None:
            return np.zeros(self.anm.FrameCount, dtype=np.float64)
        lrot = self.anm.get_local_rot(toe_bone).astype(np.float64)
        ang = 2.0 * np.arcsin(np.clip(np.linalg.norm(lrot[:, :3], axis=-1), 0.0, 1.0))
        ang_rel = np.degrees(ang - ang[0])
        return np.clip(ang_rel, -45.0, 45.0)

    def _extract_finger_curl_seq(self, side: str) -> np.ndarray:
        """Estimate [0, 1] 4-finger curl from palm3l/palm3r local Z hinge angle if present."""
        curl_bone = self.bones[f"{side}_finger_curl"]
        if curl_bone is None:
            return np.zeros(self.anm.FrameCount, dtype=np.float64)
        lrot = self.anm.get_local_rot(curl_bone).astype(np.float64)
        # palm3 curls around its local Z axis; 0 deg = straight, ~110 deg = closed fist
        ang_deg = np.degrees(2.0 * np.arctan2(np.abs(lrot[:, 2]), np.maximum(lrot[:, 3], 1e-6)))
        return np.clip(ang_deg / 110.0, 0.0, 1.0)

    def build_ik_sequence(
        self,
        frame_indices: list[int] | None = None,
        finger_curl_override: float | None = None,
        thumb_curl_override: float | None = None,
    ) -> tuple[list[Any], list[Any]]:
        """Build ``(ik_inputs, extras_list)`` ready for ``CorePBIKSolver.solve_sequence``."""
        from mathutils import Quaternion, Vector
        from goh_anim_mapper import EndEffectorExtras
        from goh_ik_core import IKFrameInput

        # Use hip midpoint (foot1l/foot1r) + rotated (Pelvis - HipMid) offset for Pelvis target
        hip_mid_pos = 0.5 * (
            self.anm.get_global_pos(self.bones["l_thigh"]).astype(np.float64)
            + self.anm.get_global_pos(self.bones["r_thigh"]).astype(np.float64)
        ) * self.extra_scale
        l_wrist_pos = self.anm.get_global_pos(self.bones["l_wrist"]).astype(np.float64) * self.extra_scale
        r_wrist_pos = self.anm.get_global_pos(self.bones["r_wrist"]).astype(np.float64) * self.extra_scale
        l_foot_pos = self.anm.get_global_pos(self.bones["l_foot"]).astype(np.float64) * self.extra_scale
        r_foot_pos = self.anm.get_global_pos(self.bones["r_foot"]).astype(np.float64) * self.extra_scale

        pelvis_rot = self._delta_quat_seq(self.bones["pelvis"], self.rest_ref.pelvis_rot_xyzw)
        from .goh_anim import quat_rotate_vec_xyzw
        pelvis_pos = hip_mid_pos + quat_rotate_vec_xyzw(
            pelvis_rot,
            np.broadcast_to(self.pelvis_from_hip_offset, hip_mid_pos.shape),
        )

        # Align XY to frame 0 pelvis and Z so lowest foot ankle sits near target ankle height
        if self.anchor_mode == "pelvis_xy_ground_z":
            xy_shift = np.array([pelvis_pos[0, 0], pelvis_pos[0, 1], 0.0], dtype=np.float64)
            min_foot_z = float(min(np.min(l_foot_pos[:, 2]), np.min(r_foot_pos[:, 2])))
            z_shift = self.ref_ankle_z - min_foot_z
            shift = np.array([xy_shift[0], xy_shift[1], -z_shift], dtype=np.float64)
            pelvis_pos -= shift
            l_wrist_pos -= shift
            r_wrist_pos -= shift
            l_foot_pos -= shift
            r_foot_pos -= shift

        spine2_rot = self._delta_quat_seq(self.bones["spine2"], self.rest_ref.spine2_rot_xyzw)
        head_rot = self._delta_quat_seq(self.bones["head"], self.rest_ref.head_rot_xyzw)
        l_wrist_rot = self._delta_quat_seq(self.bones["l_wrist"], self.rest_ref.l_wrist_rot_xyzw)
        r_wrist_rot = self._delta_quat_seq(self.bones["r_wrist"], self.rest_ref.r_wrist_rot_xyzw)
        l_foot_rot = self._delta_quat_seq(self.bones["l_foot"], self.rest_ref.l_foot_rot_xyzw)
        r_foot_rot = self._delta_quat_seq(self.bones["r_foot"], self.rest_ref.r_foot_rot_xyzw)

        l_toe_seq = self._extract_toe_deg_seq("l")
        r_toe_seq = self._extract_toe_deg_seq("r")
        l_fcurl_seq = self._extract_finger_curl_seq("l")
        r_fcurl_seq = self._extract_finger_curl_seq("r")

        if frame_indices is None:
            frame_indices = list(range(self.anm.FrameCount))

        ik_inputs: list[IKFrameInput] = []
        extras_list: list[EndEffectorExtras] = []
        for fi in frame_indices:
            ik_inputs.append(
                IKFrameInput(
                    pelvis_pos=Vector(pelvis_pos[fi].tolist()),
                    pelvis_rot=Quaternion(_xyzw_to_wxyz_tuple(pelvis_rot[fi])),
                    spine2_rot=Quaternion(_xyzw_to_wxyz_tuple(spine2_rot[fi])),
                    head_rot=Quaternion(_xyzw_to_wxyz_tuple(head_rot[fi])),
                    l_wrist_pos=Vector(l_wrist_pos[fi].tolist()),
                    l_wrist_rot=Quaternion(_xyzw_to_wxyz_tuple(l_wrist_rot[fi])),
                    r_wrist_pos=Vector(r_wrist_pos[fi].tolist()),
                    r_wrist_rot=Quaternion(_xyzw_to_wxyz_tuple(r_wrist_rot[fi])),
                    l_foot_pos=Vector(l_foot_pos[fi].tolist()),
                    l_foot_rot=Quaternion(_xyzw_to_wxyz_tuple(l_foot_rot[fi])),
                    r_foot_pos=Vector(r_foot_pos[fi].tolist()),
                    r_foot_rot=Quaternion(_xyzw_to_wxyz_tuple(r_foot_rot[fi])),
                )
            )
            lf = float(finger_curl_override) if finger_curl_override is not None else float(l_fcurl_seq[fi])
            rf = float(finger_curl_override) if finger_curl_override is not None else float(r_fcurl_seq[fi])
            lt = float(thumb_curl_override) if thumb_curl_override is not None else lf * 0.85
            rt = float(thumb_curl_override) if thumb_curl_override is not None else rf * 0.85
            extras_list.append(
                EndEffectorExtras(
                    l_toe_deg=float(l_toe_seq[fi]),
                    r_toe_deg=float(r_toe_seq[fi]),
                    l_thumb_curl=lt,
                    l_fingers_curl=lf,
                    r_thumb_curl=rt,
                    r_fingers_curl=rf,
                )
            )
        return ik_inputs, extras_list


def extract_ik_sequence_from_anm(
    anm_path: str,
    target_skel: Any = None,
    scale_m_per_unit: float | None = None,
    frame_indices: list[int] | None = None,
) -> tuple[list[Any], list[Any]]:
    """Convenience wrapper: load .anm in Blender coordinates and build IK + Extras sequences."""
    anm = GOHAnim(anm_path, coord_space=COORD_SPACE_BLENDER, scale_m_per_unit=0.05)
    adapter = GOHToIKAdapter(anm, target_skel=target_skel, scale_m_per_unit=scale_m_per_unit)
    return adapter.build_ik_sequence(frame_indices=frame_indices)
