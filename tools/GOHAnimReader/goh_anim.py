"""Pure-NumPy reader, interpolator, FK evaluator, and writer for GOH (.anm / EANM) animations."""

from __future__ import annotations

import math
import struct
from typing import Iterable

import numpy as np

from .goh_skeleton_defs import (
    GOH_PARENT_DICT_CONSTRUCTION,
    get_direct_children_in_construction_ske,
    is_parent_in_modification_ske,
)

COORD_SPACE_Z_UP_RH = "z_up_rh"        # +X Front, +Y Left, +Z Up (Right-Handed)
COORD_SPACE_BLENDER = "blender"        # -Y Front, +X Left, +Z Up (Right-Handed, scaled to meters)
COORD_SPACE_LEGACY_GOH = "legacy_goh"  # Legacy GOHAnimation.py space: +X Front, +Y Left, +Z Down

# Rotate -90 deg around +Z maps (+X Front, +Y Left, +Z Up) -> (-Y Front, +X Left, +Z Up)
_HALF_NEG_PI_2 = -math.pi / 4.0
_Q_Z_NEG90_XYZW = np.array([0.0, 0.0, math.sin(_HALF_NEG_PI_2), math.cos(_HALF_NEG_PI_2)], dtype=np.float64)
_Q_Z_POS90_XYZW = np.array([0.0, 0.0, -math.sin(_HALF_NEG_PI_2), math.cos(_HALF_NEG_PI_2)], dtype=np.float64)


def quat_normalize_xyzw(q: np.ndarray) -> np.ndarray:
    """Normalize quaternion array along last axis (shape (..., 4), xyzw)."""
    norm = np.linalg.norm(q, axis=-1, keepdims=True)
    safe = np.where(norm > 1e-12, norm, 1.0)
    out = q / safe
    if np.any(norm <= 1e-12):
        zero_mask = (norm[..., 0] <= 1e-12)
        out = out.copy()
        out[zero_mask] = np.array([0.0, 0.0, 0.0, 1.0], dtype=out.dtype)
    return out


def align_quat_shortest_path(quats: np.ndarray) -> np.ndarray:
    """Ensure consecutive quaternions lie in the same hemisphere (dot >= 0)."""
    out = quats.copy()
    for i in range(1, len(out)):
        if float(np.dot(out[i], out[i - 1])) < 0.0:
            out[i] = -out[i]
    return out


def align_quat_positive_w(quats: np.ndarray) -> np.ndarray:
    """Flip quaternions with negative w so w >= 0."""
    out = quats.copy()
    neg = out[..., 3] < 0.0
    out[neg] *= -1.0
    return out


def quat_mul_xyzw(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    """Hamilton product of xyzw quaternions (broadcast-compatible along leading axes)."""
    x1, y1, z1, w1 = q1[..., 0], q1[..., 1], q1[..., 2], q1[..., 3]
    x2, y2, z2, w2 = q2[..., 0], q2[..., 1], q2[..., 2], q2[..., 3]
    return np.stack(
        [
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ],
        axis=-1,
    )


def quat_conj_xyzw(q: np.ndarray) -> np.ndarray:
    """Conjugate (inverse for unit quaternions) of xyzw quaternion."""
    out = q.copy()
    out[..., :3] *= -1.0
    return out


def quat_rotate_vec_xyzw(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotate 3D vector(s) v by unit xyzw quaternion(s) q."""
    u = q[..., :3]
    w = q[..., 3:4]
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def quat_slerp_xyzw(q0: np.ndarray, q1: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Vectorized shortest-path SLERP between xyzw quaternions q0 and q1 for t in [0, 1]."""
    q0n = quat_normalize_xyzw(q0)
    q1n = quat_normalize_xyzw(q1)
    dot = np.sum(q0n * q1n, axis=-1, keepdims=True)
    q1n = np.where(dot < 0.0, -q1n, q1n)
    dot = np.abs(dot)
    dot = np.clip(dot, -1.0, 1.0)

    t_arr = np.asarray(t, dtype=np.float64)[..., None]
    near = dot > 0.9995
    lerp = quat_normalize_xyzw((1.0 - t_arr) * q0n + t_arr * q1n)

    theta_0 = np.arccos(np.clip(dot, -1.0, 0.9995))
    sin_theta_0 = np.sin(theta_0)
    theta = theta_0 * t_arr
    s0 = np.sin(theta_0 - theta) / np.where(sin_theta_0 > 1e-8, sin_theta_0, 1.0)
    s1 = np.sin(theta) / np.where(sin_theta_0 > 1e-8, sin_theta_0, 1.0)
    slerp = quat_normalize_xyzw(s0 * q0n + s1 * q1n)
    return np.where(near, lerp, slerp)


def _quat_log_unit(q: np.ndarray) -> np.ndarray:
    """Pure-imaginary quaternion log(q) = (v * theta/2, 0) for unit xyzw quaternion."""
    v = q[..., :3]
    w = np.clip(q[..., 3], -1.0, 1.0)
    v_norm = np.linalg.norm(v, axis=-1, keepdims=True)
    theta = np.arctan2(v_norm[..., 0], w)
    scale = np.where(v_norm[..., 0] > 1e-8, theta / np.where(v_norm[..., 0] > 1e-8, v_norm[..., 0], 1.0), 1.0)
    return v * scale[..., None]


def _quat_exp_pure(v: np.ndarray) -> np.ndarray:
    """Exponential exp(v, 0) returning unit xyzw quaternion."""
    ang = np.linalg.norm(v, axis=-1, keepdims=True)
    sinc = np.where(ang > 1e-8, np.sin(ang) / np.where(ang > 1e-8, ang, 1.0), 1.0)
    xyz = v * sinc
    w = np.cos(ang)
    return quat_normalize_xyzw(np.concatenate([xyz, w], axis=-1))


def _natural_cubic_spline_eval(x: np.ndarray, y: np.ndarray, x_eval: np.ndarray) -> np.ndarray:
    """Evaluate a pure-NumPy C2 natural cubic spline (linear fallback for <= 2 points)."""
    n = len(x)
    x = np.asarray(x, dtype=np.float64)
    y = np.asarray(y, dtype=np.float64)
    x_eval = np.asarray(x_eval, dtype=np.float64)

    if n == 1:
        return np.repeat(y[:1], len(x_eval), axis=0)
    if n == 2:
        t = ((x_eval - x[0]) / max(x[1] - x[0], 1e-12))[:, None]
        return (1.0 - t) * y[0] + t * y[1]

    h = np.diff(x)
    # Solve tridiagonal system for second derivatives M (M[0] = M[-1] = 0)
    m = n - 2
    a = np.zeros((m, m), dtype=np.float64)
    rhs = np.zeros((m, y.shape[1]), dtype=np.float64)
    for i in range(m):
        hi0, hi1 = h[i], h[i + 1]
        a[i, i] = 2.0 * (hi0 + hi1)
        if i > 0:
            a[i, i - 1] = hi0
        if i < m - 1:
            a[i, i + 1] = hi1
        rhs[i] = 6.0 * ((y[i + 2] - y[i + 1]) / hi1 - (y[i + 1] - y[i]) / hi0)

    M = np.zeros((n, y.shape[1]), dtype=np.float64)
    M[1:-1] = np.linalg.solve(a, rhs)

    idx = np.clip(np.searchsorted(x, x_eval, side="right") - 1, 0, n - 2)
    hi = h[idx][:, None]
    dx0 = (x[idx + 1] - x_eval)[:, None]
    dx1 = (x_eval - x[idx])[:, None]
    out = (
        (M[idx] * (dx0 ** 3) + M[idx + 1] * (dx1 ** 3)) / (6.0 * hi)
        + (y[idx] - M[idx] * (hi ** 2) / 6.0) * (dx0 / hi)
        + (y[idx + 1] - M[idx + 1] * (hi ** 2) / 6.0) * (dx1 / hi)
    )
    return out


def _squad_spline_eval(frames: np.ndarray, quats_xyzw: np.ndarray, eval_frames: np.ndarray) -> np.ndarray:
    """Evaluate C1 spherical cubic (Squad) quaternion spline in pure NumPy."""
    n = len(frames)
    q = align_quat_shortest_path(quat_normalize_xyzw(np.asarray(quats_xyzw, dtype=np.float64)))
    if n == 1:
        return np.repeat(q[:1], len(eval_frames), axis=0)
    if n == 2:
        t = (eval_frames - frames[0]) / max(float(frames[1] - frames[0]), 1e-12)
        return quat_slerp_xyzw(np.repeat(q[0:1], len(eval_frames), axis=0), np.repeat(q[1:2], len(eval_frames), axis=0), t)

    # Compute Shoemake inner quadrangle control points s_i
    s = np.zeros_like(q)
    s[0] = q[0]
    s[-1] = q[-1]
    for i in range(1, n - 1):
        qi_inv = quat_conj_xyzw(q[i])
        q_next = q[i + 1] if np.dot(q[i + 1], q[i]) >= 0 else -q[i + 1]
        q_prev = q[i - 1] if np.dot(q[i - 1], q[i]) >= 0 else -q[i - 1]
        log_next = _quat_log_unit(quat_mul_xyzw(qi_inv, q_next))
        log_prev = _quat_log_unit(quat_mul_xyzw(qi_inv, q_prev))
        s[i] = quat_mul_xyzw(q[i], _quat_exp_pure(-0.25 * (log_next + log_prev)))

    idx = np.clip(np.searchsorted(frames, eval_frames, side="right") - 1, 0, n - 2)
    denom = np.maximum(frames[idx + 1] - frames[idx], 1e-12).astype(np.float64)
    t = np.clip((eval_frames - frames[idx]) / denom, 0.0, 1.0)
    q_outer = quat_slerp_xyzw(q[idx], q[idx + 1], t)
    q_inner = quat_slerp_xyzw(s[idx], s[idx + 1], t)
    return quat_slerp_xyzw(q_outer, q_inner, 2.0 * t * (1.0 - t))


def _decode_raw_pos_rot(
    pos_xyz: tuple[float, float, float] | None,
    rot_xyz: tuple[float, float, float] | None,
    legacy_z_flip: bool,
) -> tuple[np.ndarray | None, np.ndarray | None]:
    """Decode raw .anm local position/quaternion into Z-up RH or legacy Z-flipped space."""
    pos_out = None
    rot_out = None
    if pos_xyz is not None:
        x, y, z = pos_xyz
        pos_out = np.array([x, y, -z if legacy_z_flip else z], dtype=np.float32)
    if rot_xyz is not None:
        x, y, z = rot_xyz
        w = float(np.sqrt(np.clip(1.0 - (x * x + y * y + z * z), 0.0, 1.0)))
        if legacy_z_flip:
            rot_out = np.array([-x, -y, z, w], dtype=np.float32)
        else:
            rot_out = np.array([x, y, z, w], dtype=np.float32)
    return pos_out, rot_out


def _encode_raw_pos_rot(
    pos_xyz: np.ndarray,
    rot_xyzw: np.ndarray,
    legacy_z_flip: bool,
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Encode local position and positive-w xyzw quaternion back to raw .anm format."""
    x, y, z = float(pos_xyz[0]), float(pos_xyz[1]), float(pos_xyz[2])
    qx, qy, qz, qw = float(rot_xyzw[0]), float(rot_xyzw[1]), float(rot_xyzw[2]), float(rot_xyzw[3])
    if qw < 0.0:
        qx, qy, qz = -qx, -qy, -qz
    if legacy_z_flip:
        return (x, y, -z), (-qx, -qy, qz)
    return (x, y, z), (qx, qy, qz)


class GOHAnim:
    """Reader, FK evaluator, and writer for GOH binary ``.anm`` (``EANM``) animation files."""

    B_POSITION = 0x01
    B_ORIENTATION = 0x02
    B_LEFT_HANDED = 0x04
    B_VISIBLE_ON = 0x08
    B_VISIBLE_OFF = 0x10
    B_MESH = 0x20

    SUPPORTED_VERSIONS = {0x00060000, 0x00060001}

    def __init__(
        self,
        input_file_path: str,
        coord_space: str = COORD_SPACE_Z_UP_RH,
        scale_m_per_unit: float = 0.05,
        interpolate: bool = True,
    ):
        if coord_space not in (COORD_SPACE_Z_UP_RH, COORD_SPACE_BLENDER, COORD_SPACE_LEGACY_GOH):
            raise ValueError(f"Unknown coord_space '{coord_space}'.")

        self.filepath = input_file_path
        self.coord_space = coord_space
        self.scale_m_per_unit = float(scale_m_per_unit) if coord_space == COORD_SPACE_BLENDER else 1.0
        self._legacy_z_flip = (coord_space == COORD_SPACE_LEGACY_GOH)

        with open(input_file_path, "rb") as fp:
            head_tag = fp.read(4)
            if head_tag != b"EANM":
                raise ValueError(f"Not a valid EANM file - missing EANM header, got {head_tag!r}")
            self.FileVer: int = struct.unpack("<I", fp.read(4))[0]
            if self.FileVer not in self.SUPPORTED_VERSIONS:
                raise NotImplementedError(
                    f"Unsupported ANM version 0x{self.FileVer:08X} for '{input_file_path}' "
                    f"(only 0x00060000 / 0x00060001 FRM2 are supported)."
                )

            frms_tag = fp.read(4)
            if frms_tag != b"FRMS":
                raise ValueError(f"Expected FRMS tag, got {frms_tag!r}")
            self.FrameCount: int = struct.unpack("<I", fp.read(4))[0]

            bmap_tag = fp.read(4)
            if bmap_tag != b"BMAP":
                raise ValueError(f"Expected BMAP tag, got {bmap_tag!r}")
            self.BoneCount: int = struct.unpack("<I", fp.read(4))[0]

            self.BoneNames: list[str] = []
            self.BoneNamesUpper: list[str] = []
            for _ in range(self.BoneCount):
                name_size = struct.unpack("<I", fp.read(4))[0]
                name = fp.read(name_size).decode("latin-1")
                self.BoneNames.append(name)
                self.BoneNamesUpper.append(name.upper())

            self.Pos = np.full((self.BoneCount, self.FrameCount, 3), np.nan, dtype=np.float32)
            self.Rot = np.full((self.BoneCount, self.FrameCount, 4), np.nan, dtype=np.float32)
            self.Vis = np.full((self.BoneCount, self.FrameCount), -1, dtype=int)
            self.RawChunks: dict[int, dict[int, int]] = {}

            while True:
                next_tag = fp.read(4)
                if not next_tag or len(next_tag) < 4:
                    break
                if next_tag != b"FRM2":
                    raise NotImplementedError(
                        f"Expected FRM2 tag, got {next_tag!r} in '{input_file_path}'."
                    )
                frame_id = struct.unpack("<H", fp.read(2))[0]
                chunk_count = struct.unpack("<B", fp.read(1))[0]
                self.RawChunks[frame_id] = {}

                for _ in range(chunk_count):
                    bone_id = struct.unpack("<B", fp.read(1))[0]
                    flags = struct.unpack("<H", fp.read(2))[0]
                    self.RawChunks[frame_id][bone_id] = flags

                    if flags > 63:
                        raise ValueError(f"Unknown chunk flags detected: 0x{flags:04X}")
                    if flags & self.B_MESH:
                        raise ValueError("MESH data in animation is not supported.")

                    raw_pos = struct.unpack("<3f", fp.read(12)) if (flags & self.B_POSITION) else None
                    raw_rot = struct.unpack("<3f", fp.read(12)) if (flags & self.B_ORIENTATION) else None
                    dec_pos, dec_rot = _decode_raw_pos_rot(raw_pos, raw_rot, legacy_z_flip=self._legacy_z_flip)
                    if dec_pos is not None:
                        self.Pos[bone_id, frame_id, :] = dec_pos
                    if dec_rot is not None:
                        self.Rot[bone_id, frame_id, :] = dec_rot

                    if flags & self.B_VISIBLE_ON:
                        self.Vis[bone_id, frame_id] = 1
                    elif flags & self.B_VISIBLE_OFF:
                        self.Vis[bone_id, frame_id] = 0

        self._name_to_idx = {u: i for i, u in enumerate(self.BoneNamesUpper)}

        if interpolate:
            self.interpolate()

        self._local_to_global_fk()

        if coord_space == COORD_SPACE_BLENDER:
            self._apply_z_up_rh_to_blender()

    def interpolate(self) -> None:
        """Fill sparse missing keyframes per bone with pure-NumPy splines (C2 cubic pos, Squad rot)."""
        if self.FrameCount <= 1:
            return
        all_frames = np.arange(self.FrameCount, dtype=np.float64)
        for bone_id in range(self.BoneCount):
            rot_curve = self.Rot[bone_id]
            rot_nan = np.any(np.isnan(rot_curve), axis=-1)
            if rot_nan.any():
                if rot_nan.all():
                    raise ValueError(f"Bone '{self.BoneNames[bone_id]}' (id={bone_id}) has no rotation keys.")
                key_frames = np.where(~rot_nan)[0].astype(np.float64)
                key_rots = rot_curve[key_frames.astype(int)]
                interp_rots = _squad_spline_eval(key_frames, key_rots, all_frames)
                self.Rot[bone_id] = align_quat_positive_w(interp_rots).astype(np.float32)

            pos_curve = self.Pos[bone_id]
            pos_nan = np.any(np.isnan(pos_curve), axis=-1)
            if pos_nan.any():
                if pos_nan.all():
                    raise ValueError(f"Bone '{self.BoneNames[bone_id]}' (id={bone_id}) has no position keys.")
                key_frames = np.where(~pos_nan)[0].astype(np.float64)
                key_pos = pos_curve[key_frames.astype(int)]
                self.Pos[bone_id] = _natural_cubic_spline_eval(key_frames, key_pos, all_frames).astype(np.float32)

    def _local_to_global_fk(self) -> None:
        """Accumulate local Pos/Rot into global Pos/Rot along GOH_PARENT_DICT_CONSTRUCTION."""
        roots: list[str] = []
        for up in self.BoneNamesUpper:
            parent_up = GOH_PARENT_DICT_CONSTRUCTION.get(up)
            if parent_up is None or parent_up not in self._name_to_idx:
                roots.append(up)

        frontier = get_direct_children_in_construction_ske(self.BoneNamesUpper, roots)
        while frontier:
            for bone_up in frontier:
                cur_id = self._name_to_idx[bone_up]
                par_id = self._name_to_idx[GOH_PARENT_DICT_CONSTRUCTION[bone_up]]
                p_rot = self.Rot[par_id].astype(np.float64)
                l_rot = self.Rot[cur_id].astype(np.float64)
                g_rot = quat_normalize_xyzw(quat_mul_xyzw(p_rot, l_rot))
                self.Rot[cur_id] = align_quat_positive_w(g_rot).astype(np.float32)
                l_pos = self.Pos[cur_id].astype(np.float64)
                self.Pos[cur_id] = (self.Pos[par_id].astype(np.float64) + quat_rotate_vec_xyzw(p_rot, l_pos)).astype(
                    np.float32
                )
            frontier = get_direct_children_in_construction_ske(self.BoneNamesUpper, frontier)

    def _apply_z_up_rh_to_blender(self) -> None:
        """Convert global Pos/Rot from Z-up RH (+X Front, +Y Left, +Z Up) to Blender (-Y Front, +X Left, +Z Up)."""
        pos64 = self.Pos.astype(np.float64)
        bx = pos64[..., 1] * self.scale_m_per_unit
        by = -pos64[..., 0] * self.scale_m_per_unit
        bz = pos64[..., 2] * self.scale_m_per_unit
        self.Pos = np.stack([bx, by, bz], axis=-1).astype(np.float32)

        q_conv = np.broadcast_to(_Q_Z_NEG90_XYZW, self.Rot.shape)
        rot64 = quat_mul_xyzw(q_conv, self.Rot.astype(np.float64))
        self.Rot = align_quat_positive_w(quat_normalize_xyzw(rot64)).astype(np.float32)

    def _to_z_up_rh_arrays(self) -> tuple[np.ndarray, np.ndarray]:
        """Return global (Pos, Rot_xyzw) converted back out of Blender scale/yaw if needed."""
        if self.coord_space != COORD_SPACE_BLENDER:
            return self.Pos.astype(np.float64), self.Rot.astype(np.float64)
        inv_s = 1.0 / max(self.scale_m_per_unit, 1e-9)
        pos64 = self.Pos.astype(np.float64)
        gx = -pos64[..., 1] * inv_s
        gy = pos64[..., 0] * inv_s
        gz = pos64[..., 2] * inv_s
        q_inv = np.broadcast_to(_Q_Z_POS90_XYZW, self.Rot.shape)
        grot = align_quat_positive_w(quat_normalize_xyzw(quat_mul_xyzw(q_inv, self.Rot.astype(np.float64))))
        return np.stack([gx, gy, gz], axis=-1), grot

    def is_bone_exist(self, bone_name: str) -> bool:
        return bone_name.upper() in self._name_to_idx

    def has_full_body(self) -> bool:
        """Return True when pelvis and both legs are present (not an upper-body overlay clip)."""
        required = ("BODY", "FOOT1L", "FOOT2L", "FOOT3L", "FOOT1R", "FOOT2R", "FOOT3R")
        return all(r in self._name_to_idx for r in required)

    def get_bone_index(self, bone_name: str) -> int:
        up = bone_name.upper()
        if up not in self._name_to_idx:
            raise ValueError(f"Target bone '{bone_name}' not found in animation '{self.filepath}'.")
        return self._name_to_idx[up]

    def get_global_pos(self, bone_name: str) -> np.ndarray:
        """Return copy of global position trajectory shape (FrameCount, 3)."""
        return self.Pos[self.get_bone_index(bone_name)].copy()

    def get_global_rot(self, bone_name: str) -> np.ndarray:
        """Return copy of global xyzw quaternion trajectory shape (FrameCount, 4)."""
        return self.Rot[self.get_bone_index(bone_name)].copy()

    def get_local_rot(self, bone_name: str) -> np.ndarray:
        """Return local xyzw quaternion relative to construction parent shape (FrameCount, 4)."""
        idx = self.get_bone_index(bone_name)
        g_rot = self.Rot[idx].astype(np.float64)
        parent_up = GOH_PARENT_DICT_CONSTRUCTION.get(bone_name.upper())
        if parent_up is None or parent_up not in self._name_to_idx:
            return g_rot.astype(np.float32)
        p_rot = self.Rot[self._name_to_idx[parent_up]].astype(np.float64)
        l_rot = quat_normalize_xyzw(quat_mul_xyzw(quat_conj_xyzw(p_rot), g_rot))
        return align_quat_positive_w(l_rot).astype(np.float32)

    def get_local_pos(self, bone_name: str) -> np.ndarray:
        """Return local position relative to construction parent shape (FrameCount, 3)."""
        idx = self.get_bone_index(bone_name)
        parent_up = GOH_PARENT_DICT_CONSTRUCTION.get(bone_name.upper())
        if parent_up is None or parent_up not in self._name_to_idx:
            return self.Pos[idx].copy()
        par_idx = self._name_to_idx[parent_up]
        p_rot = self.Rot[par_idx].astype(np.float64)
        rel = self.Pos[idx].astype(np.float64) - self.Pos[par_idx].astype(np.float64)
        return quat_rotate_vec_xyzw(quat_conj_xyzw(p_rot), rel).astype(np.float32)

    def get_self_and_children_indices(self, bone_name: str) -> list[int]:
        """Return indices of bone_name and all descendants in GOH modification tree."""
        up = bone_name.upper()
        out = [self.get_bone_index(up)]
        for idx, cur_up in enumerate(self.BoneNamesUpper):
            if is_parent_in_modification_ske(cur_up, up):
                out.append(idx)
        return out

    def export_frame_csv(self, frame_id: int, output_path: str) -> None:
        """Export one frame's global bone positions and xyzw quaternions to CSV."""
        with open(output_path, "w", encoding="utf-8") as fp:
            for bone_id, name in enumerate(self.BoneNames):
                p = self.Pos[bone_id, frame_id]
                q = self.Rot[bone_id, frame_id]
                fp.write(
                    f"{name}, {p[0]}, {p[1]}, {p[2]}, {q[0]}, {q[1]}, {q[2]}, {q[3]}\n"
                )

    def write(self, output_file_path: str) -> None:
        """Convert global Pos/Rot back to local coordinates and write EANM 0x00060001 FRM2 file."""
        gpos, grot = self._to_z_up_rh_arrays()
        local_pos = np.full((self.BoneCount, self.FrameCount, 3), np.nan, dtype=np.float32)
        local_rot = np.full((self.BoneCount, self.FrameCount, 4), np.nan, dtype=np.float32)

        for bone_id, up in enumerate(self.BoneNamesUpper):
            parent_up = GOH_PARENT_DICT_CONSTRUCTION.get(up)
            if parent_up is None or parent_up not in self._name_to_idx:
                local_pos[bone_id] = gpos[bone_id].astype(np.float32)
                local_rot[bone_id] = align_quat_positive_w(grot[bone_id]).astype(np.float32)
            else:
                par_id = self._name_to_idx[parent_up]
                p_rot = grot[par_id]
                p_inv = quat_conj_xyzw(p_rot)
                l_rot = align_quat_positive_w(quat_normalize_xyzw(quat_mul_xyzw(p_inv, grot[bone_id])))
                rel = gpos[bone_id] - gpos[par_id]
                local_pos[bone_id] = quat_rotate_vec_xyzw(p_inv, rel).astype(np.float32)
                local_rot[bone_id] = l_rot.astype(np.float32)

        with open(output_file_path, "wb") as fp:
            fp.write(b"EANM")
            fp.write(struct.pack("<I", 0x00060001))
            fp.write(b"FRMS")
            fp.write(struct.pack("<I", self.FrameCount))
            fp.write(b"BMAP")
            fp.write(struct.pack("<I", self.BoneCount))
            for name in self.BoneNames:
                name_bytes = name.encode("latin-1")
                fp.write(struct.pack("<I", len(name_bytes)))
                fp.write(name_bytes)

            for frame_id, frame_chunks in self.RawChunks.items():
                fp.write(b"FRM2")
                fp.write(struct.pack("<H", frame_id))
                fp.write(struct.pack("<B", len(frame_chunks)))
                for bone_id, flags in frame_chunks.items():
                    fp.write(struct.pack("<B", bone_id))
                    fp.write(struct.pack("<H", flags))
                    enc_pos, enc_rot = _encode_raw_pos_rot(
                        local_pos[bone_id, frame_id],
                        local_rot[bone_id, frame_id],
                        legacy_z_flip=self._legacy_z_flip,
                    )
                    if flags & self.B_POSITION:
                        fp.write(struct.pack("<3f", *enc_pos))
                    if flags & self.B_ORIENTATION:
                        fp.write(struct.pack("<3f", *enc_rot))
