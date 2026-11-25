import json
import os
import sys
import bpy
from mathutils import Quaternion

ws = r"d:\Develop\GOH_ModernSkeleton"
sys.path.insert(0, os.path.join(ws, "tools"))
sys.path.insert(0, os.path.join(ws, "tools", "PyScripts"))

from GOHAnimReader import extract_ik_sequence_from_anm  # noqa: E402
from goh_anim_mapper import AnimMapperConfig, FullBodyAnimMapper  # noqa: E402
from goh_ik_core import (  # noqa: E402
    CorePBIKSolver,
    IKConfig,
    IK_MODE_AIM_IK,
    IK_MODE_FULL_BODY,
    IK_MODE_JOINT_ANGLE,
    LogicalSkeleton,
    SUPPORTED_IK_MODES,
    quat_angle_deg,
)

arm_obj = bpy.data.objects["GOH_Ref_Skeleton"]
skel = LogicalSkeleton(arm_obj)
assert SUPPORTED_IK_MODES == (IK_MODE_FULL_BODY, IK_MODE_JOINT_ANGLE, IK_MODE_AIM_IK)

solver_ja = CorePBIKSolver(skel, ik_mode=IK_MODE_JOINT_ANGLE)
solver_aim = CorePBIKSolver(skel, ik_mode=IK_MODE_AIM_IK)

lw_i = skel.name_to_idx["L_Wrist"]
rw_i = skel.name_to_idx["R_Wrist"]
lf_i = skel.name_to_idx["L_Foot"]
rf_i = skel.name_to_idx["R_Foot"]

# 1. Full-body rifle aiming clip: squat_assault-fire_rifle.anm
squat_path = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\animation\human\squat_assault-fire_rifle.anm"
sq_inps, sq_exts = extract_ik_sequence_from_anm(squat_path, target_skel=skel)
assert sq_inps[0].l_wrist_chest_offset is not None and sq_inps[0].r_wrist_chest_offset is not None
sq_ja = solver_ja.solve_sequence(sq_inps)
sq_aim = solver_aim.solve_sequence(sq_inps)

src_sq_grip_m = [(i.l_wrist_chest_offset - i.r_wrist_chest_offset).length for i in sq_inps]
ja_sq_grip_m = [(r.positions[lw_i] - r.positions[rw_i]).length for r in sq_ja]
aim_sq_grip_m = [(r.positions[lw_i] - r.positions[rw_i]).length for r in sq_aim]

sq_l_err = [r.metrics["l_aim_pos_err_mm"] for r in sq_aim]
sq_r_err = [r.metrics["r_aim_pos_err_mm"] for r in sq_aim]
sq_grip_diff_ja = [abs(a - b) * 1000.0 for a, b in zip(ja_sq_grip_m, src_sq_grip_m)]
sq_grip_diff_aim = [abs(a - b) * 1000.0 for a, b in zip(aim_sq_grip_m, src_sq_grip_m)]

mapper_sq = FullBodyAnimMapper(skel, cfg=AnimMapperConfig(fps=30.0, physics_boundary_mode="zero"))
sq_mapped = mapper_sq.map_sequence(sq_aim, extras_list=sq_exts)
assert max(f["max_decomp_err_deg"] for f in sq_mapped) < 1e-4

# 2. Half-body rifle aiming up overlay: stand_assault-fire_rifle_up.anm
up_path = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\animation\human\stand_assault-fire_rifle_up.anm"
up_inps, up_exts = extract_ik_sequence_from_anm(up_path, target_skel=skel)
assert not up_inps[0].has_pelvis and not up_inps[0].has_legs
up_ja = solver_ja.solve_sequence(up_inps)
up_aim = solver_aim.solve_sequence(up_inps)

src_up_grip_m = [(i.l_wrist_chest_offset - i.r_wrist_chest_offset).length for i in up_inps]
ja_up_grip_m = [(r.positions[lw_i] - r.positions[rw_i]).length for r in up_ja]
aim_up_grip_m = [(r.positions[lw_i] - r.positions[rw_i]).length for r in up_aim]

ident = Quaternion((1.0, 0.0, 0.0, 0.0))
pv_rest = skel.nodes[skel.name_to_idx["Pelvis"]].rest_head
mapper_up = FullBodyAnimMapper(skel, cfg=AnimMapperConfig(fps=30.0, physics_boundary_mode="zero"))
up_mapped = mapper_up.map_sequence(up_aim, extras_list=up_exts)

max_up_pelvis_drift_mm = max((r.positions[0] - pv_rest).length * 1000.0 for r in up_aim)
max_up_lower_rot_deg = max(
    quat_angle_deg(f["local_quats"][bname], ident)
    for f in up_mapped
    for bname in ("Pelvis", "L_Thigh_Helper", "L_Thigh_PreRot", "L_Thigh", "L_Knee_Helper", "L_Knee", "L_Foot", "L_Toe", "R_Thigh_PreRot", "R_Thigh", "R_Knee", "R_Foot", "R_Toe")
)
assert max_up_pelvis_drift_mm < 1e-4
assert max_up_lower_rot_deg < 1e-4
assert max(f["max_decomp_err_deg"] for f in up_mapped) < 1e-4

# 3. Half-body sprint gun clip using right_hand fallback: anim_sprint_gun_2hand_up.anm
sp_path = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\animation\human\locomotion\sprint_gun_up\anim_sprint_gun_2hand_up.anm"
sp_inps, sp_exts = extract_ik_sequence_from_anm(sp_path, target_skel=skel)
sp_aim = solver_aim.solve_sequence(sp_inps)
sp_mapped = FullBodyAnimMapper(skel, cfg=AnimMapperConfig(fps=30.0, physics_boundary_mode="loop")).map_sequence(sp_aim, extras_list=sp_exts)
assert max(f["max_decomp_err_deg"] for f in sp_mapped) < 1e-4

# 4. Verify strict no-animation-scaling policy (adapter.extra_scale == 1.0, no aim_offset_scale)
from GOHAnimReader import GOHAnim, COORD_SPACE_BLENDER, GOHToIKAdapter  # noqa: E402
sq_anm = GOHAnim(squat_path, coord_space=COORD_SPACE_BLENDER, scale_m_per_unit=0.05)
sq_adapter = GOHToIKAdapter(sq_anm, target_skel=skel)
assert sq_adapter.extra_scale == 1.0
assert not hasattr(IKConfig(), "aim_offset_scale")

report = {
    "supported_modes": list(SUPPORTED_IK_MODES),
    "no_anim_scaling_extra_scale": sq_adapter.extra_scale,
    "squat_assault_fire_rifle": {
        "frames": len(sq_aim),
        "max_l_aim_err_mm": round(max(sq_l_err), 4),
        "max_r_aim_err_mm": round(max(sq_r_err), 4),
        "src_f0_grip_mm": round(src_sq_grip_m[0] * 1000.0, 2),
        "joint_angle_max_grip_err_mm": round(max(sq_grip_diff_ja), 2),
        "aim_ik_max_grip_err_mm": round(max(sq_grip_diff_aim), 2),
        "max_decomp_err_deg": round(max(f["max_decomp_err_deg"] for f in sq_mapped), 6),
    },
    "stand_assault_fire_rifle_up": {
        "frames": len(up_aim),
        "max_l_aim_err_mm": round(max(r.metrics["l_aim_pos_err_mm"] for r in up_aim), 4),
        "max_r_aim_err_mm": round(max(r.metrics["r_aim_pos_err_mm"] for r in up_aim), 4),
        "src_f0_grip_mm": round(src_up_grip_m[0] * 1000.0, 2),
        "joint_angle_max_grip_err_mm": round(max(abs(a - b) * 1000.0 for a, b in zip(ja_up_grip_m, src_up_grip_m)), 2),
        "aim_ik_max_grip_err_mm": round(max(abs(a - b) * 1000.0 for a, b in zip(aim_up_grip_m, src_up_grip_m)), 2),
        "max_pelvis_drift_mm": round(max_up_pelvis_drift_mm, 6),
        "max_lower_rot_deg": round(max_up_lower_rot_deg, 6),
        "max_decomp_err_deg": round(max(f["max_decomp_err_deg"] for f in up_mapped), 6),
    },
    "sprint_gun_2hand_up": {
        "frames": len(sp_aim),
        "max_l_aim_err_mm": round(max(r.metrics["l_aim_pos_err_mm"] for r in sp_aim), 4),
        "max_r_aim_err_mm": round(max(r.metrics["r_aim_pos_err_mm"] for r in sp_aim), 4),
        "max_decomp_err_deg": round(max(f["max_decomp_err_deg"] for f in sp_mapped), 6),
    },
}
out_json = os.path.join(ws, "tools", "TempScripts", "aim_ik_mode_report.json")
with open(out_json, "w", encoding="utf-8") as f:
    json.dump(report, f, ensure_ascii=False, indent=2)
print("AIM_IK_TEST_OK", json.dumps(report, ensure_ascii=False))
