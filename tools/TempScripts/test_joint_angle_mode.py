import json
import math
import os
import sys
import bpy
from mathutils import Quaternion, Vector

ws = r"d:\Develop\GOH_ModernSkeleton"
sys.path.insert(0, os.path.join(ws, "tools"))
sys.path.insert(0, os.path.join(ws, "tools", "PyScripts"))

from GOHAnimReader import extract_ik_sequence_from_anm  # noqa: E402
from goh_anim_mapper import (  # noqa: E402
    AnimMapperConfig,
    FullBodyAnimMapper,
    bake_mapped_sequence_to_armature,
)
from goh_ik_core import (  # noqa: E402
    CorePBIKSolver,
    IK_MODE_FULL_BODY,
    IK_MODE_JOINT_ANGLE,
    LogicalSkeleton,
    SUPPORTED_IK_MODES,
    quat_angle_deg,
)

arm_obj = bpy.data.objects["GOH_Ref_Skeleton"]
skel = LogicalSkeleton(arm_obj)
assert IK_MODE_FULL_BODY in SUPPORTED_IK_MODES and IK_MODE_JOINT_ANGLE in SUPPORTED_IK_MODES

solver = CorePBIKSolver(skel, ik_mode=IK_MODE_JOINT_ANGLE)

# 1. Full-body running animation in joint_angle mode
run_path = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\animation\human\locomotion\anim_run_empty_all.anm"
run_inps, run_exts = extract_ik_sequence_from_anm(run_path, target_skel=skel)
run_res = solver.solve_sequence(run_inps)

lf_i, rf_i = skel.name_to_idx["L_Foot"], skel.name_to_idx["R_Foot"]
max_ankle_mid_err_mm = max(
    (0.5 * (r.positions[lf_i] + r.positions[rf_i]) - 0.5 * (i.l_foot_pos + i.r_foot_pos)).length * 1000.0
    for r, i in zip(run_res, run_inps)
)
assert max_ankle_mid_err_mm < 1e-3, f"Ankle midpoint mismatch: {max_ankle_mid_err_mm} mm"

mapper_loop = FullBodyAnimMapper(skel, cfg=AnimMapperConfig(fps=30.0, physics_boundary_mode="loop"))
run_mapped = mapper_loop.map_sequence(run_res, extras_list=run_exts)
max_decomp_run = max(f["max_decomp_err_deg"] for f in run_mapped)
assert max_decomp_run < 1e-4

# Compare L_Elbow flexion angle against source animation elbow angle at frame 0
l_sh_i, l_el_i, l_wr_i = skel.name_to_idx["L_Shoulder"], skel.name_to_idx["L_Elbow"], skel.name_to_idx["L_Wrist"]
u_src = (run_inps[0].l_elbow_pos - run_inps[0].l_shoulder_pos).normalized()
l_src = (run_inps[0].l_wrist_pos - run_inps[0].l_elbow_pos).normalized()
src_elb_deg = math.degrees(math.acos(max(-1.0, min(1.0, u_src.dot(l_src)))))
u_out = (run_res[0].positions[l_el_i] - run_res[0].positions[l_sh_i]).normalized()
l_out = (run_res[0].positions[l_wr_i] - run_res[0].positions[l_el_i]).normalized()
out_elb_deg = math.degrees(math.acos(max(-1.0, min(1.0, u_out.dot(l_out)))))

# 2. Half-body overlay animation (sprint_gun_2hand_up.anm) in joint_angle mode
up_path = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\animation\human\locomotion\sprint_gun_up\anim_sprint_gun_2hand_up.anm"
up_inps, up_exts = extract_ik_sequence_from_anm(up_path, target_skel=skel)
assert not up_inps[0].has_pelvis and not up_inps[0].has_legs
assert up_inps[0].has_spine2 and up_inps[0].has_head and up_inps[0].has_l_arm and up_inps[0].has_r_arm

up_res = solver.solve_sequence(up_inps)
mapper_zero = FullBodyAnimMapper(skel, cfg=AnimMapperConfig(fps=30.0, physics_boundary_mode="zero"))
up_mapped = mapper_zero.map_sequence(up_res, extras_list=up_exts)

ident = Quaternion((1.0, 0.0, 0.0, 0.0))
pv_rest = skel.nodes[skel.name_to_idx["Pelvis"]].rest_head
max_half_pelvis_drift_mm = max((r.positions[0] - pv_rest).length * 1000.0 for r in up_res)
max_half_lower_rot_deg = max(
    quat_angle_deg(f["local_quats"][bname], ident)
    for f in up_mapped
    for bname in ("Pelvis", "L_Thigh_Helper", "L_Thigh_PreRot", "L_Thigh", "L_Knee_Helper", "L_Knee", "L_Foot", "L_Toe", "R_Thigh_PreRot", "R_Thigh", "R_Knee", "R_Foot", "R_Toe")
)
assert max_half_pelvis_drift_mm < 1e-4
assert max_half_lower_rot_deg < 1e-4

bake_mapped_sequence_to_armature(arm_obj, up_mapped, start_frame=1)

report = {
    "supported_modes": list(SUPPORTED_IK_MODES),
    "run_full_body_joint_angle": {
        "frames": len(run_res),
        "max_ankle_midpoint_err_mm": round(max_ankle_mid_err_mm, 6),
        "f0_src_l_elbow_bend_deg": round(src_elb_deg, 2),
        "f0_out_l_elbow_bend_deg": round(out_elb_deg, 2),
        "max_decomp_err_deg": round(max_decomp_run, 6),
    },
    "sprint_up_half_body_joint_angle": {
        "frames": len(up_res),
        "max_pelvis_drift_mm": round(max_half_pelvis_drift_mm, 6),
        "max_lower_body_rot_deg": round(max_half_lower_rot_deg, 6),
        "max_decomp_err_deg": round(max(f["max_decomp_err_deg"] for f in up_mapped), 6),
    },
}
out_json = os.path.join(ws, "tools", "TempScripts", "joint_angle_mode_report.json")
with open(out_json, "w", encoding="utf-8") as f:
    json.dump(report, f, ensure_ascii=False, indent=2)
print("JOINT_ANGLE_OK", json.dumps(report, ensure_ascii=False))
