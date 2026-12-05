import importlib
import json
import os
import sys
import bpy
from mathutils import Vector

WS = r"d:\Develop\GOH_ModernSkeleton"
PYSCRIPTS = os.path.join(WS, "tools", "PyScripts")
TEMPSCRIPTS = os.path.join(WS, "tools", "TempScripts")
for p in (PYSCRIPTS, TEMPSCRIPTS):
    if p not in sys.path:
        sys.path.insert(0, p)

import audit_goh_skeleton  # noqa: E402
import goh_anim_mapper  # noqa: E402
import goh_ik_core  # noqa: E402
import test_ik_core  # noqa: E402

importlib.reload(goh_ik_core)
importlib.reload(goh_anim_mapper)
importlib.reload(test_ik_core)

arm_obj = bpy.data.objects.get("GOH_Ref_Skeleton")
if arm_obj is None:
    raise RuntimeError("GOH_Ref_Skeleton not found in current scene.")

if arm_obj.animation_data:
    arm_obj.animation_data_clear()

# 1. Run TC0-TC6 on CorePBIKSolver
cfg = goh_ik_core.IKConfig()
skel = goh_ik_core.LogicalSkeleton(arm_obj, cfg)
solver = goh_ik_core.CorePBIKSolver(skel, cfg)
cases = test_ik_core.build_test_cases(solver)

ik_report = {}
cur_frame = 1
tc1_frames = None
tc1_results = None
for cname, frames in cases:
    results = solver.solve_sequence(frames)
    ik_report[cname] = test_ik_core.evaluate_case(solver, cname, frames, results, arm_obj, cur_frame)
    if cname == "TC1_DeepSquat":
        tc1_frames = frames
        tc1_results = results
    cur_frame += len(frames) + 5

# 2. Run FullBodyAnimMapper on TC1_DeepSquat with finger curl + toe bend + physics
if arm_obj.animation_data:
    arm_obj.animation_data_clear()

extras_list = []
n_tc1 = len(tc1_results)
for fi in range(n_tc1):
    t = fi / max(1, n_tc1 - 1)
    extras_list.append(
        goh_anim_mapper.EndEffectorExtras(
            l_toe_deg=15.0 * t,
            r_toe_deg=-15.0 * t,
            l_fingers_curl=t,
            r_fingers_curl=t,
            l_thumb_curl=t,
            r_thumb_curl=t,
        )
    )

mapper = goh_anim_mapper.FullBodyAnimMapper(skel)
mapped = mapper.map_sequence(tc1_results, extras_list=extras_list)
goh_anim_mapper.bake_mapped_sequence_to_armature(arm_obj, mapped, start_frame=1)

# Verify Blender depsgraph end-effector consistency & finger curl distance at mid-frame
mid_f = n_tc1 // 2
bpy.context.scene.frame_set(1 + mid_f)
bpy.context.view_layer.update()

max_eval_pos_diff_mm = 0.0
for bname in ("L_Wrist", "R_Wrist", "L_Elbow", "R_Elbow", "L_Foot", "R_Foot"):
    ni = skel.name_to_idx[bname]
    b_head_w = arm_obj.matrix_world @ arm_obj.pose.bones[bname].head
    diff_mm = (b_head_w - tc1_results[mid_f].positions[ni]).length * 1000.0
    max_eval_pos_diff_mm = max(max_eval_pos_diff_mm, diff_mm)

# Check max decomp error and physics roll error across all frames
max_decomp_err = max(m["max_decomp_err_deg"] for m in mapped)
max_phys_roll = max(
    max(abs(m["physics_roll_err_deg"].get(pb, 0.0)) for pb in ("L_Breast_P", "R_Breast_P", "L_Butt_P", "R_Butt_P"))
    for m in mapped
    if "physics_roll_err_deg" in m
) if mapped and "physics_roll_err_deg" in mapped[0] else None

# Restore clean rest pose & clear animation data so live scene matches saved asset
if arm_obj.animation_data:
    arm_obj.animation_data_clear()
for pb in arm_obj.pose.bones:
    pb.location = Vector((0.0, 0.0, 0.0))
    pb.rotation_quaternion = (1.0, 0.0, 0.0, 0.0)
    pb.scale = Vector((1.0, 1.0, 1.0))
bpy.context.scene.frame_set(1)
bpy.context.view_layer.update()

report = {
    "ik_tc0_tc6": ik_report,
    "mapper_tc1_deep_squat": {
        "frames": n_tc1,
        "max_decomp_err_deg": round(float(max_decomp_err), 6),
        "max_blender_eval_pos_diff_mm": round(float(max_eval_pos_diff_mm), 6),
        "max_physics_roll_err_deg": round(float(max_phys_roll), 6) if max_phys_roll is not None else None,
    },
}

out_path = os.path.join(TEMPSCRIPTS, "v2_small_regression_report.json")
with open(out_path, "w", encoding="utf-8") as f:
    json.dump(report, f, ensure_ascii=False, indent=2)

RESULT = report
