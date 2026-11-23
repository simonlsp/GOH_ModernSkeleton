import json
import os
import sys
import bpy

ws = r"d:\Develop\GOH_ModernSkeleton"
sys.path.insert(0, os.path.join(ws, "tools"))
sys.path.insert(0, os.path.join(ws, "tools", "PyScripts"))

from GOHAnimReader import extract_ik_sequence_from_anm  # noqa: E402
from goh_anim_mapper import FullBodyAnimMapper, bake_mapped_sequence_to_armature  # noqa: E402
from goh_ik_core import CorePBIKSolver, LogicalSkeleton  # noqa: E402

arm_obj = bpy.data.objects["GOH_Ref_Skeleton"]
skel = LogicalSkeleton(arm_obj)

run_path = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\animation\human\locomotion\anim_run_empty_all.anm"
ik_inputs, extras_list = extract_ik_sequence_from_anm(run_path, target_skel=skel)

solver = CorePBIKSolver(skel)
ik_results = solver.solve_sequence(ik_inputs)

mapper = FullBodyAnimMapper(skel)
mapped = mapper.map_sequence(ik_results, extras_list=extras_list)
bake_mapped_sequence_to_armature(arm_obj, mapped, start_frame=1)

# Summarize solved tracking metrics across all 37 frames
max_wrist_err_mm = max(
    max(r.metrics["l_wrist_pos_err_mm"], r.metrics["r_wrist_pos_err_mm"])
    for r in ik_results
)
max_foot_err_mm = max(
    max(r.metrics["l_foot_pos_err_mm"], r.metrics["r_foot_pos_err_mm"])
    for r in ik_results
)
max_pelvis_off_mm = max(r.metrics["pelvis_pos_offset_mm"] for r in ik_results)
max_pelvis_rot_deg = max(r.metrics["pelvis_rot_offset_deg"] for r in ik_results)
max_spine2_rot_deg = max(r.metrics["spine2_rot_offset_deg"] for r in ik_results)
max_decomp_deg = max(f["max_decomp_err_deg"] for f in mapped)

report = {
    "blend": bpy.data.filepath,
    "anm": run_path,
    "frames": len(ik_results),
    "baked_bones": len(mapped[0]["local_quats"]),
    "max_wrist_pos_err_mm": round(max_wrist_err_mm, 3),
    "max_foot_pos_err_mm": round(max_foot_err_mm, 3),
    "max_pelvis_pos_offset_mm": round(max_pelvis_off_mm, 3),
    "max_pelvis_rot_offset_deg": round(max_pelvis_rot_deg, 3),
    "max_spine2_rot_offset_deg": round(max_spine2_rot_deg, 3),
    "max_decomp_err_deg": round(max_decomp_deg, 6),
    "sample_extras_f0": {
        "l_toe_deg": round(extras_list[0].l_toe_deg, 2),
        "r_toe_deg": round(extras_list[0].r_toe_deg, 2),
        "l_fingers_curl": round(extras_list[0].l_fingers_curl, 3),
        "r_fingers_curl": round(extras_list[0].r_fingers_curl, 3),
    },
}
out_json = os.path.join(ws, "tools", "TempScripts", "anm_ik_skin_example_report.json")
with open(out_json, "w", encoding="utf-8") as f:
    json.dump(report, f, ensure_ascii=False, indent=2)
print("ANM_IK_OK", json.dumps(report, ensure_ascii=False))
