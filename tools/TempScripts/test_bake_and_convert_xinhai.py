import importlib
import json
import os
import sys
import bpy

ws = globals().get("WORKSPACE") or r"d:\Develop\GOH_ModernSkeleton"
pyscripts = os.path.join(ws, "tools", "PyScripts")
if pyscripts not in sys.path:
    sys.path.insert(0, pyscripts)

import _rig_utils
import TrimSkeleton
import align_mmd_to_goh
import convert_mmd_to_goh
import audit_goh_skeleton

for mod in (_rig_utils, TrimSkeleton, align_mmd_to_goh, convert_mmd_to_goh, audit_goh_skeleton):
    importlib.reload(mod)

# Re-import clean Kokomi PMX and run full pipeline: align -> bake -> convert -> audit
bpy.ops.object.select_all(action="SELECT")
bpy.ops.object.delete(use_global=False)
for col in list(bpy.data.collections):
    bpy.data.collections.remove(col)

pmx_path = os.path.join(ws, "Asset_MMD_XH", "珊瑚宫心海.pmx")
bpy.ops.mmd_tools.import_model(
    filepath=pmx_path,
    scale=0.08,
    rename_bones=True,
    use_underscore=True,
    dictionary="INTERNAL",
)

arm_obj, mesh_objs = _rig_utils.resolve_armature_and_meshes()
ref_obj = _rig_utils.ensure_goh_reference("GOH_Ref_Skeleton", align_mmd_to_goh.DEFAULT_REF_BLEND)

align_res = align_mmd_to_goh.align_mmd_to_goh(
    arm_obj, mesh_objs, ref_obj, max_stage=4, pre_trim=True, clear_constraints=True, clean_physics_objs=True
)
bake_res = _rig_utils.bake_aligned_rig_to_rest_pose(arm_obj, mesh_objs)
convert_res = convert_mmd_to_goh.convert_armature_mmd_to_goh(arm_obj, mesh_objs, clean_mmd_physics_objs=True)
audit_res = audit_goh_skeleton.audit_goh_skeleton(arm_obj, write_report=False)

out = {
    "align": align_res,
    "bake": bake_res,
    "convert": convert_res,
    "audit": audit_res,
}
out_path = os.path.join(ws, "tools", "TempScripts", "xinhai_full_pipeline_report.json")
with open(out_path, "w", encoding="utf-8") as f:
    json.dump(out, f, ensure_ascii=False, indent=2)

RESULT = {
    "bake": bake_res,
    "convert_meshes": convert_res["meshes"],
    "audit_summary": {
        "bones_count": audit_res["bones_count"],
        "hierarchy_exact_match": audit_res["hierarchy_exact_match"],
        "issues": audit_res["issues"],
        "center_skew": audit_res["center_skew"],
        "symmetry_warnings": audit_res["symmetry_warnings"],
        "coincidence_warnings": audit_res["coincidence_warnings"],
        "min_bone_length": audit_res["min_bone_length"],
    },
}
