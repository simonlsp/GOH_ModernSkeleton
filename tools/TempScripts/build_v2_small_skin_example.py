import json
import os
import sys
import bpy

WS = r"d:\Develop\GOH_ModernSkeleton"
PYSCRIPTS = os.path.join(WS, "tools", "PyScripts")
if PYSCRIPTS not in sys.path:
    sys.path.insert(0, PYSCRIPTS)

import _rig_utils  # noqa: E402
import align_mmd_to_goh  # noqa: E402
import audit_goh_skeleton  # noqa: E402
import convert_mmd_to_goh  # noqa: E402
import goh_anim_mapper  # noqa: E402
import goh_ik_core  # noqa: E402

small_ref_blend = os.path.join(WS, "assets", "GOH_Ref_Skeleton_V2_Small.blend")
out_blend = os.path.join(WS, "assets", "GOH_Ref_Skeleton_V2_Small_Skin_Example.blend")

# Switch bpy.data.filepath away from small_ref_blend if it is currently open
if os.path.normcase(os.path.abspath(bpy.data.filepath or "")) == os.path.normcase(os.path.abspath(small_ref_blend)):
    bpy.ops.wm.save_as_mainfile(filepath=out_blend)

if bpy.context.mode != "OBJECT":
    bpy.ops.object.mode_set(mode="OBJECT")
bpy.ops.object.select_all(action="SELECT")
bpy.ops.object.delete(use_global=False)
for col in list(bpy.data.collections):
    bpy.data.collections.remove(col)
bpy.ops.outliner.orphans_purge(do_recursive=True)

pmx_path = os.path.join(WS, "Asset_MMD_XH", "珊瑚宫心海.pmx")
bpy.ops.mmd_tools.import_model(
    filepath=pmx_path,
    scale=0.08,
    rename_bones=True,
    use_underscore=True,
    dictionary="INTERNAL",
)

arm_obj, mesh_objs = _rig_utils.resolve_armature_and_meshes()
ref_obj = _rig_utils.ensure_goh_reference("GOH_Ref_Skeleton", small_ref_blend)

align_res = align_mmd_to_goh.align_mmd_to_goh(
    arm_obj,
    mesh_objs,
    ref_obj,
    max_stage=4,
    pre_trim=True,
    clear_constraints=True,
    clean_physics_objs=True,
)
bake_res = _rig_utils.bake_aligned_rig_to_rest_pose(arm_obj, mesh_objs)
convert_res = convert_mmd_to_goh.convert_armature_mmd_to_goh(
    arm_obj, mesh_objs, clean_mmd_physics_objs=True
)

# Remove unskinned GOH_Reference object & collection
ref_col = bpy.data.collections.get("GOH_Reference")
if ref_obj.name in bpy.data.objects:
    bpy.data.objects.remove(ref_obj, do_unlink=True)
if ref_col is not None:
    bpy.data.collections.remove(ref_col)

# Detach from mmd_tools empty root and remove empty root
parent_empty = arm_obj.parent
arm_obj.parent = None
arm_obj.matrix_parent_inverse.identity()
if parent_empty is not None and parent_empty.type == "EMPTY" and len(parent_empty.children) == 0:
    bpy.data.objects.remove(parent_empty, do_unlink=True)

arm_obj.name = "GOH_Ref_Skeleton"
arm_obj.data.name = "GOH_Ref_Skeleton"

bpy.ops.outliner.orphans_purge(do_recursive=True)
bpy.ops.file.pack_all()

# Run 70-bone full audit and IK + AnimMapper init sanity check
audit_res = audit_goh_skeleton.audit_goh_skeleton(arm_obj, write_report=False)
logical_skel = goh_ik_core.LogicalSkeleton(arm_obj)
ik_solver = goh_ik_core.CorePBIKSolver(logical_skel)
rest_ik_res = ik_solver.solve_frame(ik_solver.rest_frame_input())
anim_mapper = goh_anim_mapper.FullBodyAnimMapper(logical_skel)
mapped = anim_mapper.map_sequence([rest_ik_res], [goh_anim_mapper.EndEffectorExtras()])

bpy.ops.wm.save_as_mainfile(filepath=out_blend)

report = {
    "saved_blend": out_blend,
    "file_size_bytes": os.path.getsize(out_blend),
    "objects": [(o.name, o.type) for o in bpy.data.objects],
    "align_stage2": align_res.get("stage2"),
    "align_stage3": align_res.get("stage3"),
    "align_stage4": align_res.get("stage4"),
    "bake": bake_res,
    "convert_meshes": convert_res["meshes"],
    "audit": {
        "bones_count": audit_res["bones_count"],
        "hierarchy_exact_match": audit_res["hierarchy_exact_match"],
        "issues": audit_res["issues"],
        "center_skew": audit_res["center_skew"],
        "symmetry_warnings": audit_res["symmetry_warnings"],
        "coincidence_warnings": audit_res["coincidence_warnings"],
        "min_bone_length": audit_res["min_bone_length"],
    },
    "ik_solver_rest_metrics": {k: round(float(v), 6) for k, v in rest_ik_res.metrics.items()},
    "anim_mapper_frames": len(mapped),
    "anim_mapper_bones": len(mapped[0]["local_quats"]) if mapped else 0,
    "anim_mapper_max_decomp_err_deg": round(mapped[0]["max_decomp_err_deg"], 6) if mapped else None,
}

report_path = os.path.join(WS, "tools", "TempScripts", "v2_small_skin_example_build_report.json")
with open(report_path, "w", encoding="utf-8") as f:
    json.dump(report, f, ensure_ascii=False, indent=2)

RESULT = report
