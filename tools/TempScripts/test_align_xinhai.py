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

importlib.reload(_rig_utils)
importlib.reload(TrimSkeleton)
importlib.reload(align_mmd_to_goh)

# Re-import fresh Kokomi PMX so test is repeatable from clean PMX import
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

res = align_mmd_to_goh.align_mmd_to_goh(
    arm_obj,
    mesh_objs,
    ref_obj,
    max_stage=4,
    pre_trim=True,
    clear_constraints=True,
    clean_physics_objs=True,
)

# Also verify NotImplementedError when spine/breast or twist structure does not match Case 1
mock_arm_data = bpy.data.armatures.new("MockMMDArm")
mock_arm = bpy.data.objects.new("MockMMDArm", mock_arm_data)
bpy.context.scene.collection.objects.link(mock_arm)
bpy.context.view_layer.objects.active = mock_arm
bpy.ops.object.mode_set(mode="EDIT")
for bname in ("UpperBody", "UpperBody1", "UpperBody2"):
    eb = mock_arm_data.edit_bones.new(bname)
    eb.head = (0, 0, 1)
    eb.tail = (0, 0, 1.1)
bpy.ops.object.mode_set(mode="OBJECT")

spine_not_impl = False
twist_not_impl = False
try:
    align_mmd_to_goh.classify_mmd_spine_and_breast(mock_arm)
except NotImplementedError as exc:
    spine_not_impl = "当前MMD骨骼结构不在设计好的分类中" in str(exc)

try:
    align_mmd_to_goh.classify_mmd_twist_chains(mock_arm)
except NotImplementedError as exc:
    twist_not_impl = "当前MMD骨骼结构不在设计好的分类中" in str(exc)

bpy.data.objects.remove(mock_arm, do_unlink=True)
bpy.data.armatures.remove(mock_arm_data)

res["negative_checks"] = {
    "spine_not_implemented_raised": spine_not_impl,
    "twist_not_implemented_raised": twist_not_impl,
}
res["remaining_bone_count"] = len(arm_obj.data.bones)

out_path = os.path.join(ws, "tools", "TempScripts", "mmd_align_xinhai_report.json")
with open(out_path, "w", encoding="utf-8") as f:
    json.dump(res, f, ensure_ascii=False, indent=2)

RESULT = res
