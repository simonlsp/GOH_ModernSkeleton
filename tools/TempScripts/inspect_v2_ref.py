import json
import os
import sys
import bpy

WORKSPACE = globals().get("WORKSPACE") or r"d:\Develop\GOH_NEW_SKE"
PYSCRIPTS = os.path.join(WORKSPACE, "tools", "PyScripts")
if PYSCRIPTS not in sys.path:
    sys.path.insert(0, PYSCRIPTS)

from audit_goh_skeleton import audit_goh_skeleton  # noqa: E402

blend_path = os.path.join(WORKSPACE, "assets", "GOH_Ref_Skeleton_V2.blend")

# Load all objects from GOH_Ref_Skeleton_V2.blend if scene has no armature yet
existing_arms = [o for o in bpy.data.objects if o.type == "ARMATURE"]
loaded_names = []
if not existing_arms:
    with bpy.data.libraries.load(blend_path, link=False) as (data_from, data_to):
        data_to.objects = list(data_from.objects)
    for obj in data_to.objects:
        if obj is not None:
            bpy.context.scene.collection.objects.link(obj)
            loaded_names.append(obj.name)

arms = [o for o in bpy.data.objects if o.type == "ARMATURE"]
arm_obj = arms[0]
bpy.context.view_layer.objects.active = arm_obj
arm_obj.select_set(True)

audit_res = audit_goh_skeleton(arm_obj, write_report=True)
RESULT = {
    "loaded_objects": loaded_names,
    "armature_name": arm_obj.name,
    "audit": audit_res,
}
