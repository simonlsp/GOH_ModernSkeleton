import json
import os
import sys
import bpy

WS = r"d:\Develop\GOH_ModernSkeleton"
PYSCRIPTS = os.path.join(WS, "tools", "PyScripts")
if PYSCRIPTS not in sys.path:
    sys.path.insert(0, PYSCRIPTS)

import goh_ik_core  # noqa: E402

def extract_spec_from_blend(blend_path: str) -> dict:
    if bpy.context.mode != "OBJECT":
        bpy.ops.object.mode_set(mode="OBJECT")
    for obj in list(bpy.data.objects):
        bpy.data.objects.remove(obj, do_unlink=True)
    for col in list(bpy.data.collections):
        bpy.data.collections.remove(col)
    for act in list(bpy.data.actions):
        bpy.data.actions.remove(act)
    bpy.ops.outliner.orphans_purge(do_recursive=True)

    with bpy.data.libraries.load(blend_path, link=False) as (df, dt):
        dt.objects = ["GOH_Ref_Skeleton"]
    for obj in dt.objects:
        if obj is not None:
            bpy.context.scene.collection.objects.link(obj)
    bpy.context.view_layer.update()

    arm_obj = bpy.data.objects["GOH_Ref_Skeleton"]
    skel = goh_ik_core.LogicalSkeleton(arm_obj)
    nodes_out = []
    for nd in skel.nodes:
        nodes_out.append({
            "index": nd.index,
            "name": nd.name,
            "parent_idx": nd.parent_idx,
            "children_idx": list(nd.children_idx),
            "rest_head": [float(x) for x in nd.rest_head],
            "rest_tail": [float(x) for x in nd.rest_tail],
            "rest_world_rot_wxyz": [float(x) for x in nd.rest_world_rot],
            "rest_offset_from_parent": [float(x) for x in nd.rest_offset_from_parent],
            "bone_length": float(nd.bone_length),
            "anat_basis_cols": [
                [float(nd.anat_basis[r][c]) for r in range(3)]
                for c in range(3)
            ],
            "limit": {
                "kind": nd.limit.kind,
                "flex_pos_deg": nd.limit.flex_pos_deg,
                "flex_neg_deg": nd.limit.flex_neg_deg,
                "lat_pos_deg": nd.limit.lat_pos_deg,
                "lat_neg_deg": nd.limit.lat_neg_deg,
                "twist_min_deg": nd.limit.twist_min_deg,
                "twist_max_deg": nd.limit.twist_max_deg,
                "twist_scale": nd.limit.twist_scale,
            },
            "stiffness": float(nd.stiffness),
        })
    return {
        "blend_path": blend_path,
        "nodes": nodes_out,
        "topo_order": list(skel.topo_order),
    }

# Save current filepath check: if Small_Skin_Example is open, use a tiny safeguard by checking filepath
cur_fp = bpy.data.filepath or ""
specs = {}
targets = [
    ("v2_small_skin", os.path.join(WS, "assets", "GOH_Ref_Skeleton_V2_Small_Skin_Example.blend")),
    ("v2_adult", os.path.join(WS, "assets", "GOH_Ref_Skeleton_V2.blend")),
    ("v2_small", os.path.join(WS, "assets", "GOH_Ref_Skeleton_V2_Small.blend")),
]
for key, path in targets:
    if os.path.normcase(os.path.abspath(cur_fp)) == os.path.normcase(os.path.abspath(path)):
        arm_obj = bpy.data.objects["GOH_Ref_Skeleton"]
        skel = goh_ik_core.LogicalSkeleton(arm_obj)
        nodes_out = []
        for nd in skel.nodes:
            nodes_out.append({
                "index": nd.index,
                "name": nd.name,
                "parent_idx": nd.parent_idx,
                "children_idx": list(nd.children_idx),
                "rest_head": [float(x) for x in nd.rest_head],
                "rest_tail": [float(x) for x in nd.rest_tail],
                "rest_world_rot_wxyz": [float(x) for x in nd.rest_world_rot],
                "rest_offset_from_parent": [float(x) for x in nd.rest_offset_from_parent],
                "bone_length": float(nd.bone_length),
                "anat_basis_cols": [
                    [float(nd.anat_basis[r][c]) for r in range(3)]
                    for c in range(3)
                ],
                "limit": {
                    "kind": nd.limit.kind,
                    "flex_pos_deg": nd.limit.flex_pos_deg,
                    "flex_neg_deg": nd.limit.flex_neg_deg,
                    "lat_pos_deg": nd.limit.lat_pos_deg,
                    "lat_neg_deg": nd.limit.lat_neg_deg,
                    "twist_min_deg": nd.limit.twist_min_deg,
                    "twist_max_deg": nd.limit.twist_max_deg,
                    "twist_scale": nd.limit.twist_scale,
                },
                "stiffness": float(nd.stiffness),
            })
        specs[key] = {"blend_path": path, "nodes": nodes_out, "topo_order": list(skel.topo_order)}
    else:
        specs[key] = extract_spec_from_blend(path)

out_path = os.path.join(WS, "tools", "GOHTrajOpt", "skel_specs.json")
with open(out_path, "w", encoding="utf-8") as f:
    json.dump(specs, f, ensure_ascii=False, indent=2)

RESULT = {"out_path": out_path, "keys": list(specs.keys())}
