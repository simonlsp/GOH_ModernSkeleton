import json
import os
import bpy

pmx_path = r"d:\Develop\GOH_ModernSkeleton\Asset_MMD_XH\珊瑚宫心海.pmx"
ws = globals().get("WORKSPACE") or r"d:\Develop\GOH_ModernSkeleton"
out_path = os.path.join(ws, "tools", "TempScripts", "xinhai_inspect_report.json")

# Check available mmd_tools operators
has_mmd_tools = hasattr(bpy.ops, "mmd_tools") and hasattr(bpy.ops.mmd_tools, "import_model")
if not has_mmd_tools:
    RESULT = {"ok": False, "error": "mmd_tools.import_model not found"}
else:
    # Only import if scene is empty
    arms = [o for o in bpy.data.objects if o.type == "ARMATURE"]
    if not arms:
        bpy.ops.mmd_tools.import_model(
            filepath=pmx_path,
            scale=0.08,
            types={"MESH", "ARMATURE", "PHYSICS", "DISPLAY", "MORPHS"},
            bone_mapper="PMX",
            use_mipmap=True,
            sph_blend_factor=1.0,
            spawn_rigid_body_in_edit_mode=False,
        ) if "bone_mapper" in bpy.ops.mmd_tools.import_model.get_rna_type().properties else bpy.ops.mmd_tools.import_model(filepath=pmx_path)
    # Wait: check how mmd_tools names bones (Japanese vs English internal dictionary)
    arms = [o for o in bpy.data.objects if o.type == "ARMATURE"]
    arm_obj = arms[0]
    meshes = [
        o for o in bpy.data.objects
        if o.type == "MESH" and (any(m.type == "ARMATURE" and m.object == arm_obj for m in o.modifiers) or o.parent == arm_obj)
    ]

    # Collect vertex weight stats per bone
    vg_verts = {}
    vg_wsum = {}
    for m in meshes:
        idx_to_name = {vg.index: vg.name for vg in m.vertex_groups}
        for v in m.data.vertices:
            for g in v.groups:
                if g.weight > 1e-6:
                    gn = idx_to_name.get(g.group)
                    if gn:
                        vg_verts[gn] = vg_verts.get(gn, 0) + 1
                        vg_wsum[gn] = vg_wsum.get(gn, 0.0) + g.weight

    bones_info = []
    for b in arm_obj.data.bones:
        pb = arm_obj.pose.bones[b.name]
        mb = getattr(pb, "mmd_bone", None)
        bones_info.append({
            "name": b.name,
            "name_j": getattr(mb, "name_j", None) if mb else None,
            "name_e": getattr(mb, "name_e", None) if mb else None,
            "parent": b.parent.name if b.parent else None,
            "head": [round(x, 4) for x in (arm_obj.matrix_world @ b.head_local)],
            "tail": [round(x, 4) for x in (arm_obj.matrix_world @ b.tail_local)],
            "use_connect": b.use_connect,
            "constraints": [c.type for c in pb.constraints],
            "has_add_rot": getattr(mb, "has_additional_rotation", False) if mb else False,
            "has_add_loc": getattr(mb, "has_additional_location", False) if mb else False,
            "add_bone": getattr(mb, "additional_transform_bone", "") if mb else "",
            "add_ratio": round(getattr(mb, "additional_transform_influence", 0.0), 3) if mb else 0.0,
            "verts": vg_verts.get(b.name, 0),
            "w_sum": round(vg_wsum.get(b.name, 0.0), 2),
        })

    report = {
        "armature": arm_obj.name,
        "armature_scale": [round(x, 4) for x in arm_obj.scale],
        "meshes": [m.name for m in meshes],
        "total_bones": len(bones_info),
        "bones": bones_info,
    }
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    RESULT = {
        "ok": True,
        "armature": arm_obj.name,
        "total_bones": len(bones_info),
        "sample_bones": [b["name"] for b in bones_info[:25]],
        "report_path": out_path,
    }
