import importlib
import os
import sys
import bpy

ws = globals().get("WORKSPACE") or r"d:\Develop\GOH_ModernSkeleton"
tools_dir = os.path.join(ws, "tools")
pyscripts_dir = os.path.join(tools_dir, "PyScripts")
for p in (tools_dir, pyscripts_dir):
    if p not in sys.path:
        sys.path.insert(0, p)

import GOHAnimReader
import GOHAnimReader.goh_skeleton_defs
import GOHAnimReader.goh_anim
import GOHAnimReader.ik_adapter
import goh_ik_core
import goh_anim_mapper

for mod in (
    GOHAnimReader.goh_skeleton_defs,
    GOHAnimReader.goh_anim,
    GOHAnimReader.ik_adapter,
    GOHAnimReader,
    goh_ik_core,
    goh_anim_mapper,
):
    importlib.reload(mod)

# Clear current scene cleanly without touching GOH_Ref_Skeleton_V2_Skin_Example.blend on disk
if bpy.context.mode != "OBJECT":
    bpy.ops.object.mode_set(mode="OBJECT")
for obj in list(bpy.data.objects):
    bpy.data.objects.remove(obj, do_unlink=True)
for col in list(bpy.data.collections):
    bpy.data.collections.remove(col)
for act in list(bpy.data.actions):
    bpy.data.actions.remove(act)
bpy.ops.outliner.orphans_purge(do_recursive=True)

blend_path = os.path.join(ws, "assets", "GOH_Ref_Skeleton_V2_Skin_Example.blend")
with bpy.data.libraries.load(blend_path, link=False) as (data_from, data_to):
    data_to.objects = list(data_from.objects)

for obj in data_to.objects:
    if obj is not None and obj.name not in bpy.context.scene.collection.objects:
        bpy.context.scene.collection.objects.link(obj)

bpy.context.view_layer.update()
arm_obj = bpy.data.objects["GOH_Ref_Skeleton"]

anm_path = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\animation\human\cannon_small_charger2_reload.anm"
anm = GOHAnimReader.GOHAnim(anm_path, coord_space=GOHAnimReader.COORD_SPACE_BLENDER, scale_m_per_unit=0.05)
skel = goh_ik_core.LogicalSkeleton(arm_obj)
adapter = GOHAnimReader.GOHToIKAdapter(anm, target_skel=skel)
ik_inputs, extras_list = adapter.build_ik_sequence()

solver = goh_ik_core.CorePBIKSolver(skel, ik_mode=goh_ik_core.IK_MODE_FULL_BODY)
ik_results = solver.solve_sequence(ik_inputs)

cfg = goh_anim_mapper.AnimMapperConfig(fps=30.0, physics_boundary_mode="zero")
mapper = goh_anim_mapper.FullBodyAnimMapper(skel, cfg=cfg)
mapped = mapper.map_sequence(ik_results, extras_list=extras_list)
goh_anim_mapper.bake_mapped_sequence_to_armature(arm_obj, mapped, start_frame=1)

scene = bpy.context.scene
scene.render.fps = 30
scene.frame_start = 1
scene.frame_end = len(mapped)
scene.frame_set(1)

bpy.ops.object.select_all(action="DESELECT")
arm_obj.select_set(True)
bpy.context.view_layer.objects.active = arm_obj

RESULT = {
    "ik_mode": solver.ik_mode,
    "armature": arm_obj.name,
    "meshes": [o.name for o in bpy.data.objects if o.type == "MESH"],
    "blend_filepath_unsaved": bpy.data.filepath or "<unsaved>",
    "animation_file": anm_path,
    "has_full_body": anm.has_full_body(),
    "bone_count_in_anm": anm.BoneCount,
    "bones_in_anm": list(anm.BoneNames),
    "extra_scale": round(adapter.extra_scale, 4),
    "frame_start": scene.frame_start,
    "frame_end": scene.frame_end,
    "fps": scene.render.fps,
    "max_l_wrist_err_mm": round(max(r.metrics["l_wrist_pos_err_mm"] for r in ik_results), 3),
    "max_r_wrist_err_mm": round(max(r.metrics["r_wrist_pos_err_mm"] for r in ik_results), 3),
    "max_l_foot_err_mm": round(max(r.metrics["l_foot_pos_err_mm"] for r in ik_results), 3),
    "max_r_foot_err_mm": round(max(r.metrics["r_foot_pos_err_mm"] for r in ik_results), 3),
    "max_pelvis_offset_mm": round(max(r.metrics["pelvis_pos_offset_mm"] for r in ik_results), 3),
    "max_pelvis_rot_offset_deg": round(max(r.metrics["pelvis_rot_offset_deg"] for r in ik_results), 3),
    "max_spine2_rot_offset_deg": round(max(r.metrics["spine2_rot_offset_deg"] for r in ik_results), 3),
    "max_decomp_err_deg": round(max(f["max_decomp_err_deg"] for f in mapped), 6),
}
