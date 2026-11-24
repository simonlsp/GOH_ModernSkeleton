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

aim_anm = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\animation\human\squat_assault-fire_rifle.anm"
skel = goh_ik_core.LogicalSkeleton(arm_obj)
ik_inputs, extras_list = GOHAnimReader.extract_ik_sequence_from_anm(aim_anm, target_skel=skel)

solver = goh_ik_core.CorePBIKSolver(skel, ik_mode=goh_ik_core.IK_MODE_AIM_IK)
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

lw_i, rw_i = skel.name_to_idx["L_Wrist"], skel.name_to_idx["R_Wrist"]
src_grip = [(i.l_wrist_chest_offset - i.r_wrist_chest_offset).length for i in ik_inputs]
out_grip = [(r.positions[lw_i] - r.positions[rw_i]).length for r in ik_results]

RESULT = {
    "ik_mode": solver.ik_mode,
    "armature": arm_obj.name,
    "meshes": [o.name for o in bpy.data.objects if o.type == "MESH"],
    "blend_filepath_unsaved": bpy.data.filepath or "<unsaved>",
    "animation_file": aim_anm,
    "frame_start": scene.frame_start,
    "frame_end": scene.frame_end,
    "fps": scene.render.fps,
    "max_l_aim_pos_err_mm": round(max(r.metrics["l_aim_pos_err_mm"] for r in ik_results), 4),
    "max_r_aim_pos_err_mm": round(max(r.metrics["r_aim_pos_err_mm"] for r in ik_results), 4),
    "max_grip_dist_err_mm": round(max(abs(a - b) * 1000.0 for a, b in zip(out_grip, src_grip)), 4),
    "max_decomp_err_deg": round(max(f["max_decomp_err_deg"] for f in mapped), 6),
}
