"""Load an offline-solved GOHTrajOpt .npz sequence into Blender and bake 70 bones."""

import importlib
import os
import sys
import bpy
import numpy as np
from mathutils import Quaternion, Vector

_DIR = (
    os.path.dirname(os.path.abspath(__file__))
    if "__file__" in globals()
    else os.path.join(globals().get("WORKSPACE") or r"d:\Develop\GOH_ModernSkeleton", "tools", "GOHTrajOpt")
)
_TOOLS_DIR = os.path.dirname(_DIR)
_PYSCRIPTS_DIR = os.path.join(_TOOLS_DIR, "PyScripts")
_WS_DIR = os.path.dirname(_TOOLS_DIR)

for _p in (_TOOLS_DIR, _PYSCRIPTS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import _rig_utils  # noqa: E402
import goh_anim_mapper  # noqa: E402
import goh_ik_core  # noqa: E402


def bake_traj_opt_npz_to_blender(
    npz_path: str,
    blend_path: str,
    fps: float = 30.0,
    physics_boundary_mode: str = "zero",
    armature_name: str = "GOH_Ref_Skeleton",
) -> dict:
    """Load target .blend cleanly, apply .npz 19-node solution via FullBodyAnimMapper, and bake."""
    importlib.reload(_rig_utils)
    importlib.reload(goh_ik_core)
    importlib.reload(goh_anim_mapper)

    cur_fp = bpy.data.filepath or ""
    same_file = os.path.normcase(os.path.abspath(cur_fp)) == os.path.normcase(os.path.abspath(blend_path))

    if same_file:
        bpy.ops.wm.open_mainfile(filepath=blend_path)
        if bpy.context.mode != "OBJECT":
            bpy.ops.object.mode_set(mode="OBJECT")
        arm_obj = bpy.data.objects[armature_name]
        if arm_obj.animation_data:
            arm_obj.animation_data_clear()
        for act in list(bpy.data.actions):
            bpy.data.actions.remove(act)
        for pb in arm_obj.pose.bones:
            pb.location = Vector((0.0, 0.0, 0.0))
            pb.rotation_quaternion = Quaternion((1.0, 0.0, 0.0, 0.0))
            pb.scale = Vector((1.0, 1.0, 1.0))
        bpy.context.view_layer.update()
    else:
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
            dt.objects = list(df.objects)
        for obj in dt.objects:
            if obj is not None and obj.name not in bpy.context.scene.collection.objects:
                bpy.context.scene.collection.objects.link(obj)
        bpy.context.view_layer.update()
        arm_obj = bpy.data.objects[armature_name]

    skel = goh_ik_core.LogicalSkeleton(arm_obj)
    data = np.load(npz_path)
    pos_nodes = data["pos_nodes"]
    q_nodes = data["q_nodes_wxyz"]
    t_frames = pos_nodes.shape[0]

    ik_results = []
    extras_list = []
    for fi in range(t_frames):
        positions = [Vector(pos_nodes[fi, ni].tolist()) for ni in range(len(skel.nodes))]
        rotations = [Quaternion(q_nodes[fi, ni].tolist()).normalized() for ni in range(len(skel.nodes))]
        ik_results.append(goh_ik_core.IKFrameResult(positions=positions, rotations=rotations, metrics={}))
        extras_list.append(
            goh_anim_mapper.EndEffectorExtras(
                l_toe_deg=float(data["l_toe_deg"][fi]),
                r_toe_deg=float(data["r_toe_deg"][fi]),
                l_thumb_curl=float(data["l_thumb_curl"][fi]),
                l_fingers_curl=float(data["l_fingers_curl"][fi]),
                r_thumb_curl=float(data["r_thumb_curl"][fi]),
                r_fingers_curl=float(data["r_fingers_curl"][fi]),
            )
        )

    cfg = goh_anim_mapper.AnimMapperConfig(fps=fps, physics_boundary_mode=physics_boundary_mode)
    mapper = goh_anim_mapper.FullBodyAnimMapper(skel, cfg=cfg)
    mapped = mapper.map_sequence(ik_results, extras_list=extras_list)
    goh_anim_mapper.bake_mapped_sequence_to_armature(arm_obj, mapped, start_frame=1)

    scene = bpy.context.scene
    scene.render.fps = int(round(fps))
    scene.frame_start = 1
    scene.frame_end = len(mapped)
    scene.frame_set(1)
    bpy.context.view_layer.update()

    max_eval_diff_mm = 0.0
    sample_frames = sorted(set([0, t_frames // 3, t_frames // 2, (2 * t_frames) // 3, t_frames - 1]))
    for fi in sample_frames:
        scene.frame_set(fi + 1)
        bpy.context.view_layer.update()
        for bname in ("L_Wrist", "R_Wrist", "L_Foot", "R_Foot"):
            ni = skel.name_to_idx[bname]
            w_pos = arm_obj.matrix_world @ arm_obj.pose.bones[bname].head
            max_eval_diff_mm = max(max_eval_diff_mm, (w_pos - ik_results[fi].positions[ni]).length * 1000.0)

    scene.frame_set(1)
    bpy.context.view_layer.update()
    bpy.ops.object.select_all(action="DESELECT")
    arm_obj.select_set(True)
    bpy.context.view_layer.objects.active = arm_obj

    return {
        "blend_path": blend_path,
        "npz_path": npz_path,
        "frames": len(mapped),
        "max_decomp_err_deg": round(max(m["max_decomp_err_deg"] for m in mapped), 6),
        "max_blender_eval_pos_diff_mm": round(max_eval_diff_mm, 6),
    }


if __name__ in ("__main__", "__goh_bridge__"):
    _raw_args = globals().get("ARGS")
    args = _raw_args if isinstance(_raw_args, dict) else _rig_utils.get_bridge_args()
    default_blend = os.path.join(_WS_DIR, "assets", "GOH_Ref_Skeleton_V2_Small_Skin_Example.blend")
    default_npz = os.path.join(_WS_DIR, "tools", "TempScripts", "traj_opt_cannon_v2_small_skin.npz")
    RESULT = bake_traj_opt_npz_to_blender(
        npz_path=args.get("npz_path", default_npz),
        blend_path=args.get("blend_path", default_blend),
        fps=float(args.get("fps", 30.0)),
        physics_boundary_mode=args.get("physics_boundary_mode", "zero"),
    )
