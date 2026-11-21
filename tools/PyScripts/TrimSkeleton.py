"""Generic bone-trimming utility: keep only bones in a given whitelist and merge removed weights upward."""

import os
import sys
from collections.abc import Iterable
import bpy

_DIR = (
    os.path.dirname(os.path.abspath(__file__))
    if "__file__" in globals()
    else os.path.join(globals().get("WORKSPACE") or r"d:\Develop\GOH_NEW_SKE", "tools", "PyScripts")
)
if _DIR not in sys.path:
    sys.path.insert(0, _DIR)

from _rig_utils import (  # noqa: E402
    get_bridge_args,
    remove_bones_with_weight_transfer,
    resolve_armature_and_meshes,
)


def trim_skeleton(
    keep_bones: Iterable[str],
    arm_obj: bpy.types.Object | None = None,
    mesh_objs: list[bpy.types.Object] | None = None,
) -> dict:
    """Remove all bones not in keep_bones, transferring weights to nearest kept ancestor and reparenting children."""
    keep_set = {name for name in keep_bones if name}
    if not keep_set:
        raise ValueError("keep_bones must be a non-empty collection of bone names.")

    if arm_obj is None or mesh_objs is None:
        arm_obj, mesh_objs = resolve_armature_and_meshes()

    arm = arm_obj.data
    existing_bones = {b.name for b in arm.bones}
    remove_set = existing_bones - keep_set
    matched_keep = sorted(existing_bones & keep_set)
    missing_keep = sorted(keep_set - existing_bones)

    transfer_res = remove_bones_with_weight_transfer(arm_obj, mesh_objs, remove_set)
    return {
        "armature": arm_obj.name,
        "keep_requested_count": len(keep_set),
        "keep_matched_count": len(matched_keep),
        "keep_missing_in_armature": missing_keep,
        **transfer_res,
        "remaining_bones": [b.name for b in arm.bones],
    }


if __name__ in ("__main__", "__goh_bridge__"):
    args = get_bridge_args()
    keep_bones = args.get("keep_bones")
    if not keep_bones:
        raise ValueError("ARGS['keep_bones'] is required and must be a non-empty list of bone names.")
    arm_obj, mesh_objs = resolve_armature_and_meshes(
        args.get("armature_name"), args.get("mesh_names")
    )
    RESULT = trim_skeleton(keep_bones, arm_obj=arm_obj, mesh_objs=mesh_objs)
