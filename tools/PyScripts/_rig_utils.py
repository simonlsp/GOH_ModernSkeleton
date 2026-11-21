"""Shared utilities for reusable Blender rig cleanup, inspection, and conversion scripts."""

import bpy


def get_bridge_args() -> dict:
    """Return bridge ARGS dict when executed via GOH Live Bridge, else empty dict."""
    args = globals().get("ARGS")
    return args if isinstance(args, dict) else {}


def resolve_armature_and_meshes(
    armature_name: str | None = None,
    mesh_names: list[str] | None = None,
) -> tuple[bpy.types.Object, list[bpy.types.Object]]:
    """Resolve target armature object and all mesh objects deformed by or parented to it."""
    arm_obj: bpy.types.Object | None = None
    if armature_name:
        arm_obj = bpy.data.objects.get(armature_name)
        if arm_obj is None or arm_obj.type != "ARMATURE":
            raise ValueError(f"Armature '{armature_name}' not found.")
    else:
        active = getattr(bpy.context, "active_object", None)
        if active is not None and active.type == "ARMATURE":
            arm_obj = active
        else:
            arms = [o for o in bpy.data.objects if o.type == "ARMATURE"]
            if len(arms) == 1:
                arm_obj = arms[0]
            elif not arms:
                raise ValueError("No Armature object found in current Blender scene.")
            else:
                raise ValueError(
                    f"Multiple armatures found ({[a.name for a in arms]}); pass armature_name."
                )

    if mesh_names:
        mesh_objs = [bpy.data.objects[n] for n in mesh_names if n in bpy.data.objects]
    else:
        mesh_objs = [
            o
            for o in bpy.data.objects
            if o.type == "MESH"
            and (
                any(m.type == "ARMATURE" and m.object == arm_obj for m in o.modifiers)
                or o.parent == arm_obj
            )
        ]

    return arm_obj, mesh_objs


def remove_bones_with_weight_transfer(
    arm_obj: bpy.types.Object,
    mesh_objs: list[bpy.types.Object],
    remove_set: set[str],
    target_override: dict[str, str] | None = None,
) -> dict:
    """Remove bones in remove_set, merging weights to nearest kept ancestor and reparenting children."""
    arm = arm_obj.data
    target_override = target_override or {}
    bone_parent = {b.name: (b.parent.name if b.parent else None) for b in arm.bones}
    all_bone_names = set(bone_parent.keys())
    actual_remove = set(remove_set) & all_bone_names

    if not actual_remove:
        return {
            "removed_bones_count": 0,
            "remaining_bones_count": len(arm.bones),
            "transferred_vg_entries": 0,
            "max_weight_sum_delta_all_meshes": 0.0,
            "meshes_processed": len(mesh_objs),
        }

    def nearest_kept_ancestor(bname: str) -> str | None:
        if bname in target_override and target_override[bname] not in actual_remove:
            return target_override[bname]
        cur = bone_parent.get(bname)
        while cur is not None:
            if cur not in actual_remove:
                return cur
            if cur in target_override and target_override[cur] not in actual_remove:
                return target_override[cur]
            cur = bone_parent.get(cur)
        return None

    rollup_map = {bname: nearest_kept_ancestor(bname) for bname in actual_remove}
    kept_bone_names = all_bone_names - actual_remove

    if bpy.context.mode != "OBJECT":
        bpy.ops.object.mode_set(mode="OBJECT")

    max_delta_all = 0.0
    transferred_entries = 0

    for m_obj in mesh_objs:
        mesh = m_obj.data
        vg_idx_to_name = {vg.index: vg.name for vg in m_obj.vertex_groups}

        pre_sums = [0.0] * len(mesh.vertices)
        add_weights: dict[int, dict[str, float]] = {}
        needed_dst_bones: set[str] = set()

        for v in mesh.vertices:
            s_bone = 0.0
            to_add: dict[str, float] = {}
            for g in v.groups:
                if g.weight <= 1e-8:
                    continue
                gname = vg_idx_to_name.get(g.group)
                if not gname or gname not in all_bone_names:
                    continue
                s_bone += g.weight
                if gname in actual_remove:
                    dst = rollup_map.get(gname)
                    if dst is not None:
                        to_add[dst] = to_add.get(dst, 0.0) + g.weight
                        needed_dst_bones.add(dst)
                    transferred_entries += 1
            pre_sums[v.index] = s_bone
            if to_add:
                add_weights[v.index] = to_add

        for vg in list(m_obj.vertex_groups):
            if vg.name in actual_remove:
                m_obj.vertex_groups.remove(vg)

        vg_by_name = {vg.name: vg for vg in m_obj.vertex_groups}
        for bname in needed_dst_bones:
            if bname not in vg_by_name:
                vg_by_name[bname] = m_obj.vertex_groups.new(name=bname)

        for v_idx, dst_map in add_weights.items():
            for bname, w in dst_map.items():
                vg_by_name[bname].add([v_idx], w, "ADD")

        vg_idx_to_name_new = {vg.index: vg.name for vg in m_obj.vertex_groups}
        for v in mesh.vertices:
            post_s = 0.0
            for g in v.groups:
                gn = vg_idx_to_name_new.get(g.group)
                if gn in kept_bone_names:
                    post_s += g.weight
            d = abs(post_s - pre_sums[v.index])
            if d > max_delta_all:
                max_delta_all = d

    def get_depth(name: str) -> int:
        d = 0
        cur = bone_parent.get(name)
        while cur is not None:
            d += 1
            cur = bone_parent.get(cur)
        return d

    remove_sorted = sorted(actual_remove, key=lambda n: (-get_depth(n), n))

    bpy.ops.object.select_all(action="DESELECT")
    arm_obj.select_set(True)
    bpy.context.view_layer.objects.active = arm_obj
    bpy.ops.object.mode_set(mode="EDIT")

    ebones = arm.edit_bones
    removed_count = 0
    for bname in remove_sorted:
        eb = ebones.get(bname)
        if eb is None:
            continue
        parent_eb = eb.parent
        for ch in list(eb.children):
            ch.use_connect = False
            ch.parent = parent_eb
        ebones.remove(eb)
        removed_count += 1

    bpy.ops.object.mode_set(mode="OBJECT")

    return {
        "removed_bones_count": removed_count,
        "remaining_bones_count": len(arm.bones),
        "transferred_vg_entries": transferred_entries,
        "max_weight_sum_delta_all_meshes": round(max_delta_all, 8),
        "meshes_processed": len(mesh_objs),
    }


def clear_mmd_constraints_and_physics_objs(
    arm_obj: bpy.types.Object,
    remove_physics_objs: bool = True,
) -> dict:
    """Remove leftover pose constraints, mmd_bone additional transform flags, and MMD rigid/joint objects."""
    cleared_constraints = 0
    for pb in arm_obj.pose.bones:
        for c in list(pb.constraints):
            pb.constraints.remove(c)
            cleared_constraints += 1
        if hasattr(pb, "mmd_bone"):
            mb = pb.mmd_bone
            if hasattr(mb, "has_additional_rotation"):
                mb.has_additional_rotation = False
            if hasattr(mb, "has_additional_location"):
                mb.has_additional_location = False
            if hasattr(mb, "additional_transform_bone"):
                mb.additional_transform_bone = ""

    removed_rb = 0
    removed_joint = 0
    if remove_physics_objs:
        for obj in list(bpy.data.objects):
            mmd_type = getattr(obj, "mmd_type", "NONE")
            if mmd_type in ("RIGID_BODY", "RIGID_GRP_OBJ"):
                bpy.data.objects.remove(obj, do_unlink=True)
                removed_rb += 1
            elif mmd_type in ("JOINT", "JOINT_GRP_OBJ"):
                bpy.data.objects.remove(obj, do_unlink=True)
                removed_joint += 1

    return {
        "cleared_constraints": cleared_constraints,
        "removed_rigidbody_objs": removed_rb,
        "removed_joint_objs": removed_joint,
    }
