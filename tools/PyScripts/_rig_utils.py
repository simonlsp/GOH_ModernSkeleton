"""Shared utilities for reusable Blender rig cleanup, inspection, alignment, and conversion scripts."""

import math
import os
import sys
import bpy
from mathutils import Matrix, Quaternion, Vector

_PYSCRIPTS_DIR = (
    os.path.dirname(os.path.abspath(__file__))
    if "__file__" in globals()
    else os.path.join(globals().get("WORKSPACE") or r"d:\Develop\GOH_ModernSkeleton", "tools", "PyScripts")
)
DEFAULT_GOH_REF_BLEND = os.path.join(
    os.path.dirname(os.path.dirname(_PYSCRIPTS_DIR)), "assets", "GOH_Ref_Skeleton_V2.blend"
)


def ensure_goh_reference(
    ref_name: str = "GOH_Ref_Skeleton",
    ref_blend_path: str = DEFAULT_GOH_REF_BLEND,
) -> bpy.types.Object:
    """Return GOH reference armature object in current scene, appending from assets if absent."""
    ref_obj = bpy.data.objects.get(ref_name)
    if ref_obj is not None and ref_obj.type == "ARMATURE":
        return ref_obj

    with bpy.data.libraries.load(ref_blend_path, link=False) as (data_from, data_to):
        if ref_name not in data_from.objects:
            raise ValueError(f"Object '{ref_name}' not found in '{ref_blend_path}'.")
        data_to.objects = [ref_name]

    ref_obj = bpy.data.objects.get(ref_name)
    if ref_obj is None:
        raise RuntimeError(f"Failed to load '{ref_name}' from '{ref_blend_path}'.")

    ref_col = bpy.data.collections.get("GOH_Reference")
    if ref_col is None:
        ref_col = bpy.data.collections.new("GOH_Reference")
        bpy.context.scene.collection.children.link(ref_col)
    if ref_obj.name not in ref_col.objects:
        ref_col.objects.link(ref_obj)
    ref_obj.hide_viewport = False
    ref_obj.hide_set(True)
    bpy.context.view_layer.update()
    return ref_obj


def world_head(arm_obj: bpy.types.Object, bone_name: str) -> Vector:
    """Return world-space head position of a pose bone."""
    return arm_obj.matrix_world @ arm_obj.pose.bones[bone_name].head


def world_tail(arm_obj: bpy.types.Object, bone_name: str) -> Vector:
    """Return world-space tail position of a pose bone."""
    return arm_obj.matrix_world @ arm_obj.pose.bones[bone_name].tail


def rotate_pbone_world(arm_obj: bpy.types.Object, bone_name: str, q_world: Quaternion) -> None:
    """Apply a world-space delta rotation around the pose bone's current head."""
    pb = arm_obj.pose.bones[bone_name]
    m_w = arm_obj.matrix_world @ pb.matrix
    loc, rot, scale = m_w.decompose()
    m_w_new = Matrix.LocRotScale(loc, q_world @ rot, scale)
    pb.matrix = arm_obj.matrix_world.inverted() @ m_w_new
    bpy.context.view_layer.update()


def translate_pbone_world(arm_obj: bpy.types.Object, bone_name: str, delta_world: Vector) -> None:
    """Apply a world-space translation to the pose bone."""
    pb = arm_obj.pose.bones[bone_name]
    m_w = arm_obj.matrix_world @ pb.matrix
    m_w.translation = m_w.translation + delta_world
    pb.matrix = arm_obj.matrix_world.inverted() @ m_w
    bpy.context.view_layer.update()


def signed_angle_around_axis(v_from: Vector, v_to: Vector, axis: Vector) -> float:
    """Return signed angle (rad) from v_from to v_to projected onto the plane perpendicular to axis."""
    u = axis.normalized()
    p1 = v_from - u * v_from.dot(u)
    p2 = v_to - u * v_to.dot(u)
    if p1.length < 1e-6 or p2.length < 1e-6:
        return 0.0
    p1.normalize()
    p2.normalize()
    cos_a = max(-1.0, min(1.0, p1.dot(p2)))
    sin_a = p1.cross(p2).dot(u)
    return float(math.atan2(sin_a, cos_a))


def compute_foot_sole_z(
    mesh_objs: list[bpy.types.Object],
    foot_bone_names: set[str],
    min_weight: float = 0.01,
) -> float:
    """Compute minimum posed world Z across vertices weighted to the specified foot bones."""
    depsgraph = bpy.context.evaluated_depsgraph_get()
    min_z = 1e9
    found = False
    for m_obj in mesh_objs:
        vg_indices = {
            vg.index for vg in m_obj.vertex_groups if vg.name in foot_bone_names
        }
        if not vg_indices:
            continue
        eval_obj = m_obj.evaluated_get(depsgraph)
        mesh_eval = eval_obj.to_mesh()
        try:
            mat = eval_obj.matrix_world
            orig_verts = m_obj.data.vertices
            for v in orig_verts:
                if any(g.group in vg_indices and g.weight >= min_weight for g in v.groups):
                    w_co = mat @ mesh_eval.vertices[v.index].co
                    if w_co.z < min_z:
                        min_z = w_co.z
                        found = True
        finally:
            eval_obj.to_mesh_clear()
    if not found:
        raise RuntimeError(f"No vertices found with weight >= {min_weight} on {sorted(foot_bone_names)}.")
    return float(min_z)


def set_bone_inherit_scale(arm_obj: bpy.types.Object, bone_name: str, mode: str) -> None:
    """Set inherit_scale mode on an armature bone if present."""
    b = arm_obj.data.bones.get(bone_name)
    if b is not None:
        b.inherit_scale = mode


def scale_pbone_local(arm_obj: bpy.types.Object, bone_name: str, sx: float, sy: float, sz: float) -> None:
    """Assign local scale to a pose bone and update the view layer."""
    pb = arm_obj.pose.bones[bone_name]
    pb.scale = Vector((sx, sy, sz))
    bpy.context.view_layer.update()


def find_closest_local_axis_index(arm_obj: bpy.types.Object, bone_name: str, world_dir: Vector) -> int:
    """Return local axis index (0=X, 1=Y, 2=Z) of pose bone most collinear with world_dir."""
    pb = arm_obj.pose.bones[bone_name]
    rot_w = (arm_obj.matrix_world @ pb.matrix).to_3x3().normalized()
    dots = [abs(rot_w.col[i].normalized().dot(world_dir.normalized())) for i in range(3)]
    return max(range(3), key=lambda i: dots[i])


def bake_aligned_rig_to_rest_pose(
    arm_obj: bpy.types.Object,
    mesh_objs: list[bpy.types.Object],
) -> dict:
    """Bake posed mesh deformation (including Shape Keys) and pose bones into clean world-space Rest Pose."""
    if bpy.context.mode != "OBJECT":
        bpy.ops.object.mode_set(mode="OBJECT")

    bpy.context.view_layer.update()

    # 1. Capture posed world-space bone heads, tails, and z-axes before resetting transforms
    bone_world_geom: dict[str, tuple[Vector, Vector, Vector]] = {}
    for pb in arm_obj.pose.bones:
        h_w = (arm_obj.matrix_world @ pb.head).copy()
        t_w = (arm_obj.matrix_world @ pb.tail).copy()
        z_w = ((arm_obj.matrix_world @ pb.matrix).to_3x3().normalized().col[2]).copy()
        bone_world_geom[pb.name] = (h_w, t_w, z_w)

    # 2. Evaluate posed world vertex positions (Basis + relative Shape Keys if present)
    baked_meshes: list[dict] = []
    for m_obj in mesh_objs:
        mesh = m_obj.data
        n_verts = len(mesh.vertices)
        sk = mesh.shape_keys

        def _eval_world_coords() -> list[Vector]:
            bpy.context.view_layer.update()
            depsgraph = bpy.context.evaluated_depsgraph_get()
            eval_obj = m_obj.evaluated_get(depsgraph)
            eval_mesh = eval_obj.to_mesh()
            try:
                mat = eval_obj.matrix_world.copy()
                if len(eval_mesh.vertices) != n_verts:
                    raise RuntimeError(
                        f"Evaluated vertex count mismatch on '{m_obj.name}': "
                        f"{len(eval_mesh.vertices)} vs {n_verts}."
                    )
                return [mat @ eval_mesh.vertices[i].co for i in range(n_verts)]
            finally:
                eval_obj.to_mesh_clear()

        if sk is not None and len(sk.key_blocks) > 0:
            key_blocks = list(sk.key_blocks)
            saved_states = [(kb.value, kb.mute) for kb in key_blocks]
            raw_basis = [key_blocks[0].data[i].co.copy() for i in range(n_verts)]
            for idx, kb in enumerate(key_blocks):
                kb.mute = False
                if idx > 0:
                    kb.value = 0.0
            basis_world = _eval_world_coords()

            key_world_coords: dict[str, list[Vector]] = {}
            re_eval_keys = 0
            for kb in key_blocks[1:]:
                if any((kb.data[i].co - raw_basis[i]).length_squared > 1e-12 for i in range(n_verts)):
                    kb.value = 1.0
                    key_world_coords[kb.name] = _eval_world_coords()
                    kb.value = 0.0
                    re_eval_keys += 1
                else:
                    key_world_coords[kb.name] = basis_world

            for kb, (val, mute) in zip(key_blocks, saved_states):
                kb.value = val
                kb.mute = mute

            for i in range(n_verts):
                co = basis_world[i]
                mesh.vertices[i].co = co
                key_blocks[0].data[i].co = co
            for kb in key_blocks[1:]:
                coords = key_world_coords[kb.name]
                for i in range(n_verts):
                    kb.data[i].co = coords[i]

            baked_meshes.append({
                "mesh": m_obj.name,
                "vertices": n_verts,
                "shape_keys": len(key_blocks),
                "re_evaluated_keys": re_eval_keys,
            })
        else:
            basis_world = _eval_world_coords()
            for i in range(n_verts):
                mesh.vertices[i].co = basis_world[i]
            baked_meshes.append({
                "mesh": m_obj.name,
                "vertices": n_verts,
                "shape_keys": 0,
                "re_evaluated_keys": 0,
            })

        mesh.update()

    # 3. Reset Armature and Mesh object transforms to world identity
    arm_obj.location = Vector((0.0, 0.0, 0.0))
    arm_obj.rotation_mode = "QUATERNION"
    arm_obj.rotation_quaternion = Quaternion((1.0, 0.0, 0.0, 0.0))
    arm_obj.scale = Vector((1.0, 1.0, 1.0))

    for m_obj in mesh_objs:
        m_obj.parent = arm_obj
        m_obj.matrix_parent_inverse.identity()
        m_obj.location = Vector((0.0, 0.0, 0.0))
        m_obj.rotation_mode = "QUATERNION"
        m_obj.rotation_quaternion = Quaternion((1.0, 0.0, 0.0, 0.0))
        m_obj.scale = Vector((1.0, 1.0, 1.0))

    # 4. Write posed world heads/tails/rolls into EditBones and reset PoseBones
    bpy.ops.object.select_all(action="DESELECT")
    arm_obj.select_set(True)
    bpy.context.view_layer.objects.active = arm_obj
    bpy.ops.object.mode_set(mode="EDIT")

    for eb in arm_obj.data.edit_bones:
        eb.use_connect = False
        h_w, t_w, z_w = bone_world_geom[eb.name]
        eb.head = h_w
        if (t_w - h_w).length < 1e-4:
            t_w = h_w + Vector((0.0, 0.0, 0.05))
        eb.tail = t_w
        if z_w.length > 1e-5:
            eb.align_roll(z_w)

    bpy.ops.object.mode_set(mode="OBJECT")

    for b in arm_obj.data.bones:
        b.inherit_scale = "FULL"
    for pb in arm_obj.pose.bones:
        pb.rotation_mode = "QUATERNION"
        pb.location = Vector((0.0, 0.0, 0.0))
        pb.rotation_quaternion = Quaternion((1.0, 0.0, 0.0, 0.0))
        pb.scale = Vector((1.0, 1.0, 1.0))

    bpy.context.view_layer.update()
    return {
        "armature": arm_obj.name,
        "baked_bones": len(bone_world_geom),
        "baked_meshes": baked_meshes,
    }


def get_bridge_args() -> dict:
    """Return bridge ARGS dict when executed via GOH Live Bridge, else empty dict."""
    args = globals().get("ARGS")
    if isinstance(args, dict):
        return args
    try:
        caller_args = sys._getframe(1).f_globals.get("ARGS")
        if isinstance(caller_args, dict):
            return caller_args
    except Exception:
        pass
    return {}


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
