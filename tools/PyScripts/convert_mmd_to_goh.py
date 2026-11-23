"""Convert an English-named humanoid MMD armature into the standardized 70-bone GOH skeleton."""

import os
import sys
import bpy
from mathutils import Vector

_DIR = (
    os.path.dirname(os.path.abspath(__file__))
    if "__file__" in globals()
    else os.path.join(globals().get("WORKSPACE") or r"d:\Develop\GOH_NEW_SKE", "tools", "PyScripts")
)
if _DIR not in sys.path:
    sys.path.insert(0, _DIR)

from _rig_utils import (  # noqa: E402
    clear_mmd_constraints_and_physics_objs,
    get_bridge_args,
    resolve_armature_and_meshes,
)


def convert_armature_mmd_to_goh(
    arm_obj: bpy.types.Object,
    mesh_objs: list[bpy.types.Object],
    clean_mmd_physics_objs: bool = True,
) -> dict:
    """Convert an MMD English-named humanoid armature and its skinned meshes into the 70-bone GOH skeleton."""
    arm = arm_obj.data

    # 1. Pure bone-level proportional mapping table (ratios per source bone sum to 1.0)
    bone_ratio_map: dict[str, dict[str, float]] = {
        "LowerBody": {"Pelvis": 1.0},
        "UpperBody": {"M_Spine_1": 1.0},
        "UpperBody1": {"M_Spine_1": 0.5, "M_Spine_2": 0.5},
        "UpperBody3": {"M_Spine_1": 0.5, "M_Spine_2": 0.5},
        "UpperBody2": {"M_Spine_2": 1.0},
        "Neck": {"M_Neck": 1.0},
        "Head": {"M_Head": 1.0},
    }

    for side in ("L", "R"):
        has_arm_twist = any(
            f"{prefix}_{side}" in arm.bones
            for prefix in ("ArmTwist", "ArmTwist1", "ArmTwist2", "ArmTwist3")
        )
        has_d_leg = f"LegD_{side}" in arm.bones

        bone_ratio_map.update({
            f"Breast_{side}": {f"{side}_Breast_P": 1.0},
            f"Breast1_{side}": {f"{side}_Breast_P": 1.0},
            f"Breast2_{side}": {f"{side}_Breast_P": 1.0},
            f"BreastUpper2_{side}": {f"{side}_Breast_P": 1.0},
            f"Shoulder_{side}": {f"{side}_Clavicle": 1.0},
            f"Arm_{side}": (
                {f"{side}_Shoulder_PreRot": 1.0}
                if has_arm_twist
                else {f"{side}_Shoulder": 1.0}
            ),
            f"ArmTwist1_{side}": {f"{side}_Shoulder_PreRot": 0.75, f"{side}_Shoulder": 0.25},
            f"ArmTwist2_{side}": {f"{side}_Shoulder_PreRot": 0.50, f"{side}_Shoulder": 0.50},
            f"ArmTwist3_{side}": {f"{side}_Shoulder_PreRot": 0.25, f"{side}_Shoulder": 0.75},
            f"ArmTwist_{side}": {f"{side}_Shoulder": 1.0},
            f"Elbow_{side}": {f"{side}_Elbow": 1.0},
            f"HandTwist1_{side}": {f"{side}_Elbow": 0.75, f"{side}_Wrist_Rot": 0.25},
            f"HandTwist2_{side}": {f"{side}_Elbow": 0.50, f"{side}_Wrist_Rot": 0.50},
            f"HandTwist3_{side}": {f"{side}_Elbow": 0.25, f"{side}_Wrist_Rot": 0.75},
            f"HandTwist_{side}": {f"{side}_Wrist_Rot": 1.0},
            f"Wrist_{side}": {f"{side}_Wrist": 1.0},
            f"Thumb0_{side}": {f"{side}_Finger_1a": 1.0},
            f"Thumb1_{side}": {f"{side}_Finger_1b": 1.0},
            f"Thumb2_{side}": {f"{side}_Finger_1c": 1.0},
            f"IndexFinger1_{side}": {f"{side}_Finger_2a": 1.0},
            f"IndexFinger2_{side}": {f"{side}_Finger_2b": 1.0},
            f"IndexFinger3_{side}": {f"{side}_Finger_2c": 1.0},
            f"MiddleFinger1_{side}": {f"{side}_Finger_3a": 1.0},
            f"MiddleFinger2_{side}": {f"{side}_Finger_3b": 1.0},
            f"MiddleFinger3_{side}": {f"{side}_Finger_3c": 1.0},
            f"RingFinger1_{side}": {f"{side}_Finger_4a": 1.0},
            f"RingFinger2_{side}": {f"{side}_Finger_4b": 1.0},
            f"RingFinger3_{side}": {f"{side}_Finger_4c": 1.0},
            f"LittleFinger1_{side}": {f"{side}_Finger_5a": 1.0},
            f"LittleFinger2_{side}": {f"{side}_Finger_5b": 1.0},
            f"LittleFinger3_{side}": {f"{side}_Finger_5c": 1.0},
        })

        leg_key = f"LegD_{side}" if has_d_leg else f"Leg_{side}"
        knee_key = f"KneeD_{side}" if has_d_leg else f"Knee_{side}"
        ank_key = f"AnkleD_{side}" if has_d_leg else f"Ankle_{side}"
        toe_key = f"LegTipEX_{side}" if f"LegTipEX_{side}" in arm.bones else f"ToeTip_{side}"

        bone_ratio_map.update({
            leg_key: {f"{side}_Thigh": 1.0},
            f"Leg2_{side}": {f"{side}_Thigh": 1.0},
            knee_key: {f"{side}_Knee": 1.0},
            ank_key: {f"{side}_Foot": 1.0},
            toe_key: {f"{side}_Toe": 1.0},
        })

    for src, dist in bone_ratio_map.items():
        if abs(sum(dist.values()) - 1.0) > 1e-8:
            raise ValueError(f"Mapping ratios for {src} must sum to 1.0, got {dist}")

    # 2. Compute rollup map for any bone outside bone_ratio_map
    rollup_map: dict[str, str | None] = {}
    auto_removed_bones: list[dict] = []
    for b in arm.bones:
        if b.name in bone_ratio_map:
            rollup_map[b.name] = b.name
        else:
            cur = b.parent
            nearest = None
            while cur is not None:
                if cur.name in bone_ratio_map:
                    nearest = cur.name
                    break
                cur = cur.parent
            rollup_map[b.name] = nearest
            auto_removed_bones.append({"bone": b.name, "merge_to": nearest})

    # 3. Extract landmarks and finger rolls from source bones
    if bpy.context.mode != "OBJECT":
        bpy.ops.object.mode_set(mode="OBJECT")

    bpy.ops.object.select_all(action="DESELECT")
    arm_obj.select_set(True)
    bpy.context.view_layer.objects.active = arm_obj
    bpy.ops.object.mode_set(mode="EDIT")

    src_eb_geom: dict[str, tuple[Vector, Vector, float]] = {
        eb.name: (eb.head.copy(), eb.tail.copy(), float(eb.roll))
        for eb in arm.edit_bones
    }

    def bh(name: str) -> Vector:
        return src_eb_geom[name][0].copy()

    def bt(name: str) -> Vector:
        return src_eb_geom[name][1].copy()

    def get_forward_dir() -> Vector:
        for side in ("L", "R"):
            ank = f"AnkleD_{side}" if f"AnkleD_{side}" in src_eb_geom else f"Ankle_{side}"
            toe = f"LegTipEX_{side}" if f"LegTipEX_{side}" in src_eb_geom else f"ToeTip_{side}"
            if ank in src_eb_geom and toe in src_eb_geom:
                d = bh(toe) - bh(ank)
                d.z = 0.0
                if d.length > 1e-4:
                    return d.normalized()
        return Vector((0.0, -1.0, 0.0))

    fwd = get_forward_dir()
    if abs(fwd.x) < 1e-2 and fwd.y < -0.99:
        fwd = Vector((0.0, -1.0, 0.0))
    up = Vector((0.0, 0.0, 1.0))

    lb_head = bh("LowerBody")
    ub_head = bh("UpperBody")
    ub2_head = bh("UpperBody2")
    neck_head = bh("Neck")
    head_head = bh("Head")
    head_tail = bt("Head")

    l_leg_n = "LegD_L" if "LegD_L" in src_eb_geom else "Leg_L"
    r_leg_n = "LegD_R" if "LegD_R" in src_eb_geom else "Leg_R"
    l_hip = bh(l_leg_n)
    r_hip = bh(r_leg_n)
    pelvis_head = Vector(((l_hip.x + r_hip.x) * 0.5, (l_hip.y + r_hip.y) * 0.5, lb_head.z))

    specs: list[tuple[str, str | None, Vector, Vector, str, object]] = [
        ("Root", None, Vector((0.0, 0.0, 0.0)), Vector((0.0, 0.0, 0.2)), "align", fwd),
        ("Pelvis", "Root", pelvis_head, ub_head + Vector((0.0, 0.0, 0.05)), "align", fwd),
        ("M_Spine_1", "Pelvis", ub_head, ub2_head, "align", fwd),
        ("M_Spine_2", "M_Spine_1", ub2_head, neck_head, "align", fwd),
        ("M_Neck", "M_Spine_2", neck_head, head_head, "align", fwd),
        ("M_Head", "M_Neck", head_head, head_tail, "align", fwd),
    ]

    for side in ("L", "R"):
        leg_n = f"LegD_{side}" if f"LegD_{side}" in src_eb_geom else f"Leg_{side}"
        knee_n = f"KneeD_{side}" if f"KneeD_{side}" in src_eb_geom else f"Knee_{side}"
        ank_n = f"AnkleD_{side}" if f"AnkleD_{side}" in src_eb_geom else f"Ankle_{side}"
        toe_n = f"LegTipEX_{side}" if f"LegTipEX_{side}" in src_eb_geom else f"ToeTip_{side}"

        hip_p = bh(leg_n)
        knee_p = bh(knee_n)
        ank_p = bh(ank_n)
        if toe_n in src_eb_geom:
            toe_p = bh(toe_n)
            toe_t = bt(toe_n)
        else:
            toe_p = ank_p + fwd * 0.10 - Vector((0.0, 0.0, ank_p.z * 0.5))
            toe_t = toe_p + fwd * 0.08

        sh_p = bh(f"Shoulder_{side}")
        arm_p = bh(f"Arm_{side}")
        elb_p = bh(f"Elbow_{side}")
        wri_p = bh(f"Wrist_{side}")
        wri_t = bt(f"Wrist_{side}")

        th_dir = (knee_p - hip_p).normalized()
        kn_dir = (ank_p - knee_p).normalized()
        arm_dir = (elb_p - arm_p).normalized()
        fore_dir = (wri_p - elb_p).normalized()

        butt_h = hip_p - fwd * (abs(hip_p.x) * 0.55) - Vector((0.0, 0.0, 0.03))
        butt_t = butt_h - fwd * 0.09

        if f"Breast1_{side}" in src_eb_geom:
            br_h = bh(f"Breast1_{side}")
            br_t = bt(f"Breast2_{side}") if f"Breast2_{side}" in src_eb_geom else bt(f"Breast1_{side}")
        elif f"Breast_{side}" in src_eb_geom:
            br_h = bh(f"Breast_{side}")
            br_t = bt(f"Breast_{side}")
        elif f"BreastUpper2_{side}" in src_eb_geom:
            br_h = bh(f"BreastUpper2_{side}")
            # BreastUpper2_* often uses a dummy +Z tail; orient Breast_P forward along fwd (-Y)
            raw_dir = bt(f"BreastUpper2_{side}") - br_h
            if raw_dir.length > 1e-4 and abs(raw_dir.normalized().dot(fwd)) > 0.35:
                br_t = bt(f"BreastUpper2_{side}")
            else:
                br_t = br_h + fwd * 0.08
        else:
            chest_mid = ub2_head.lerp(neck_head, 0.45)
            side_sign = 1.0 if side == "L" else -1.0
            br_h = chest_mid + Vector((side_sign * 0.05, 0.0, 0.0)) + fwd * 0.05
            br_t = br_h + fwd * 0.08

        specs.extend([
            (f"{side}_Thigh_Helper", "Pelvis", hip_p, hip_p + th_dir * 0.08, "align", fwd),
            (f"{side}_Butt_P", f"{side}_Thigh_Helper", butt_h, butt_t, "align", up),
            (f"{side}_Thigh_PreRot", "Pelvis", hip_p, hip_p + th_dir * 0.12, "align", fwd),
            (f"{side}_Thigh", f"{side}_Thigh_PreRot", hip_p, knee_p, "align", fwd),
            (f"{side}_Knee_Helper", f"{side}_Thigh", knee_p, knee_p + kn_dir * 0.08, "align", fwd),
            (f"{side}_Knee", f"{side}_Thigh", knee_p, ank_p, "align", fwd),
            (f"{side}_Foot", f"{side}_Knee", ank_p, toe_p, "align", up),
            (f"{side}_Toe", f"{side}_Foot", toe_p, toe_t, "align", up),
            (f"{side}_Breast_P", "M_Spine_2", br_h, br_t, "align", up),
            (f"{side}_Clavicle", "M_Spine_2", sh_p, arm_p, "align", up),
            (f"{side}_Shoulder_Helper", f"{side}_Clavicle", arm_p, arm_p + arm_dir * 0.07, "align", up),
            (f"{side}_Shoulder_PreRot", f"{side}_Clavicle", arm_p, arm_p + arm_dir * 0.10, "align", up),
            (f"{side}_Shoulder", f"{side}_Shoulder_PreRot", arm_p, elb_p, "align", up),
            (f"{side}_Elbow_Helper", f"{side}_Shoulder", elb_p, elb_p + fore_dir * 0.07, "align", up),
            (f"{side}_Elbow", f"{side}_Shoulder", elb_p, wri_p, "align", up),
            (f"{side}_Wrist_Rot", f"{side}_Elbow", wri_p, wri_p + fore_dir * 0.08, "align", up),
            (f"{side}_Wrist", f"{side}_Wrist_Rot", wri_p, wri_t, "align", up),
        ])

        finger_map = [
            (1, ("Thumb0", "Thumb1", "Thumb2")),
            (2, ("IndexFinger1", "IndexFinger2", "IndexFinger3")),
            (3, ("MiddleFinger1", "MiddleFinger2", "MiddleFinger3")),
            (4, ("RingFinger1", "RingFinger2", "RingFinger3")),
            (5, ("LittleFinger1", "LittleFinger2", "LittleFinger3")),
        ]
        for fnum, (fa, fb, fc) in finger_map:
            parent_name = f"{side}_Wrist"
            prev_head = wri_p
            for seg_char, src_prefix in zip(("a", "b", "c"), (fa, fb, fc)):
                src_n = f"{src_prefix}_{side}"
                tgt_n = f"{side}_Finger_{fnum}{seg_char}"
                if src_n in src_eb_geom:
                    fh, ft, froll = src_eb_geom[src_n]
                    if fnum == 1:
                        l_thumb_n = f"{src_prefix}_L"
                        if side == "R" and l_thumb_n in src_eb_geom:
                            specs.append((tgt_n, parent_name, fh, ft, "mirror_l_thumb", f"L_Finger_1{seg_char}"))
                        else:
                            specs.append((tgt_n, parent_name, fh, ft, "exact", froll))
                    else:
                        specs.append((tgt_n, parent_name, fh, ft, "align", up))
                    prev_head = ft
                else:
                    fh = prev_head
                    ft = fh + (wri_t - wri_p).normalized() * 0.025
                    specs.append((tgt_n, parent_name, fh, ft, "align", up))
                    prev_head = ft
                parent_name = tgt_n

    # 4. Replace EditBones with the 70 target bones
    old_bone_set = {eb.name for eb in arm.edit_bones}
    for eb in list(arm.edit_bones):
        arm.edit_bones.remove(eb)

    created_ebs: dict[str, bpy.types.EditBone] = {}
    for bname, parent_name, head, tail, roll_mode, roll_arg in specs:
        eb = arm.edit_bones.new(bname)
        eb.head = head
        if (tail - head).length < 1e-4:
            tail = head + Vector((0.0, 0.0, 0.05))
        eb.tail = tail
        eb.use_deform = True
        eb.use_connect = False
        if roll_mode == "align":
            eb.align_roll(roll_arg)
        elif roll_mode == "mirror_l_thumb":
            l_z = created_ebs[roll_arg].z_axis.copy()
            eb.align_roll(Vector((-l_z.x, l_z.y, l_z.z)))
        else:
            eb.roll = float(roll_arg)
        created_ebs[bname] = eb

    for bname, parent_name, *_ in specs:
        if parent_name is not None:
            created_ebs[bname].parent = created_ebs[parent_name]

    bpy.ops.object.mode_set(mode="OBJECT")

    for pb in arm_obj.pose.bones:
        pb.rotation_mode = "QUATERNION"

    cleanup_res = clear_mmd_constraints_and_physics_objs(
        arm_obj, remove_physics_objs=clean_mmd_physics_objs
    )

    # 5. Remap vertex weights (preserving non-bone VGs like mmd_edge_scale)
    mesh_reports = []
    for m_obj in mesh_objs:
        mesh = m_obj.data
        vg_idx_to_name = {vg.index: vg.name for vg in m_obj.vertex_groups}

        pre_sums = [0.0] * len(mesh.vertices)
        new_vert_weights: list[dict[str, float]] = [{} for _ in range(len(mesh.vertices))]
        used_target_bones: set[str] = set()

        for v in mesh.vertices:
            dst_w: dict[str, float] = {}
            s_bone = 0.0
            for g in v.groups:
                if g.weight <= 1e-8:
                    continue
                gname = vg_idx_to_name.get(g.group)
                if not gname or gname not in old_bone_set:
                    continue
                s_bone += g.weight
                src = rollup_map.get(gname)
                if not src:
                    continue
                for dst_bone, ratio in bone_ratio_map[src].items():
                    w_add = g.weight * ratio
                    if w_add > 1e-8:
                        dst_w[dst_bone] = dst_w.get(dst_bone, 0.0) + w_add
                        used_target_bones.add(dst_bone)
            pre_sums[v.index] = s_bone
            new_vert_weights[v.index] = dst_w

        for vg in list(m_obj.vertex_groups):
            if vg.name in old_bone_set:
                m_obj.vertex_groups.remove(vg)

        target_vgs: dict[str, bpy.types.VertexGroup] = {}
        for bname, *_ in specs:
            if bname in used_target_bones:
                target_vgs[bname] = m_obj.vertex_groups.new(name=bname)

        for v_idx, dst_w in enumerate(new_vert_weights):
            for bname, w in dst_w.items():
                target_vgs[bname].add([v_idx], w, "REPLACE")

        target_bone_set = {bname for bname, *_ in specs}
        vg_idx_to_name_new = {vg.index: vg.name for vg in m_obj.vertex_groups}
        max_delta = 0.0
        for v in mesh.vertices:
            post_s = 0.0
            for g in v.groups:
                gn = vg_idx_to_name_new.get(g.group)
                if gn in target_bone_set:
                    post_s += g.weight
            max_delta = max(max_delta, abs(post_s - pre_sums[v.index]))

        mesh_reports.append({
            "mesh": m_obj.name,
            "vertices": len(mesh.vertices),
            "weighted_target_bones": len(target_vgs),
            "preserved_non_bone_vgs": [
                vg.name for vg in m_obj.vertex_groups if vg.name not in target_bone_set
            ],
            "max_bone_weight_sum_delta": max_delta,
        })

    return {
        "armature": arm_obj.name,
        "target_bones_count": len(arm.bones),
        "auto_removed_count": len(auto_removed_bones),
        "auto_removed": auto_removed_bones,
        **cleanup_res,
        "meshes": mesh_reports,
    }


if __name__ in ("__main__", "__goh_bridge__"):
    args = get_bridge_args()
    arm_obj, mesh_objs = resolve_armature_and_meshes(
        args.get("armature_name"), args.get("mesh_names")
    )
    RESULT = convert_armature_mmd_to_goh(
        arm_obj,
        mesh_objs,
        clean_mmd_physics_objs=bool(args.get("clean_mmd_physics_objs", True)),
    )
