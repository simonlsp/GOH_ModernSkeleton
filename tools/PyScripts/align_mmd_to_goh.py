"""Pre-trim, clear constraints, and align an English-named MMD armature to GOH_Ref_Skeleton_V2."""

import math
import os
import sys
import bpy
from mathutils import Quaternion, Vector

_DIR = (
    os.path.dirname(os.path.abspath(__file__))
    if "__file__" in globals()
    else os.path.join(globals().get("WORKSPACE") or r"d:\Develop\GOH_ModernSkeleton", "tools", "PyScripts")
)
if _DIR not in sys.path:
    sys.path.insert(0, _DIR)

from TrimSkeleton import trim_skeleton  # noqa: E402
from _rig_utils import (  # noqa: E402
    DEFAULT_GOH_REF_BLEND,
    clear_mmd_constraints_and_physics_objs,
    compute_foot_sole_z,
    ensure_goh_reference,
    find_closest_local_axis_index,
    get_bridge_args,
    resolve_armature_and_meshes,
    rotate_pbone_world,
    scale_pbone_local,
    set_bone_inherit_scale,
    signed_angle_around_axis,
    translate_pbone_world,
    world_head,
    world_tail,
)

DEFAULT_REF_BLEND = DEFAULT_GOH_REF_BLEND


def _snapshot_bone_topology(arm_obj: bpy.types.Object) -> tuple[set[str], dict[str, str | None]]:
    """Snapshot bone existence set and parent lookup map from raw armature data."""
    bones = arm_obj.data.bones
    existing = {b.name for b in bones}
    parent_map = {b.name: (b.parent.name if b.parent else None) for b in bones}
    return existing, parent_map


def _has_bone_chain(
    existing: set[str],
    parent_map: dict[str, str | None],
    chain: list[str],
) -> bool:
    """Return True iff every bone in chain exists and chain[i+1].parent == chain[i]."""
    if not all(n in existing for n in chain):
        return False
    return all(parent_map.get(chain[i + 1]) == chain[i] for i in range(len(chain) - 1))


def classify_mmd_spine_and_breast(arm_obj: bpy.types.Object) -> dict:
    """Classify MMD spine & breast structure via an explicit decision tree.

    Returns:
        dict with keys: ``case``, ``spine_bones`` (ordered bottom-to-top list),
        ``breast_bones`` (``[L, R]``).
    Raises:
        NotImplementedError: When the armature does not match any implemented case.
    """
    existing, parent_map = _snapshot_bone_topology(arm_obj)

    # ------------------------------------------------------------------
    # Case 1: UpperBody -> UpperBody3 -> UpperBody2, UpperBody1 absent,
    #         BreastUpper2_L/R present, Breast_L/R absent.
    # ------------------------------------------------------------------
    is_case_1 = (
        _has_bone_chain(existing, parent_map, ["UpperBody", "UpperBody3", "UpperBody2"])
        and "UpperBody1" not in existing
        and "BreastUpper2_L" in existing
        and "BreastUpper2_R" in existing
        and "Breast_L" not in existing
        and "Breast_R" not in existing
    )
    if is_case_1:
        return {
            "case": "case_1_upperbody3_breast_upper2",
            "spine_bones": ["UpperBody", "UpperBody3", "UpperBody2"],
            "breast_bones": ["BreastUpper2_L", "BreastUpper2_R"],
        }

    # Add future spine/breast topology cases here as explicit elif branches.

    raise NotImplementedError(
        "当前MMD骨骼结构不在设计好的分类中（脊椎与胸部骨骼分类未匹配："
        f"UpperBody={ 'UpperBody' in existing }, "
        f"UpperBody1={ 'UpperBody1' in existing }, "
        f"UpperBody3={ 'UpperBody3' in existing }, "
        f"UpperBody2={ 'UpperBody2' in existing }, "
        f"Breast_L/R={ 'Breast_L' in existing }/{ 'Breast_R' in existing }, "
        f"BreastUpper2_L/R={ 'BreastUpper2_L' in existing }/{ 'BreastUpper2_R' in existing }）"
    )


def classify_mmd_twist_chains(arm_obj: bpy.types.Object) -> dict:
    """Classify MMD arm/forearm Twist bone chains via an explicit decision tree.

    Returns:
        dict with ``case`` and ``sides`` mapping ``"L"``/``"R"`` to serial and
        weighted branch twist bone specifications.
    Raises:
        NotImplementedError: When the armature does not match any implemented case.
    """
    existing, parent_map = _snapshot_bone_topology(arm_obj)

    # ------------------------------------------------------------------
    # Case 1: Both sides have serial Arm -> ArmTwist -> Elbow -> HandTwist -> Wrist
    #         and branch children ArmTwist1/2/3 (under Arm) + HandTwist1/2/3 (under Elbow).
    # ------------------------------------------------------------------
    is_case_1 = True
    for side in ("L", "R"):
        upper_serial_ok = _has_bone_chain(existing, parent_map, [f"Arm_{side}", f"ArmTwist_{side}", f"Elbow_{side}"])
        upper_branch_ok = all(
            f"ArmTwist{k}_{side}" in existing
            and parent_map.get(f"ArmTwist{k}_{side}") == f"Arm_{side}"
            for k in (1, 2, 3)
        )
        fore_serial_ok = _has_bone_chain(existing, parent_map, [f"Elbow_{side}", f"HandTwist_{side}", f"Wrist_{side}"])
        fore_branch_ok = all(
            f"HandTwist{k}_{side}" in existing
            and parent_map.get(f"HandTwist{k}_{side}") == f"Elbow_{side}"
            for k in (1, 2, 3)
        )
        if not (upper_serial_ok and upper_branch_ok and fore_serial_ok and fore_branch_ok):
            is_case_1 = False
            break

    if is_case_1:
        sides = {}
        for side in ("L", "R"):
            sides[side] = {
                "upper_serial_twist": f"ArmTwist_{side}",
                "upper_branch_twists": [
                    (f"ArmTwist1_{side}", 0.25),
                    (f"ArmTwist2_{side}", 0.50),
                    (f"ArmTwist3_{side}", 0.75),
                ],
                "fore_serial_twist": f"HandTwist_{side}",
                "fore_branch_twists": [
                    (f"HandTwist1_{side}", 0.25),
                    (f"HandTwist2_{side}", 0.50),
                    (f"HandTwist3_{side}", 0.75),
                ],
            }
        return {
            "case": "case_1_serial_twist_with_3_branch_children",
            "sides": sides,
        }

    # Add future twist topology cases here as explicit elif branches.

    raise NotImplementedError(
        "当前MMD骨骼结构不在设计好的分类中（Twist骨骼链分类未匹配）"
    )


def _ancestors_of(parent_map: dict[str, str | None], bone_name: str) -> list[str]:
    chain: list[str] = []
    cur: str | None = bone_name
    while cur is not None:
        chain.append(cur)
        cur = parent_map.get(cur)
    return chain


def inspect_mmd_root_and_legs(arm_obj: bpy.types.Object) -> dict:
    """Resolve the shared root bone above LowerBody/UpperBody and per-side leg chains."""
    existing, parent_map = _snapshot_bone_topology(arm_obj)

    for req in ("LowerBody", "UpperBody", "Neck", "Head"):
        if req not in existing:
            raise ValueError(f"Required MMD core bone '{req}' not found in '{arm_obj.name}'.")

    lower_anc = _ancestors_of(parent_map, "LowerBody")
    upper_anc_set = set(_ancestors_of(parent_map, "UpperBody"))
    common_ancestors = [b for b in lower_anc if b in upper_anc_set]

    if "ParentNode" in common_ancestors:
        root_bone = "ParentNode"
    elif common_ancestors:
        # Pick the highest common ancestor so intermediate Center/Groove/Waist bones can be trimmed
        root_bone = common_ancestors[-1]
    else:
        raise ValueError(
            f"Could not find a common ancestor for 'LowerBody' and 'UpperBody' in '{arm_obj.name}'."
        )

    legs: dict[str, dict[str, str | None]] = {}
    for side in ("L", "R"):
        if all(f"{p}_{side}" in existing for p in ("LegD", "KneeD", "AnkleD")):
            toe_name = f"LegTipEX_{side}" if f"LegTipEX_{side}" in existing else None
            legs[side] = {
                "thigh": f"LegD_{side}",
                "knee": f"KneeD_{side}",
                "ankle": f"AnkleD_{side}",
                "toe": toe_name,
                "mode": "D_bone",
            }
        elif all(f"{p}_{side}" in existing for p in ("Leg", "Knee", "Ankle")):
            toe_name = f"ToeTip_{side}" if f"ToeTip_{side}" in existing else None
            legs[side] = {
                "thigh": f"Leg_{side}",
                "knee": f"Knee_{side}",
                "ankle": f"Ankle_{side}",
                "toe": toe_name,
                "mode": "standard",
            }
        else:
            raise ValueError(f"Missing required MMD leg chain bones for side '{side}'.")

    return {"root_bone": root_bone, "legs": legs}


def build_mmd_alignment_keep_bones(
    root_bone: str,
    spine_spec: dict,
    twist_spec: dict,
    leg_spec: dict,
) -> list[str]:
    """Build the minimal whitelist of bones needed for alignment and downstream weight mapping."""
    keep: list[str] = [
        root_bone,
        "LowerBody",
        *spine_spec["spine_bones"],
        "Neck",
        "Head",
        *spine_spec["breast_bones"],
    ]
    finger_prefixes = (
        "Thumb0", "Thumb1", "Thumb2",
        "IndexFinger1", "IndexFinger2", "IndexFinger3",
        "MiddleFinger1", "MiddleFinger2", "MiddleFinger3",
        "RingFinger1", "RingFinger2", "RingFinger3",
        "LittleFinger1", "LittleFinger2", "LittleFinger3",
    )
    for side in ("L", "R"):
        leg = leg_spec["legs"][side]
        keep.extend([leg["thigh"], leg["knee"], leg["ankle"]])
        if leg["toe"]:
            keep.append(leg["toe"])

        tw = twist_spec["sides"][side]
        keep.extend([
            f"Shoulder_{side}",
            f"Arm_{side}",
            tw["upper_serial_twist"],
            *[b for b, _ in tw["upper_branch_twists"]],
            f"Elbow_{side}",
            tw["fore_serial_twist"],
            *[b for b, _ in tw["fore_branch_twists"]],
            f"Wrist_{side}",
        ])
        keep.extend(f"{prefix}_{side}" for prefix in finger_prefixes)

    # Preserve order while deduplicating
    return list(dict.fromkeys(keep))


def reset_mmd_pose(arm_obj: bpy.types.Object, disconnect_bones: list[str]) -> None:
    """Reset armature object transform, pose bones, and inherit_scale flags to clean Rest state."""
    if bpy.context.mode != "OBJECT":
        bpy.ops.object.mode_set(mode="OBJECT")

    arm_obj.location = Vector((0.0, 0.0, 0.0))
    arm_obj.rotation_mode = "QUATERNION"
    arm_obj.rotation_quaternion = Quaternion((1.0, 0.0, 0.0, 0.0))
    arm_obj.scale = Vector((1.0, 1.0, 1.0))

    if any(arm_obj.data.bones[n].use_connect for n in disconnect_bones if n in arm_obj.data.bones):
        bpy.ops.object.select_all(action="DESELECT")
        arm_obj.select_set(True)
        bpy.context.view_layer.objects.active = arm_obj
        bpy.ops.object.mode_set(mode="EDIT")
        for n in disconnect_bones:
            eb = arm_obj.data.edit_bones.get(n)
            if eb is not None:
                eb.use_connect = False
        bpy.ops.object.mode_set(mode="OBJECT")

    for b in arm_obj.data.bones:
        b.inherit_scale = "FULL"
    for pb in arm_obj.pose.bones:
        pb.rotation_mode = "QUATERNION"
        pb.location = Vector((0.0, 0.0, 0.0))
        pb.rotation_quaternion = Quaternion((1.0, 0.0, 0.0, 0.0))
        pb.scale = Vector((1.0, 1.0, 1.0))
    bpy.context.view_layer.update()


def apply_mmd_twist_roll(
    arm_obj: bpy.types.Object,
    serial_twist_bone: str,
    branch_twists: list[tuple[str, float]],
    axis: Vector,
    angle: float,
) -> None:
    """Apply world-axis roll to a serial twist bone (carrying child 1.0) and weighted branch twist bones."""
    if abs(angle) <= 1e-4:
        return
    u = axis.normalized()
    rotate_pbone_world(arm_obj, serial_twist_bone, Quaternion(u, angle))
    for bname, ratio in branch_twists:
        if bname in arm_obj.pose.bones and abs(ratio) > 1e-6:
            rotate_pbone_world(arm_obj, bname, Quaternion(u, angle * ratio))


def align_mmd_to_goh(
    arm_obj: bpy.types.Object,
    mesh_objs: list[bpy.types.Object],
    ref_obj: bpy.types.Object,
    max_stage: int = 4,
    pre_trim: bool = True,
    clear_constraints: bool = True,
    clean_physics_objs: bool = True,
) -> dict:
    """Classify, optionally trim/clean, and align an MMD armature to GOH_Ref_Skeleton_V2."""
    # 0. Classify actual raw MMD bone structure before trimming
    spine_spec = classify_mmd_spine_and_breast(arm_obj)
    twist_spec = classify_mmd_twist_chains(arm_obj)
    root_leg_spec = inspect_mmd_root_and_legs(arm_obj)

    root_bone: str = root_leg_spec["root_bone"]
    spine_bones: list[str] = spine_spec["spine_bones"]
    breast_bones: list[str] = spine_spec["breast_bones"]
    legs: dict = root_leg_spec["legs"]

    metrics: dict = {
        "max_stage": max_stage,
        "spine_case": spine_spec["case"],
        "twist_case": twist_spec["case"],
        "root_bone": root_bone,
        "spine_bones": spine_bones,
        "breast_bones": breast_bones,
        "leg_modes": {s: legs[s]["mode"] for s in ("L", "R")},
    }

    if pre_trim:
        keep_bones = build_mmd_alignment_keep_bones(root_bone, spine_spec, twist_spec, root_leg_spec)
        metrics["pre_trim"] = trim_skeleton(keep_bones, arm_obj=arm_obj, mesh_objs=mesh_objs)

    if clear_constraints:
        metrics["cleanup"] = clear_mmd_constraints_and_physics_objs(
            arm_obj, remove_physics_objs=clean_physics_objs
        )

    disconnect_bones = [
        *spine_bones,
        "LowerBody",
        "Arm_L",
        "Arm_R",
        *(
            f"{prefix}_{side}"
            for side in ("L", "R")
            for prefix in ("IndexFinger1", "MiddleFinger1", "RingFinger1", "LittleFinger1")
        ),
    ]
    reset_mmd_pose(arm_obj, disconnect_bones=disconnect_bones)

    ank_l, ank_r = legs["L"]["ankle"], legs["R"]["ankle"]

    # --- Stage 1: Global Orientation -> Root Pitch -> Thigh/Knee Pre-Alignment ---
    if max_stage >= 1:
        mmd_up = (
            (world_head(arm_obj, "Arm_L") + world_head(arm_obj, "Arm_R")) * 0.5
            - (world_head(arm_obj, ank_l) + world_head(arm_obj, ank_r)) * 0.5
        ).normalized()
        goh_up = (
            (world_head(ref_obj, "L_Shoulder") + world_head(ref_obj, "R_Shoulder")) * 0.5
            - (world_head(ref_obj, "L_Foot") + world_head(ref_obj, "R_Foot")) * 0.5
        ).normalized()
        q_up = mmd_up.rotation_difference(goh_up)
        if q_up.angle > 1e-3:
            arm_obj.rotation_quaternion = q_up @ arm_obj.rotation_quaternion
            bpy.context.view_layer.update()

        mmd_lr = (world_head(arm_obj, "Arm_L") - world_head(arm_obj, "Arm_R")).normalized()
        goh_lr = (world_head(ref_obj, "L_Shoulder") - world_head(ref_obj, "R_Shoulder")).normalized()
        yaw_err = signed_angle_around_axis(mmd_lr, goh_lr, goh_up)
        if abs(yaw_err) > 1e-3:
            arm_obj.rotation_quaternion = Quaternion(goh_up, yaw_err) @ arm_obj.rotation_quaternion
            bpy.context.view_layer.update()

        # 1b. Root-bone sagittal pitch alignment (hip_mid -> shoulder_mid around L->R axis only)
        mmd_hip_mid = 0.5 * (
            world_head(arm_obj, legs["L"]["thigh"]) + world_head(arm_obj, legs["R"]["thigh"])
        )
        mmd_sh_mid = 0.5 * (world_head(arm_obj, "Arm_L") + world_head(arm_obj, "Arm_R"))
        goh_hip_mid = 0.5 * (world_head(ref_obj, "L_Thigh") + world_head(ref_obj, "R_Thigh"))
        goh_sh_mid = 0.5 * (world_head(ref_obj, "L_Shoulder") + world_head(ref_obj, "R_Shoulder"))
        u_torso_mmd = (mmd_sh_mid - mmd_hip_mid).normalized()
        u_torso_goh = (goh_sh_mid - goh_hip_mid).normalized()
        pitch_ang = signed_angle_around_axis(u_torso_mmd, u_torso_goh, goh_lr)
        if abs(pitch_ang) > 1e-4:
            rotate_pbone_world(arm_obj, root_bone, Quaternion(goh_lr, pitch_ang))
        metrics["stage1_root_pitch_deg"] = round(math.degrees(pitch_ang), 3)

        # 1c. Thigh & Knee rotation pre-alignment (MMD has no thigh twist ctr compensation)
        leg_roll_deg = {}
        for side in ("L", "R"):
            th_n = legs[side]["thigh"]
            kn_n = legs[side]["knee"]
            ak_n = legs[side]["ankle"]
            to_n = legs[side]["toe"]
            g_th, g_kn, g_ft, g_to = f"{side}_Thigh", f"{side}_Knee", f"{side}_Foot", f"{side}_Toe"

            u_th_src = (world_head(arm_obj, kn_n) - world_head(arm_obj, th_n)).normalized()
            u_th_dst = (world_head(ref_obj, g_kn) - world_head(ref_obj, g_th)).normalized()
            rotate_pbone_world(arm_obj, th_n, u_th_src.rotation_difference(u_th_dst))

            if to_n:
                f_src = world_head(arm_obj, to_n) - world_head(arm_obj, ak_n)
                f_dst = world_head(ref_obj, g_to) - world_head(ref_obj, g_ft)
                roll_ang = signed_angle_around_axis(f_src, f_dst, u_th_dst)
                if abs(roll_ang) > 1e-4:
                    rotate_pbone_world(arm_obj, th_n, Quaternion(u_th_dst, roll_ang))
                leg_roll_deg[side] = round(math.degrees(roll_ang), 2)
            else:
                leg_roll_deg[side] = None

            u_kn_src = (world_head(arm_obj, ak_n) - world_head(arm_obj, kn_n)).normalized()
            u_kn_dst = (world_head(ref_obj, g_ft) - world_head(ref_obj, g_kn)).normalized()
            rotate_pbone_world(arm_obj, kn_n, u_kn_src.rotation_difference(u_kn_dst))

        metrics["stage1_leg_roll_deg"] = leg_roll_deg

    # --- Stage 2: Foot-sole weighted min_z + Overall Scale ---
    if max_stage >= 2:
        foot_bones = {ank_l, ank_r}
        for side in ("L", "R"):
            if legs[side]["toe"]:
                foot_bones.add(legs[side]["toe"])

        sole_z_before = compute_foot_sole_z(mesh_objs, foot_bones, min_weight=0.01)
        arm_obj.location.z -= sole_z_before
        bpy.context.view_layer.update()

        mmd_sh_mid_z = 0.5 * (world_head(arm_obj, "Arm_L").z + world_head(arm_obj, "Arm_R").z)
        goh_sh_mid_z = 0.5 * (world_head(ref_obj, "L_Shoulder").z + world_head(ref_obj, "R_Shoulder").z)
        s_height = goh_sh_mid_z / mmd_sh_mid_z

        mmd_sh_w = (world_head(arm_obj, "Arm_L") - world_head(arm_obj, "Arm_R")).length
        goh_sh_w = (world_head(ref_obj, "L_Shoulder") - world_head(ref_obj, "R_Shoulder")).length
        s_width = goh_sh_w / mmd_sh_w

        arm_obj.scale = Vector((s_height, s_height, s_height))
        bpy.context.view_layer.update()
        sole_z_after = compute_foot_sole_z(mesh_objs, foot_bones, min_weight=0.01)
        arm_obj.location.z -= sole_z_after
        bpy.context.view_layer.update()

        metrics["stage2"] = {
            "sole_z_before": round(sole_z_before, 4),
            "overall_height_scale": round(s_height, 4),
            "shoulder_width_ratio_before_scale": round(s_width, 4),
            "sole_z_after": round(compute_foot_sole_z(mesh_objs, foot_bones, min_weight=0.01), 5),
        }

    # --- Stage 3: Root Hip Anchor -> Spine 6:1:1 Distributed -> Clavicle/Arm Share ---
    if max_stage >= 3:
        # 3a. Translate common root bone so hip midpoint matches GOH hip midpoint
        mmd_hip_mid = 0.5 * (
            world_head(arm_obj, legs["L"]["thigh"]) + world_head(arm_obj, legs["R"]["thigh"])
        )
        goh_hip_mid = 0.5 * (world_head(ref_obj, "L_Thigh") + world_head(ref_obj, "R_Thigh"))
        translate_pbone_world(arm_obj, root_bone, goh_hip_mid - mmd_hip_mid)

        # 3b. Distributed rotation + translation across spine_bones targeting 6:1:1 anchor
        def mmd_weighted_anchor() -> Vector:
            return (
                6.0 * world_head(arm_obj, "Neck")
                + 1.0 * world_head(arm_obj, "Arm_L")
                + 1.0 * world_head(arm_obj, "Arm_R")
            ) / 8.0

        goh_anchor = (
            6.0 * world_head(ref_obj, "M_Neck")
            + 1.0 * world_head(ref_obj, "L_Shoulder")
            + 1.0 * world_head(ref_obj, "R_Shoulder")
        ) / 8.0

        for idx, bname in enumerate(spine_bones):
            rem = len(spine_bones) - idx
            u_src = (mmd_weighted_anchor() - world_head(arm_obj, bname)).normalized()
            u_dst = (goh_anchor - world_head(arm_obj, bname)).normalized()
            q_sw = u_src.rotation_difference(u_dst)
            rotate_pbone_world(arm_obj, bname, Quaternion().slerp(q_sw, 1.0 / rem))

        for idx, bname in enumerate(spine_bones):
            rem = len(spine_bones) - idx
            delta = goh_anchor - mmd_weighted_anchor()
            translate_pbone_world(arm_obj, bname, delta / rem)

        # 3c. Clavicle & Arm distributed alignment (50% / 50%)
        shoulder_errors = {}
        for side in ("L", "R"):
            clav_n = f"Shoulder_{side}"
            arm_n = f"Arm_{side}"
            t_sh = world_head(ref_obj, f"{side}_Shoulder")

            u_cl_src = (world_head(arm_obj, arm_n) - world_head(arm_obj, clav_n)).normalized()
            u_cl_dst = (t_sh - world_head(arm_obj, clav_n)).normalized()
            rotate_pbone_world(arm_obj, clav_n, u_cl_src.rotation_difference(u_cl_dst))

            err = t_sh - world_head(arm_obj, arm_n)
            translate_pbone_world(arm_obj, clav_n, err * 0.5)
            rem_err = t_sh - world_head(arm_obj, arm_n)
            translate_pbone_world(arm_obj, arm_n, rem_err)

            shoulder_errors[side] = round((world_head(arm_obj, arm_n) - t_sh).length, 6)

        metrics["stage3"] = {
            "weighted_anchor_error_m": round((mmd_weighted_anchor() - goh_anchor).length, 6),
            "neck_head_error_m": round((world_head(arm_obj, "Neck") - world_head(ref_obj, "M_Neck")).length, 4),
            "hip_mid_error_m": round((
                0.5 * (world_head(arm_obj, legs["L"]["thigh"]) + world_head(arm_obj, legs["R"]["thigh"]))
                - goh_hip_mid
            ).length, 6),
            "shoulder_head_error_m": shoulder_errors,
        }

    # --- Stage 4: Lower Limbs + Upper Limbs with Twist Chains & 5-Step Hand/Finger Alignment ---
    if max_stage >= 4:
        # 4a. Lower limbs
        leg_errors = {}
        for side in ("L", "R"):
            th_n = legs[side]["thigh"]
            kn_n = legs[side]["knee"]
            ak_n = legs[side]["ankle"]
            to_n = legs[side]["toe"]
            g_th, g_kn, g_ft, g_to = f"{side}_Thigh", f"{side}_Knee", f"{side}_Foot", f"{side}_Toe"

            set_bone_inherit_scale(arm_obj, kn_n, "NONE")
            set_bone_inherit_scale(arm_obj, ak_n, "NONE")
            bpy.context.view_layer.update()

            l_th_src = (world_head(arm_obj, kn_n) - world_head(arm_obj, th_n)).length
            l_th_dst = (world_head(ref_obj, g_kn) - world_head(ref_obj, g_th)).length
            r_th = l_th_dst / l_th_src
            u_th_vec = world_head(arm_obj, kn_n) - world_head(arm_obj, th_n)
            ax_th = find_closest_local_axis_index(arm_obj, th_n, u_th_vec)
            sc_th = [r_th ** (1.0 / 3.0)] * 3
            sc_th[ax_th] = r_th
            scale_pbone_local(arm_obj, th_n, *sc_th)

            l_kn_src = (world_head(arm_obj, ak_n) - world_head(arm_obj, kn_n)).length
            l_kn_dst = (world_head(ref_obj, g_ft) - world_head(ref_obj, g_kn)).length
            r_kn = l_kn_dst / l_kn_src
            u_kn_vec = world_head(arm_obj, ak_n) - world_head(arm_obj, kn_n)
            ax_kn = find_closest_local_axis_index(arm_obj, kn_n, u_kn_vec)
            sc_kn = [r_kn ** 0.25] * 3
            sc_kn[ax_kn] = r_kn
            scale_pbone_local(arm_obj, kn_n, *sc_kn)
            scale_pbone_local(arm_obj, ak_n, 1.0, 1.0, 1.0)

            u_leg_src = (world_head(arm_obj, ak_n) - world_head(arm_obj, th_n)).normalized()
            u_leg_dst = (world_head(ref_obj, g_ft) - world_head(arm_obj, th_n)).normalized()
            rotate_pbone_world(arm_obj, th_n, u_leg_src.rotation_difference(u_leg_dst))

            # If toe bone exists, align ankle -> toe and keep toe horizontally forward;
            # otherwise preserve ankle's native relative rotation to its parent knee bone.
            if to_n:
                u_ft_src = (world_head(arm_obj, to_n) - world_head(arm_obj, ak_n)).normalized()
                u_ft_dst = (world_head(ref_obj, g_to) - world_head(ref_obj, g_ft)).normalized()
                rotate_pbone_world(arm_obj, ak_n, u_ft_src.rotation_difference(u_ft_dst))

                u_toe_src = world_tail(arm_obj, to_n) - world_head(arm_obj, to_n)
                u_toe_h_src = Vector((u_toe_src.x, u_toe_src.y, 0.0)).normalized()
                u_toe_h_dst = Vector((
                    world_tail(ref_obj, g_to).x - world_head(ref_obj, g_to).x,
                    world_tail(ref_obj, g_to).y - world_head(ref_obj, g_to).y,
                    0.0,
                )).normalized()
                yaw_toe = signed_angle_around_axis(u_toe_h_src, u_toe_h_dst, Vector((0.0, 0.0, 1.0)))
                if abs(yaw_toe) > 1e-4:
                    rotate_pbone_world(arm_obj, to_n, Quaternion(Vector((0.0, 0.0, 1.0)), yaw_toe))

            leg_errors[side] = {
                "knee_err_m": round((world_head(arm_obj, kn_n) - world_head(ref_obj, g_kn)).length, 4),
                "ankle_err_m": round((world_head(arm_obj, ak_n) - world_head(ref_obj, g_ft)).length, 4),
            }

        # 4b. Upper limbs & Twist chains & 5-step hand/finger alignment
        arm_errors = {}
        for side in ("L", "R"):
            tw = twist_spec["sides"][side]
            arm_n = f"Arm_{side}"
            elb_n = f"Elbow_{side}"
            wri_n = f"Wrist_{side}"
            g_sh, g_elb, g_wri = f"{side}_Shoulder", f"{side}_Elbow", f"{side}_Wrist"

            # Step 1a: Hand width ratio (IndexFinger1 <-> LittleFinger1)
            w_src = (
                world_head(arm_obj, f"IndexFinger1_{side}")
                - world_head(arm_obj, f"LittleFinger1_{side}")
            ).length
            w_dst = (
                world_head(ref_obj, f"{side}_Finger_2a")
                - world_head(ref_obj, f"{side}_Finger_5a")
            ).length
            s_hand = w_dst / w_src
            s_step = s_hand ** (1.0 / 3.0)

            # Isolate Elbow and Wrist; Twist bones stay inherit_scale='FULL' with scale=(1,1,1)
            set_bone_inherit_scale(arm_obj, elb_n, "NONE")
            set_bone_inherit_scale(arm_obj, wri_n, "NONE")
            bpy.context.view_layer.update()

            s_elb_cross = s_step ** 2
            s_wri_uniform = s_hand
            scale_pbone_local(arm_obj, arm_n, s_step, s_step, s_step)
            scale_pbone_local(arm_obj, elb_n, s_elb_cross, s_elb_cross, s_elb_cross)
            scale_pbone_local(arm_obj, wri_n, s_wri_uniform, s_wri_uniform, s_wri_uniform)

            # Step 1b: Upper arm pointing Swing + elbow bend plane Roll + longitudinal scale
            u_up_src = (world_head(arm_obj, elb_n) - world_head(arm_obj, arm_n)).normalized()
            u_up_dst = (world_head(ref_obj, g_elb) - world_head(ref_obj, g_sh)).normalized()
            rotate_pbone_world(arm_obj, arm_n, u_up_src.rotation_difference(u_up_dst))

            u_lo_dst = (world_head(ref_obj, g_wri) - world_head(ref_obj, g_elb)).normalized()
            hum_roll = 0.0
            u_lo_cur = (world_head(arm_obj, wri_n) - world_head(arm_obj, elb_n)).normalized()
            n_src = u_up_dst.cross(u_lo_cur)
            n_dst = u_up_dst.cross(u_lo_dst)
            if n_src.length > 0.05 and n_dst.length > 0.002:
                bend_roll = signed_angle_around_axis(n_src, n_dst, u_up_dst)
                rotate_pbone_world(arm_obj, arm_n, Quaternion(u_up_dst, bend_roll))
                hum_roll += bend_roll

            l_up_src = (world_head(arm_obj, elb_n) - world_head(arm_obj, arm_n)).length
            l_up_dst = (world_head(ref_obj, g_elb) - world_head(ref_obj, g_sh)).length
            r_up = l_up_dst / l_up_src
            ax_up = find_closest_local_axis_index(arm_obj, arm_n, u_up_dst)
            sc_up = [s_step, s_step, s_step]
            sc_up[ax_up] = s_step * r_up
            scale_pbone_local(arm_obj, arm_n, *sc_up)

            # Step 1c: Forearm pointing Swing + longitudinal scale
            u_lo_src = (world_head(arm_obj, wri_n) - world_head(arm_obj, elb_n)).normalized()
            rotate_pbone_world(arm_obj, elb_n, u_lo_src.rotation_difference(u_lo_dst))

            l_lo_src = (world_head(arm_obj, wri_n) - world_head(arm_obj, elb_n)).length
            l_lo_dst = (world_head(ref_obj, g_wri) - world_head(ref_obj, g_elb)).length
            r_lo = l_lo_dst / l_lo_src
            ax_lo = find_closest_local_axis_index(arm_obj, elb_n, u_lo_dst)
            sc_lo = [s_elb_cross, s_elb_cross, s_elb_cross]
            sc_lo[ax_lo] = s_elb_cross * r_lo
            scale_pbone_local(arm_obj, elb_n, *sc_lo)

            # Step 2: Wrist pointing + Twist-chain Roll distribution + palm-length-only scale
            def palm_vec(obj, names_2_to_5, w_name):
                c = sum((world_head(obj, n) for n in names_2_to_5), Vector((0.0, 0.0, 0.0))) / 4.0
                return c - world_head(obj, w_name)

            mmd_f_roots = [
                f"IndexFinger1_{side}",
                f"MiddleFinger1_{side}",
                f"RingFinger1_{side}",
                f"LittleFinger1_{side}",
            ]
            goh_f_roots = [f"{side}_Finger_{i}a" for i in (2, 3, 4, 5)]

            p_wri_src = palm_vec(arm_obj, mmd_f_roots, wri_n).normalized()
            p_wri_dst = palm_vec(ref_obj, goh_f_roots, g_wri).normalized()
            q_wri_preview = p_wri_src.rotation_difference(p_wri_dst)
            w_line_src = world_head(arm_obj, mmd_f_roots[-1]) - world_head(arm_obj, mmd_f_roots[0])
            w_line_dst = world_head(ref_obj, goh_f_roots[-1]) - world_head(ref_obj, goh_f_roots[0])
            preview_roll = signed_angle_around_axis(q_wri_preview @ w_line_src, w_line_dst, p_wri_dst)

            # Excess forearm pronation/supination goes to serial ArmTwist (1.0) + ArmTwist1/2/3 (0.25/0.5/0.75)
            max_forearm_roll = math.radians(35.0)
            if abs(preview_roll) > max_forearm_roll:
                excess_roll = preview_roll - math.copysign(max_forearm_roll, preview_roll)
                apply_mmd_twist_roll(
                    arm_obj,
                    tw["upper_serial_twist"],
                    tw["upper_branch_twists"],
                    u_up_dst,
                    excess_roll,
                )
                hum_roll += excess_roll
                u_lo_re = (world_head(arm_obj, wri_n) - world_head(arm_obj, elb_n)).normalized()
                rotate_pbone_world(arm_obj, elb_n, u_lo_re.rotation_difference(u_lo_dst))
                p_wri_src = palm_vec(arm_obj, mmd_f_roots, wri_n).normalized()
                q_wri_preview = p_wri_src.rotation_difference(p_wri_dst)

            # Apply forearm roll around forearm axis u_lo_dst to serial HandTwist (carrying Wrist 1.0)
            # + HandTwist1/2/3 (0.25/0.5/0.75) so Wrist.head does not orbit off GOH_Wrist.
            fore_roll = signed_angle_around_axis(q_wri_preview @ w_line_src, w_line_dst, u_lo_dst)
            apply_mmd_twist_roll(
                arm_obj,
                tw["fore_serial_twist"],
                tw["fore_branch_twists"],
                u_lo_dst,
                fore_roll,
            )

            # Re-point Wrist palm vector after HandTwist roll, then absorb any tiny residual roll
            p_wri_cur = palm_vec(arm_obj, mmd_f_roots, wri_n).normalized()
            rotate_pbone_world(arm_obj, wri_n, p_wri_cur.rotation_difference(p_wri_dst))

            w_line_cur = world_head(arm_obj, mmd_f_roots[-1]) - world_head(arm_obj, mmd_f_roots[0])
            residual_palm_roll = signed_angle_around_axis(w_line_cur, w_line_dst, p_wri_dst)
            if abs(residual_palm_roll) > 1e-4:
                rotate_pbone_world(arm_obj, wri_n, Quaternion(p_wri_dst, residual_palm_roll))

            # Isolate all 5 finger roots from wrist palm-length stretch
            all_finger_roots = (
                f"Thumb0_{side}",
                f"IndexFinger1_{side}",
                f"MiddleFinger1_{side}",
                f"RingFinger1_{side}",
                f"LittleFinger1_{side}",
            )
            for fa in all_finger_roots:
                set_bone_inherit_scale(arm_obj, fa, "NONE")
                scale_pbone_local(arm_obj, fa, s_wri_uniform, s_wri_uniform, s_wri_uniform)

            # Palm-length-only scaling on Wrist
            l_palm_src = palm_vec(arm_obj, mmd_f_roots, wri_n).dot(p_wri_dst)
            l_palm_dst = palm_vec(ref_obj, goh_f_roots, g_wri).dot(p_wri_dst)
            r_palm = l_palm_dst / l_palm_src
            palm_axis_idx = find_closest_local_axis_index(arm_obj, wri_n, p_wri_dst)
            wri_scales = [s_wri_uniform, s_wri_uniform, s_wri_uniform]
            wri_scales[palm_axis_idx] *= r_palm
            scale_pbone_local(arm_obj, wri_n, *wri_scales)

            # Step 3: Move the 4 finger roots (Index..Little) to GOH finger root heads
            finger_specs = (
                (2, "IndexFinger1", "IndexFinger2", "IndexFinger3"),
                (3, "MiddleFinger1", "MiddleFinger2", "MiddleFinger3"),
                (4, "RingFinger1", "RingFinger2", "RingFinger3"),
                (5, "LittleFinger1", "LittleFinger2", "LittleFinger3"),
            )
            for fnum, p1, _, _ in finger_specs:
                fa = f"{p1}_{side}"
                g_fa = f"{side}_Finger_{fnum}a"
                translate_pbone_world(arm_obj, fa, world_head(ref_obj, g_fa) - world_head(arm_obj, fa))

            # Step 4: Align 4 fingers segment by segment (1 -> 2 -> 3) with longitudinal scale
            for fnum, p1, p2, p3 in finger_specs:
                fa, fb, fc = f"{p1}_{side}", f"{p2}_{side}", f"{p3}_{side}"
                ga, gb, gc = f"{side}_Finger_{fnum}a", f"{side}_Finger_{fnum}b", f"{side}_Finger_{fnum}c"

                set_bone_inherit_scale(arm_obj, fb, "NONE")
                set_bone_inherit_scale(arm_obj, fc, "NONE")
                scale_pbone_local(arm_obj, fb, s_wri_uniform, s_wri_uniform, s_wri_uniform)
                scale_pbone_local(arm_obj, fc, s_wri_uniform, s_wri_uniform, s_wri_uniform)

                for cur_n, nxt_n, g_cur, g_nxt in ((fa, fb, ga, gb), (fb, fc, gb, gc)):
                    u_s = (world_head(arm_obj, nxt_n) - world_head(arm_obj, cur_n)).normalized()
                    u_d = (world_head(ref_obj, g_nxt) - world_head(ref_obj, g_cur)).normalized()
                    rotate_pbone_world(arm_obj, cur_n, u_s.rotation_difference(u_d))

                    l_s = (world_head(arm_obj, nxt_n) - world_head(arm_obj, cur_n)).length
                    l_d = (world_head(ref_obj, g_nxt) - world_head(ref_obj, g_cur)).length
                    r_seg = l_d / l_s
                    ax_idx = find_closest_local_axis_index(arm_obj, cur_n, u_d)
                    sc = [s_wri_uniform, s_wri_uniform, s_wri_uniform]
                    sc[ax_idx] *= r_seg
                    scale_pbone_local(arm_obj, cur_n, *sc)

                uc_s = (world_tail(arm_obj, fc) - world_head(arm_obj, fc)).normalized()
                uc_d = (world_tail(ref_obj, gc) - world_head(ref_obj, gc)).normalized()
                rotate_pbone_world(arm_obj, fc, uc_s.rotation_difference(uc_d))
                lc_s = (world_tail(arm_obj, fc) - world_head(arm_obj, fc)).length
                lc_d = (world_tail(ref_obj, gc) - world_head(ref_obj, gc)).length
                ax_c = find_closest_local_axis_index(arm_obj, fc, uc_d)
                sc_c = [s_wri_uniform, s_wri_uniform, s_wri_uniform]
                sc_c[ax_c] *= (lc_d / lc_s)
                scale_pbone_local(arm_obj, fc, *sc_c)

            # Step 5: Thumb alignment by pointing rotation only (Thumb0 -> Thumb1 -> Thumb2)
            t_a, t_b, t_c = f"Thumb0_{side}", f"Thumb1_{side}", f"Thumb2_{side}"
            g_ta, g_tb, g_tc = f"{side}_Finger_1a", f"{side}_Finger_1b", f"{side}_Finger_1c"
            set_bone_inherit_scale(arm_obj, t_b, "NONE")
            set_bone_inherit_scale(arm_obj, t_c, "NONE")
            scale_pbone_local(arm_obj, t_b, s_wri_uniform, s_wri_uniform, s_wri_uniform)
            scale_pbone_local(arm_obj, t_c, s_wri_uniform, s_wri_uniform, s_wri_uniform)

            for cur_n, nxt_n, g_cur, g_nxt in ((t_a, t_b, g_ta, g_tb), (t_b, t_c, g_tb, g_tc)):
                ut_s = (world_head(arm_obj, nxt_n) - world_head(arm_obj, cur_n)).normalized()
                ut_d = (world_head(ref_obj, g_nxt) - world_head(ref_obj, g_cur)).normalized()
                rotate_pbone_world(arm_obj, cur_n, ut_s.rotation_difference(ut_d))
            ut_cs = (world_tail(arm_obj, t_c) - world_head(arm_obj, t_c)).normalized()
            ut_cd = (world_tail(ref_obj, g_tc) - world_head(ref_obj, g_tc)).normalized()
            rotate_pbone_world(arm_obj, t_c, ut_cs.rotation_difference(ut_cd))

            arm_errors[side] = {
                "s_hand": round(s_hand, 4),
                "r_palm": round(r_palm, 4),
                "hum_roll_deg": round(math.degrees(hum_roll), 2),
                "forearm_roll_deg": round(math.degrees(fore_roll), 2),
                "residual_palm_roll_deg": round(math.degrees(residual_palm_roll), 2),
                "elbow_err_m": round((world_head(arm_obj, elb_n) - world_head(ref_obj, g_elb)).length, 4),
                "wrist_err_m": round((world_head(arm_obj, wri_n) - world_head(ref_obj, g_wri)).length, 4),
                "finger_2a_err_m": round((world_head(arm_obj, f"IndexFinger1_{side}") - world_head(ref_obj, f"{side}_Finger_2a")).length, 5),
                "finger_5a_err_m": round((world_head(arm_obj, f"LittleFinger1_{side}") - world_head(ref_obj, f"{side}_Finger_5a")).length, 5),
                "finger_3c_head_err_m": round((world_head(arm_obj, f"MiddleFinger3_{side}") - world_head(ref_obj, f"{side}_Finger_3c")).length, 4),
            }

        foot_bones = {ank_l, ank_r}
        for side in ("L", "R"):
            if legs[side]["toe"]:
                foot_bones.add(legs[side]["toe"])
        metrics["stage4"] = {
            "leg_errors": leg_errors,
            "arm_errors": arm_errors,
            "final_sole_z": round(compute_foot_sole_z(mesh_objs, foot_bones, min_weight=0.01), 4),
        }

    return metrics


if __name__ in ("__main__", "__goh_bridge__"):
    args = get_bridge_args()
    arm_obj, mesh_objs = resolve_armature_and_meshes(
        args.get("armature_name"), args.get("mesh_names")
    )
    ref_obj = ensure_goh_reference(
        args.get("ref_name", "GOH_Ref_Skeleton"),
        args.get("ref_blend_path", DEFAULT_REF_BLEND),
    )
    RESULT = align_mmd_to_goh(
        arm_obj,
        mesh_objs,
        ref_obj,
        max_stage=int(args.get("max_stage", 4)),
        pre_trim=bool(args.get("pre_trim", True)),
        clear_constraints=bool(args.get("clear_constraints", True)),
        clean_physics_objs=bool(args.get("clean_physics_objs", True)),
    )
