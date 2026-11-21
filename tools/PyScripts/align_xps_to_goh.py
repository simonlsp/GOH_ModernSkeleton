"""Align a trimmed Xnalara (XPS) humanoid armature to GOH_Ref_Skeleton via PoseBone transforms."""

import math
import os
import sys
import bpy
from mathutils import Matrix, Quaternion, Vector

_DIR = (
    os.path.dirname(os.path.abspath(__file__))
    if "__file__" in globals()
    else os.path.join(globals().get("WORKSPACE") or r"d:\Develop\GOH_NEW_SKE", "tools", "PyScripts")
)
if _DIR not in sys.path:
    sys.path.insert(0, _DIR)

from _rig_utils import get_bridge_args, resolve_armature_and_meshes  # noqa: E402

DEFAULT_REF_BLEND = os.path.join(
    os.path.dirname(os.path.dirname(_DIR)), "assets", "GOH_Ref_Skeleton.blend"
)


def ensure_goh_reference(ref_name: str = "GOH_Ref_Skeleton", ref_blend_path: str = DEFAULT_REF_BLEND) -> bpy.types.Object:
    """Return GOH_Ref_Skeleton object in current scene, appending from assets if absent."""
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


def reset_xps_pose(arm_obj: bpy.types.Object) -> None:
    """Reset armature object transform, pose bones, and inherit_scale flags to clean Rest state."""
    if bpy.context.mode != "OBJECT":
        bpy.ops.object.mode_set(mode="OBJECT")

    arm_obj.location = Vector((0.0, 0.0, 0.0))
    arm_obj.rotation_mode = "QUATERNION"
    arm_obj.rotation_quaternion = Quaternion((1.0, 0.0, 0.0, 0.0))
    arm_obj.scale = Vector((1.0, 1.0, 1.0))

    # Unlock PoseBone.location on bones that receive distributed translation
    disconnect_names = (
        "spine upper",
        "arm left shoulder 2",
        "arm right shoulder 2",
    )
    if any(arm_obj.data.bones[n].use_connect for n in disconnect_names if n in arm_obj.data.bones):
        bpy.ops.object.select_all(action="DESELECT")
        arm_obj.select_set(True)
        bpy.context.view_layer.objects.active = arm_obj
        bpy.ops.object.mode_set(mode="EDIT")
        for n in disconnect_names:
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


def world_head(arm_obj: bpy.types.Object, bone_name: str) -> Vector:
    return arm_obj.matrix_world @ arm_obj.pose.bones[bone_name].head


def world_tail(arm_obj: bpy.types.Object, bone_name: str) -> Vector:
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


def apply_compensated_roll(
    arm_obj: bpy.types.Object,
    main_bone: str,
    ctr1_bone: str,
    ctr2_bone: str,
    axis: Vector,
    angle: float,
) -> None:
    """Apply world-axis roll to main_bone and distribute -1.0 / -0.5 compensation to twist ctr children."""
    if abs(angle) <= 1e-4:
        return
    u = axis.normalized()
    rotate_pbone_world(arm_obj, main_bone, Quaternion(u, angle))
    if ctr1_bone in arm_obj.pose.bones:
        rotate_pbone_world(arm_obj, ctr1_bone, Quaternion(u, -1.0 * angle))
    if ctr2_bone in arm_obj.pose.bones:
        rotate_pbone_world(arm_obj, ctr2_bone, Quaternion(u, -0.5 * angle))


def compute_foot_sole_z(
    mesh_objs: list[bpy.types.Object],
    foot_bone_names: set[str],
    min_weight: float = 0.01,
) -> float:
    """Compute minimum posed world Z across vertices weighted to foot/toe bones only."""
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
            # Vertex group weights reside on original mesh data with identical vertex indices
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
    b = arm_obj.data.bones.get(bone_name)
    if b is not None:
        b.inherit_scale = mode


def scale_pbone_local(arm_obj: bpy.types.Object, bone_name: str, sx: float, sy: float, sz: float) -> None:
    pb = arm_obj.pose.bones[bone_name]
    pb.scale = Vector((sx, sy, sz))
    bpy.context.view_layer.update()


def find_closest_local_axis_index(arm_obj: bpy.types.Object, bone_name: str, world_dir: Vector) -> int:
    """Return local axis index (0=X, 1=Y, 2=Z) of pose bone most collinear with world_dir."""
    pb = arm_obj.pose.bones[bone_name]
    rot_w = (arm_obj.matrix_world @ pb.matrix).to_3x3().normalized()
    dots = [abs(rot_w.col[i].normalized().dot(world_dir.normalized())) for i in range(3)]
    return max(range(3), key=lambda i: dots[i])


def align_xps_to_goh(
    arm_obj: bpy.types.Object,
    mesh_objs: list[bpy.types.Object],
    ref_obj: bpy.types.Object,
    max_stage: int = 4,
) -> dict:
    """Align XPS armature pose to GOH_Ref_Skeleton stage by stage."""
    reset_xps_pose(arm_obj)
    metrics: dict = {"max_stage": max_stage}

    # --- Stage 1: Global Orientation -> Pelvis Alignment -> Thigh/Knee Rotation Pre-Alignment ---
    if max_stage >= 1:
        # 1a. Global orientation via shoulder & ankle landmarks
        xps_up = (
            (world_head(arm_obj, "arm left shoulder 2") + world_head(arm_obj, "arm right shoulder 2")) * 0.5
            - (world_head(arm_obj, "leg left ankle") + world_head(arm_obj, "leg right ankle")) * 0.5
        ).normalized()
        goh_up = (
            (world_head(ref_obj, "L_Shoulder") + world_head(ref_obj, "R_Shoulder")) * 0.5
            - (world_head(ref_obj, "L_Foot") + world_head(ref_obj, "R_Foot")) * 0.5
        ).normalized()
        q_up = xps_up.rotation_difference(goh_up)
        if q_up.angle > 1e-3:
            arm_obj.rotation_quaternion = q_up @ arm_obj.rotation_quaternion
            bpy.context.view_layer.update()

        xps_lr = (world_head(arm_obj, "arm left shoulder 2") - world_head(arm_obj, "arm right shoulder 2")).normalized()
        goh_lr = (world_head(ref_obj, "L_Shoulder") - world_head(ref_obj, "R_Shoulder")).normalized()
        yaw_err = signed_angle_around_axis(xps_lr, goh_lr, goh_up)
        if abs(yaw_err) > 1e-3:
            arm_obj.rotation_quaternion = Quaternion(goh_up, yaw_err) @ arm_obj.rotation_quaternion
            bpy.context.view_layer.update()

        # 1b. Root-bone sagittal pitch alignment (hip_mid -> shoulder_mid around L->R axis only)
        xps_hip_mid = 0.5 * (world_head(arm_obj, "leg left thigh") + world_head(arm_obj, "leg right thigh"))
        xps_sh_mid = 0.5 * (world_head(arm_obj, "arm left shoulder 2") + world_head(arm_obj, "arm right shoulder 2"))
        goh_hip_mid = 0.5 * (world_head(ref_obj, "L_Thigh") + world_head(ref_obj, "R_Thigh"))
        goh_sh_mid = 0.5 * (world_head(ref_obj, "L_Shoulder") + world_head(ref_obj, "R_Shoulder"))
        u_torso_xps = (xps_sh_mid - xps_hip_mid).normalized()
        u_torso_goh = (goh_sh_mid - goh_hip_mid).normalized()
        pitch_ang = signed_angle_around_axis(u_torso_xps, u_torso_goh, goh_lr)
        if abs(pitch_ang) > 1e-4:
            root_bone = (
                "root ground"
                if "root ground" in arm_obj.pose.bones
                else next((b.name for b in arm_obj.data.bones if b.parent is None), None)
            )
            if root_bone is not None:
                rotate_pbone_world(arm_obj, root_bone, Quaternion(goh_lr, pitch_ang))
            else:
                arm_obj.rotation_quaternion = Quaternion(goh_lr, pitch_ang) @ arm_obj.rotation_quaternion
                bpy.context.view_layer.update()
        metrics["stage1_root_pitch_deg"] = round(math.degrees(pitch_ang), 3)

        # 1c. Thigh & Knee rotation pre-alignment (pointing Swing + explicit thigh Roll + ctr compensation)
        leg_roll_deg = {}
        for x_side, g_side in (("left", "L"), ("right", "R")):
            thigh_n = f"leg {x_side} thigh"
            knee_n = f"leg {x_side} knee"
            ank_n = f"leg {x_side} ankle"
            toe_n = f"leg {x_side} toes"
            g_th, g_kn, g_ft, g_to = (
                f"{g_side}_Thigh", f"{g_side}_Knee", f"{g_side}_Foot", f"{g_side}_Toe"
            )

            # Thigh pointing (Swing)
            u_th_src = (world_head(arm_obj, knee_n) - world_head(arm_obj, thigh_n)).normalized()
            u_th_dst = (world_head(ref_obj, g_kn) - world_head(ref_obj, g_th)).normalized()
            rotate_pbone_world(arm_obj, thigh_n, u_th_src.rotation_difference(u_th_dst))

            # Thigh Roll: align horizontal foot direction to GOH foot direction
            f_src = world_head(arm_obj, toe_n) - world_head(arm_obj, ank_n)
            f_dst = world_head(ref_obj, g_to) - world_head(ref_obj, g_ft)
            roll_ang = signed_angle_around_axis(f_src, f_dst, u_th_dst)
            apply_compensated_roll(
                arm_obj,
                thigh_n,
                f"leg {x_side} thigh ctr",
                f"leg {x_side} thigh ctr 2",
                u_th_dst,
                roll_ang,
            )
            leg_roll_deg[x_side] = round(math.degrees(roll_ang), 2)

            # Knee pointing (Swing only, zero knee Roll)
            u_kn_src = (world_head(arm_obj, ank_n) - world_head(arm_obj, knee_n)).normalized()
            u_kn_dst = (world_head(ref_obj, g_ft) - world_head(ref_obj, g_kn)).normalized()
            rotate_pbone_world(arm_obj, knee_n, u_kn_src.rotation_difference(u_kn_dst))

        metrics["stage1_leg_roll_deg"] = leg_roll_deg

    # --- Stage 2: Foot-sole weighted min_z + Overall Scale ---
    if max_stage >= 2:
        foot_bones = {"leg left ankle", "leg left toes", "leg right ankle", "leg right toes"}
        sole_z_before = compute_foot_sole_z(mesh_objs, foot_bones, min_weight=0.01)

        # Shift root so foot sole sits on ground Z = 0.0
        arm_obj.location.z -= sole_z_before
        bpy.context.view_layer.update()

        xps_sh_mid_z = 0.5 * (
            world_head(arm_obj, "arm left shoulder 2").z + world_head(arm_obj, "arm right shoulder 2").z
        )
        goh_sh_mid_z = 0.5 * (
            world_head(ref_obj, "L_Shoulder").z + world_head(ref_obj, "R_Shoulder").z
        )
        s_height = goh_sh_mid_z / xps_sh_mid_z

        xps_sh_w = (world_head(arm_obj, "arm left shoulder 2") - world_head(arm_obj, "arm right shoulder 2")).length
        goh_sh_w = (world_head(ref_obj, "L_Shoulder") - world_head(ref_obj, "R_Shoulder")).length
        s_width = goh_sh_w / xps_sh_w

        # Uniform overall scale on root hips (or arm_obj) keeps foot sole pinned at Z=0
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

    # --- Stage 3: Hip Anchor -> Spine 6:1:1 Distributed Alignment -> Clavicle/Shoulder Distributed ---
    if max_stage >= 3:
        # 3a. Anchor hip midpoint to GOH hip midpoint
        xps_hip_mid = 0.5 * (world_head(arm_obj, "leg left thigh") + world_head(arm_obj, "leg right thigh"))
        goh_hip_mid = 0.5 * (world_head(ref_obj, "L_Thigh") + world_head(ref_obj, "R_Thigh"))
        translate_pbone_world(arm_obj, "root hips", goh_hip_mid - xps_hip_mid)

        # 3b. Spine distributed rotation + translation targeting 6:1:1 weighted anchor
        def xps_weighted_anchor() -> Vector:
            return (
                6.0 * world_head(arm_obj, "head neck lower")
                + 1.0 * world_head(arm_obj, "arm left shoulder 2")
                + 1.0 * world_head(arm_obj, "arm right shoulder 2")
            ) / 8.0

        goh_anchor = (
            6.0 * world_head(ref_obj, "M_Neck")
            + 1.0 * world_head(ref_obj, "L_Shoulder")
            + 1.0 * world_head(ref_obj, "R_Shoulder")
        ) / 8.0

        spine_chain = [n for n in ("spine lower", "spine upper") if n in arm_obj.pose.bones]
        # Pass 1: distributed pointing Swing
        for idx, bname in enumerate(spine_chain):
            rem = len(spine_chain) - idx
            p_src = xps_weighted_anchor()
            u_src = (p_src - world_head(arm_obj, bname)).normalized()
            u_dst = (goh_anchor - world_head(arm_obj, bname)).normalized()
            q_sw = u_src.rotation_difference(u_dst)
            rotate_pbone_world(arm_obj, bname, Quaternion().slerp(q_sw, 1.0 / rem))

        # Pass 2: distributed translation residual
        for idx, bname in enumerate(spine_chain):
            rem = len(spine_chain) - idx
            delta = goh_anchor - xps_weighted_anchor()
            translate_pbone_world(arm_obj, bname, delta / rem)

        # 3c. Clavicle & Shoulder distributed alignment (rotation + translation share)
        shoulder_errors = {}
        for x_side, g_side in (("left", "L"), ("right", "R")):
            clav_n = f"arm {x_side} shoulder 1"
            sh_n = f"arm {x_side} shoulder 2"
            t_sh = world_head(ref_obj, f"{g_side}_Shoulder")

            # Clavicle Swing toward target shoulder head (pointing from actual joint heads)
            u_cl_src = (world_head(arm_obj, sh_n) - world_head(arm_obj, clav_n)).normalized()
            u_cl_dst = (t_sh - world_head(arm_obj, clav_n)).normalized()
            rotate_pbone_world(arm_obj, clav_n, u_cl_src.rotation_difference(u_cl_dst))

            # Share remaining position offset between clavicle and shoulder start (50% / 50%)
            err = t_sh - world_head(arm_obj, sh_n)
            translate_pbone_world(arm_obj, clav_n, err * 0.5)
            rem_err = t_sh - world_head(arm_obj, sh_n)
            translate_pbone_world(arm_obj, sh_n, rem_err)

            shoulder_errors[g_side] = round((world_head(arm_obj, sh_n) - t_sh).length, 6)

        metrics["stage3"] = {
            "weighted_anchor_error_m": round((xps_weighted_anchor() - goh_anchor).length, 6),
            "neck_head_error_m": round((world_head(arm_obj, "head neck lower") - world_head(ref_obj, "M_Neck")).length, 4),
            "hip_mid_error_m": round((0.5 * (world_head(arm_obj, "leg left thigh") + world_head(arm_obj, "leg right thigh")) - goh_hip_mid).length, 6),
            "shoulder_head_error_m": shoulder_errors,
        }

    # --- Stage 4: Lower Limb Lengths/Re-Aim/Foot/Toe + Hand Scale/Upper Limb/Wrist/Fingers ---
    if max_stage >= 4:
        # 4a. Lower limbs: longitudinal scale + re-aim + foot/toe pointing
        leg_errors = {}
        for x_side, g_side in (("left", "L"), ("right", "R")):
            th_n = f"leg {x_side} thigh"
            kn_n = f"leg {x_side} knee"
            ank_n = f"leg {x_side} ankle"
            toe_n = f"leg {x_side} toes"
            g_th, g_kn, g_ft, g_to = (
                f"{g_side}_Thigh", f"{g_side}_Knee", f"{g_side}_Foot", f"{g_side}_Toe"
            )

            # Isolate scale at knee and ankle so longitudinal stretches do not shear distal segments
            set_bone_inherit_scale(arm_obj, kn_n, "NONE")
            set_bone_inherit_scale(arm_obj, ank_n, "NONE")
            bpy.context.view_layer.update()

            l_th_src = (world_head(arm_obj, kn_n) - world_head(arm_obj, th_n)).length
            l_th_dst = (world_head(ref_obj, g_kn) - world_head(ref_obj, g_th)).length
            r_th = l_th_dst / l_th_src
            u_th_vec = world_head(arm_obj, kn_n) - world_head(arm_obj, th_n)
            ax_th = find_closest_local_axis_index(arm_obj, th_n, u_th_vec)
            sc_th = [r_th ** (1.0 / 3.0)] * 3
            sc_th[ax_th] = r_th
            scale_pbone_local(arm_obj, th_n, *sc_th)

            # inherit_scale='NONE' still inherits armature object scale, so pose scale=1 already equals s_base
            l_kn_src = (world_head(arm_obj, ank_n) - world_head(arm_obj, kn_n)).length
            l_kn_dst = (world_head(ref_obj, g_ft) - world_head(ref_obj, g_kn)).length
            r_kn = l_kn_dst / l_kn_src
            u_kn_vec = world_head(arm_obj, ank_n) - world_head(arm_obj, kn_n)
            ax_kn = find_closest_local_axis_index(arm_obj, kn_n, u_kn_vec)
            sc_kn = [r_kn ** 0.25] * 3
            sc_kn[ax_kn] = r_kn
            scale_pbone_local(arm_obj, kn_n, *sc_kn)
            scale_pbone_local(arm_obj, ank_n, 1.0, 1.0, 1.0)

            # Re-aim whole leg (thigh head -> ankle head) onto (thigh head -> GOH Foot head)
            u_leg_src = (world_head(arm_obj, ank_n) - world_head(arm_obj, th_n)).normalized()
            u_leg_dst = (world_head(ref_obj, g_ft) - world_head(arm_obj, th_n)).normalized()
            rotate_pbone_world(arm_obj, th_n, u_leg_src.rotation_difference(u_leg_dst))

            # Point foot (ankle -> toes) to GOH (Foot -> Toe), keep toes flat horizontally forward
            u_ft_src = (world_head(arm_obj, toe_n) - world_head(arm_obj, ank_n)).normalized()
            u_ft_dst = (world_head(ref_obj, g_to) - world_head(ref_obj, g_ft)).normalized()
            rotate_pbone_world(arm_obj, ank_n, u_ft_src.rotation_difference(u_ft_dst))

            # Ensure toes point horizontally forward (-Y) without pitching shoe geometry upward
            u_toe_src = (world_tail(arm_obj, toe_n) - world_head(arm_obj, toe_n))
            u_toe_h_src = Vector((u_toe_src.x, u_toe_src.y, 0.0)).normalized()
            u_toe_h_dst = Vector((
                world_tail(ref_obj, g_to).x - world_head(ref_obj, g_to).x,
                world_tail(ref_obj, g_to).y - world_head(ref_obj, g_to).y,
                0.0,
            )).normalized()
            yaw_toe = signed_angle_around_axis(u_toe_h_src, u_toe_h_dst, Vector((0.0, 0.0, 1.0)))
            if abs(yaw_toe) > 1e-4:
                rotate_pbone_world(arm_obj, toe_n, Quaternion(Vector((0.0, 0.0, 1.0)), yaw_toe))

            leg_errors[g_side] = {
                "knee_err_m": round((world_head(arm_obj, kn_n) - world_head(ref_obj, g_kn)).length, 4),
                "ankle_err_m": round((world_head(arm_obj, ank_n) - world_head(ref_obj, g_ft)).length, 4),
            }

        # 4b. Upper limbs & 5-step hand/finger alignment
        arm_errors = {}
        s_global = arm_obj.scale.x
        for x_side, g_side in (("left", "L"), ("right", "R")):
            sh_n = f"arm {x_side} shoulder 2"
            sh_ctr1 = f"arm {x_side} shoulder 2 ctr"
            sh_ctr2 = f"arm {x_side} shoulder 2 ctr 2"
            elb_n = f"arm {x_side} elbow"
            elb_ctr2 = f"arm {x_side} elbow ctr 2"
            wri_ctr = f"arm {x_side} wrist ctr"
            wri_n = f"arm {x_side} wrist"
            g_sh = f"{g_side}_Shoulder"
            g_elb = f"{g_side}_Elbow"
            g_wri = f"{g_side}_Wrist"

            # Step 1a: Measure hand width (index 2a <-> little 5a) and distribute s_hand^(1/3)
            w_src = (
                world_head(arm_obj, f"arm {x_side} finger 2a")
                - world_head(arm_obj, f"arm {x_side} finger 5a")
            ).length
            w_dst = (
                world_head(ref_obj, f"{g_side}_Finger_2a")
                - world_head(ref_obj, f"{g_side}_Finger_5a")
            ).length
            s_hand = w_dst / w_src
            s_step = s_hand ** (1.0 / 3.0)

            # Isolate elbow and wrist scale inheritance so longitudinal limb stretch never shears hands
            set_bone_inherit_scale(arm_obj, elb_n, "NONE")
            set_bone_inherit_scale(arm_obj, wri_n, "NONE")
            bpy.context.view_layer.update()

            # Apply uniform cross-section distribution before longitudinal scaling.
            # inherit_scale='NONE' isolates parent bone scale while still inheriting arm_obj.scale.
            s_elb_cross = s_step ** 2
            s_wri_uniform = s_hand
            scale_pbone_local(arm_obj, sh_n, s_step, s_step, s_step)
            scale_pbone_local(arm_obj, elb_n, s_elb_cross, s_elb_cross, s_elb_cross)
            scale_pbone_local(arm_obj, wri_n, s_wri_uniform, s_wri_uniform, s_wri_uniform)

            # Step 1b: Upper arm pointing Swing + elbow bend plane Roll + longitudinal scale
            u_up_src = (world_head(arm_obj, elb_n) - world_head(arm_obj, sh_n)).normalized()
            u_up_dst = (world_head(ref_obj, g_elb) - world_head(ref_obj, g_sh)).normalized()
            rotate_pbone_world(arm_obj, sh_n, u_up_src.rotation_difference(u_up_dst))

            u_lo_dst = (world_head(ref_obj, g_wri) - world_head(ref_obj, g_elb)).normalized()
            hum_roll = 0.0
            u_lo_cur = (world_head(arm_obj, wri_n) - world_head(arm_obj, elb_n)).normalized()
            n_src = u_up_dst.cross(u_lo_cur)
            n_dst = u_up_dst.cross(u_lo_dst)
            if n_src.length > 0.05 and n_dst.length > 0.002:
                bend_roll = signed_angle_around_axis(n_src, n_dst, u_up_dst)
                apply_compensated_roll(arm_obj, sh_n, sh_ctr1, sh_ctr2, u_up_dst, bend_roll)
                hum_roll += bend_roll

            l_up_src = (world_head(arm_obj, elb_n) - world_head(arm_obj, sh_n)).length
            l_up_dst = (world_head(ref_obj, g_elb) - world_head(ref_obj, g_sh)).length
            r_up = l_up_dst / l_up_src
            ax_up = find_closest_local_axis_index(arm_obj, sh_n, u_up_dst)
            sc_up = [s_step, s_step, s_step]
            sc_up[ax_up] = s_step * r_up
            scale_pbone_local(arm_obj, sh_n, *sc_up)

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

            # Step 2: Wrist pointing + explicit forearm Roll + palm-length-only scale
            def palm_vec(obj, names_2_to_5, w_name):
                c = sum((world_head(obj, n) for n in names_2_to_5), Vector((0.0, 0.0, 0.0))) / 4.0
                return c - world_head(obj, w_name)

            xps_f_roots = [f"arm {x_side} finger {i}a" for i in (2, 3, 4, 5)]
            goh_f_roots = [f"{g_side}_Finger_{i}a" for i in (2, 3, 4, 5)]

            p_wri_src = palm_vec(arm_obj, xps_f_roots, wri_n).normalized()
            p_wri_dst = palm_vec(ref_obj, goh_f_roots, g_wri).normalized()
            q_wri_preview = p_wri_src.rotation_difference(p_wri_dst)
            w_line_src = world_head(arm_obj, xps_f_roots[-1]) - world_head(arm_obj, xps_f_roots[0])
            w_line_dst = world_head(ref_obj, goh_f_roots[-1]) - world_head(ref_obj, goh_f_roots[0])
            preview_roll = signed_angle_around_axis(q_wri_preview @ w_line_src, w_line_dst, p_wri_dst)
            max_forearm_roll = math.radians(35.0)
            if abs(preview_roll) > max_forearm_roll:
                excess_roll = preview_roll - math.copysign(max_forearm_roll, preview_roll)
                apply_compensated_roll(arm_obj, sh_n, sh_ctr1, sh_ctr2, u_up_dst, excess_roll)
                hum_roll += excess_roll
                u_lo_re = (world_head(arm_obj, wri_n) - world_head(arm_obj, elb_n)).normalized()
                rotate_pbone_world(arm_obj, elb_n, u_lo_re.rotation_difference(u_lo_dst))
                p_wri_src = palm_vec(arm_obj, xps_f_roots, wri_n).normalized()
                q_wri_preview = p_wri_src.rotation_difference(p_wri_dst)

            rotate_pbone_world(arm_obj, wri_n, q_wri_preview)

            # Explicit forearm Roll around palm/forearm axis to match 2a->5a finger-root line
            w_line_src = world_head(arm_obj, xps_f_roots[-1]) - world_head(arm_obj, xps_f_roots[0])
            palm_roll = signed_angle_around_axis(w_line_src, w_line_dst, p_wri_dst)
            if abs(palm_roll) > 1e-4:
                rotate_pbone_world(arm_obj, wri_n, Quaternion(p_wri_dst, palm_roll))
                if wri_ctr in arm_obj.pose.bones:
                    rotate_pbone_world(arm_obj, wri_ctr, Quaternion(p_wri_dst, palm_roll))
                if elb_ctr2 in arm_obj.pose.bones:
                    rotate_pbone_world(arm_obj, elb_ctr2, Quaternion(p_wri_dst, 0.5 * palm_roll))

            # Isolate all 5 finger roots from wrist palm-length stretch
            for fnum in (1, 2, 3, 4, 5):
                fa = f"arm {x_side} finger {fnum}a"
                set_bone_inherit_scale(arm_obj, fa, "NONE")
                scale_pbone_local(arm_obj, fa, s_wri_uniform, s_wri_uniform, s_wri_uniform)

            # Palm-length-only scaling along wrist local axis closest to palm pointing vector
            l_palm_src = palm_vec(arm_obj, xps_f_roots, wri_n).dot(p_wri_dst)
            l_palm_dst = palm_vec(ref_obj, goh_f_roots, g_wri).dot(p_wri_dst)
            r_palm = l_palm_dst / l_palm_src
            palm_axis_idx = find_closest_local_axis_index(arm_obj, wri_n, p_wri_dst)
            wri_scales = [s_wri_uniform, s_wri_uniform, s_wri_uniform]
            wri_scales[palm_axis_idx] *= r_palm
            scale_pbone_local(arm_obj, wri_n, *wri_scales)

            # Step 3: Move the 4 finger roots (2a, 3a, 4a, 5a) to GOH finger root heads
            for fnum in (2, 3, 4, 5):
                fa = f"arm {x_side} finger {fnum}a"
                g_fa = f"{g_side}_Finger_{fnum}a"
                translate_pbone_world(arm_obj, fa, world_head(ref_obj, g_fa) - world_head(arm_obj, fa))

            # Step 4: Align 4 fingers segment by segment (a -> b -> c) with longitudinal length scale
            for fnum in (2, 3, 4, 5):
                fa = f"arm {x_side} finger {fnum}a"
                fb = f"arm {x_side} finger {fnum}b"
                fc = f"arm {x_side} finger {fnum}c"
                ga, gb, gc = f"{g_side}_Finger_{fnum}a", f"{g_side}_Finger_{fnum}b", f"{g_side}_Finger_{fnum}c"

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

                # Terminal segment c (head -> tail)
                uc_s = (world_tail(arm_obj, fc) - world_head(arm_obj, fc)).normalized()
                uc_d = (world_tail(ref_obj, gc) - world_head(ref_obj, gc)).normalized()
                rotate_pbone_world(arm_obj, fc, uc_s.rotation_difference(uc_d))
                lc_s = (world_tail(arm_obj, fc) - world_head(arm_obj, fc)).length
                lc_d = (world_tail(ref_obj, gc) - world_head(ref_obj, gc)).length
                ax_c = find_closest_local_axis_index(arm_obj, fc, uc_d)
                sc_c = [s_wri_uniform, s_wri_uniform, s_wri_uniform]
                sc_c[ax_c] *= (lc_d / lc_s)
                scale_pbone_local(arm_obj, fc, *sc_c)

            # Step 5: Thumb alignment by pointing rotation only (1a -> 1b -> 1c)
            t_a, t_b, t_c = (f"arm {x_side} finger 1a", f"arm {x_side} finger 1b", f"arm {x_side} finger 1c")
            g_ta, g_tb, g_tc = (f"{g_side}_Finger_1a", f"{g_side}_Finger_1b", f"{g_side}_Finger_1c")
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

            arm_errors[g_side] = {
                "s_hand": round(s_hand, 4),
                "r_palm": round(r_palm, 4),
                "hum_roll_deg": round(math.degrees(hum_roll), 2),
                "palm_roll_deg": round(math.degrees(palm_roll), 2),
                "elbow_err_m": round((world_head(arm_obj, elb_n) - world_head(ref_obj, g_elb)).length, 4),
                "wrist_err_m": round((world_head(arm_obj, wri_n) - world_head(ref_obj, g_wri)).length, 4),
                "finger_2a_err_m": round((world_head(arm_obj, f"arm {x_side} finger 2a") - world_head(ref_obj, f"{g_side}_Finger_2a")).length, 5),
                "finger_5a_err_m": round((world_head(arm_obj, f"arm {x_side} finger 5a") - world_head(ref_obj, f"{g_side}_Finger_5a")).length, 5),
                "finger_3c_head_err_m": round((world_head(arm_obj, f"arm {x_side} finger 3c") - world_head(ref_obj, f"{g_side}_Finger_3c")).length, 4),
            }

        foot_bones = {"leg left ankle", "leg left toes", "leg right ankle", "leg right toes"}
        metrics["stage4"] = {
            "leg_errors": leg_errors,
            "arm_errors": arm_errors,
            "final_sole_z": round(compute_foot_sole_z(mesh_objs, foot_bones, min_weight=0.01), 4),
        }

    return metrics


if __name__ in ("__main__", "__goh_bridge__"):
    args = get_bridge_args()
    arm_obj, mesh_objs = resolve_armature_and_meshes(
        args.get("armature_name", "Armature"), args.get("mesh_names")
    )
    ref_obj = ensure_goh_reference(
        args.get("ref_name", "GOH_Ref_Skeleton"),
        args.get("ref_blend_path", DEFAULT_REF_BLEND),
    )
    RESULT = align_xps_to_goh(
        arm_obj,
        mesh_objs,
        ref_obj,
        max_stage=int(args.get("max_stage", 4)),
    )
