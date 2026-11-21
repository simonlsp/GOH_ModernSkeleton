"""End-to-end Phase 2 verification for goh_anim_mapper.py in Blender 5.2."""

import importlib
import json
import math
import os
import sys
import bpy
from mathutils import Quaternion, Vector

WORKSPACE = globals().get("WORKSPACE") or r"d:\Develop\GOH_NEW_SKE"
PYSCRIPTS = os.path.join(WORKSPACE, "tools", "PyScripts")
TEMPSCRIPTS = os.path.join(WORKSPACE, "tools", "TempScripts")
for p in (PYSCRIPTS, TEMPSCRIPTS):
    if p not in sys.path:
        sys.path.insert(0, p)

import goh_ik_core  # noqa: E402
import goh_anim_mapper  # noqa: E402
import test_ik_core  # noqa: E402

importlib.reload(goh_ik_core)
importlib.reload(goh_anim_mapper)
importlib.reload(test_ik_core)

from goh_ik_core import (  # noqa: E402
    CorePBIKSolver,
    IKConfig,
    LogicalSkeleton,
    quat_angle_deg,
    quat_shortest,
    signed_twist_angle,
    swing_twist_decompose,
)
from goh_anim_mapper import (  # noqa: E402
    AnimMapperConfig,
    EndEffectorExtras,
    FullBodyAnimMapper,
    bake_mapped_sequence_to_armature,
)


def main():
    arm_obj = bpy.data.objects.get("GOH_Ref_Skeleton")
    if arm_obj is None:
        raise RuntimeError("GOH_Ref_Skeleton not found in scene.")

    if arm_obj.animation_data:
        arm_obj.animation_data_clear()

    ik_cfg = IKConfig()
    skel = LogicalSkeleton(arm_obj, ik_cfg)
    solver = CorePBIKSolver(skel, ik_cfg)
    raw_cases = dict(test_ik_core.build_test_cases(solver))

    # Build a rich Jump-Stop + Fist + Toe sequence for "zero" boundary physics test (45 frames @ 30fps = 1.5s)
    base = solver.rest_frame_input()
    jump_frames = []
    jump_extras = []
    for i in range(45):
        f = test_ik_core.copy_inp(base)
        if i < 12:
            # Drop into crouch, hold toes up
            t = math.sin(0.5 * math.pi * i / 11.0)
            f.pelvis_pos = base.pelvis_pos + Vector((0.0, 0.04 * t, -0.25 * t))
            f.pelvis_rot = test_ik_core.q_axis_deg((1, 0, 0), 12.0 * t)
            f.spine2_rot = test_ik_core.q_axis_deg((1, 0, 0), 18.0 * t)
            curl = t
            toe_deg = 25.0 * t
        elif i < 24:
            # Explosive jump up and sudden landing stop at frame 24!
            u = (i - 12) / 11.0
            arc = math.sin(math.pi * u)
            z_off = -0.25 * (1.0 - u) + 0.35 * arc
            f.pelvis_pos = base.pelvis_pos + Vector((0.0, 0.0, z_off))
            f.l_foot_pos = base.l_foot_pos + Vector((0.0, 0.0, 0.28 * arc))
            f.r_foot_pos = base.r_foot_pos + Vector((0.0, 0.0, 0.28 * arc))
            f.l_wrist_pos = base.l_wrist_pos + Vector((0.0, -0.15 * arc, 0.35 * arc))
            f.r_wrist_pos = base.r_wrist_pos + Vector((0.0, -0.15 * arc, 0.35 * arc))
            curl = 1.0 - 0.5 * arc
            toe_deg = -35.0 * arc
        else:
            # Landed & stationary for 0.7s so breast/butt oscillate and zero-mode fades out
            curl = max(0.0, 1.0 - (i - 24) / 10.0)
            toe_deg = 0.0
        jump_frames.append(f)
        jump_extras.append(
            EndEffectorExtras(
                l_toe_deg=toe_deg,
                r_toe_deg=toe_deg,
                l_thumb_curl=curl,
                l_fingers_curl=curl,
                r_thumb_curl=curl,
                r_fingers_curl=curl,
            )
        )

    # 1. Solve & map TC3 (CrossBodyTwist), TC4 (Walk - loop physics), and JumpStop (zero physics)
    tc3_ik = solver.solve_sequence(raw_cases["TC3_CrossBodyTwist"])
    tc3_ext = [
        EndEffectorExtras(
            l_thumb_curl=math.sin(math.pi * i / 29.0),
            l_fingers_curl=math.sin(math.pi * i / 29.0),
            r_thumb_curl=math.sin(math.pi * i / 29.0),
            r_fingers_curl=math.sin(math.pi * i / 29.0),
        )
        for i in range(len(tc3_ik))
    ]
    mapper_zero = FullBodyAnimMapper(skel, AnimMapperConfig(fps=30.0, physics_boundary_mode="zero"))
    tc3_mapped = mapper_zero.map_sequence(tc3_ik, tc3_ext)

    jump_ik = solver.solve_sequence(jump_frames)
    jump_mapped = mapper_zero.map_sequence(jump_ik, jump_extras)

    tc4_ik = solver.solve_sequence(raw_cases["TC4_FootYawWalk"])
    tc4_ext = [
        EndEffectorExtras(
            l_toe_deg=20.0 * math.sin(2.0 * math.pi * i / 47.0),
            r_toe_deg=-20.0 * math.sin(2.0 * math.pi * i / 47.0),
        )
        for i in range(len(tc4_ik))
    ]
    mapper_loop = FullBodyAnimMapper(skel, AnimMapperConfig(fps=30.0, physics_boundary_mode="loop"))
    tc4_mapped = mapper_loop.map_sequence(tc4_ik, tc4_ext)

    # 2. Quantitative Audits
    y_local = Vector((0.0, 1.0, 0.0))
    max_prerot_roll_deg = 0.0
    max_orig_swing_deg = 0.0
    max_wrot_swing_deg = 0.0
    max_wrist_roll_deg = 0.0
    max_helper_ratio_err_deg = 0.0

    for fdata in tc3_mapped + tc4_mapped:
        lqs = fdata["local_quats"]
        for side in ("L", "R"):
            for grp in ("Shoulder", "Thigh"):
                q_pre = lqs[f"{side}_{grp}_PreRot"]
                q_ori = lqs[f"{side}_{grp}"]
                _, q_pre_tw = swing_twist_decompose(q_pre, y_local)
                q_ori_sw, _ = swing_twist_decompose(q_ori, y_local)
                max_prerot_roll_deg = max(max_prerot_roll_deg, math.degrees(q_pre_tw.angle))
                max_orig_swing_deg = max(max_orig_swing_deg, math.degrees(q_ori_sw.angle))

            q_wr = lqs[f"{side}_Wrist_Rot"]
            q_w = lqs[f"{side}_Wrist"]
            q_wr_sw, _ = swing_twist_decompose(q_wr, y_local)
            _, q_w_tw = swing_twist_decompose(q_w, y_local)
            max_wrot_swing_deg = max(max_wrot_swing_deg, math.degrees(q_wr_sw.angle))
            max_wrist_roll_deg = max(max_wrist_roll_deg, math.degrees(q_w_tw.angle))

            for h_name, ref_name in (
                (f"{side}_Shoulder_Helper", f"{side}_Shoulder_PreRot"),
                (f"{side}_Elbow_Helper", f"{side}_Elbow"),
                (f"{side}_Thigh_Helper", f"{side}_Thigh_PreRot"),
                (f"{side}_Knee_Helper", f"{side}_Knee"),
            ):
                ang_h = quat_angle_deg(Quaternion((1, 0, 0, 0)), lqs[h_name])
                ang_r = quat_angle_deg(Quaternion((1, 0, 0, 0)), lqs[ref_name])
                max_helper_ratio_err_deg = max(max_helper_ratio_err_deg, abs(ang_h - 0.5 * ang_r))

    # 3. Physics audits (Zero-Roll, Cone Limit, Zero-Mode Boundary, Loop-Mode Continuity)
    def audit_physics(mapped, mode_name: str):
        max_roll = {"L_Breast_P": 0.0, "R_Breast_P": 0.0, "L_Butt_P": 0.0, "R_Butt_P": 0.0}
        max_defl = {"L_Breast_P": 0.0, "R_Breast_P": 0.0, "L_Butt_P": 0.0, "R_Butt_P": 0.0}
        for fd in mapped:
            lqs = fd["local_quats"]
            for pn in max_roll:
                q_p = lqs[pn]
                # Wait: local_quats is relative to parent; check roll around bone rest Y in parent local?
                # Better: compute physics bone's local delta from rest (which has 0 roll when local_quat twist around bone Y is 0?
                # Note: Breast_P rest axes differ from M_Spine_2, so check rotation applied to rest Y in bone's OWN rest frame!
                b = arm_obj.data.bones[pn]
                q_rest = b.matrix_local.to_quaternion().normalized()
                pq_rest = b.parent.matrix_local.to_quaternion().normalized()
                q_rest_rel = (pq_rest.inverted() @ q_rest).normalized()
                # When parent moves rigidly, bone's local_quat = I. Deflection in bone's own rest frame is:
                # q_def_bone_local = (q_rest_rel^-1 @ q_p @ q_rest_rel)? No, q_p IS in bone rest frame (`rest_rel^-1 @ cur_rel`)!
                # Wait: in Blender PoseBone, local rotation R_pb rotates bone's own local axes directly!
                _, qt = swing_twist_decompose(q_p, y_local)
                max_roll[pn] = max(max_roll[pn], abs(math.degrees(signed_twist_angle(qt, y_local))))
                max_defl[pn] = max(max_defl[pn], quat_angle_deg(Quaternion((1, 0, 0, 0)), q_p))
        out = {
            "mode": mode_name,
            "max_roll_deg": {k: round(v, 4) for k, v in max_roll.items()},
            "max_deflection_deg": {k: round(v, 3) for k, v in max_defl.items()},
            "start_deflection_deg": {
                k: round(quat_angle_deg(Quaternion((1, 0, 0, 0)), mapped[0]["local_quats"][k]), 4)
                for k in max_roll
            },
            "end_deflection_deg": {
                k: round(quat_angle_deg(Quaternion((1, 0, 0, 0)), mapped[-1]["local_quats"][k]), 4)
                for k in max_roll
            },
        }
        if mode_name == "loop":
            out["loop_seam_diff_deg"] = {
                k: round(quat_angle_deg(mapped[0]["local_quats"][k], mapped[-1]["local_quats"][k]), 3)
                for k in max_roll
            }
        return out

    phys_zero_audit = audit_physics(jump_mapped, "zero")
    phys_loop_audit = audit_physics(tc4_mapped, "loop")

    # 4. Bake all three sequences onto Blender timeline and verify Blender evaluated transforms match Phase 1!
    bake_mapped_sequence_to_armature(arm_obj, tc3_mapped, start_frame=1)
    bake_mapped_sequence_to_armature(arm_obj, jump_mapped, start_frame=35)
    bake_mapped_sequence_to_armature(arm_obj, tc4_mapped, start_frame=85)

    bpy.context.scene.frame_start = 1
    bpy.context.scene.frame_end = 85 + len(tc4_mapped) - 1

    # Verify Blender evaluated world positions vs Core IK logical positions on TC3 peak frame (frame 16 -> idx 15)
    bpy.context.scene.frame_set(16)
    bpy.context.view_layer.update()
    ik_res_15 = tc3_ik[15]
    eval_diff_mm = {}
    for nname in ("L_Wrist", "R_Wrist", "L_Elbow", "R_Elbow", "L_Foot", "R_Foot"):
        pb_pos = arm_obj.matrix_world @ arm_obj.pose.bones[nname].head
        ik_pos = ik_res_15.positions[skel.name_to_idx[nname]]
        eval_diff_mm[nname] = round((pb_pos - ik_pos).length * 1000.0, 4)

    # Verify Finger curl on Jump frame (frame 35 = open, frame 46 = fist) & Toe bend
    bpy.context.scene.frame_set(35)
    bpy.context.view_layer.update()
    palm_open = (
        arm_obj.matrix_world @ arm_obj.pose.bones["L_Wrist"].head
        + arm_obj.matrix_world @ arm_obj.pose.bones["L_Finger_3a"].head
    ) * 0.5
    tip_dists_open = {
        f"L_Finger_{fn}c": (arm_obj.matrix_world @ arm_obj.pose.bones[f"L_Finger_{fn}c"].tail - palm_open).length
        for fn in range(1, 6)
    }
    toe_z_open = (arm_obj.matrix_world @ arm_obj.pose.bones["L_Toe"].tail).z

    bpy.context.scene.frame_set(46)  # idx 11: curl=1.0, toe=+25 deg
    bpy.context.view_layer.update()
    palm_closed = (
        arm_obj.matrix_world @ arm_obj.pose.bones["L_Wrist"].head
        + arm_obj.matrix_world @ arm_obj.pose.bones["L_Finger_3a"].head
    ) * 0.5
    tip_dists_closed = {
        f"L_Finger_{fn}c": (arm_obj.matrix_world @ arm_obj.pose.bones[f"L_Finger_{fn}c"].tail - palm_closed).length
        for fn in range(1, 6)
    }
    toe_z_up = (arm_obj.matrix_world @ arm_obj.pose.bones["L_Toe"].tail).z
    toe_head_up = (arm_obj.matrix_world @ arm_obj.pose.bones["L_Toe"].head).z

    bpy.context.scene.frame_set(52)  # idx 17: toe ~ -35 deg
    bpy.context.view_layer.update()
    toe_z_down = (arm_obj.matrix_world @ arm_obj.pose.bones["L_Toe"].tail).z
    toe_head_down = (arm_obj.matrix_world @ arm_obj.pose.bones["L_Toe"].head).z

    bpy.context.scene.frame_set(1)

    report = {
        "decomposition_purity": {
            "max_prerot_roll_deg": round(max_prerot_roll_deg, 5),
            "max_orig_swing_deg": round(max_orig_swing_deg, 5),
            "max_wrist_rot_swing_deg": round(max_wrot_swing_deg, 5),
            "max_wrist_roll_deg": round(max_wrist_roll_deg, 5),
            "max_helper_50pct_err_deg": round(max_helper_ratio_err_deg, 5),
        },
        "blender_vs_core_ik_eval_diff_mm_tc3_f15": eval_diff_mm,
        "finger_curl_palm_dist_m": {
            fn: {"open": round(tip_dists_open[fn], 4), "fist": round(tip_dists_closed[fn], 4)}
            for fn in tip_dists_open
        },
        "toe_bend_delta_z_m": {
            "up_25deg_tail_minus_head": round(toe_z_up - toe_head_up, 4),
            "down_35deg_tail_minus_head": round(toe_z_down - toe_head_down, 4),
        },
        "physics_zero_mode": phys_zero_audit,
        "physics_loop_mode": phys_loop_audit,
    }

    out_path = os.path.join(TEMPSCRIPTS, "anim_mapper_test_report.json")
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)

    return {"out_path": out_path, "report": report}


if __name__ in ("__main__", "__goh_bridge__"):
    RESULT = main()
