"""Run TC0-TC6 diagnostic tests on CorePBIKSolver in Blender 5.2."""

import importlib
import json
import math
import os
import sys
import bpy
from mathutils import Quaternion, Vector

WORKSPACE = globals().get("WORKSPACE") or r"d:\Develop\GOH_NEW_SKE"
PYSCRIPTS = os.path.join(WORKSPACE, "tools", "PyScripts")
if PYSCRIPTS not in sys.path:
    sys.path.insert(0, PYSCRIPTS)

import goh_ik_core  # noqa: E402
importlib.reload(goh_ik_core)
from goh_ik_core import (  # noqa: E402
    CorePBIKSolver,
    IKConfig,
    IKFrameInput,
    LogicalSkeleton,
    apply_logical_result_to_pose,
    project_joint_limit,
    quat_angle_deg,
    signed_twist_angle,
    swing_twist_decompose,
)


def q_axis_deg(axis_xyz, deg: float) -> Quaternion:
    return Quaternion(Vector(axis_xyz).normalized(), math.radians(deg))


def copy_inp(base: IKFrameInput) -> IKFrameInput:
    return IKFrameInput(
        pelvis_pos=base.pelvis_pos.copy(),
        pelvis_rot=base.pelvis_rot.copy(),
        spine2_rot=base.spine2_rot.copy(),
        head_rot=base.head_rot.copy(),
        l_wrist_pos=base.l_wrist_pos.copy(),
        l_wrist_rot=base.l_wrist_rot.copy(),
        r_wrist_pos=base.r_wrist_pos.copy(),
        r_wrist_rot=base.r_wrist_rot.copy(),
        l_foot_pos=base.l_foot_pos.copy(),
        l_foot_rot=base.l_foot_rot.copy(),
        r_foot_pos=base.r_foot_pos.copy(),
        r_foot_rot=base.r_foot_rot.copy(),
    )


def build_test_cases(solver: CorePBIKSolver):
    base = solver.rest_frame_input()
    arm_len = solver.skel.limb_triplets[0][4]
    l_sh_head = solver.skel.nodes[solver.skel.name_to_idx["L_Shoulder"]].rest_head
    r_sh_head = solver.skel.nodes[solver.skel.name_to_idx["R_Shoulder"]].rest_head

    cases = []

    # TC0: Rest Pose Sanity (1 frame)
    cases.append(("TC0_RestSanity", [copy_inp(base)]))

    # TC1: Deep Squat (24 frames) - Pelvis descends 35 cm & pitches slightly forward (-Y), feet planted!
    tc1 = []
    for i in range(24):
        t = 0.5 * (1.0 - math.cos(2.0 * math.pi * i / 23.0))  # 0 -> 1 -> 0
        f = copy_inp(base)
        f.pelvis_pos = base.pelvis_pos + Vector((0.0, 0.06 * t, -0.35 * t))
        # Forward pitch around +X (Left)
        q_lean = q_axis_deg((1, 0, 0), 15.0 * t)
        f.pelvis_rot = q_lean
        f.spine2_rot = q_axis_deg((1, 0, 0), 22.0 * t)
        f.head_rot = q_axis_deg((1, 0, 0), 5.0 * t)
        # Hands counterbalance slightly forward (-Y)
        f.l_wrist_pos = base.l_wrist_pos + Vector((-0.05 * t, -0.25 * t, -0.15 * t))
        f.r_wrist_pos = base.r_wrist_pos + Vector((0.05 * t, -0.25 * t, -0.15 * t))
        tc1.append(f)
    cases.append(("TC1_DeepSquat", tc1))

    # TC2: Overhead & Far Reach (30 frames) - Tests Clavicle + Spine2/Pelvis relaxation + Soft-IK
    tc2 = []
    for i in range(30):
        t = math.sin(math.pi * i / 29.0)
        f = copy_inp(base)
        # Left arm reaches high overhead & slightly past rest reach (tests Clavicle + Spine2 + Soft-IK)
        f.l_wrist_pos = base.l_wrist_pos.lerp(l_sh_head + Vector((0.08, -0.10, arm_len + 0.05)), t)
        f.l_wrist_rot = q_axis_deg((0, 1, 0), -110.0 * t)
        # Right arm reaches straight forward past arm_len (+Z rotation turns -X toward -Y forward!)
        f.r_wrist_pos = base.r_wrist_pos.lerp(r_sh_head + Vector((0.02, -(arm_len + 0.06), -0.05)), t)
        f.r_wrist_rot = q_axis_deg((0, 0, 1), 85.0 * t)
        tc2.append(f)
    cases.append(("TC2_OverheadFarReach", tc2))

    # TC3: Cross-Body Reach & High Twist (30 frames)
    tc3 = []
    for i in range(30):
        t = math.sin(math.pi * i / 29.0)
        f = copy_inp(base)
        # Left hand reaches across chest toward right shoulder + 110 deg pronation/supination twist
        f.l_wrist_pos = base.l_wrist_pos.lerp(r_sh_head + Vector((0.05, -0.22, -0.05)), t)
        f.l_wrist_rot = q_axis_deg((1, 0, 0), 40.0 * t) @ q_axis_deg((0, 1, 0), 110.0 * t)
        # Right hand reaches behind hip
        f.r_wrist_pos = base.r_wrist_pos.lerp(base.pelvis_pos + Vector((-0.18, 0.16, 0.05)), t)
        f.r_wrist_rot = q_axis_deg((0, 0, 1), -60.0 * t)
        tc3.append(f)
    cases.append(("TC3_CrossBodyTwist", tc3))

    # TC4: Foot Yaw Turnout + Step Cycle (48 frames) - Tests Thigh-Foot yaw sharing & Warm Start
    tc4 = []
    for i in range(48):
        ph = 2.0 * math.pi * i / 47.0
        s = math.sin(ph)
        f = copy_inp(base)
        # Left foot steps forward/up & yaws outward (+Z = 40 deg!)
        lift_l = max(0.0, math.sin(ph))
        lift_r = max(0.0, -math.sin(ph))
        f.l_foot_pos = base.l_foot_pos + Vector((0.04 * lift_l, -0.22 * s, 0.12 * lift_l))
        f.l_foot_rot = q_axis_deg((0, 0, 1), 40.0 * max(0.0, s)) @ q_axis_deg((1, 0, 0), -18.0 * lift_l)
        f.r_foot_pos = base.r_foot_pos + Vector((-0.04 * lift_r, 0.22 * s, 0.12 * lift_r))
        f.r_foot_rot = q_axis_deg((0, 0, 1), -40.0 * max(0.0, -s))
        f.pelvis_pos = base.pelvis_pos + Vector((0.03 * s, -0.04 * abs(s), -0.04))
        tc4.append(f)
    cases.append(("TC4_FootYawWalk", tc4))

    # TC5: Head Look-Around + Torso Twist (30 frames)
    tc5 = []
    for i in range(30):
        ph = 2.0 * math.pi * i / 29.0
        f = copy_inp(base)
        f.spine2_rot = q_axis_deg((0, 0, 1), 25.0 * math.sin(ph)) @ q_axis_deg((1, 0, 0), 12.0 * math.cos(ph))
        f.head_rot = q_axis_deg((0, 0, 1), 65.0 * math.sin(ph)) @ q_axis_deg((0, 1, 0), 22.0 * math.sin(2.0 * ph))
        tc5.append(f)
    cases.append(("TC5_HeadSpineTwist", tc5))

    # TC6: Contradictory / Impossible Target Stress Test (20 frames)
    tc6 = []
    for i in range(20):
        t = i / 19.0
        f = copy_inp(base)
        # 25 cm beyond max arm reach AND 180 deg opposing rotation
        f.l_wrist_pos = l_sh_head + Vector((arm_len + 0.25, -0.10, 0.20 * t))
        f.l_wrist_rot = q_axis_deg((0, 1, 0), 180.0)
        f.r_foot_pos = base.r_foot_pos + Vector((-0.30, -0.80, 0.60))  # Far unreachable leg target
        f.r_foot_rot = q_axis_deg((1, 0, 0), 170.0)
        tc6.append(f)
    cases.append(("TC6_ImpossibleTarget", tc6))

    return cases


def evaluate_case(solver: CorePBIKSolver, name: str, frames, results, arm_obj, start_frame: int):
    skel = solver.skel
    depsgraph = bpy.context.evaluated_depsgraph_get()

    max_metrics = {}
    blender_wrist_err_mm = 0.0
    blender_foot_err_mm = 0.0
    blender_head_err_deg = 0.0
    knee_neg_bend_count = 0
    elbow_neg_bend_count = 0
    limit_viol_deg = 0.0
    max_frame_jump_deg = 0.0
    thigh_yaw_at_40deg_foot = 0.0

    for fi, (inp, res) in enumerate(zip(frames, results)):
        for k, v in res.metrics.items():
            max_metrics[k] = max(max_metrics.get(k, 0.0), abs(v))

        # Check joint limit compliance & hinge directions
        for node in skel.nodes:
            if node.parent_idx is None:
                continue
            q_rel = (res.rotations[node.parent_idx].inverted() @ res.rotations[node.index]).normalized()
            q_clamped = project_joint_limit(q_rel, node.anat_basis, node.limit)
            diff_deg = math.degrees(q_rel.rotation_difference(q_clamped).angle)
            if diff_deg > limit_viol_deg:
                limit_viol_deg = diff_deg

            if node.name in ("L_Knee", "R_Knee", "L_Elbow", "R_Elbow"):
                q_b = node.anat_basis.to_quaternion().normalized()
                q_anat = (q_b.inverted() @ q_rel @ q_b).normalized()
                _, q_flex = swing_twist_decompose(q_anat, Vector((1, 0, 0)))
                ang_deg = math.degrees(signed_twist_angle(q_flex, Vector((1, 0, 0))))
                if ang_deg < -0.5:
                    if "Knee" in node.name:
                        knee_neg_bend_count += 1
                    else:
                        elbow_neg_bend_count += 1

        if name == "TC4_FootYawWalk":
            lt_i = skel.name_to_idx["L_Thigh"]
            lt_node = skel.nodes[lt_i]
            q_rel_lt = (res.rotations[lt_node.parent_idx].inverted() @ res.rotations[lt_i]).normalized()
            _, qt = swing_twist_decompose(q_rel_lt, Vector((0, 0, -1)))
            yaw_deg = abs(math.degrees(signed_twist_angle(qt, Vector((0, 0, 1)))))
            thigh_yaw_at_40deg_foot = max(thigh_yaw_at_40deg_foot, yaw_deg)

        if fi > 0:
            for ni in range(len(skel.nodes)):
                jump = quat_angle_deg(results[fi - 1].rotations[ni], res.rotations[ni])
                if jump > max_frame_jump_deg:
                    max_frame_jump_deg = jump

        # Apply to Blender Pose & verify actual Blender evaluated bone world positions!
        bf = start_frame + fi
        apply_logical_result_to_pose(skel, res, frame_idx=bf)
        if fi in (0, len(frames) // 2, len(frames) - 1):
            bpy.context.view_layer.update()
            pb_lw = arm_obj.pose.bones["L_Wrist"]
            pb_rw = arm_obj.pose.bones["R_Wrist"]
            pb_lf = arm_obj.pose.bones["L_Foot"]
            pb_rf = arm_obj.pose.bones["R_Foot"]
            pb_hd = arm_obj.pose.bones["M_Head"]
            blender_wrist_err_mm = max(
                blender_wrist_err_mm,
                (arm_obj.matrix_world @ pb_lw.head - inp.l_wrist_pos).length * 1000.0,
                (arm_obj.matrix_world @ pb_rw.head - inp.r_wrist_pos).length * 1000.0,
            )
            blender_foot_err_mm = max(
                blender_foot_err_mm,
                (arm_obj.matrix_world @ pb_lf.head - inp.l_foot_pos).length * 1000.0,
                (arm_obj.matrix_world @ pb_rf.head - inp.r_foot_pos).length * 1000.0,
            )
            q_hd_rest = pb_hd.bone.matrix_local.to_quaternion().normalized()
            q_hd_cur = (arm_obj.matrix_world @ pb_hd.matrix).to_quaternion().normalized()
            q_hd_tgt = (inp.head_rot @ q_hd_rest).normalized()
            blender_head_err_deg = max(
                blender_head_err_deg,
                quat_angle_deg(q_hd_cur, q_hd_tgt),
            )

    summary = {
        "frames": len(frames),
        "frame_range": [start_frame, start_frame + len(frames) - 1],
        "max_metrics": {k: round(v, 3) for k, v in max_metrics.items()},
        "blender_eval_wrist_err_mm": round(blender_wrist_err_mm, 3),
        "blender_eval_foot_err_mm": round(blender_foot_err_mm, 3),
        "blender_eval_head_err_deg": round(blender_head_err_deg, 3),
        "limit_violation_deg": round(limit_viol_deg, 4),
        "knee_neg_bend_count": knee_neg_bend_count,
        "elbow_neg_bend_count": elbow_neg_bend_count,
        "max_frame_jump_deg": round(max_frame_jump_deg, 2),
    }
    if name == "TC4_FootYawWalk":
        summary["max_l_thigh_yaw_deg"] = round(thigh_yaw_at_40deg_foot, 2)
    return summary


def main():
    arm_obj = bpy.data.objects.get("GOH_Ref_Skeleton")
    if arm_obj is None:
        raise RuntimeError("GOH_Ref_Skeleton not found in scene.")

    # Clear previous animation data for a clean test bake
    if arm_obj.animation_data:
        arm_obj.animation_data_clear()

    cfg = IKConfig()
    skel = LogicalSkeleton(arm_obj, cfg)
    solver = CorePBIKSolver(skel, cfg)
    cases = build_test_cases(solver)

    report = {}
    cur_frame = 1
    for cname, frames in cases:
        results = solver.solve_sequence(frames)
        report[cname] = evaluate_case(solver, cname, frames, results, arm_obj, cur_frame)
        cur_frame += len(frames) + 5

    bpy.context.scene.frame_start = 1
    bpy.context.scene.frame_end = cur_frame - 5
    bpy.context.scene.frame_set(1)

    out_path = os.path.join(WORKSPACE, "tools", "TempScripts", "ik_core_test_report.json")
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)

    return {"out_path": out_path, "report": report}


if __name__ in ("__main__", "__goh_bridge__"):
    RESULT = main()
