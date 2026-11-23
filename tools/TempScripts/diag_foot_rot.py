import os
import sys
import math
import bpy
from mathutils import Quaternion, Vector

ws = r"d:\Develop\GOH_ModernSkeleton"
sys.path.insert(0, os.path.join(ws, "tools"))
sys.path.insert(0, os.path.join(ws, "tools", "PyScripts"))

from GOHAnimReader import extract_ik_sequence_from_anm, GOHAnim, COORD_SPACE_BLENDER
from goh_ik_core import CorePBIKSolver, LogicalSkeleton, quat_angle_deg

arm_obj = bpy.data.objects["GOH_Ref_Skeleton"]
skel = LogicalSkeleton(arm_obj)
run_anm = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\animation\human\locomotion\anim_run_empty_all.anm"

anm = GOHAnim(run_anm, coord_space=COORD_SPACE_BLENDER, scale_m_per_unit=0.05)
ik_inputs, _ = extract_ik_sequence_from_anm(run_anm, target_skel=skel)
solver = CorePBIKSolver(skel)
ik_results = solver.solve_sequence(ik_inputs)

inp0 = ik_inputs[0]
res0 = ik_results[0]
print("=== Frame 0 (Blender frame 1) ===")
print("metrics:", {k: round(v, 4) for k, v in res0.metrics.items()})
for side in ("l", "r"):
    bone = f"{side.upper()}_Foot"
    idx = skel.name_to_idx[bone]
    q_in = getattr(inp0, f"{side}_foot_rot")
    q_out = res0.rotations[idx]
    diff_deg = quat_angle_deg(q_in, q_out)
    # Check raw anm local axes of foot3l/foot3r at frame 0 in blender space
    anm_bone = f"foot3{side}"
    q_anm_wxyz = (anm.get_global_rot(anm_bone)[0][3], *anm.get_global_rot(anm_bone)[0][:3])
    m_anm = Quaternion(q_anm_wxyz).to_matrix()
    print(f"{bone}: input_delta_euler_deg={[round(math.degrees(a),2) for a in q_in.to_euler()]}")
    print(f"{bone}: solved_delta_euler_deg={[round(math.degrees(a),2) for a in q_out.to_euler()]} | angle(in, out)={diff_deg:.2f} deg")
    print(f"{anm_bone} blender world axes: X={[round(x,2) for x in m_anm.col[0]]}, Y={[round(x,2) for x in m_anm.col[1]]}, Z={[round(x,2) for x in m_anm.col[2]]}")
    # Also check evaluated posebone in Blender scene at frame 1
    bpy.context.scene.frame_set(1)
    pb_ft = arm_obj.pose.bones[bone]
    m_pb = (arm_obj.matrix_world @ pb_ft.matrix).to_3x3().normalized()
    fwd_pb = m_pb @ Vector((0, 1, 0))  # Foot rest head->tail is ~forward/down
    print(f"Blender evaluated {bone} world Y(bone_dir)={[round(x,2) for x in m_pb.col[1]]}, X={[round(x,2) for x in m_pb.col[0]]}, Z={[round(x,2) for x in m_pb.col[2]]}")
