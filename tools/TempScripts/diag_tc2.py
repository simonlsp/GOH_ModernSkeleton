import importlib
import os
import sys
import bpy

WORKSPACE = globals().get("WORKSPACE") or r"d:\Develop\GOH_NEW_SKE"
sys.path.insert(0, os.path.join(WORKSPACE, "tools", "PyScripts"))
sys.path.insert(0, os.path.join(WORKSPACE, "tools", "TempScripts"))

import goh_ik_core  # noqa: E402
importlib.reload(goh_ik_core)
import test_ik_core  # noqa: E402
importlib.reload(test_ik_core)

arm_obj = bpy.data.objects["GOH_Ref_Skeleton"]
cfg = goh_ik_core.IKConfig()
skel = goh_ik_core.LogicalSkeleton(arm_obj, cfg)
solver = goh_ik_core.CorePBIKSolver(skel, cfg)
cases = dict(test_ik_core.build_test_cases(solver))

res_tc2 = solver.solve_sequence(cases["TC2_OverheadFarReach"])
jumps = []
for f in range(1, len(res_tc2)):
    for n in skel.nodes:
        ang = goh_ik_core.quat_angle_deg(res_tc2[f - 1].rotations[n.index], res_tc2[f].rotations[n.index])
        if ang > 25.0:
            jumps.append({"frame": f, "node": n.name, "jump_deg": round(ang, 2)})

# Also check without temporal smoothing
cfg_nosm = goh_ik_core.IKConfig(enable_temporal_smoothing=False)
solver_nosm = goh_ik_core.CorePBIKSolver(skel, cfg_nosm)
res_nosm = solver_nosm.solve_sequence(cases["TC2_OverheadFarReach"])
jumps_nosm = []
for f in range(1, len(res_nosm)):
    for n in skel.nodes:
        ang = goh_ik_core.quat_angle_deg(res_nosm[f - 1].rotations[n.index], res_nosm[f].rotations[n.index])
        if ang > 25.0:
            jumps_nosm.append({"frame": f, "node": n.name, "jump_deg": round(ang, 2)})

RESULT = {"jumps_with_smooth": jumps, "jumps_no_smooth": jumps_nosm}
