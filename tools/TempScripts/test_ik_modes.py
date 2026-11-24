import os
import sys
import bpy

ws = r"d:\Develop\GOH_ModernSkeleton"
sys.path.insert(0, os.path.join(ws, "tools", "PyScripts"))

from goh_ik_core import (
    CorePBIKSolver,
    IKConfig,
    IK_MODE_FULL_BODY,
    LogicalSkeleton,
    SUPPORTED_IK_MODES,
)

arm_obj = bpy.data.objects["GOH_Ref_Skeleton"]
skel = LogicalSkeleton(arm_obj)

# 1. Default & explicit full_body mode
solver_default = CorePBIKSolver(skel)
assert solver_default.ik_mode == IK_MODE_FULL_BODY == "full_body"
assert IK_MODE_FULL_BODY in SUPPORTED_IK_MODES

solver_cfg = CorePBIKSolver(skel, cfg=IKConfig(ik_mode="FULL_BODY"))
assert solver_cfg.ik_mode == "full_body"

inp = solver_default.rest_frame_input()
res_default = solver_default.solve_frame(inp)
res_explicit = solver_default.solve_frame(inp, ik_mode="full_body")
assert res_default.metrics == res_explicit.metrics

seq_res = solver_default.solve_sequence([inp, inp, inp], ik_mode="full_body")
assert len(seq_res) == 3

# 2. Invalid mode raises NotImplementedError
init_err = False
try:
    CorePBIKSolver(skel, ik_mode="unknown_mode")
except NotImplementedError:
    init_err = True
assert init_err

call_err = False
try:
    solver_default.solve_sequence([inp], ik_mode="unknown_mode")
except NotImplementedError:
    call_err = True
assert call_err

print("IK_MODE_TEST_OK", {"supported_modes": SUPPORTED_IK_MODES, "rest_l_wrist_err_mm": round(res_explicit.metrics["l_wrist_pos_err_mm"], 6)})
