import importlib
import math
import os
import sys
import bpy
from mathutils import Vector

WORKSPACE = globals().get("WORKSPACE") or r"d:\Develop\GOH_NEW_SKE"
sys.path.insert(0, os.path.join(WORKSPACE, "tools", "PyScripts"))
sys.path.insert(0, os.path.join(WORKSPACE, "tools", "TempScripts"))

import goh_ik_core  # noqa: E402
import goh_anim_mapper  # noqa: E402
importlib.reload(goh_ik_core)
importlib.reload(goh_anim_mapper)

arm_obj = bpy.data.objects["GOH_Ref_Skeleton"]
cfg = goh_anim_mapper.AnimMapperConfig(fps=30.0, physics_boundary_mode="loop")
tmpl = goh_anim_mapper.calibrate_finger_curl_template(arm_obj, cfg)

# Print Left & Right finger probed axes
finger_summary = {}
for k, (ax, ang) in sorted(tmpl.phalanx_axes.items()):
    finger_summary[k] = {"axis": [round(v, 1) for v in ax], "max_deg": ang}
    if k in tmpl.splay_axes:
        sax, sang = tmpl.splay_axes[k]
        finger_summary[k]["splay_axis"] = [round(v, 1) for v in sax]
        finger_summary[k]["splay_deg"] = sang

# Test smooth periodic loop (48 frames, phase = 2*pi*i/48, smooth sin/cos)
n = 48
m_pos = [Vector((0.0, 0.0, 1.43 + 0.05 * math.sin(2.0 * math.pi * i / n))) for i in range(n)]
from mathutils import Quaternion  # noqa: E402
ident = Quaternion((1.0, 0.0, 0.0, 0.0))
m_rot = [ident.copy() for _ in range(n)]
defs = goh_anim_mapper._solve_spring_ball_stick_bone(
    mount_positions=m_pos,
    mount_world_rots=m_rot,
    bone_rest_dir_local=Vector((0.0, -1.0, 0.0)),
    bone_length=0.08,
    freq_hz=3.5,
    damping_ratio=0.35,
    max_deflection_deg=25.0,
    fps=30.0,
    mode="loop",
    fade_seconds=0.35,
    substeps=4,
    loop_passes=4,
)
seam_step = goh_ik_core.quat_angle_deg(defs[-1], defs[0])
step_0_1 = goh_ik_core.quat_angle_deg(defs[0], defs[1])

RESULT = {
    "loop_smooth_seam_step_deg": round(seam_step, 4),
    "loop_smooth_step_0_1_deg": round(step_0_1, 4),
    "finger_template_sample_L": {k: v for k, v in finger_summary.items() if k.startswith("L_")},
    "finger_template_sample_R": {k: v for k, v in finger_summary.items() if k.startswith("R_")},
}
