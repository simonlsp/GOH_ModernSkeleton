import json
import os
import sys
import numpy as np

WS = r"d:\Develop\GOH_ModernSkeleton"
sys.path.insert(0, os.path.join(WS, "tools"))

from GOHAnimReader.goh_anim import COORD_SPACE_BLENDER, GOHAnim
from GOHTrajOpt import (
    MODE_JOINT_ANGLE,
    PureLogicalSkeleton,
    TrajOptConfig,
    solve_trajectory_opt,
)

with open(os.path.join(WS, "tools", "GOHTrajOpt", "skel_specs.json"), "r", encoding="utf-8") as f:
    specs = json.load(f)

run_path = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\animation\human\locomotion\anim_run_empty_all.anm"
up_path = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\animation\human\locomotion\sprint_gun_up\anim_sprint_gun_2hand_up.anm"

anm_run = GOHAnim(run_path, coord_space=COORD_SPACE_BLENDER, scale_m_per_unit=0.05)
anm_up = GOHAnim(up_path, coord_space=COORD_SPACE_BLENDER, scale_m_per_unit=0.05)

cfg = TrajOptConfig(mode=MODE_JOINT_ANGLE, fps=30.0)
report = {"anim_run_empty_all": {}, "anim_sprint_gun_2hand_up": {}}
keep_npz = "--keep-npz" in sys.argv

for key in ("v2_adult", "v2_small", "v2_small_skin"):
    skel = PureLogicalSkeleton.from_spec_dict(specs[key])
    out = solve_trajectory_opt(anm_run, skel, cfg=cfg)
    idx = skel.name_to_idx
    pos = out["pos_nodes"]
    pv_z = pos[:, idx["Pelvis"], 2]
    pv_z_d2 = np.max(np.abs(np.diff(pv_z, n=2))) * 1000.0 if len(pv_z) >= 3 else 0.0
    l_fz = pos[:, idx["L_Foot"], 2]
    r_fz = pos[:, idx["R_Foot"], 2]
    min_both_fz = np.minimum(l_fz, r_fz)
    ref_az = out["metrics"]["ref_ankle_z_m"]

    entry = dict(out["metrics"])
    entry["max_pelvis_z_d2_mm"] = round(float(pv_z_d2), 3)
    entry["max_stance_foot_above_ref_mm"] = round(float(np.max(min_both_fz - ref_az) * 1000.0), 3)
    entry["min_stance_foot_below_ref_mm"] = round(float(np.min(min_both_fz - ref_az) * 1000.0), 3)
    report["anim_run_empty_all"][key] = entry

    if keep_npz:
        npz_path = os.path.join(WS, "tools", "TempScripts", f"traj_opt_run_ja_{key}.npz")
        np.savez(npz_path, pos_nodes=out["pos_nodes"], q_nodes_wxyz=out["q_nodes_wxyz"], **out["extras"])

# Half-body overlay check on v2_small_skin
skel_small = PureLogicalSkeleton.from_spec_dict(specs["v2_small_skin"])
out_up = solve_trajectory_opt(anm_up, skel_small, cfg=cfg)
idx_s = skel_small.name_to_idx
pv_drift_mm = float(np.max(np.linalg.norm(out_up["pos_nodes"][:, idx_s["Pelvis"]] - skel_small.rest_heads[idx_s["Pelvis"]], axis=1)) * 1000.0)
ident = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
lower_rot_err = 0.0
for bname in ("Pelvis", "L_Thigh", "L_Knee", "L_Foot", "R_Thigh", "R_Knee", "R_Foot"):
    q_arr = out_up["q_nodes_wxyz"][:, idx_s[bname]]
    dots = np.clip(np.abs(np.sum(q_arr * ident[None, :], axis=1)), -1.0, 1.0)
    lower_rot_err = max(lower_rot_err, float(np.max(np.degrees(2.0 * np.arccos(dots)))))

up_entry = dict(out_up["metrics"])
up_entry["max_pelvis_pos_drift_mm"] = round(pv_drift_mm, 6)
up_entry["max_lower_rot_deg"] = round(lower_rot_err, 6)
report["anim_sprint_gun_2hand_up"]["v2_small_skin"] = up_entry

out_json = os.path.join(WS, "tools", "TempScripts", "traj_opt_joint_angle_report.json")
with open(out_json, "w", encoding="utf-8") as f:
    json.dump(report, f, ensure_ascii=False, indent=2)

print(json.dumps(report, ensure_ascii=False, indent=2))
