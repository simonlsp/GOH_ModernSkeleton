import json
import os
import sys
import numpy as np

WS = r"d:\Develop\GOH_ModernSkeleton"
sys.path.insert(0, os.path.join(WS, "tools"))

from GOHAnimReader.goh_anim import COORD_SPACE_BLENDER, GOHAnim
from GOHTrajOpt import PureLogicalSkeleton, TrajOptConfig, solve_trajectory_opt

with open(os.path.join(WS, "tools", "GOHTrajOpt", "skel_specs.json"), "r", encoding="utf-8") as f:
    specs = json.load(f)

anm_path = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\animation\human\cannon_small_charger2_reload.anm"
anm = GOHAnim(anm_path, coord_space=COORD_SPACE_BLENDER, scale_m_per_unit=0.05)

cfg = TrajOptConfig(fps=30.0)
summary = {}
keep_npz = "--keep-npz" in sys.argv

for key in ("v2_adult", "v2_small", "v2_small_skin"):
    skel = PureLogicalSkeleton.from_spec_dict(specs[key])
    out = solve_trajectory_opt(anm, skel, cfg=cfg)
    if keep_npz:
        npz_path = os.path.join(WS, "tools", "TempScripts", f"traj_opt_cannon_{key}.npz")
        np.savez(
            npz_path,
            pos_nodes=out["pos_nodes"],
            q_nodes_wxyz=out["q_nodes_wxyz"],
            **out["extras"],
        )
    summary[key] = out["metrics"]
    print(f"=== {key} ===")
    print(json.dumps(out["metrics"], ensure_ascii=False, indent=2))

with open(os.path.join(WS, "tools", "TempScripts", "traj_opt_cannon_report.json"), "w", encoding="utf-8") as f:
    json.dump(summary, f, ensure_ascii=False, indent=2)
