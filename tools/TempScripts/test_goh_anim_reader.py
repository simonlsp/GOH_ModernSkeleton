import os
import sys
import numpy as np

ws = r"d:\Develop\GOH_ModernSkeleton"
sys.path.insert(0, os.path.join(ws, "tools"))

from GOHAnimReader import GOHAnim, COORD_SPACE_BLENDER, COORD_SPACE_LEGACY_GOH, COORD_SPACE_Z_UP_RH

idle_path = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\anim_idle_02.anm"
run_path = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\animation\human\locomotion\anim_run_empty_all.anm"
sprint_up_path = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\animation\human\locomotion\sprint_gun_up\anim_sprint_gun_2hand_up.anm"
legacy_path = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\animation\human\stand_down.anm"

# 1. Read sparse 0x60001 anim_idle_02.anm in all 3 spaces
anm_zup = GOHAnim(idle_path, coord_space=COORD_SPACE_Z_UP_RH)
anm_leg = GOHAnim(idle_path, coord_space=COORD_SPACE_LEGACY_GOH)
anm_bld = GOHAnim(idle_path, coord_space=COORD_SPACE_BLENDER, scale_m_per_unit=0.05)

assert anm_zup.has_full_body()
assert not np.isnan(anm_zup.Pos).any() and not np.isnan(anm_zup.Rot).any()
p_zup = anm_zup.get_global_pos("body")[0]
p_leg = anm_leg.get_global_pos("body")[0]
p_bld = anm_bld.get_global_pos("body")[0]
assert np.allclose(p_leg, [p_zup[0], p_zup[1], -p_zup[2]], atol=1e-4)
assert np.allclose(p_bld, np.array([p_zup[1], -p_zup[0], p_zup[2]]) * 0.05, atol=1e-4)

# 2. Read full-body 0x60000 run clip & upper-body-only clip
anm_run = GOHAnim(run_path, coord_space=COORD_SPACE_BLENDER)
assert anm_run.has_full_body() and anm_run.FrameCount == 37
anm_up = GOHAnim(sprint_up_path, coord_space=COORD_SPACE_BLENDER)
assert not anm_up.has_full_body() and anm_up.FrameCount == 94

# 3. Round-trip write & re-read check
tmp_anm = os.path.join(ws, "tools", "TempScripts", "test_roundtrip_run.anm")
anm_run.write(tmp_anm)
anm_run2 = GOHAnim(tmp_anm, coord_space=COORD_SPACE_BLENDER)
max_pos_diff = float(np.max(np.abs(anm_run.Pos - anm_run2.Pos)))
max_rot_dot = float(np.min(np.abs(np.sum(anm_run.Rot * anm_run2.Rot, axis=-1))))
assert max_pos_diff < 1e-4, f"Roundtrip pos diff too large: {max_pos_diff}"
assert max_rot_dot > 0.99999, f"Roundtrip rot dot too low: {max_rot_dot}"

# 4. Verify NotImplementedError on legacy 0x40000 file
legacy_raised = False
try:
    GOHAnim(legacy_path)
except NotImplementedError:
    legacy_raised = True
assert legacy_raised

print(
    "GOHAnimReader_OK",
    {
        "idle_frames": anm_zup.FrameCount,
        "body_zup_f0": [round(float(x), 3) for x in p_zup],
        "body_blender_f0": [round(float(x), 4) for x in p_bld],
        "roundtrip_max_pos_diff_m": round(max_pos_diff, 7),
        "roundtrip_min_rot_dot": round(max_rot_dot, 7),
        "legacy_0x40000_rejected": legacy_raised,
    },
)
