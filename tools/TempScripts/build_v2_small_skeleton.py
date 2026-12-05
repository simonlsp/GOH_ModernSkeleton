import json
import math
import os
import sys
import bpy
from mathutils import Vector

WS = r"d:\Develop\GOH_ModernSkeleton"
PYSCRIPTS = os.path.join(WS, "tools", "PyScripts")
if PYSCRIPTS not in sys.path:
    sys.path.insert(0, PYSCRIPTS)

import _rig_utils  # noqa: E402
import audit_goh_skeleton  # noqa: E402
import goh_anim_mapper  # noqa: E402
import goh_ik_core  # noqa: E402

# Target ratios from Models_20261117_BoneDist_Teen.csv ("均值")
TEEN_MEAN = {
    "hip_spacing": 0.363229,
    "shin_len": 0.998953,
    "torso_height": 0.905652,
    "shoulder_width": 0.511410,
    "upper_arm_len": 0.533994,
    "forearm_len": 0.526658,
    "palm_len": 0.172825,
    "palm_width": 0.119302,
    "finger_3a": 0.076097,
    "finger_3b": 0.057379,
}


def clear_scene():
    if bpy.context.mode != "OBJECT":
        bpy.ops.object.mode_set(mode="OBJECT")
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    for col in list(bpy.data.collections):
        bpy.data.collections.remove(col)
    bpy.ops.outliner.orphans_purge(do_recursive=True)


clear_scene()

vepley_pmx = os.path.join(
    WS, "20261117整理", "agf_weipulei_少前2少女", "GirlsFrontline VepleyDefault.pmx"
)
bpy.ops.mmd_tools.import_model(
    filepath=vepley_pmx,
    scale=0.08,
    rename_bones=True,
    use_underscore=True,
    dictionary="INTERNAL",
)

src_arm, src_meshes = _rig_utils.resolve_armature_and_meshes()
if bpy.context.mode != "OBJECT":
    bpy.ops.object.mode_set(mode="OBJECT")
bpy.ops.object.select_all(action="DESELECT")
src_arm.select_set(True)
bpy.context.view_layer.objects.active = src_arm
bpy.ops.object.mode_set(mode="EDIT")

eb_geom = {
    eb.name: (eb.head.copy(), eb.tail.copy(), float(eb.roll))
    for eb in src_arm.data.edit_bones
}
bpy.ops.object.mode_set(mode="OBJECT")

def bh(name: str) -> Vector:
    return eb_geom[name][0].copy()

def bt(name: str) -> Vector:
    return eb_geom[name][1].copy()

# Base positions (using L side and enforcing exact symmetry)
lb_h = bh("LowerBody")
ub_h = bh("UpperBody")
ub2_h = bh("UpperBody2")
nk_h = bh("Neck")
hd_h = bh("Head")

pelvis_h = Vector((0.0, lb_h.y, lb_h.z))
spine1_h = Vector((0.0, ub_h.y, ub_h.z))
spine2_h = Vector((0.0, ub2_h.y, ub2_h.z))
neck_h = Vector((0.0, nk_h.y, nk_h.z))
head_h = Vector((0.0, hd_h.y, hd_h.z))

l_thigh_h = bh("Leg_L")
l_knee_h = bh("Knee_L")
l_foot_h = bh("Ankle_L")
l_toe_h = bh("LegTipEX_L")
l_toe_t = bt("LegTipEX_L")

l_clav_h = bh("Shoulder_L")
l_sh_h = bh("Arm_L")
l_elb_h = bh("Elbow_L")
l_wri_h = bh("Wrist_L")
l_wri_t = bt("Wrist_L")

# Base thigh length T kept constant (analogous to V2 adult rule a)
T = (l_knee_h - l_thigh_h).length

# Rule b: hip spacing
target_hip_spacing = T * TEEN_MEAN["hip_spacing"]
dx_hip = 0.5 * target_hip_spacing - l_thigh_h.x
l_thigh_h.x += dx_hip
l_knee_h.x += dx_hip
l_foot_h.x += dx_hip
l_toe_h.x += dx_hip
l_toe_t.x += dx_hip

# Rule c: shin length (move Foot & Toe along Knee->Ankle direction)
target_shin_len = T * TEEN_MEAN["shin_len"]
u_shin = (l_foot_h - l_knee_h).normalized()
l_foot_h_new = l_knee_h + u_shin * target_shin_len
delta_foot = l_foot_h_new - l_foot_h
l_foot_h = l_foot_h_new
l_toe_h = l_toe_h + delta_foot
l_toe_t = l_toe_t + delta_foot

# Rule d: torso height (|Shoulder_mid - Thigh_mid|) via uniform scaling of Spine1 + Spine2
target_torso_h = T * TEEN_MEAN["torso_height"]
thigh_mid = Vector((0.0, l_thigh_h.y, l_thigh_h.z))
v_s1 = spine2_h - spine1_h
v_s2 = neck_h - spine2_h
v_s_total = v_s1 + v_s2
v_neck_to_sh_mid = Vector((0.0, l_sh_h.y - neck_h.y, l_sh_h.z - neck_h.z))

# Solve |spine1_h + k * v_s_total + v_neck_to_sh_mid - thigh_mid| == target_torso_h
base_vec = spine1_h + v_neck_to_sh_mid - thigh_mid
a_q = v_s_total.length_squared
b_q = 2.0 * base_vec.dot(v_s_total)
c_q = base_vec.length_squared - target_torso_h * target_torso_h
disc = max(0.0, b_q * b_q - 4.0 * a_q * c_q)
k_spine = (-b_q + math.sqrt(disc)) / (2.0 * a_q)

spine2_h_new = spine1_h + v_s1 * k_spine
neck_h_new = spine2_h_new + v_s2 * k_spine
delta_spine = neck_h_new - neck_h

spine2_h = spine2_h_new
neck_h = neck_h_new
head_h = head_h + delta_spine
head_t = head_h + Vector((0.0, 0.0, 0.12))  # Vertical +Z head pointer matching V2

l_clav_h = l_clav_h + delta_spine
l_sh_h = l_sh_h + delta_spine
l_elb_h = l_elb_h + delta_spine
l_wri_h = l_wri_h + delta_spine
l_wri_t = l_wri_t + delta_spine

# Finger raw points shifted by delta_spine
finger_map = [
    (1, ("Thumb0", "Thumb1", "Thumb2")),
    (2, ("IndexFinger1", "IndexFinger2", "IndexFinger3")),
    (3, ("MiddleFinger1", "MiddleFinger2", "MiddleFinger3")),
    (4, ("RingFinger1", "RingFinger2", "RingFinger3")),
    (5, ("LittleFinger1", "LittleFinger2", "LittleFinger3")),
]
l_fingers = {}
for fnum, (fa, fb, fc) in finger_map:
    segs = []
    for seg_c, src_p in zip(("a", "b", "c"), (fa, fb, fc)):
        fh, ft, froll = eb_geom[f"{src_p}_L"]
        segs.append([fh.copy() + delta_spine, ft.copy() + delta_spine, froll])
    l_fingers[fnum] = segs

# Rule e: shoulder width & clavicle
target_sh_w = T * TEEN_MEAN["shoulder_width"]
sh_x_new = 0.5 * target_sh_w
ratio_sh = sh_x_new / l_sh_h.x
dx_sh = sh_x_new - l_sh_h.x

v_clav_rel = l_clav_h - l_sh_h
l_sh_h.x = sh_x_new
l_elb_h.x += dx_sh
l_wri_h.x += dx_sh
l_wri_t.x += dx_sh
for fnum in l_fingers:
    for seg in l_fingers[fnum]:
        seg[0].x += dx_sh
        seg[1].x += dx_sh

l_clav_h = l_sh_h + v_clav_rel * ratio_sh

# Rule f: upper arm length
target_upper_arm = T * TEEN_MEAN["upper_arm_len"]
u_arm = (l_elb_h - l_sh_h).normalized()
l_elb_h_new = l_sh_h + u_arm * target_upper_arm
delta_elb = l_elb_h_new - l_elb_h
l_elb_h = l_elb_h_new
l_wri_h = l_wri_h + delta_elb
l_wri_t = l_wri_t + delta_elb
for fnum in l_fingers:
    for seg in l_fingers[fnum]:
        seg[0] = seg[0] + delta_elb
        seg[1] = seg[1] + delta_elb

# Rule g: forearm length
target_forearm = T * TEEN_MEAN["forearm_len"]
u_fore = (l_wri_h - l_elb_h).normalized()
l_wri_h_new = l_elb_h + u_fore * target_forearm
delta_wri = l_wri_h_new - l_wri_h
l_wri_h = l_wri_h_new
l_wri_t = l_wri_t + delta_wri
for fnum in l_fingers:
    for seg in l_fingers[fnum]:
        seg[0] = seg[0] + delta_wri
        seg[1] = seg[1] + delta_wri

# Rule h & i: palm length & palm width
target_palm_len = T * TEEN_MEAN["palm_len"]
target_palm_wid = T * TEEN_MEAN["palm_width"]

palm_mid_src = 0.25 * (
    l_fingers[2][0][0] + l_fingers[3][0][0] + l_fingers[4][0][0] + l_fingers[5][0][0]
)
e_long = (palm_mid_src - l_wri_h).normalized()
v_wid_raw = l_fingers[5][0][0] - l_fingers[2][0][0]
e_wid = (v_wid_raw - e_long * v_wid_raw.dot(e_long)).normalized()
e_norm = e_long.cross(e_wid).normalized()

palm_len_src = (palm_mid_src - l_wri_h).length
palm_wid_src = v_wid_raw.length
r_long = target_palm_len / palm_len_src
r_wid = target_palm_wid / palm_wid_src
r_norm = 0.5 * (r_long + r_wid)

def scale_in_palm_basis(pt: Vector) -> Vector:
    rel = pt - l_wri_h
    return (
        l_wri_h
        + e_long * (rel.dot(e_long) * r_long)
        + e_wid * (rel.dot(e_wid) * r_wid)
        + e_norm * (rel.dot(e_norm) * r_norm)
    )

l_wri_t = scale_in_palm_basis(l_wri_t)
for fnum in l_fingers:
    a_head_old = l_fingers[fnum][0][0].copy()
    a_head_new = scale_in_palm_basis(a_head_old)
    delta_f = a_head_new - a_head_old
    for seg in l_fingers[fnum]:
        seg[0] = seg[0] + delta_f
        seg[1] = seg[1] + delta_f

# Rule j: finger phalange lengths
target_f3a = T * TEEN_MEAN["finger_3a"]
target_f3b = T * TEEN_MEAN["finger_3b"]
f3a_src_len = (l_fingers[3][1][0] - l_fingers[3][0][0]).length
f3b_src_len = (l_fingers[3][2][0] - l_fingers[3][1][0]).length
k_fa = target_f3a / f3a_src_len
k_fb = target_f3b / f3b_src_len

for fnum, segs in l_fingers.items():
    d_a = segs[0][1] - segs[0][0]
    d_b = segs[1][1] - segs[1][0]
    d_c = segs[2][1] - segs[2][0]
    segs[0][1] = segs[0][0] + d_a * k_fa
    segs[1][0] = segs[0][1].copy()
    segs[1][1] = segs[1][0] + d_b * k_fb
    segs[2][0] = segs[1][1].copy()
    segs[2][1] = segs[2][0] + d_c * k_fb

# Anatomical placements for Breast_P and Butt_P (proportional to V2 on Vepley torso/pelvis)
scale_from_v2 = T / 0.4750819508709883
sp2_breast = spine2_h.lerp(neck_h, 0.45254)
l_breast_h = Vector((0.51588 * l_sh_h.x, -0.050, sp2_breast.z))
l_breast_t = l_breast_h + Vector((0.0, -0.060, 0.0))

l_butt_h = l_thigh_h + Vector((0.00488, 0.07535, -0.01700)) * scale_from_v2
l_butt_t = l_butt_h + Vector((0.0, 0.066, 0.0))

# Build clean standalone 70-bone armature (no Vepley mesh/materials/orphan data)
clear_scene()

arm_data = bpy.data.armatures.new("GOH_Ref_Skeleton")
arm_obj = bpy.data.objects.new("GOH_Ref_Skeleton", arm_data)
bpy.context.scene.collection.objects.link(arm_obj)
bpy.context.view_layer.objects.active = arm_obj
arm_obj.select_set(True)

bpy.ops.object.mode_set(mode="EDIT")

fwd = Vector((0.0, -1.0, 0.0))
up = Vector((0.0, 0.0, 1.0))

def mir(v: Vector) -> Vector:
    return Vector((-v.x, v.y, v.z))

l_th_dir = (l_knee_h - l_thigh_h).normalized()
l_kn_dir = (l_foot_h - l_knee_h).normalized()
l_arm_dir = (l_elb_h - l_sh_h).normalized()
l_fore_dir = (l_wri_h - l_elb_h).normalized()

specs = [
    ("Root", None, Vector((0.0, 0.0, 0.0)), Vector((0.0, 0.0, 0.2)), "align", fwd),
    ("Pelvis", "Root", pelvis_h, pelvis_h + Vector((0.0, 0.0, 0.05)), "align", fwd),
    ("M_Spine_1", "Pelvis", spine1_h, spine2_h, "align", fwd),
    ("M_Spine_2", "M_Spine_1", spine2_h, neck_h, "align", fwd),
    ("M_Neck", "M_Spine_2", neck_h, head_h, "align", fwd),
    ("M_Head", "M_Neck", head_h, head_t, "align", fwd),
]

for side in ("L", "R"):
    fn = (lambda v: v.copy()) if side == "L" else mir
    th_h = fn(l_thigh_h)
    kn_h = fn(l_knee_h)
    ft_h = fn(l_foot_h)
    to_h = fn(l_toe_h)
    to_t = fn(l_toe_t)
    # Match V2 clean horizontal toe length 0.06 m straight -Y
    to_t = Vector((to_h.x, to_h.y - 0.06, to_h.z))

    th_d = (kn_h - th_h).normalized()
    kn_d = (ft_h - kn_h).normalized()
    cl_h = fn(l_clav_h)
    sh_h = fn(l_sh_h)
    el_h = fn(l_elb_h)
    wr_h = fn(l_wri_h)
    wr_t = fn(l_wri_t)
    ar_d = (el_h - sh_h).normalized()
    fo_d = (wr_h - el_h).normalized()

    specs.extend([
        (f"{side}_Thigh_Helper", "Pelvis", th_h, th_h + th_d * 0.06, "align", fwd),
        (f"{side}_Butt_P", f"{side}_Thigh_Helper", fn(l_butt_h), fn(l_butt_t), "align", up),
        (f"{side}_Thigh_PreRot", "Pelvis", th_h, th_h + th_d * 0.09, "align", fwd),
        (f"{side}_Thigh", f"{side}_Thigh_PreRot", th_h, kn_h, "align", fwd),
        (f"{side}_Knee_Helper", f"{side}_Thigh", kn_h, kn_h + kn_d * 0.06, "align", fwd),
        (f"{side}_Knee", f"{side}_Thigh", kn_h, ft_h, "align", fwd),
        (f"{side}_Foot", f"{side}_Knee", ft_h, to_h, "align", up),
        (f"{side}_Toe", f"{side}_Foot", to_h, to_t, "align", up),
        (f"{side}_Breast_P", "M_Spine_2", fn(l_breast_h), fn(l_breast_t), "align", up),
        (f"{side}_Clavicle", "M_Spine_2", cl_h, sh_h, "align", up),
        (f"{side}_Shoulder_Helper", f"{side}_Clavicle", sh_h, sh_h + ar_d * 0.05, "align", up),
        (f"{side}_Shoulder_PreRot", f"{side}_Clavicle", sh_h, sh_h + ar_d * 0.075, "align", up),
        (f"{side}_Shoulder", f"{side}_Shoulder_PreRot", sh_h, el_h, "align", up),
        (f"{side}_Elbow_Helper", f"{side}_Shoulder", el_h, el_h + fo_d * 0.05, "align", up),
        (f"{side}_Elbow", f"{side}_Shoulder", el_h, wr_h, "align", up),
        (f"{side}_Wrist_Rot", f"{side}_Elbow", wr_h, wr_h + fo_d * 0.06, "align", up),
        (f"{side}_Wrist", f"{side}_Wrist_Rot", wr_h, wr_t, "align", up),
    ])

    for fnum, segs in l_fingers.items():
        p_name = f"{side}_Wrist"
        for seg_char, (fh, ft, froll) in zip(("a", "b", "c"), segs):
            tgt = f"{side}_Finger_{fnum}{seg_char}"
            if fnum == 1:
                if side == "L":
                    specs.append((tgt, p_name, fh.copy(), ft.copy(), "exact", froll))
                else:
                    specs.append((tgt, p_name, mir(fh), mir(ft), "mirror_l_thumb", f"L_Finger_1{seg_char}"))
            else:
                specs.append((tgt, p_name, fn(fh), fn(ft), "align", up))
            p_name = tgt

created_ebs = {}
for bname, pname, head, tail, roll_mode, roll_arg in specs:
    eb = arm_data.edit_bones.new(bname)
    eb.head = head
    eb.tail = tail
    eb.use_deform = True
    eb.use_connect = False
    if roll_mode == "align":
        eb.align_roll(roll_arg)
    elif roll_mode == "mirror_l_thumb":
        l_z = created_ebs[roll_arg].z_axis.copy()
        eb.align_roll(Vector((-l_z.x, l_z.y, l_z.z)))
    else:
        eb.roll = float(roll_arg)
    created_ebs[bname] = eb

for bname, pname, *_ in specs:
    if pname is not None:
        created_ebs[bname].parent = created_ebs[pname]

bpy.ops.object.mode_set(mode="OBJECT")
for pb in arm_obj.pose.bones:
    pb.rotation_mode = "QUATERNION"

# Audit 70 bones
audit_res = audit_goh_skeleton.audit_goh_skeleton(arm_obj, write_report=False)

# Verify normalized proportions against Models_20261117_BoneDist_Teen.csv ("均值")
def bh_final(n):
    return arm_obj.data.bones[n].head_local.copy()

def bt_final(n):
    return arm_obj.data.bones[n].tail_local.copy()

T_out = (bh_final("L_Knee") - bh_final("L_Thigh")).length
hm_out = 0.5 * (bh_final("L_Thigh") + bh_final("R_Thigh"))
sm_out = 0.5 * (bh_final("L_Shoulder") + bh_final("R_Shoulder"))
pm_out = 0.25 * (
    bh_final("L_Finger_2a") + bh_final("L_Finger_3a") + bh_final("L_Finger_4a") + bh_final("L_Finger_5a")
)
measured_ratios = {
    "thigh_len_m": round(T_out, 6),
    "hip_spacing": round((bh_final("L_Thigh") - bh_final("R_Thigh")).length / T_out, 6),
    "shin_len": round((bh_final("L_Foot") - bh_final("L_Knee")).length / T_out, 6),
    "torso_height": round((sm_out - hm_out).length / T_out, 6),
    "shoulder_width": round((bh_final("L_Shoulder") - bh_final("R_Shoulder")).length / T_out, 6),
    "upper_arm_len": round((bh_final("L_Elbow") - bh_final("L_Shoulder")).length / T_out, 6),
    "forearm_len": round((bh_final("L_Wrist") - bh_final("L_Elbow")).length / T_out, 6),
    "palm_len": round((pm_out - bh_final("L_Wrist")).length / T_out, 6),
    "palm_width": round((bh_final("L_Finger_5a") - bh_final("L_Finger_2a")).length / T_out, 6),
    "finger_3a": round((bh_final("L_Finger_3b") - bh_final("L_Finger_3a")).length / T_out, 6),
    "finger_3b": round((bh_final("L_Finger_3c") - bh_final("L_Finger_3b")).length / T_out, 6),
}
max_ratio_err = max(abs(measured_ratios[k] - TEEN_MEAN[k]) for k in TEEN_MEAN)

# Test IK + AnimMapper init & finger curl calibration
skel = goh_ik_core.LogicalSkeleton(arm_obj)
solver = goh_ik_core.CorePBIKSolver(skel)
rest_ik = solver.solve_frame(solver.rest_frame_input())
mapper = goh_anim_mapper.FullBodyAnimMapper(skel)
mapped = mapper.map_sequence([rest_ik], [goh_anim_mapper.EndEffectorExtras()])

# Save GOH_Ref_Skeleton_V2_Small.blend
out_blend = os.path.join(WS, "assets", "GOH_Ref_Skeleton_V2_Small.blend")
bpy.ops.wm.save_as_mainfile(filepath=out_blend)

report = {
    "saved_blend": out_blend,
    "file_size_bytes": os.path.getsize(out_blend),
    "measured_ratios": measured_ratios,
    "target_ratios": TEEN_MEAN,
    "max_ratio_err": round(max_ratio_err, 8),
    "key_heights_m": {
        "pelvis_z": round(float(bh_final("Pelvis").z), 6),
        "thigh_z": round(float(bh_final("L_Thigh").z), 6),
        "foot_z": round(float(bh_final("L_Foot").z), 6),
        "toe_z": round(float(bh_final("L_Toe").z), 6),
        "shoulder_z": round(float(bh_final("L_Shoulder").z), 6),
        "head_z": round(float(bh_final("M_Head").z), 6),
        "head_tail_z": round(float(bt_final("M_Head").z), 6),
    },
    "audit": {
        "bones_count": audit_res["bones_count"],
        "hierarchy_exact_match": audit_res["hierarchy_exact_match"],
        "issues": audit_res["issues"],
        "center_skew": audit_res["center_skew"],
        "symmetry_warnings": audit_res["symmetry_warnings"],
        "coincidence_warnings": audit_res["coincidence_warnings"],
        "min_bone_length": audit_res["min_bone_length"],
    },
    "ik_rest_metrics": {k: round(float(v), 6) for k, v in rest_ik.metrics.items()},
    "finger_curl_axes": {
        side: {
            f"{fnum}{seg}": {
                "axis": [round(float(v), 3) for v in mapper.finger_template.phalanx_axes[f"{side}_Finger_{fnum}{seg}"][0]],
                "max_deg": mapper.finger_template.phalanx_axes[f"{side}_Finger_{fnum}{seg}"][1],
            }
            for fnum in range(1, 6)
            for seg in ("a", "b", "c")
        }
        for side in ("L", "R")
    },
    "anim_mapper_max_decomp_err_deg": round(mapped[0]["max_decomp_err_deg"], 6),
}

report_path = os.path.join(WS, "tools", "TempScripts", "v2_small_build_report.json")
with open(report_path, "w", encoding="utf-8") as f:
    json.dump(report, f, ensure_ascii=False, indent=2)

RESULT = report
