"""Audit a 70-bone GOH skeleton for hierarchy, constraints/locks, symmetry, and joint continuity."""

import json
import os
import sys
import bpy

_DIR = (
    os.path.dirname(os.path.abspath(__file__))
    if "__file__" in globals()
    else os.path.join(globals().get("WORKSPACE") or r"d:\Develop\GOH_NEW_SKE", "tools", "PyScripts")
)
if _DIR not in sys.path:
    sys.path.insert(0, _DIR)

from _rig_utils import get_bridge_args, resolve_armature_and_meshes  # noqa: E402


def build_expected_parents() -> dict[str, str | None]:
    expected: dict[str, str | None] = {
        "Root": None,
        "Pelvis": "Root",
        "M_Spine_1": "Pelvis",
        "M_Spine_2": "M_Spine_1",
        "M_Neck": "M_Spine_2",
        "M_Head": "M_Neck",
    }
    for s in ("L", "R"):
        expected.update({
            f"{s}_Thigh_Helper": "Pelvis",
            f"{s}_Butt_P": f"{s}_Thigh_Helper",
            f"{s}_Thigh_PreRot": "Pelvis",
            f"{s}_Thigh": f"{s}_Thigh_PreRot",
            f"{s}_Knee_Helper": f"{s}_Thigh",
            f"{s}_Knee": f"{s}_Thigh",
            f"{s}_Foot": f"{s}_Knee",
            f"{s}_Toe": f"{s}_Foot",
            f"{s}_Breast_P": "M_Spine_2",
            f"{s}_Clavicle": "M_Spine_2",
            f"{s}_Shoulder_Helper": f"{s}_Clavicle",
            f"{s}_Shoulder_PreRot": f"{s}_Clavicle",
            f"{s}_Shoulder": f"{s}_Shoulder_PreRot",
            f"{s}_Elbow_Helper": f"{s}_Shoulder",
            f"{s}_Elbow": f"{s}_Shoulder",
            f"{s}_Wrist_Rot": f"{s}_Elbow",
            f"{s}_Wrist": f"{s}_Wrist_Rot",
        })
        for fnum in range(1, 6):
            expected[f"{s}_Finger_{fnum}a"] = f"{s}_Wrist"
            expected[f"{s}_Finger_{fnum}b"] = f"{s}_Finger_{fnum}a"
            expected[f"{s}_Finger_{fnum}c"] = f"{s}_Finger_{fnum}b"
    return expected


def audit_goh_skeleton(arm_obj: bpy.types.Object, write_report: bool = False) -> dict:
    """Validate 70-bone hierarchy, zero constraints/locks, L/R mirror symmetry, and joint coincidences."""
    arm = arm_obj.data
    expected = build_expected_parents()
    actual_parents = {b.name: (b.parent.name if b.parent else None) for b in arm.bones}
    missing = sorted(set(expected) - set(actual_parents))
    extra = sorted(set(actual_parents) - set(expected))
    parent_mismatches = [
        {"bone": k, "expected": expected[k], "actual": actual_parents.get(k)}
        for k in expected
        if actual_parents.get(k) != expected[k]
    ]

    issues = []
    if arm_obj.constraints:
        issues.append(f"Object constraints: {[c.name for c in arm_obj.constraints]}")
    if arm_obj.animation_data is not None or arm.animation_data is not None:
        issues.append("Has animation_data")
    if arm_obj.location.length > 1e-6 or (arm_obj.scale - arm_obj.scale.__class__((1, 1, 1))).length > 1e-6:
        issues.append("Non-identity object transform")

    by_name = {}
    bones_dump = []
    min_len = 1e9
    min_len_bone = None

    for pb in arm_obj.pose.bones:
        b = pb.bone
        length = (b.tail_local - b.head_local).length
        if length < min_len:
            min_len = length
            min_len_bone = b.name
        if length < 0.005:
            issues.append(f"Short bone {b.name}: {length}")
        if pb.constraints:
            issues.append(f"Bone constraint on {b.name}")
        if any(pb.lock_location) or any(pb.lock_rotation) or pb.lock_rotation_w or any(pb.lock_scale):
            issues.append(f"Transform lock on {b.name}")
        if any((pb.lock_ik_x, pb.lock_ik_y, pb.lock_ik_z)):
            issues.append(f"IK lock on {b.name}")
        if pb.rotation_mode != "QUATERNION":
            issues.append(f"Rotation mode {pb.rotation_mode} on {b.name}")
        if not b.use_deform or not b.use_inherit_rotation or b.inherit_scale != "FULL":
            issues.append(f"Bone flags on {b.name}")

        m = b.matrix_local.to_3x3()
        by_name[b.name] = {
            "head": b.head_local.copy(),
            "tail": b.tail_local.copy(),
            "length": length,
            "x": m.col[0].copy(),
            "y": m.col[1].copy(),
            "z": m.col[2].copy(),
        }
        bones_dump.append({
            "name": b.name,
            "parent": b.parent.name if b.parent else None,
            "length": round(length, 5),
            "head": [round(v, 4) for v in b.head_local],
            "tail": [round(v, 4) for v in b.tail_local],
            "x_axis": [round(v, 3) for v in m.col[0]],
            "y_axis": [round(v, 3) for v in m.col[1]],
            "z_axis": [round(v, 3) for v in m.col[2]],
        })

    center_skew = []
    for cname in ("Root", "Pelvis", "M_Spine_1", "M_Spine_2", "M_Neck", "M_Head"):
        if cname in by_name:
            xv = by_name[cname]["x"]
            if abs(xv.x - 1.0) > 1e-4 or abs(xv.y) > 1e-4 or abs(xv.z) > 1e-4:
                center_skew.append({cname: [round(v, 5) for v in xv]})

    asym = []
    for n, info in by_name.items():
        if n.startswith("L_"):
            rn = "R_" + n[2:]
            rinfo = by_name.get(rn)
            if not rinfo:
                asym.append(f"Missing {rn}")
                continue
            if abs(info["length"] - rinfo["length"]) > 0.001:
                asym.append(f"len {n}={info['length']:.4f} vs {rn}={rinfo['length']:.4f}")
            dy = (info["y"] - info["y"].__class__((-rinfo["y"].x, rinfo["y"].y, rinfo["y"].z))).length
            dz = (info["z"] - info["z"].__class__((-rinfo["z"].x, rinfo["z"].y, rinfo["z"].z))).length
            if dy > 0.01 or dz > 0.01:
                asym.append(f"axes {n} vs {rn}: dy={dy:.4f}, dz={dz:.4f}")

    coincidence_checks = []
    if not missing:
        pairs = [
            ("M_Spine_1.tail", by_name["M_Spine_1"]["tail"], "M_Spine_2.head", by_name["M_Spine_2"]["head"]),
            ("M_Spine_2.tail", by_name["M_Spine_2"]["tail"], "M_Neck.head", by_name["M_Neck"]["head"]),
            ("M_Neck.tail", by_name["M_Neck"]["tail"], "M_Head.head", by_name["M_Head"]["head"]),
        ]
        for s in ("L", "R"):
            pairs.extend([
                (f"{s}_Shoulder_Helper.head", by_name[f"{s}_Shoulder_Helper"]["head"], f"{s}_Shoulder_PreRot.head", by_name[f"{s}_Shoulder_PreRot"]["head"]),
                (f"{s}_Shoulder_PreRot.head", by_name[f"{s}_Shoulder_PreRot"]["head"], f"{s}_Shoulder.head", by_name[f"{s}_Shoulder"]["head"]),
                (f"{s}_Elbow_Helper.head", by_name[f"{s}_Elbow_Helper"]["head"], f"{s}_Elbow.head", by_name[f"{s}_Elbow"]["head"]),
                (f"{s}_Wrist_Rot.head", by_name[f"{s}_Wrist_Rot"]["head"], f"{s}_Wrist.head", by_name[f"{s}_Wrist"]["head"]),
                (f"{s}_Thigh_Helper.head", by_name[f"{s}_Thigh_Helper"]["head"], f"{s}_Thigh_PreRot.head", by_name[f"{s}_Thigh_PreRot"]["head"]),
                (f"{s}_Thigh_PreRot.head", by_name[f"{s}_Thigh_PreRot"]["head"], f"{s}_Thigh.head", by_name[f"{s}_Thigh"]["head"]),
                (f"{s}_Knee_Helper.head", by_name[f"{s}_Knee_Helper"]["head"], f"{s}_Knee.head", by_name[f"{s}_Knee"]["head"]),
                (f"{s}_Foot.tail", by_name[f"{s}_Foot"]["tail"], f"{s}_Toe.head", by_name[f"{s}_Toe"]["head"]),
            ])
        for n1, p1, n2, p2 in pairs:
            dist = (p1 - p2).length
            if dist > 1e-4:
                coincidence_checks.append(f"{n1} != {n2}: dist={dist:.5f}")

    result = {
        "armature": arm_obj.name,
        "bones_count": len(arm.bones),
        "hierarchy_exact_match": (not missing and not extra and not parent_mismatches),
        "missing": missing,
        "extra": extra,
        "parent_mismatches": parent_mismatches,
        "issues": issues,
        "center_skew": center_skew,
        "symmetry_warnings": asym,
        "coincidence_warnings": coincidence_checks,
        "min_bone_length": {"bone": min_len_bone, "length_m": round(min_len, 5)},
    }

    if write_report:
        temp_dir = os.path.join(os.path.dirname(_DIR), "TempScripts")
        os.makedirs(temp_dir, exist_ok=True)
        out_path = os.path.join(temp_dir, "audit_70_bones.json")
        with open(out_path, "w", encoding="utf-8") as f:
            json.dump({**result, "bones": bones_dump}, f, ensure_ascii=False, indent=2)
        result["out_path"] = out_path

    return result


if __name__ in ("__main__", "__goh_bridge__"):
    args = get_bridge_args()
    arm_obj, _ = resolve_armature_and_meshes(args.get("armature_name"))
    RESULT = audit_goh_skeleton(arm_obj, write_report=bool(args.get("write_report", False)))
