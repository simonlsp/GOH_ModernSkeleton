"""Inspect armature bone hierarchy, per-bone spatial weight distribution, and optional axis projections."""

import json
import os
import sys
import bpy
from mathutils import Vector

_DIR = (
    os.path.dirname(os.path.abspath(__file__))
    if "__file__" in globals()
    else os.path.join(globals().get("WORKSPACE") or r"d:\Develop\GOH_NEW_SKE", "tools", "PyScripts")
)
if _DIR not in sys.path:
    sys.path.insert(0, _DIR)

from _rig_utils import get_bridge_args, resolve_armature_and_meshes  # noqa: E402


def inspect_rig_weights(
    arm_obj: bpy.types.Object,
    mesh_objs: list[bpy.types.Object],
    co_weight_bones: list[str] | None = None,
    axis_specs: list[dict] | None = None,
    write_report: bool = True,
) -> dict:
    """Compute per-bone vertex counts, weight sums, centroids, bounding boxes, and optional co-weights/projections."""
    arm = arm_obj.data
    vg_stats: dict[str, dict] = {}

    co_targets = set(co_weight_bones or [])
    co_details = {
        t: {"verts": 0, "w_sum": 0.0, "co_weights": {}}
        for t in co_targets
    }

    axis_specs = axis_specs or []
    axis_buffers: list[tuple[dict, Vector, Vector, float, dict[str, list]]] = []
    for spec in axis_specs:
        origin = arm_obj.matrix_world @ arm.bones[spec["start_bone"]].head_local
        end_pt = arm_obj.matrix_world @ arm.bones[spec["end_bone"]].head_local
        vec = end_pt - origin
        length = vec.length
        u = vec.normalized()
        axis_buffers.append((spec, origin, u, length, {n: [] for n in spec["bones"]}))

    for m_obj in mesh_objs:
        idx_to_name = {vg.index: vg.name for vg in m_obj.vertex_groups}
        mat = m_obj.matrix_world
        for v in m_obj.data.vertices:
            co = mat @ v.co
            bw = {}
            for g in v.groups:
                if g.weight <= 1e-6:
                    continue
                gn = idx_to_name.get(g.group)
                if not gn:
                    continue
                bw[gn] = g.weight
                st = vg_stats.setdefault(gn, {
                    "verts": 0,
                    "w_sum": 0.0,
                    "w_pos": Vector((0.0, 0.0, 0.0)),
                    "min_co": [1e9, 1e9, 1e9],
                    "max_co": [-1e9, -1e9, -1e9],
                })
                st["verts"] += 1
                st["w_sum"] += g.weight
                st["w_pos"] += co * g.weight
                for i in range(3):
                    st["min_co"][i] = min(st["min_co"][i], co[i])
                    st["max_co"][i] = max(st["max_co"][i], co[i])

            for t in co_targets:
                wt = bw.get(t, 0.0)
                if wt > 1e-6:
                    co_details[t]["verts"] += 1
                    co_details[t]["w_sum"] += wt
                    for ob, ow in bw.items():
                        if ob != t:
                            co_details[t]["co_weights"][ob] = (
                                co_details[t]["co_weights"].get(ob, 0.0) + ow * wt
                            )

            for _, origin, u, length, buf in axis_buffers:
                if length <= 1e-6:
                    continue
                t_proj = (co - origin).dot(u) / length
                for bname, items in buf.items():
                    w = bw.get(bname, 0.0)
                    if w > 1e-6:
                        items.append((t_proj, co.z, (origin + u * (t_proj * length)).z, w))

    bones_list = []
    for b in arm.bones:
        st = vg_stats.get(b.name)
        centroid = None
        if st and st["w_sum"] > 0:
            c = st["w_pos"] / st["w_sum"]
            centroid = [round(c.x, 4), round(c.y, 4), round(c.z, 4)]
        bones_list.append({
            "name": b.name,
            "parent": b.parent.name if b.parent else None,
            "children_count": len(b.children),
            "head": [round(x, 4) for x in (arm_obj.matrix_world @ b.head_local)],
            "tail": [round(x, 4) for x in (arm_obj.matrix_world @ b.tail_local)],
            "verts": st["verts"] if st else 0,
            "w_sum": round(st["w_sum"], 2) if st else 0.0,
            "centroid": centroid,
            "min_co": [round(x, 4) for x in st["min_co"]] if (st and st["verts"] > 0) else None,
            "max_co": [round(x, 4) for x in st["max_co"]] if (st and st["verts"] > 0) else None,
        })

    co_summary = {}
    for t, d in co_details.items():
        top_co = sorted(d["co_weights"].items(), key=lambda x: -x[1])[:5]
        co_summary[t] = {
            "verts": d["verts"],
            "w_sum": round(d["w_sum"], 2),
            "top_co_occurring_bones": [(k, round(v, 2)) for k, v in top_co],
        }

    axis_summary = {}
    for spec, _, _, _, buf in axis_buffers:
        label = spec.get("label", f"{spec['start_bone']}->{spec['end_bone']}")
        axis_summary[label] = {}
        for bname, items in buf.items():
            if not items:
                axis_summary[label][bname] = {"verts": 0}
                continue
            items.sort(key=lambda x: x[0])
            ws = sum(x[3] for x in items)
            t_mean = sum(x[0] * x[3] for x in items) / ws
            cum = 0.0
            p10 = p50 = p90 = items[0][0]
            got10 = got50 = False
            for tp, _, _, w in items:
                cum += w
                if not got10 and cum >= 0.10 * ws:
                    p10 = tp
                    got10 = True
                if not got50 and cum >= 0.50 * ws:
                    p50 = tp
                    got50 = True
                if cum >= 0.90 * ws:
                    p90 = tp
                    break
            axis_summary[label][bname] = {
                "verts": len(items),
                "w_sum": round(ws, 2),
                "t_mean": round(t_mean, 3),
                "t_p10_p50_p90": [round(p10, 3), round(p50, 3), round(p90, 3)],
            }

    report = {
        "armature": arm_obj.name,
        "meshes": [m.name for m in mesh_objs],
        "bone_count": len(bones_list),
        "bones": bones_list,
        "co_weight_summary": co_summary,
        "axis_projections": axis_summary,
    }

    out_path = None
    if write_report:
        temp_dir = os.path.join(os.path.dirname(_DIR), "TempScripts")
        os.makedirs(temp_dir, exist_ok=True)
        out_path = os.path.join(temp_dir, "rig_weights_inspect.json")
        with open(out_path, "w", encoding="utf-8") as f:
            json.dump(report, f, ensure_ascii=False, indent=2)

    return {
        "out_path": out_path,
        "armature": arm_obj.name,
        "meshes_count": len(mesh_objs),
        "bone_count": len(bones_list),
        "co_weight_summary": co_summary,
        "axis_projections": axis_summary,
    }


if __name__ in ("__main__", "__goh_bridge__"):
    args = get_bridge_args()
    arm_obj, mesh_objs = resolve_armature_and_meshes(
        args.get("armature_name"), args.get("mesh_names")
    )
    RESULT = inspect_rig_weights(
        arm_obj,
        mesh_objs,
        co_weight_bones=args.get("co_weight_bones"),
        axis_specs=args.get("axis_specs"),
        write_report=bool(args.get("write_report", True)),
    )
