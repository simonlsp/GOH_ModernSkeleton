# `TrimSkeleton.py` 通用骨骼精简指南

对应脚本：[TrimSkeleton.py](../TrimSkeleton.py)

---

## 一、设计定位

[TrimSkeleton.py](../TrimSkeleton.py) 不耦合任何特定骨架格式（MMD / XPS / 其他），仅提供单一通用能力：**根据输入的保留骨骼白名单 `keep_bones`，移除骨架中所有不在列表内的骨骼**。

- **权重传递**：将所有待移除骨骼的蒙皮权重（跨全部受该骨架影响的网格对象）累加传递给其最近保留祖先骨骼；保留非骨骼用途的顶点组（如 `mmd_edge_scale`、`mmd_vertex_order`）不受影响。
- **层级维护**：待移除骨骼若下挂保留子骨骼，会自动解除连接（`use_connect = False`）并将其父骨骼重设为原待移除骨骼的父骨骼。
- **守恒校验**：执行完成后自动核验所有关联网格的骨骼权重和前后差值（`max_weight_sum_delta_all_meshes`）。

---

## 二、接口与参数

### Python 函数调用
```python
from TrimSkeleton import trim_skeleton

res = trim_skeleton(
    keep_bones=["Pelvis", "M_Spine_1", ...],
    arm_obj=None,     # 可选；省略时自动解析当前激活骨架或场景唯一骨架
    mesh_objs=None,   # 可选；省略时自动收集所有受该骨架驱动或子级关联的网格
)
```

### Live Bridge 参数（`ARGS`）
- `keep_bones` *(`list[str]`，必填且非空)*：需要保留的源骨骼名称列表。
- `armature_name` *(可选 `str`)*：目标骨架对象名。
- `mesh_names` *(可选 `list[str]`)*：需要联动传递权重的网格对象列表。

---

## 三、与 MMD / XPS 转换流程的衔接

后续构建正式转换脚本时，MMD 与 XPS 各自需要保留的源骨骼列表直接从对应的映射文档读取：
- MMD 保留列表来源：[MMD_BoneCast.md](../../../MMD_BoneCast.md)
- XPS 保留列表来源：[XPS_BoneCast.md](../../../XPS_BoneCast.md)
