# 骨架审计与权重空间分析脚本指南

---

## 1. [audit_goh_skeleton.py](../audit_goh_skeleton.py)

### 功能
用于检验任意 GOH 70 骨目标骨架（包括 [GOH_Ref_Skeleton.blend](../../../assets/GOH_Ref_Skeleton.blend) 及转换后的测试角色骨架）是否完全符合 [MainDoc.md](../../../MainDoc.md) 与 [Discussion.md](../../../Discussion.md) 规范：
1. **70 骨层级核查**：检查骨名无缺失、无多余、父子链 100% 匹配；
2. **纯净度核查**：确认 0 对象/骨骼约束、0 变换锁、0 IK 锁、0 动画数据、旋转模式全为 `QUATERNION`、`use_deform = True`、`inherit_scale = "FULL"`、骨长均大于 `5 mm`；
3. **中线与 L/R 对称性核查**：检查中线骨局部 X 轴对齐 `[1, 0, 0]`，并逐对校验全部 32 对左右骨骼的长度与局部三轴镜像对称；
4. **关节原点重合度**：校验 `Shoulder_Helper / PreRot / Shoulder`、`Elbow_Helper / Elbow`、`Wrist_Rot / Wrist`、`Thigh_Helper / PreRot / Thigh`、`Knee_Helper / Knee` 的原点重合，以及 `Spine → Neck → Head`、`Foot → Toe` 的首尾衔接。

### 参数（`ARGS`）
- `armature_name` *(可选 `str`)*：待审计骨架名（默认自动解析）。
- `write_report` *(默认 `False`)*：设为 `True` 时将含 70 根骨轴明细的报告写入 `tools/TempScripts/audit_70_bones.json`。

---

## 2. [inspect_rig_weights.py](../inspect_rig_weights.py)

### 功能
用于读取任意骨架（MMD / XPS / GOH）在全部关联网格上的真实蒙皮分布，辅助制定或校验权重映射方案：
1. **基础空间统计**：输出每根骨骼的世界坐标 `head` / `tail`、受影响顶点数、权重总和、加权质心与三维包围盒；
2. **共现权重分析（可选）**：统计指定骨骼与哪些其他骨骼在同一批顶点上重叠及重叠强度；
3. **沿骨轴投影分布（可选）**：计算一组骨骼沿指定 `start_bone → end_bone` 方向的归一化投影均值与分位数（`p10 / p50 / p90`），用于判断 Twist 分段与过渡区域。

### 参数（`ARGS`）
- `armature_name`、`mesh_names` *(可选)*：目标骨架与网格（默认自动解析）。
- `co_weight_bones` *(可选 `list[str]`)*：需要统计 Top-5 共现骨骼的骨名列表。
- `axis_specs` *(可选 `list[dict]`)*：每项形如 `{"label": "...", "start_bone": "...", "end_bone": "...", "bones": [...]}`。
- `write_report` *(默认 `True`)*：结果写入 `tools/TempScripts/rig_weights_inspect.json`。
