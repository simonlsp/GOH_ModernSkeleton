# MMD 骨架转换脚本指南

对应映射规范：[MMD_BoneCast.md](../../../MMD_BoneCast.md) | 目标骨架定义：[MainDoc.md](../../../MainDoc.md)

---

## [convert_mmd_to_goh.py](../convert_mmd_to_goh.py)

### 功能
将标准英文骨名（`mmd_tools` Internal Dictionary）的人形 MMD 骨架直接转换为 **70 根** [MainDoc.md](../../../MainDoc.md) 规范骨架，并完成权重映射：
- **表外骨骼白名单自动回溯**：任意不在映射表内的骨骼（如 `UpperBody1` 以外的 `Tongue*`、`EyeTip_*`、`DownTeeth`/`UpTeeth` 或前置未清理的物理/IK/辅助骨）自动合入最近保留祖先骨；若需先做独立精简预览，可配合 [TrimSkeleton.py](../TrimSkeleton.py) 与 [MMD_BoneCast.md](../../../MMD_BoneCast.md) 白名单使用；
- **条件化 Roll 拆解**：仅当检测到 `ArmTwist*` / `HandTwist*` 时才将上臂/前臂拆解到 `Shoulder_PreRot + Shoulder` / `Elbow + Wrist_Rot`；
- **非骨骼顶点组保护**：保留 `mmd_edge_scale`、`mmd_vertex_order` 等非骨骼功能顶点组不被删除或计入骨骼权重守恒误差；
- **对称轴向与关节对齐**：使 `L/R_Wrist_Rot` 关节头重合至 `L/R_Wrist`、中线骨 X 轴对齐 `[1, 0, 0]`、左右指骨与四肢三轴镜像对称。

### 参数（`ARGS`）
- `armature_name` *(可选 `str`)*：源 MMD 骨架名（默认自动解析）。
- `mesh_names` *(可选 `list[str]`)*：受影响网格列表（默认自动解析）。
- `clean_mmd_physics_objs` *(默认 `True`)*：转换后是否清理场景残留 MMD 刚体/关节对象与 Pose 约束。
