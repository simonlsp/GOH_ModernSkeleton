# MMD 骨架对齐与转换指南

对应对齐规范：[MMD_BoneAlignment.md](../../../MMD_BoneAlignment.md) | 映射规范：[MMD_BoneCast.md](../../../MMD_BoneCast.md) | 目标骨架定义：[MainDoc.md](../../../MainDoc.md)

---

## 1. [align_mmd_to_goh.py](../align_mmd_to_goh.py)（分类 + 精简 + 四阶段对齐）

### 功能
将 `mmd_tools`（`INTERNAL` 英文骨名）导入的 MMD 模型对齐至 [GOH_Ref_Skeleton_V2.blend](../../../assets/GOH_Ref_Skeleton_V2.blend)：
- **显式结构分类决策树**：在精简前调用 `classify_mmd_spine_and_breast` 与 `classify_mmd_twist_chains` 严格判定当前脊椎/胸部与 Twist 骨骼链类别；未匹配已知分类时抛出 `NotImplementedError("当前MMD骨骼结构不在设计好的分类中...")`。扩展新骨骼结构的详细步骤见 [MMD_BoneAlignment.md](../../../MMD_BoneAlignment.md)。
- **前置精简与清约束**：自动定位共同根骨与 D 骨/普通腿链，调用 [TrimSkeleton.py](../TrimSkeleton.py) 精简至对齐与权重所需白名单，并清理 MMD 约束与刚体/关节对象。
- **四阶段对齐**：支持多节脊椎逐节分摊、`ArmTwist`/`HandTwist` 串联与旁支滚转分配，以及缺失脚趾骨时保留脚踝原生相对旋转。

### 参数（`ARGS`）
- `armature_name` / `mesh_names` *(可选)*：源骨架与关联网格（默认自动解析）。
- `ref_name` / `ref_blend_path`：参考骨架名与路径（默认 `GOH_Ref_Skeleton_V2.blend`）。
- `max_stage` *(默认 `4`)*：执行阶段上限（`1`~`4`）。
- `pre_trim` / `clear_constraints` / `clean_physics_objs` *(均默认 `True`)*：是否执行前置精简、清约束与清物理刚体。

---

## 2. [convert_mmd_to_goh.py](../convert_mmd_to_goh.py)（70 骨重构与权重映射）

### 功能
将标准英文骨名（`mmd_tools` Internal Dictionary 导入）的人形 MMD 骨架直接转换为 **70 根** [MainDoc.md](../../../MainDoc.md) 规范骨架，并完成权重映射（若需对齐后再转换，先调用 `_rig_utils.bake_aligned_rig_to_rest_pose` 烘焙网格、Shape Keys 与 Rest Pose）：
- **表外骨骼白名单自动回溯**：任意不在映射表内的骨骼（如 `Tongue*`、`EyeTip_*`、`DownTeeth`/`UpTeeth` 或前置未清理的物理/IK/辅助骨）自动合入最近保留祖先骨；若需先做独立精简预览，可配合 [TrimSkeleton.py](../TrimSkeleton.py) 与 [MMD_BoneCast.md](../../../MMD_BoneCast.md) 白名单使用；
- **条件化 Roll 拆解**：仅当检测到 `ArmTwist*` / `HandTwist*` 时才将上臂/前臂拆解到 `Shoulder_PreRot + Shoulder` / `Elbow + Wrist_Rot`；
- **兼容变体**：支持 3 节脊椎中段 `UpperBody1` / `UpperBody3`（`0.5/0.5`）与胸部 `BreastUpper2_{L/R}`（映射至 `{L/R}_Breast_P` 且朝向前方）；
- **非骨骼顶点组保护**：保留 `mmd_edge_scale`、`mmd_vertex_order` 等非骨骼功能顶点组不被删除或计入骨骼权重守恒误差；
- **对称轴向与关节对齐**：使 `L/R_Wrist_Rot` 关节头重合至 `L/R_Wrist`、中线骨 X 轴对齐 `[1, 0, 0]`、左右指骨与四肢三轴镜像对称。

### 参数（`ARGS`）
- `armature_name` *(可选 `str`)*：源 MMD 骨架名（默认自动解析）。
- `mesh_names` *(可选 `list[str]`)*：受影响网格列表（默认自动解析）。
- `clean_mmd_physics_objs` *(默认 `True`)*：转换后是否清理场景残留 MMD 刚体/关节对象与 Pose 约束。
