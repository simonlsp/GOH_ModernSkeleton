# `align_mmd_to_goh.py` MMD 骨骼对齐与分类指南

本文档梳理 [align_mmd_to_goh.py](tools/PyScripts/align_mmd_to_goh.py) 的结构分类思想、前置精简策略、四阶段姿态/尺度对齐流水线，以及后续扩展新 MMD 骨骼变体的接入规范；完整流水线配合 [convert_mmd_to_goh.py](tools/PyScripts/convert_mmd_to_goh.py)（规则见 [MMD_BoneCast.md](MMD_BoneCast.md)）可生成标准 70 骨带蒙皮资产（如 [GOH_Ref_Skeleton_V2_Skin_Example.blend](assets/GOH_Ref_Skeleton_V2_Skin_Example.blend)）。

---

## 一、核心设计原则：为什么先分类再精简与对齐

不同来源的 MMD 模型（TDA、YYB、原神/二游改模、早期标准 PMX 等）虽然经 `mmd_tools`（`INTERNAL` 英文字典）导入后共享基础命名风格，但**骨骼拓扑存在显著差异**：
- 脊椎可能是 2 节或 3 节，中间节可能叫 `UpperBody1` 或 `UpperBody3`；
- 胸部物理骨可能叫 `Breast_L/R`、`Breast1/2_L/R` 或 `BreastUpper2_L/R`；
- 上肢 Twist 骨可能是“主链串联 `ArmTwist` + 旁支 `ArmTwist1..3`”，也可能是无 Twist 或其他串联形式；
- 下肢可能是带控制约束的 D 骨（`LegD/KneeD/AnkleD/LegTipEX`）或直接蒙皮骨（`Leg/Knee/Ankle/ToeTip`），且部分模型缺少脚趾骨；
- `LowerBody` 与 `UpperBody` 常为共同父骨（如 `Waist` / `Center` / `ParentNode`）下的兄弟骨。

因此，[align_mmd_to_goh.py](tools/PyScripts/align_mmd_to_goh.py) 采用 **“先严格结构分类 → 再白名单精简与清约束 → 再统一对齐”** 的设计，避免用隐式猜骨或静默跳过掩盖结构差异。

---

## 二、不同结构骨骼区分方式（决策树机制）

所有结构检测均在 **精简骨骼与清理约束之前** 对原始骨架执行（`_snapshot_bone_topology` 快照存在集合 `existing` 与父级映射 `parent_map`，配合 `_has_bone_chain` 校验逐级父子链）。

### 1. 脊椎与胸部结构分类（`classify_mmd_spine_and_breast`）
通过显式可读的 `if / elif` 决策树依次匹配已知类别，并将匹配到的 **`spine_bones`（自底向上列表）** 与 **`breast_bones`（`[L, R]`）** 传递给后续精简与对齐流程；若全部已知类别均不匹配，立即抛出 `NotImplementedError("当前MMD骨骼结构不在设计好的分类中...")`。

当前已实现分类：
- **Case 1（`case_1_upperbody3_breast_upper2`，代表模型：`珊瑚宫心海.pmx`）**：
  - 逐级严格存在链 `UpperBody -> UpperBody3 -> UpperBody2`；
  - `UpperBody1` 不存在；
  - `BreastUpper2_L` 与 `BreastUpper2_R` 均存在，且 `Breast_L` 与 `Breast_R` 均不存在。
  - 输出：`spine_bones = ["UpperBody", "UpperBody3", "UpperBody2"]`、`breast_bones = ["BreastUpper2_L", "BreastUpper2_R"]`。

### 2. 上肢 Twist 骨骼链分类（`classify_mmd_twist_chains`）
同样采用显式决策树，同时校验 `L` 与 `R` 双侧父子链，并输出各侧串联主 Twist 骨（`upper_serial_twist` / `fore_serial_twist`）及旁支权重分摊列表（`upper_branch_twists` / `fore_branch_twists`）；未命中任何分支时抛出 `NotImplementedError("当前MMD骨骼结构不在设计好的分类中...")`。

当前已实现分类：
- **Case 1（`case_1_serial_twist_with_3_branch_children`）**：
  - 上臂串联链逐级严格存在：`Arm_{L/R} -> ArmTwist_{L/R} -> Elbow_{L/R}`；
  - 上臂旁支子骨存在且直挂于 `Arm_{L/R}` 下：`ArmTwist1_{L/R}`、`ArmTwist2_{L/R}`、`ArmTwist3_{L/R}`；
  - 前臂串联链逐级严格存在：`Elbow_{L/R} -> HandTwist_{L/R} -> Wrist_{L/R}`；
  - 前臂旁支子骨存在且直挂于 `Elbow_{L/R}` 下：`HandTwist1_{L/R}`、`HandTwist2_{L/R}`、`HandTwist3_{L/R}`。
  - 输出：串联骨承担 `1.0` 轴向滚转（同时带动下游 `Elbow`/`Wrist`），旁支 `1/2/3` 分别按 `0.25 / 0.50 / 0.75` 随动滚转；所有 Twist 骨均保持 `inherit_scale = "FULL"` 与 `scale = (1, 1, 1)`，不参与长度缩放分摊。

### 3. 共同根骨与下肢链解析（`inspect_mmd_root_and_legs`）
- **共同根骨**：沿 `LowerBody` 与 `UpperBody` 的祖先链查找共同祖先（优先 `"ParentNode"`，否则取最高共同祖先），在精简时移除 `Center*`/`Groove*`/`Waist` 等中间虚骨，使 `LowerBody` 与 `UpperBody` 直接挂于同一根骨下，从而让 Stage 1b（俯仰）与 Stage 3a（髋中点平移）可以只操作该根骨就同时带动上下半身。
- **下肢 D 骨 / 普通骨**：自动识别 `LegD/KneeD/AnkleD`（可选 `LegTipEX`）或 `Leg/Knee/Ankle`（可选 `ToeTip`），并在前置精简时直接移除未采用的那套驱动骨/IK 骨。

---

## 三、如何加入一种新的骨骼结构

当遇到新的 MMD 模型触发 `NotImplementedError("当前MMD骨骼结构不在设计好的分类中...")` 时，按以下 4 步扩展即可：

1. **查看新模型的原始英文骨名与父子拓扑**：
   - 使用 `mmd_tools`（`dictionary="INTERNAL"`, `rename_bones=True`, `use_underscore=True`）导入模型，检查 `UpperBody*`、`Breast*`、`ArmTwist*`、`HandTwist*` 的实际存在性与 `.parent` 层级关系，以及是否有新命名变体（如 `UpperBody1`、`Breast1/2_L/R`、无 Twist 或无串联 `ArmTwist` 仅旁支等）。
2. **在对应决策树中新增 `is_case_N` 分支**：
   - 若属于脊椎/胸部新结构：在 [align_mmd_to_goh.py](tools/PyScripts/align_mmd_to_goh.py) 的 `classify_mmd_spine_and_breast` 中，在原有分支后添加清晰的 `is_case_2 = (...)` 判断（用 `_has_bone_chain` 校验链条，用 `in` / `not in existing` 明确互斥条件避免与 Case 1 冲突），并返回对应的 `case` 标识、`spine_bones` 列表与 `breast_bones` 列表。
   - 若属于 Twist 新结构：在 `classify_mmd_twist_chains` 中新增 `is_case_2 = (...)` 分支，返回各侧 `upper_serial_twist`、`upper_branch_twists`、`fore_serial_twist`、`fore_branch_twists`（若某侧无串联 Twist 骨可设为 `None`，并在调用 `apply_mmd_twist_roll` 时增加 `None` 回退到 `Arm` / `Wrist` 的逻辑）。
3. **同步核对下游白名单与 70 骨映射表**：
   - 检查 `build_mmd_alignment_keep_bones` 是否已包含该新分类的全部所需骨骼；
   - 核对 [MMD_BoneCast.md](MMD_BoneCast.md) 与 [convert_mmd_to_goh.py](tools/PyScripts/convert_mmd_to_goh.py) 的 `bone_ratio_map` 及地标构造逻辑，确保新骨名（尤其是脊椎中段、胸部骨与 Twist 骨）能正确分配权重与生成 `EditBone`。
4. **运行对齐与转换回归验证**：
   - 在 Blender 5.1 中执行对齐 → `bake_aligned_rig_to_rest_pose` → `convert_armature_mmd_to_goh` → [audit_goh_skeleton.py](tools/PyScripts/audit_goh_skeleton.py)，同时确认未匹配异常测试仍正确抛出 `NotImplementedError`。

---

## 四、完整 MMD 对齐与 70 骨转换流水线

1. **前置精简与清约束**（`align_mmd_to_goh(..., pre_trim=True, clear_constraints=True)`）：
   - 先分类，再调用 [TrimSkeleton.py](tools/PyScripts/TrimSkeleton.py) 精简至 71 骨（示例模型从 434 骨精简至 71 骨，表外头发/衣袖/裙摆/IK/`_dummy_`/`_shadow_`/`ShoulderP`/`ShoulderC` 与非主链腿骨权重自动向上合并）；
   - 调用 `clear_mmd_constraints_and_physics_objs` 清除 Pose 约束、`mmd_bone` 附加变换与刚体/关节对象。
2. **四阶段 Pose 对齐至 [GOH_Ref_Skeleton_V2.blend](assets/GOH_Ref_Skeleton_V2.blend)**：
   - **Stage 1**：全局朝向 → 根骨（`ParentNode`）矢状面俯仰 → 大腿/小腿直立与 Roll 预对齐（无脚趾骨时跳过靠脚趾求大腿 Roll）；
   - **Stage 2**：足底加权最低点置地（有脚趾骨时取 `{ankle, toe}`，缺失时仅取 `{ankle}`）+ 肩高整体等比缩放；
   - **Stage 3**：平移根骨 `ParentNode` 对齐双髋中点 → 沿 `spine_bones` 逐节 `1/rem` 分摊对齐 `6:1:1` 锚点 → 锁骨/上臂 `50%/50%` 位置分摊；
   - **Stage 4**：下肢纵向缩放与重瞄（有脚趾骨时对齐 `ankle -> toe` 并水平偏航脚趾；**无脚趾骨时保留脚踝相对膝骨的原生相对旋转**）→ 上肢按手宽缩放与肘弯折面 Roll、超限前臂 Roll 分摊至 `ArmTwist` 链、前臂轴向 Roll 分摊至 `HandTwist` 链（避免手腕偏移）、以及四指逐节与拇指旋转对齐。
3. **形变烘焙与 Rest Pose 应用**（`_rig_utils.bake_aligned_rig_to_rest_pose`）：
   - 对带有 Shape Keys 的网格（如心海含 63 个面部形态键）在评估 depsgraph 下逐一重算世界空间形态键位置，写入网格与 Rest EditBone，归零物体变换并清除 `inherit_scale = "NONE"`。
4. **70 骨重构与审计**（`convert_armature_mmd_to_goh` → `audit_goh_skeleton`）：
   - 输出 70 骨标准骨架（[GOH_Ref_Skeleton_V2_Skin_Example.blend](assets/GOH_Ref_Skeleton_V2_Skin_Example.blend) 通过全量 70 骨审计，零层级/对称/重合/约束告警）。
