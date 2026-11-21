# XPS 骨架姿态与尺度对齐指南（`align_xps_to_goh.py`）

[align_xps_to_goh.py](../align_xps_to_goh.py) 将已完成精简（79 骨，映射规则见 [XPS_BoneCast.md](../../../XPS_BoneCast.md)）的 XPS 骨架，通过 `PoseBone` 变换逐阶段对齐至 [GOH_Ref_Skeleton.blend](../../../assets/GOH_Ref_Skeleton.blend) 的 70 骨标准空间。

> [!IMPORTANT]
> 本脚本**严格只负责骨架对齐（Pose 与尺度匹配）**，不执行网格应用修改器、权重重铸或骨架合并/重命名；网格烘焙与骨架转换由独立的后续转换脚本负责。

---

## 一、核心设计原则

1. **动态计算实际指向向量**：所有指向（Aim / Swing）旋转与分摊计算，均实时使用骨骼及其功能下游关节的 `head` 世界坐标差（仅在末梢端骨如 `leg * toes`、`arm * finger *c` 使用 `head -> tail`），不盲信 Blender 资产里注册的 `bone.tail` 朝向。
2. **指向与显式滚转分离 + 过渡骨补偿**：先用 Swing 对齐轴向，再按指定局部/解剖特征对齐滚转（Roll），并显式将反向补偿分配给过渡骨：
   - 大腿：`leg * thigh` 承担 Roll，`leg * thigh ctr` 补偿 `-1.0`，`leg * thigh ctr 2` 补偿 `-0.5`。
   - 上臂：`arm * shoulder 2` 承担肘折弯面或超限扭转 Roll，`arm * shoulder 2 ctr` 补偿 `-1.0`，`arm * shoulder 2 ctr 2` 补偿 `-0.5`。
   - 前臂/手腕：`arm * wrist` 与 `arm * wrist ctr` 承担 `1.0` 旋前/旋后 Roll，`arm * elbow ctr 2` 承担 `0.5`。
3. **缩放隔离说明**：Blender 中设置 `bone.inherit_scale = "NONE"` 仅隔离子骨对**父骨缩放**的继承，仍会继承 `Armature` 对象缩放；因此在计算并设置了总体比例后，隔离骨的本地基础缩放从 `1.0` 起步（而非再乘一次 `arm_obj.scale`）。

---

## 二、四阶段对齐流程（`max_stage = 1..4`）

| 阶段 | 执行内容 | 说明 |
| :--- | :--- | :--- |
| **Stage 1** | 全局朝向 -> 根骨骼（`root ground`）前后俯仰对齐 -> 大腿/小腿旋转预对齐 | 在缩放前先摆正整体朝向、按髋中点到肩中点绕左右轴单轴俯仰拉正，再将腿部拉直，避免歪斜姿态影响后续脚底测高 |
| **Stage 2** | 脚底加权最低点置地（`Z = 0`）+ 全局等比缩放 | 仅筛选对 `leg left/right ankle` 或 `leg left/right toes` 权重 `>= 0.01` 的顶点求 `min_z`，避免低垂衣物或长发干扰；按肩高比例缩放并重新置地 |
| **Stage 3** | 髋部锚定 -> 脊椎 `6:1:1` 加权分摊 -> 锁骨/肩膀分摊 | 脊椎（`spine lower`/`upper`）分摊旋转与位移，逼近颈部权重 `6`、左右肩各权重 `1` 的加权中心；锁骨与 `shoulder 2` 分摊偏移使 `shoulder 2.head` 精确落于 `L/R_Shoulder.head`。颈部与头部不额外对齐 |
| **Stage 4a** | 下肢纵向缩放、整腿重瞄与脚/脚趾朝向 | 隔离 `knee`/`ankle` 继承缩放，按 `GOH` 股骨/胫骨长度缩放并重瞄 `thigh -> ankle` 至 `GOH_Foot`；对齐 `ankle -> toes` 方向，保持 `toes` 仅水平正对前向而不上翘 |
| **Stage 4b** | 上肢与 5 步手部/手指/拇指对齐 | 1. 按 `2a <-> 5a` 宽度算手部缩放 `s_hand` 并将 `s_hand^(1/3)` 逐节分摊至 `shoulder 2 -> elbow -> wrist`，再各自叠加纵轴缩放并隔离末端；<br>2. 对齐 `wrist` 指向并执行前臂 Roll，仅沿掌长轴缩放手腕以保持手部宽度并隔离 5 根手指根部；<br>3. 将 `2a~5a` 根部直接平移至 `GOH_Finger_2a..5a`；<br>4. 依次对齐 2~5 指各节（`a -> b -> c`）指向与段长；<br>5. 拇指（`1a -> 1b -> 1c`）仅做指向旋转对齐 |

---

## 三、桥接参数与返回指标

### 请求参数（`args`）

| 参数 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `armature_name` | `"Armature"` | 待对齐 XPS 骨架对象名 |
| `mesh_names` | `null` | 关联变形网格名列表，省略时自动解析全部关联子网格 |
| `ref_name` | `"GOH_Ref_Skeleton"` | 参考标准骨架对象名（若场景中不存在则自动从 `ref_blend_path` 导入） |
| `ref_blend_path` | `assets/GOH_Ref_Skeleton.blend` | 参考骨架 `.blend` 文件路径 |
| `max_stage` | `4` | 调试用分段执行上限（`1`~`4`），默认执行全部四阶段 |

### 典型校验输出（`RESULT`）

- `stage1_leg_roll_deg`：左右大腿滚转角（°）
- `stage2`：`sole_z_before`、`overall_height_scale`、`shoulder_width_ratio_before_scale`、`sole_z_after`
- `stage3`：`weighted_anchor_error_m`、`neck_head_error_m`、`hip_mid_error_m`、`shoulder_head_error_m`
- `stage4`：`leg_errors`（`knee_err_m` / `ankle_err_m`）、`arm_errors`（`s_hand` / `r_palm` / `hum_roll_deg` / `palm_roll_deg` / `elbow_err_m` / `wrist_err_m` / `finger_*_err_m`）、`final_sole_z`
