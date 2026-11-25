# 核心全身 PBIK 算法文档（`goh_ik_core.py`）

本文档完整梳理 [goh_ik_core.py](../goh_ik_core.py) 的算法原理、逻辑骨架分组、解算流水线、全部核心参数及其成熟方案来源，并汇总实测验证结果。对应规范与参数源头见 [MainDoc.md](../../../MainDoc.md)、[Discussion.md](../../../Discussion.md) 与 [IK_Params.md](../../../IK_Params.md)。

---

## 一、定位、工作模式、坐标系与输入语义

- **定位**：实现 70 骨标准骨架的**离线 IK 求解**。输出 19 个逻辑节点的世界空间位置与 Rest Pose 相对世界旋转增量，供后续阶段 2（[goh_anim_mapper.py](../goh_anim_mapper.py)）拆解至 `PreRot`/`Rot`/`Helper` 并运行胸臀物理模拟。
- **工作模式选择（`ik_mode` 参数）**：
  - 支持通过 `IKConfig(ik_mode=...)`、`CorePBIKSolver(skel, ik_mode=...)` 或单次调用 `solve_frame(..., ik_mode=...)` / `solve_sequence(..., ik_mode=...)` 切换工作模式（未识别模式将抛出 `NotImplementedError`）；
  - **`"full_body"`（模式 1，默认，全骨骼 PBIK）**：完整 19 节点全身 PBIK + Soft-IK + AAOS 限位 + 双向 1€ 平滑 + 10 轮末端抛光。对于包含四肢关键点的全身动画，内置 **Step 1–2 矢状面脊柱/骨盆四点预配准（`_prealign_pelvis_and_spine`）**：先基于 `joint_angle` 允许脊柱额外前屈/后伸（`+27.0° / -18.0°`）及骨盆配合俯仰（`+22.5° / -15.0°`，零侧倾、`M_Head` 保持原始世界朝向），配合等权 4 末端闭式最优平移 $t^*$ 将目标骨架贴近不缩放的四肢目标，随后以求解出的新 `Pelvis` / `Spine_2` 轨迹（经 1€ 平滑）作为新锚点，不再回拉至原 `Pelvis`，并在新锚点上保留 `3 cm / 5°` 精细微调。
  - **`"joint_angle"`（模式 2，纯关节夹角重定向）**：不做末端位置 IK 反解，直接按源动画关节夹角与骨段朝向重定向至 19 逻辑节点（脊柱 `0.45:0.55`、头颈 `0.40:0.60`、单轴铰链肘/膝屈曲夹角 + 弯折面极向量拆分、末端 `Wrist`/`Foot` 限位及轴向扭转耦合，半身叠加动画中缺失骨骼保持 Rest Pose），再由阶段 2 正常拆分 `PreRot`/`Rot`/`Helper`、手指/脚趾及胸臀物理；根位移方面，有脚踝时通过平移 `Pelvis` 使 `L/R_Foot` 中点精准对齐原动画双脚踝中点参考点，无脚踝时以 `Root` 为参考保持恒定。
  - **`"aim_ik"`（模式 3，瞄准动画专用混合模式）**：结合模式 2 与手部局部 IK。先通过 `"joint_angle"` 完成全身角度转移并提取肘部极向量；随后锁定下肢、骨盆、脊椎与头颈，基于转移后的 `M_Spine_2` 旋转与 `0.5 * (L_Clavicle.head + R_Clavicle.head)` 重建原动画记录的物理手腕相对偏移 `l/r_wrist_chest_offset`（**严禁做任何缩放**），仅对 `Clavicle -> Shoulder -> Elbow -> Wrist` 执行 Soft-IK + 两段式解析对齐与残余跨度锁骨前探（保留手腕角度转移结果并将前臂残余滚转耦合至肩部；序列模式下经 1€ 平滑后再次上肢抛光），从而维持枪械握持间距与瞄准线不变。
- **【硬性约束】严禁对输入动画进行任何缩放**：所有 `ik_mode` 与动画适配器均不得按目标骨骼比例对输入位置或手腕偏移做任何缩放（仅使用固定的引擎物理单位米制）；骨骼缩放仅发生在前序**骨骼对齐阶段**，确保 IK 准确还原人物与场景的交互位置。
- **Blender 世界坐标约定**（基于 [GOH_Ref_Skeleton_V2.blend](../../../assets/GOH_Ref_Skeleton_V2.blend) 实测）：
  - 人物正面朝 **`-Y`**，左侧为 **`+X`**，右侧为 **`-X`**，头顶为 **`+Z`**（脚底贴近 `Z = 0`）。
- **输入接口（`IKFrameInput`）**：
  - 全部输入均为**世界空间绝对值**，且方向以 Rest Pose 为单位四元数基准 $I = (1, 0, 0, 0)$，即目标世界朝向为 `input_quat @ rest_world_rot`。
  - **位置 + 旋转目标**：`Pelvis`、`L/R_Wrist`（手腕关节头）、`L/R_Foot`（踝关节头），其中手脚末端遵循 **`Position > Rotation`** 优先级；
  - **纯旋转目标**：`M_Spine_2`、`M_Head`（头部不对齐位置）；
  - **附加存在标志与局部量**：`has_pelvis`、`has_legs`、`has_spine2`、`has_head`、`has_l_arm`、`has_r_arm`、`has_l_wrist_rot`、`has_r_wrist_rot`（当原动画仅有武器挂点 `left_hand`/`right_hand` 时置 `False`，避免武器矩阵误扭前臂）、以及供 `"aim_ik"` 使用的 `l_wrist_chest_offset` / `r_wrist_chest_offset`。
  - **硬性微调上限**：`Pelvis` 允许位置 `<= 3 cm`、旋转 `<= 5°` 微调；`M_Spine_2` 允许世界旋转 `<= 5°` 微调。

---

## 二、逻辑节点分组（33 骨 → 19 节点）与解剖局部基

### 1. 70 骨职责划分与 `LOGICAL_NODE_DEFS`

- **核心 IK 参与骨（33 根 → 19 个逻辑刚体节点）**：

| 逻辑节点 | 合并的原始骨骼 | 父逻辑节点 | 限位类型 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| `Pelvis` | `Pelvis` | `None`（Solver Root） | `free` | 锚点（硬钳位 `3 cm / 5°`） |
| `M_Spine_1` | `M_Spine_1` | `Pelvis` | `swing_twist` | 承担脊椎总活动度 `45%` |
| `M_Spine_2` | `M_Spine_2` | `M_Spine_1` | `swing_twist` | 承担脊椎总活动度 `55%`（世界旋转硬钳位 `5°`） |
| `M_Neck` | `M_Neck` | `M_Spine_2` | `swing_twist` | 承担颈部总活动度 `40%`，`twist_scale = 0.20` |
| `M_Head` | `M_Head` | `M_Neck` | `swing_twist` | 承担颈部总活动度 `60%`，对齐头部旋转目标 |
| `L/R_Clavicle` | `L/R_Clavicle` | `M_Spine_2` | `swing_twist` | 锁骨 2-DOF Swing，`Twist = 0°` |
| `L/R_Shoulder` | `L/R_Shoulder_Helper`, `PreRot`, `Shoulder` | `L/R_Clavicle` | `swing_twist` | 合并共原点 3 骨；上臂轴向扭转与肩球窝 |
| `L/R_Elbow` | `L/R_Elbow_Helper`, `L/R_Elbow` | `L/R_Shoulder` | `hinge` | 单轴铰链（仅绕解剖屈曲轴 `0° ~ 145°`） |
| `L/R_Wrist` | `L/R_Wrist_Rot`, `L/R_Wrist` | `L/R_Elbow` | `swing_twist` | 合并前臂 Roll（`±85°`）与腕部 Swing 末端 |
| `L/R_Thigh` | `L/R_Thigh_Helper`, `PreRot`, `Thigh` | `Pelvis` | `swing_twist` | 合并共原点 3 骨；大腿轴向扭转与髋球窝 |
| `L/R_Knee` | `L/R_Knee_Helper`, `L/R_Knee` | `L/R_Thigh` | `hinge` | 单轴铰链（仅绕解剖屈曲轴 `0° ~ 160°`） |
| `L/R_Foot` | `L/R_Foot` | `L/R_Knee` | `swing_twist` | 脚尖水平偏航（小腿轴 Twist）收紧至 `±15°`，迫使大幅转向由髋部分担 |

- **核心 IK 不参与骨（37 根）**：`Root`（1 根，整体移动占位）、`L/R_Toe`（2 根）与 `L/R_Finger_1a..5c`（30 根，由阶段 2 局部映射）、`L/R_Butt_P` 与 `L/R_Breast_P`（4 根，由阶段 2 物理后处理求解）。

### 2. 解剖局部参考基 `[e_flex, e_lat, e_twist]`

由于 Blender EditBone 骨轴在躯干、上肢、下肢间存在差异，初始化时 `LogicalSkeleton._build_anat_frame_and_limit` 为每个节点构造统一的右手正交解剖基 `anat_basis`（以 Rest Pose 为零位）：
- **`e_twist`（Z 列）**：骨段指向（`L/R_Foot` 使用小腿垂向 `-Z`，使水平脚尖转向直接对应 Twist `±15°`）。
- **`e_flex`（X 列）**：正向右手螺旋旋转对应**解剖前屈/屈曲**（脊柱/头/髋前倾、肘前屈、膝后屈）。
- **`e_lat`（Y 列）**：`e_twist × e_flex`，对应侧弯或内收/外展。
- **A-Pose 与 Rest 外翻补偿**：
  - `GOH_Ref_Skeleton_V2` 的 Rest Pose 为双臂外展约 `55°` 的 A-Pose，故 `L/R_Shoulder` 相对于 Rest Pose 的上举限位设为 `135°`（对应解剖外展约 `190°` 上限内覆盖过顶）、内收下垂 `85°`；
  - 大腿与小腿在 Rest Pose 下存在约 `2°` 轻微外翻夹角，肢体求解器通过平面投影扣除沿铰链轴的轴向偏置，确保 Rest Pose 零偏移。

---

## 三、核心求解算法与流程

### 1. 四元数工具与关节限位投影

- **半球对齐（`quat_shortest`, `quat_angle_deg`, `quat_slerp_short`）**：所有四元数运算统一归入 $w \ge 0$ 半球，避免 `mathutils.Quaternion.rotation_difference` 跨越对跖点时出现 $360^\circ - \theta$ 假跳变。
- **限位投影（`project_joint_limit`）**：
  - 将父子相对旋转 $q_{\text{rel}} = q_p^{-1} q_c$ 共轭变换到 `anat_basis` 下得 $q_{\text{anat}}$：
  - **`hinge`**：对 $(1, 0, 0)$ 做 Swing-Twist 拆解，丢弃侧摆与滚转，仅保留并钳位屈曲角至 `[-flex_neg_deg, +flex_pos_deg]`；
  - **`swing_twist`**：对 $(0, 0, 1)$ 做 Swing-Twist 拆解；Twist 乘以 `twist_scale` 后钳位至 `[twist_min_deg, twist_max_deg]`；Swing 在 $(e_{\text{flex}}, e_{\text{lat}})$ 象限内用**非对称四向椭圆锥**半径
    $$\theta_{\max}(u_x, u_y) = \left(\sqrt{(u_x / L_x)^2 + (u_y / L_y)^2}\right)^{-1}$$
    进行平滑钳位。

### 2. 单帧迭代求解流水线（`CorePBIKSolver.solve_frame`）

1. **状态初始化（Warm Start）**：
   - 若启用 `warm_start` 且存在上一帧解，则将上一帧节点位置/旋转按当前 `Pelvis` 输入增量刚体迁移作为初值，并将 `M_Spine_2` 半程插值至当前输入，随后执行前向 FK 重建精确骨长；否则由 Rest Pose 直接对齐 `Pelvis` / `M_Spine_2` / `M_Head` 起步。
2. **每轮 PBIK 迭代（共 `iterations = 24` 轮）**：
   - **Step 1 · Andy Nicholas Soft-IK 目标调制（`_soft_ik_target`）**：
     基于当前肩/髋关节位置与肢体总长 $D = L_1 + L_2$，在接近伸直的过渡区间 $D_{\text{soft}} = D - S$（其中 $S = \min(0.008\text{ m}, D - D_{\text{rest}} + 0.004\text{ m})$）启用指数平滑衰减：
     $$d_{\text{new}} = D_{\text{soft}} + S \left(1 - e^{-(d - D_{\text{soft}}) / S}\right)$$
     既防止接近 $180^\circ$ 伸直时的瞬间弹跳，又避免静息微屈站立腿被过度缩短离地。
   - **Step 2 · 二段式铰链肢体精确对齐（`_align_hinge_limb_triplet`）**：
     针对 `Shoulder -> Elbow -> Wrist` 与 `Thigh -> Knee -> Foot`：
     1. 扣除沿铰链轴的静息偏置后，按余弦定理与固有静息弯角精确求解铰链（`Elbow`/`Knee`）屈曲角并钳位；
     2. 计算弯曲后末端方向与目标射线的**最短弧摆动**旋转根关节（`Shoulder`/`Thigh`），保证对任意 Rest Pose 外翻角均能精准命中目标射线；
     3. 绕目标弦向量温和引导极向量（手臂朝向后外下方；腿部使用 `_compute_level_foot_pole_hint` 先将 `Foot_Up` 旋回 `Pelvis_Up` 剥离跖屈/背屈俯仰后再提取水平偏航，并采用 `_smoothstep` 连续渐变权重在接近奇异共线区平滑交由 Warm Start 保持连贯，消除硬阈值跳变）。
   - **Step 3 · 全身自底向上拉伸拉动（Bottom-Up Pull）**：
     末端位置直接拉向**未经 Soft-IK 截断的原始目标 `raw_pos_targets`**，从而使上方的 `L/R_Clavicle`、`M_Spine_1`、`M_Spine_2`、`Pelvis` 能真正感知超伸拉力并按刚度分配参与代偿（对 `Clavicle` 赋予不低于 `0.35` 的旋转分担以实现自然耸肩/前引）；位置间隙乘以 `over_relaxation = 1.3` 按逆质量分配回传。
   - **Step 4 · 冗余姿态保持与头颈分担**：
     `M_Spine_1`、`M_Neck`、`L/R_Clavicle` 按 `pose_retention_gain * stiffness` 轻微回拉至父骨齐平方向防漂移；`M_Head` 对齐目标后将 `40%` 残余旋转误差分担给 `M_Neck`。
   - **Step 5 · 轴向扭转耦合传递（Twist-Only Upstream Coupling）**：
     当 `Wrist` / `Foot` 旋转目标超出自身限位（如脚尖外展 $40^\circ$ 超出踝偏航 $\pm 15^\circ$）时，提取残余旋转在肩/髋骨轴上的**纯 Twist 分量**并乘以弯曲衰减系数 `bend_align = max(0.20, 0.5 * (1 + u_upper · u_lower))` 向上传递给 `Shoulder` / `Thigh`，既实现站姿扭转联动，又防止深蹲大弯折时脚踝旋转反向拖偏膝盖弯曲平面（严格保持 `Position > Rotation`）。
   - **Step 6 · 硬钳位、全限位投影与精确骨长 FK**：
     先后执行 `_clamp_pelvis_and_spine2`（`3 cm / 5°` 与 `5°`）、`_enforce_all_joint_limits`、二次硬钳位，以及 `_propagate_fk_positions` 强制消除任何骨骼拉伸。
3. **迭代收尾抛光**：再执行一次纯净的两段式肢体对齐 + 末端旋转限位投影，确保最终位置误差收敛且全部关节严格位于解剖限位内。

### 3. 全序列求解与离线 1€ 滤波（`CorePBIKSolver.solve_sequence`）

1. 顺序执行 `solve_frame` 完成全帧段 Warm Start 求解；
2. 对内部关节（排除 `Pelvis`、`M_Spine_2`、`L/R_Wrist`、`L/R_Foot` 等直接目标骨）的世界旋转轨迹执行**双向零相移 Casiez (2012) One-Euro Filter**（前向 + 反向各一遍，消除相位滞后）；
3. 从平滑后姿态出发执行 `10` 轮轻量末端抛光迭代，重新锁死手脚与目标的接触精度。

---

## 四、关键参数与成熟方案来源表

以下参数直接定义于 `IKConfig` 与 `LogicalSkeleton._build_anat_frame_and_limit`：

| 参数 | 当前数值 | 成熟方案 / 权威来源 |
| :--- | :--- | :--- |
| `iterations` | `24` | **Unreal Engine 5 `FRigUnit_PBIK`**：默认 `20`（多肢体全身推荐 `16~32`） |
| `max_angle_deg` | `30.0°` | **UE5 `FRigUnit_PBIK.MaxAngle`**：默认值 `30.0°`（单步旋转防发散） |
| `over_relaxation` | `1.3` | **UE5 `FRigUnit_PBIK.OverRelaxation`**：默认值 `1.3`（加速位置收敛） |
| `mass_multiplier` | `1.0` | **UE5 `FRigUnit_PBIK.MassMultiplier`**：默认值 `1.0` |
| `stiffness_power` | `2.0` | `[0, 1]` 刚度映射到逆活动度 $(1 - s)^2$（下限 `1e-4`） |
| `pose_retention_gain` | `0.06` | 冗余自由度（`Spine_1` / `Neck` / `Clavicle`）弱回拉增益 |
| `effector_pos_alpha` / `rot_alpha` | `1.0` / `0.85` | **Position > Rotation** 末端权重优先 |
| `head_rot_alpha` | `0.95` | 头部旋转目标对齐增益 |
| `pelvis_max_pos_offset_m` / `rot` | `0.03 m` / `5.0°` | [IK_Params.md](../../../IK_Params.md) 已确认硬钳位 |
| `spine2_max_rot_offset_deg` | `5.0°` | [IK_Params.md](../../../IK_Params.md) 已确认硬钳位 |
| `soft_ik_softness_m` | `0.008 m` | **Andy Nicholas Soft-IK** 指数缓冲（渐近线为 $D$） |
| `elbow_preferred_flex_deg` / `knee` | `8.0°` / `4.0°` | **UE5 PBIK `PreferredAngles`** 防直臂/直膝奇异 |
| `one_euro_min_cutoff_hz` / `beta` / `d_cutoff_hz` | `2.5 Hz` / `0.05` / `1.0 Hz` | **Casiez et al. (2012) One-Euro Filter**（`d_cutoff = 1.0 Hz` 为原论文默认值） |
| `aim_ik_iterations` / `aim_clavicle_assist` | `12` / `0.45` | **`"aim_ik"` 模式专用参数**：局部上肢精修迭代数与锁骨协同比例（手部相对偏移严格零缩放） |
| `prealign_spine_extra_flex/ext` & `pelvis_pitch` | `+27.0° / -18.0°` & `+22.5° / -15.0°`（`reg = 0.002`） | **`"full_body"` 预配准参数**：等权 4 末端闭式质心平移 + 矢状面脊柱/骨盆配合搜优，重定新锚点且不回拉 |
| 分级 `stiffness` 表 | `Pelvis 0.98`, `Spine_2 0.92`, `Clavicle 0.85`, `Spine_1 0.80`, `Neck 0.75`, `Thigh 0.55`, `Head 0.50`, `Shoulder 0.45`, `Knee 0.30`, `Elbow 0.25`, `Foot 0.20`, `Wrist 0.15` | [IK_Params.md](../../../IK_Params.md) 结合 **UE5 PBIK 人形惯例**（`Clavicle` `0.7~0.9`、`Spine` 下柔上硬） |
| 各关节 `JointLimitSpec` | 脊椎 `80°/30°/±30°/±40°`、颈头 `50°/60°/±45°/±75°`、锁骨 `30°/8°/±20°/0°`、肩 `135°/85°/130°/55°/-90°~+70°`、肘 `0°~145°`、腕/前臂 `±75°/20°/35°/±85°`、髋 `120°/25°/45°/25°/±45°`、膝 `0°~160°`、踝 `50°/20°/30°/20°/±15°` | **AAOS / AMA / OpenSim** 生物力学关节活动度标准（见 [IK_Params.md](../../../IK_Params.md)） |

---

## 五、TC0–TC6 实测验证汇总

通过 [test_ik_core.py](../../TempScripts/test_ik_core.py) 在 Blender 5.2 中的 `GOH_Ref_Skeleton`（V2）上连续跑通 7 组测试用例（报告见 [ik_core_test_report.json](../../TempScripts/ik_core_test_report.json)）：

| 用例 | 实测最大误差 / 核心表现 | 验证结论 |
| :--- | :--- | :--- |
| **TC0_RestSanity** | 腕误差 `1.27 mm`，足误差 `1.34 mm`，旋转误差 `0.00°` | 静息零偏移、无膝外翻误差 |
| **TC1_DeepSquat** | 腕误差 `1.75 mm`，足误差 `1.34 mm`，膝反折 `0` 次，最大跳变 `12.53°` | 膝单轴屈曲稳定、足底精准贴地 |
| **TC2_OverheadFarReach** | 腕目标超臂长 `64 mm` 时误差 `20.96 / 31.51 mm`，最大跳变 `30.49°` | 锁骨与 Soft-IK 平滑代偿，无过顶极向量翻转 |
| **TC3_CrossBodyTwist** | 腕误差 `3.06 / 2.80 mm`，足误差 `1.34 mm`，最大跳变 `27.86°` | 跨体伸手与高扭转平滑无奇异跳变 |
| **TC4_FootYawWalk** | `40°` 外八步态下左大腿扭转 `25.45°`，评估误差 `0.002 mm`，最大跳变 `5.85°` | `Foot ±15°` 限位成功驱动髋部分担扭转 |
| **TC5_HeadSpineTwist** | 头部朝向误差 `0.00°`，`M_Spine_2` 微调 `1.56°`，最大跳变 `16.93°` | 头颈 `40:60` 与低 Roll 约束工作正常 |
| **TC6_ImpossibleTarget** | `Pelvis` 偏移 `0.09 mm / 2.16°`，`M_Spine_2` `1.74°`，限位违例 `0.00°`，跳变 `0.79°` | 不可达矛盾目标下 `Position > Rotation` 与硬钳位零违例 |

### 模式 2 / 模式 3 真实 GOH `.anm` 回归验证（Blender 5.1.0）

通过 [test_ik_modes.py](../../TempScripts/test_ik_modes.py)、[test_joint_angle_mode.py](../../TempScripts/test_joint_angle_mode.py) 与 [test_aim_ik_mode.py](../../TempScripts/test_aim_ik_mode.py) 在 [GOH_Ref_Skeleton_V2.blend](../../../assets/GOH_Ref_Skeleton_V2.blend) 与 [GOH_Ref_Skeleton_V2_Skin_Example.blend](../../../assets/GOH_Ref_Skeleton_V2_Skin_Example.blend) 上验证通过：

- **`joint_angle`（`anim_run_empty_all.anm`，37 帧）**：双踝中点误差 `3.3e-05 mm`，左肘弯曲角 `68.76° -> 68.75°`，70 骨拆解误差 `0.0°`；半身 `anim_sprint_gun_2hand_up.anm` 下肢与 `Pelvis` 保持 Rest Pose（`0.0` 偏移/旋转）。
- **`aim_ik`（`squat_assault-fire_rifle.anm`，11 帧全身瞄准）**：
  - V2 参考骨架：左/右腕相对上胸偏移误差 `0.8355 / 0.0002 mm`，双手握持间距误差由 `joint_angle` 的 `160.06 mm` 降至 **`0.37 mm`**；
  - 带蒙皮示例骨架（珊瑚宫心海）：左/右腕偏移误差 `0.3097 / 0.0002 mm`，握持间距误差 **`0.14 mm`**（已通过 Live Bridge 推送至视口预览）。
- **`aim_ik`（`stand_assault-fire_rifle_up.anm`，8 帧半身瞄准）**：左/右腕误差 `1.6023 / 0.0002 mm`（V2）/ `0.9651 / 0.0829 mm`（蒙皮示例），握距误差降至 `0.86 mm` / `0.57 mm`，下肢及 `Pelvis` 严格保持 `0.0` 偏移。
- **`aim_ik`（`anim_sprint_gun_2hand_up.anm`，94 帧半身持枪跑，`right_hand` 回退）**：左/右腕误差 `0.3506 / 0.0004 mm`（V2）/ `0.4437 / 0.0003 mm`（蒙皮示例），70 骨拆解误差 `0.0°`。
- **`full_body`（`anim_run_empty_all.anm` 在蒙皮示例骨架，37 帧、严格零动画缩放）**：`max_wrist_pos_err_mm = 9.643 mm`、`max_foot_pos_err_mm = 0.264 mm`、`max_pelvis_pos_offset_mm = 0.008 mm`、`max_decomp_err_deg = 0.0°`。
- **`full_body`（`cannon_small_charger2_reload.anm` 在蒙皮示例骨架，100 帧极端深蹲装填、严格零动画缩放）**：启用 `Pelvis/Spine` 4 点预配准与去俯仰 Smoothstep 极向量后，四末端误差从 `266.0 / 291.0 / 513.8 / 132.0 mm` 降至 `129.07 / 163.36 / 79.83 / 25.77 mm`，`45–55 / 60–70 / 90–100` 帧腿部跳变完全消除，全序列前三跳变仅上肢（`f39 R_Elbow 24.8°`、`f39 R_Wrist 23.02°`、`f38 R_Elbow 16.83°`），`max_decomp_err_deg = 0.0°`。
