# 动画映射与物理模拟算法文档（`goh_anim_mapper.py`）

本文档完整梳理 [goh_anim_mapper.py](../goh_anim_mapper.py) 的算法流程、旋转拆解公式、`Helper` 空间对齐回填、末端映射标定、胸臀弹簧球棍物理模拟及全关键参数。本模块承接阶段 1 [goh_ik_core.py](../goh_ik_core.py) 的逻辑节点求解结果，负责将其还原至完整的 **70 骨标准骨架**并烘焙为 Blender 动作关键帧。

---

## 一、总体职责与执行顺序

按 [Discussion.md](../../../Discussion.md) 第一章第 5 节流水线约定，`FullBodyAnimMapper.map_sequence` 在核心 IK 与离线平滑全部完成后按以下严格顺序执行：

1. **核心节点与 `Pelvis` 平移转换**：将 `IKFrameResult` 中的世界增量旋转与 `Pelvis` 平移转为 Blender `PoseBone.rotation_quaternion` 与 `location`。
2. **四元数 Swing-Twist 拆解**：将逻辑 `Shoulder`、`Thigh`、`Wrist` 旋转无损拆解到 `PreRot + Original` 与 `Rot + Original` 双骨链。
3. **空间对齐的 `Helper` 50% SLERP 回填**：计算全部 8 根 `*_Helper` 过渡骨的半程旋转（**需先于 `Butt_P` 物理模拟执行**，因为 `L/R_Butt_P` 挂载在 `L/R_Thigh_Helper` 下）。
4. **末端 `Toe` 与手指 `0-1` 弯曲映射**：施加 `L/R_Toe` 单轴折弯与 30 根指骨 `0-1` 握拳模板。
5. **离线弹簧球棍物理模拟**：提取 `L/R_Breast_P` 与 `L/R_Butt_P` 的世界挂载点轨迹，执行零滚转 2-DOF 阻尼弹簧模拟（支持 `"zero"` / `"loop"` 边界模式）。
6. **70 骨关键帧烘焙**：由 `bake_mapped_sequence_to_armature` 写入 Blender Pose 关键帧。

---

## 二、核心算法详解

### 1. 世界增量到 Blender 局部四元数转换（`compute_bone_local_quat_from_world_deltas`）

已知节点与父节点的 Rest-World 增量旋转 $q_{\text{world\_delta}}$、$p_{\text{world\_delta}}$，以及 Blender 骨架编辑态 Rest 旋转 $Q_{\text{rest}}$、$Q_{p,\text{rest}}$：
$$Q_{\text{parent\_cur}} = p_{\text{world\_delta}} \cdot Q_{p,\text{rest}},\qquad Q_{\text{node\_cur}} = q_{\text{world\_delta}} \cdot Q_{\text{rest}}$$
$$Q_{\text{rest\_rel}} = Q_{p,\text{rest}}^{-1} Q_{\text{rest}},\qquad Q_{\text{cur\_rel}} = Q_{\text{parent\_cur}}^{-1} Q_{\text{node\_cur}}$$
$$\text{PoseBone.rotation\_quaternion} = Q_{\text{rest\_rel}}^{-1} \cdot Q_{\text{cur\_rel}}$$
当 `Pelvis` 存在世界空间平移增量 $\Delta \mathbf{p}_{\text{world}}$ 时，转换为 `Pelvis` 局部坐标系位移：$\mathbf{loc}_{\text{pb}} = R_{\text{Pelvis,rest}}^T \Delta \mathbf{p}_{\text{world}}$。

### 2. Swing-Twist 轴向拆解（`PreRot` vs `Rot`）

在辅助骨 `Aux` 的 Rest 局部坐标系下（局部 `+Y = (0, 1, 0)` 为骨段纵向滚转轴），先计算关节总相对旋转：
$$q_{\text{joint}} = Q_{\text{aux,rest}}^{-1} \left(q_{\text{parent}}^{-1} q_{\text{node}}\right) Q_{\text{aux,rest}}$$

- **模式 A：`PreRot -> Original`（`L/R_Shoulder`、`L/R_Thigh`）**
  - 按 [MainDoc.md](../../../MainDoc.md) 规范，父骨 `PreRot` 负责**滚转外旋转（Swing）**，子骨 `Original` 负责**滚转（Twist）**：
    $$q_{\text{joint}} = q_{\text{swing}} \cdot q_{\text{twist}} \implies \text{PreRot} \leftarrow q_{\text{swing}},\quad \text{Original} \leftarrow q_{\text{twist}}$$
- **模式 B：`Rot -> Original`（`L/R_Wrist_Rot -> L/R_Wrist`）**
  - 父骨 `Wrist_Rot` 在前，负责**小臂滚转（Twist）**；子骨 `Wrist` 在后，负责**腕部俯仰/偏航（Swing）**。
  - 通过求逆变换 `swing_twist_twist_first` 实现“先 Twist 后 Swing”精确拆解：
    $$q_{\text{joint}}^{-1} = q_{\text{sw}}' \cdot q_{\text{tw}}' \implies q_{\text{joint}} = \underbrace{(q_{\text{tw}}')^{-1}}_{q_{\text{twist}}} \cdot \underbrace{(q_{\text{sw}}')^{-1}}_{q_{\text{swing}}}$$
  - 对 `Wrist_Rot` 强制复验并钳位至 `±85°`（前臂旋前/旋后 ROM）。

### 3. 空间对齐的 `Helper` 50% SLERP（`_space_aligned_half_slerp`）

映射关系（[MainDoc.md](../../../MainDoc.md) 第 19 行）：
- `L/R_Shoulder_Helper` ← `0.5 × L/R_Shoulder_PreRot`（同挂 `L/R_Clavicle` 下）
- `L/R_Elbow_Helper` ← `0.5 × L/R_Elbow`（同挂 `L/R_Shoulder` 下）
- `L/R_Thigh_Helper` ← `0.5 × L/R_Thigh_PreRot`（同挂 `Pelvis` 下）
- `L/R_Knee_Helper` ← `0.5 × L/R_Knee`（同挂 `L/R_Thigh` 下）

为兼容未来转换模型中 `Helper` 与参照骨 Rest Pose 骨轴不一致的情况，严禁直接拷贝局部四元数，而是按 [Discussion.md](../../../Discussion.md) 原则执行空间对齐转换：
1. 取参照骨相对父骨的世界增量 $q_{\text{rel\_world}} = q_{\text{parent}}^{-1} q_{\text{ref}}$；
2. 投影至参照骨自身 Rest 坐标系：$q_{\text{in\_ref}} = Q_{\text{ref,rest}}^{-1} q_{\text{rel\_world}} Q_{\text{ref,rest}}$；
3. 映射回 `Helper` 的 Rest 坐标系并取 `50%` 球面插值：
   $$q_{\text{helper\_world}} = q_{\text{parent}} \cdot \text{SLERP}\!\left(I,\; Q_{\text{hlp,rest}}\, q_{\text{in\_ref}}\, Q_{\text{hlp,rest}}^{-1},\; 0.5\right)$$

### 4. `Toe` 单轴折弯与手指 `0-1` 自动标定

- **`L/R_Toe` 单轴映射**：输入角度 `l_toe_deg` / `r_toe_deg` 钳位至 `[-45°, +45°]`（`+` 为向上背屈，`-` 为向下跖屈）。脚本动态以 `toe_fwd_world × (0, 0, 1)` 构造水平横折轴并转入 `Toe` 局部空间，不依赖静态骨轴假设。
- **手指 `0-1` 模板自动标定（`calibrate_finger_curl_template`）**：
  - 借鉴 [BoneAlignment.md](../../../BoneAlignment.md) 的 `GetExpectedRotationAxis` 试探旋转思路：遍历指骨局部 `±X / ±Y / ±Z` 六向候选轴（排除沿指骨的滚转轴），选出使指节末端最显著向掌心方向移动的局部屈曲轴，以及令四指近节（`*a`）向中指微拢的侧偏轴。
  - 在 `GOH_Ref_Skeleton_V2` 上实测探明 30 根指骨屈曲轴均为局部 `-X`，四指并拢轴为左 `+Z` / 右 `-Z`。

### 5. 胸/臀弹簧球棍物理模拟（`_solve_spring_ball_stick_bone`）

在所有 IK、`PreRot`/`Rot` 与 `Helper` 完成后，对 `L/R_Breast_P`（父骨 `M_Spine_2`）与 `L/R_Butt_P`（父骨 `L/R_Thigh_Helper`）执行全帧段离线计算：

1. **世界挂载轨迹提取**：逐帧计算物理骨挂载原点 $\mathbf{p}_{\text{mount}}(t)$、无偏转世界基准轴 $\mathbf{u}_0(t)$（`+Y` 骨方向）及平衡球心位置 $\mathbf{p}_{\text{eq}}(t) = \mathbf{p}_{\text{mount}}(t) + L \cdot \mathbf{u}_0(t)$；平衡速度 $\dot{\mathbf{p}}_{\text{eq}}(t)$ 采用中心差分求得（`"loop"` 模式下首尾循环差分）。
2. **有阻尼弹簧 ODE 子步积分**：
   在每帧内划分 `substeps = 4` 个子步，在世界空间积分虚拟小球位置 $\mathbf{x}(t)$：
   $$\ddot{\mathbf{x}} = \omega_0^2 \left(\mathbf{p}_{\text{eq}}(t) - \mathbf{x}\right) + 2 \zeta \omega_0 \left(\dot{\mathbf{p}}_{\text{eq}}(t) - \dot{\mathbf{x}}\right),\qquad \omega_0 = 2\pi f_{\text{hz}}$$
   直接对 $\mathbf{x}(t)$ 积分可自然响应挂载点加速度，且避免对位置求二阶数值导数放大离散噪声。
3. **最大偏转角锥形钳位与零滚转输出**：
   - 将向量 $\mathbf{x}(t) - \mathbf{p}_{\text{mount}}(t)$ 钳位在以 $\mathbf{u}_0(t)$ 为轴、半顶角 $\theta_{\max}$ 的圆锥内，防止剧烈加速导致虚拟球飞过根部引起 $180^\circ$ 翻转；
   - 由最小弧旋转 `u0.rotation_difference(u_clamped)` 计算世界偏转四元数，从数学定义上严格保证 **`Roll = 0°`**。
4. **双边界模式（`physics_boundary_mode`）**：
   - **`"zero"`（单次动作）**：首帧从平衡零偏转启动；末尾 `zero_mode_fade_seconds = 0.35 s` 窗口内使用余弦淡出窗 $w(\tau) = 0.5(1 + \cos(\pi \tau))$ 平滑归零至精确 `0.0°`。
   - **`"loop"`（循环动作）**：首尾相连循环预热运行 `loop_warmup_passes = 4` 遍，使末帧与首帧的位置和速度收敛至周期稳态。

---

## 三、关键参数配置表（`AnimMapperConfig`）

| 参数名 | 当前数值 | 适用对象 | 来源与说明 |
| :--- | :--- | :--- | :--- |
| `fps` | `30.0` | 物理与淡出窗 | 与输入动画帧率一致（可配置） |
| `toe_max_angle_deg` | `45.0°` | `L/R_Toe` | [IK_Params.md](../../../IK_Params.md) 讨论确认上下限位 `±45°` |
| `wrist_rot_max_twist_deg` | `85.0°` | `L/R_Wrist_Rot` | **AAOS** 前臂旋前/旋后 ROM `±85°` |
| `finger_curl_a/b/c_deg` | `85° / 100° / 70°` | `2~5` 指三节 | **AAOS** 指骨屈曲 ROM + V2 骨架自动标定 |
| `finger_splay_deg` | `{2: +4°, 3: 0°, 4: -4°, 5: -8°}` | `2~5` 指近节 `*a` | 握拳向中指自然收拢角度（`L: +Z / R: -Z`） |
| `thumb_curl_a/b/c_deg` | `35° / 55° / 65°` | 拇指 `1a/1b/1c` | **AAOS** 拇指屈曲/对掌 ROM + V2 骨架自动标定 |
| `physics_boundary_mode` | `"zero"` / `"loop"` | 全部 `_P` 物理骨 | [MainDoc.md](../../../MainDoc.md) / [IK_Params.md](../../../IK_Params.md) 要求参数 |
| `breast_spring_freq_hz` / `damping_ratio` | `3.5 Hz` / `0.35` | `L/R_Breast_P` | [IK_Params.md](../../../IK_Params.md) |
| `breast_max_deflection_deg` | `25.0°` | `L/R_Breast_P` | [IK_Params.md](../../../IK_Params.md) 锥形最大偏转角 |
| `butt_spring_freq_hz` / `damping_ratio` | `4.5 Hz` / `0.45` | `L/R_Butt_P` | [IK_Params.md](../../../IK_Params.md) |
| `butt_max_deflection_deg` | `18.0°` | `L/R_Butt_P` | [IK_Params.md](../../../IK_Params.md) 锥形最大偏转角 |
| `zero_mode_fade_seconds` | `0.35 s` | `"zero"` 模式 | [IK_Params.md](../../../IK_Params.md) 末尾归零平滑窗口 |
| `physics_substeps` | `4` | 弹簧 ODE 积分 | 每帧 4 子步保证 `4.5 Hz` 下数值稳定 |
| `loop_warmup_passes` | `4` | `"loop"` 模式 | 4 遍周期预热确保首尾连续衔接 |

---

## 四、实测验证汇总

通过 [test_anim_mapper.py](../../TempScripts/test_anim_mapper.py)（报告见 [anim_mapper_test_report.json](../../TempScripts/anim_mapper_test_report.json)）与 [check_finger_and_loop.py](../../TempScripts/check_finger_and_loop.py) 在 Blender 5.2 中的 `GOH_Ref_Skeleton`（V2）上完成以下量化审计：

1. **旋转拆解与 `Helper` 纯度**：
   - `PreRot` 残余滚转、`Shoulder/Thigh` 残余摆动、`Wrist_Rot` 残余摆动、`Wrist` 残余滚转全部为 **`0.0000°`**；
   - 全部 8 根 `*_Helper` 与参照骨 `50%` 角度偏差上限 **`0.0154°`**。
2. **Blender 评估位置一致性**：
   - 对比阶段 1 逻辑解与阶段 2 全 70 骨烘焙后的 Blender `depsgraph` 世界位置，`L/R_Wrist`、`L/R_Elbow`、`L/R_Foot` 最大偏差为 **`0.0002 mm`**。
3. **手指与脚趾映射**：
   - 握拳 `curl = 1.0` 时 `L_Finger_1c ~ 5c` 指尖至掌心距离由伸直态 `0.0835 ~ 0.1335 m` 均匀收拢至 `0.0180 ~ 0.0452 m`；
   - `L_Toe` `+25° / -35°` 实测分别正确产生向上（`+0.0114 m`）与向下（`-0.0456 m`）偏转。
4. **物理模拟约束与边界模式**：
   - 4 根物理骨全序列轴向滚转误差均为 **`0.0000°`**；
   - 剧烈跳跃急停压测中严格触发胸部 `25.0°` / 臀部 `18.0°` 锥限位而不翻转；`"zero"` 模式下首尾帧偏转精确归 **`0.0°`**；
   - 在 48 帧光滑周期上下起伏测试下，`"loop"` 模式末帧到首帧接缝步长为 **`0.1427°`**（与首帧步长 `0.1251°` 连续衔接）。
