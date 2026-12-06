# 设计讨论记录

本文档用于记录 [MainDoc.md](MainDoc.md) 在算法设计讨论中已经确认的结论，以及尚待拍板的事项。
所有刚度、比例与限位数值单独维护在 [IK_Params.md](IK_Params.md) 中，并标注其数值来源。

## 一、已确定事项

### 0. 项目定位与技术选型边界
* **项目性质**：个人游戏 MOD（非商用），无需考虑商业许可限制，也**不强制要求参考/引用方案必须开源**。
* **技术路线边界**：不考虑机器人仿真控制方案（如 Pinocchio、MuJoCo、Pink 等），重点聚焦**游戏与影视动画领域的 IK / 绑定方案**。
* **架构扩展性要求**：当前方案设计需考虑与后续 **Full-Body IK（尤其是锁骨推理）** 结合的兼容性。

### 1. 输入定义、参考空间与松弛边界
* **【硬性约束】禁止对输入动画做任何比例缩放**：所有的 IK 计算（含 `.anm` 适配与各求解模式）**严禁对输入动画施加任何按腿长/臂长/身高的缩放**（仅做固定的引擎物理单位换算 `1 unit = 0.05 m` 与刚体地面锚定平移）；模型体型尺度缩放**只允许在骨骼对齐阶段完成**，以确保 IK 忠实还原人物与场景/武器/载具的真实交互空间位置。
* **参考空间与坐标系**：输入值（`Pelvis`、手、脚、头、`M_Spine_2`）均为**世界空间绝对值**，且输入数据的坐标轴系会提前对齐到 Blender 坐标系。
* **位置锚点**：手、脚等输入位置均对应**关节中心**（即对应目标骨骼 `Wrist` / `Foot` 的关节头 Head）。
* **旋转表示与基准**：手、脚、头、`Pelvis`、`M_Spine_2` 的旋转输入均为单位四元数（Quaternion）；角色处于 Rest Pose 时输入为单位四元数 $I = (1, 0, 0, 0)$，即目标世界朝向为 `input_quat @ rest_world_quat`。
* **脚趾输入**：为一个**单独的角度数字**，表示相对 `Foot` 无折弯状态的单轴折弯角；仅允许上下折弯（暂定上下 `±45°`，见参数表）。
* **脊椎输入**：对应 `M_Spine_2` 的总旋转量；当手目标较远或抬高、需要锁骨联动 / FBIK 推理时，允许 `M_Spine_2` 在 **<= 5°** 范围内做受限微调。
* **Pelvis 输入**：位置与旋转基本对齐输入，允许在 **位置 <= 3 cm、旋转 <= 5°** 范围内做受限微调。
* **手指弯曲映射**：`0-1` 弯曲到指骨局部旋转的映射暂定，待构建测试模型后再标定。

### 2. 总体实现、求解路线与数学基础
* **总体 IK 路线（路线 2）**：采用**游戏式位置迭代 Full-Body IK（借鉴 Unreal `PBIK` 思路）**，在 Blender Python 中离线求解，再结合 Swing-Twist 拆解还原 `PreRot`/`Rot`/`Helper`。
* **逻辑骨架映射**：`PreRot` / `Rot` 与对应原始骨的**关节头重合在同一关节原点**，因此 PBIK 在合并后的逻辑骨架上迭代求解，求解后通过四元数 Swing-Twist 分解回填到拆解骨骼与 `Helper`。
* **冲突优先级与平滑策略**：
  * 末端目标发生位置与旋转冲突时，**位置优先**；
  * 求解采用 **Warm Start**（从上一帧结果出发），并允许对结果做**时序平滑**；
  * 球窝关节采用 **Swing-Twist 分离限位**、铰链关节采用单轴限位，四肢接近伸直时启用 **Soft-IK**。
* **参数独立管理**：刚度、比例、限位等可调参数统一存放于 [IK_Params.md](IK_Params.md)，并明确记录数值来源（讨论确认 / 权威来源 / 临时值 / 试验确定）。
* **离线计算与四元数运算**：允许基于完整动画帧序列进行离线全局求解；旋转拆解与插值统一基于四元数实现，避免直接欧拉角拆解带来的万向节锁。

### 3. 骨骼职责与拆解轴向
* **Root**：仅用于整体移动对象，不参与动画重建计算。
* **PreRot 扩展**：已为 `Thigh` 增加 `Thigh_PreRot`，含义与 `Shoulder_PreRot` 相同（`*_PreRot` 负责滚转外旋转，原始骨骼负责滚转）。
* **各滚转骨骼的轴向定义**：
  * `Shoulder`（含 `L_Shoulder` / `R_Shoulder`）：上臂轴。
  * `Wrist_Rot`：小臂轴。
  * （注：已从骨架中移除 `Foot_Rot`，踝/足旋转直接由 `Foot` 承担，大角度脚尖转向由髋部 `Thigh` 分担。）
* **`Helper` 骨骼 50% 旋转的空间对齐原则**：
  * `Helper` 骨骼在 Blender 编辑模式（Rest Pose）下的本地骨轴朝向可能与对应参照骨（如 `Thigh_Helper` vs `Thigh_PreRot`）不一致；计算 50% SLERP 时不可直接拷贝局部四元数，须先通过父空间或 Rest Pose 差异矩阵转换到同一参考轴系后再取 50% 旋转。

### 4. 物理模拟骨骼（`Butt_P` / `Breast_P`）
* **执行顺序**：在全身 IK（含 `Helper`）全部解算完成后单独执行。
* **自由度约束**：`Butt` 和 `Breast` 不发生任何滚转（Roll = 0），仅通过指向虚拟小球确定 2 DOF 摆动。
* **动力学模型**：通过世界空间速度变化计算加速度作为惯性驱动力，建立带**弹簧阻尼**与**最大偏转角限位**的弹簧球棍模型。
* **边界模式参数**：物理模拟需提供一个模式参数（**归零 / 循环**），用于支持单次动作末尾平滑归零或循环动作首尾连续衔接，确保动画开始和结束帧符合预期。

### 5. 整体解算流水线顺序（实现参考）
1. **逻辑骨架构建与 PBIK 迭代**：合并 `PreRot` / `Rot` 与对应原始骨为逻辑链，按输入目标执行 PBIK 迭代（Warm Start、分级刚度、Swing-Twist/单轴限位、Soft-IK、以及 `Pelvis` 3cm/5° 与 `M_Spine_2` 5° 硬钳位）。
2. **离线时序平滑**：对逻辑骨架（极向量/微调轨迹等）执行全帧段轻量时序平滑，消除奇异点附近帧间抖动。
3. **旋转拆解与 Helper 回填**：通过四元数 Swing-Twist 分解将联合旋转还原为 `*_PreRot` + 原始骨、`*_Rot` + 原始骨；并按 Rest Pose 轴向对齐原则计算各 `*_Helper` 的 50% 旋转。
4. **末端局部映射**：解算 `L/R_Toe` 单轴折弯（限位内）与左右手指 `0-1` 弯曲映射。
5. **物理模拟后处理**：在以上所有步骤完成后，逐帧提取 `L/R_Butt_P`（依赖 `L/R_Thigh_Helper` 的最终世界位姿）与 `L/R_Breast_P` 的世界空间挂载点轨迹，求导计算加速度并运行带阻尼、最大偏转限位和 `zero`/`loop` 边界条件的弹簧球棍求解，最终全部烘焙为 Blender Pose 关键帧。

---

## 二、待确认事项（仅剩外部文件接口格式）

架构、参数与算法均已在 `GOH_Ref_Skeleton_V2.blend` 上落地验证，仅剩以下外部接口适配项：
1. **外部输入数据文件格式**：待确认实际动画输入数据源的文件格式（JSON / CSV / BVH 等）以编写解析适配器；当前测试与实现默认采用 `fps = 30.0`（可配置）、`Toe` 输入单位为度数 `deg`（`+` 上翘背屈、`-` 下扣跖屈）。
2. *(已解决)* **手指 `0-1` 弯曲映射模板**：已通过 `calibrate_finger_curl_template` 在 [GOH_Ref_Skeleton_V2.blend](assets/GOH_Ref_Skeleton_V2.blend) 上自动探明并标定完成（详见 [IK_Params.md](IK_Params.md#L85-L92)）。

---

## 三、参考骨架（`GOH_Ref_Skeleton_V2`）成女均值比例调整已确认结论

基于 [Models_20261117_BoneDist_Adult.csv](Models_20261117_BoneDist_Adult.csv) 的成女组均值（以各自大腿长度为 `1.0` 归一化，在 Blender 编辑模式 `EditBone` 下直接修改，**零骨骼缩放**、且**所有骨骼均保持原本指向方向/旋转不变**），对 [assets/GOH_Ref_Skeleton_V2.blend](assets/GOH_Ref_Skeleton_V2.blend)（初版命名为 `GOH_Ref_Skeleton_GF2Ver.blend`，以 `GirlsFrontline VoymastinaDefault.pmx` 为基础位置、复用 `GOH_Ref_Skeleton` 70 骨结构）的逐项调整规则确认如下：

1. **a. 大腿长度（保持不变）**：固定 `L/R_Thigh` 3D 骨长为 `0.475082 m` 不变；`L/R_Thigh_PreRot`（`0.12 m`）与 `L/R_Thigh_Helper`（`0.08 m`）共原点同向。
2. **b. 大腿根部间距（`0.194892 -> 0.175350 m`）**：整条下肢（`L/R_Thigh* -> Knee* -> Foot -> Toe`）连同 `L/R_Butt_P` 整体沿 `X` 轴向中线内收平移 `9.771 mm`（单侧 `Thigh.x: ±0.097446 -> ±0.087675 m`），保持大腿与小腿倾角不变。
3. **c. 小腿长度（`0.487029 -> 0.480685 m`）**：沿当前 `Knee -> Foot` 方向缩短 `L/R_Knee` 至 `0.480685 m`，同时移动 `L/R_Foot` 与 `L/R_Toe` 跟随 `Knee.tail`（不移动 `Thigh` 及上身 `Z` 基准，`L/R_Knee_Helper` 保持 `0.08 m` 同向）。
4. **d. 上身总高度（`0.404540 -> 0.432782 m`）**：保持 `Pelvis` 与 `M_Spine_1.head` 相对 `Thigh` 中点位置不变，将 `M_Spine_1` 与 `M_Spine_2` 沿各自原骨方向等比例伸长（实测系数 `1.075558x`），`M_Neck`、`M_Head`、`L/R_Clavicle` 及上肢刚性跟随平移，使 `|Shoulder中点 - Thigh中点| = 0.432782 m`。
5. **e. 肩宽、锁骨与胸部（`0.299750 -> 0.249018 m`）**：
   - 将 `L/R_Shoulder.head.x` 内收至 `±0.124509 m`（`ratio_sh = 0.830752`），上肢后续骨骼同步内移；
   - 按 `ratio_sh` 同步缩放 `L/R_Clavicle` 相对 `Shoulder.head` 的向量（`Clavicle.head.x: ±0.054030 -> ±0.044886 m`），保持 `Clavicle` 原指向不变且**不二次影响肩宽**；
   - `L/R_Breast_P` 的 `Z/Y` 随 `M_Spine_2` 插值同步上移，`X` 坐标按肩宽收缩幅度的**折半比例**收窄（`0.915376x`，`±0.070170 -> ±0.064232 m`）。
6. **f. 上臂长度（`0.258345 -> 0.252206 m`）**：沿原 `L/R_Shoulder` 方向缩短至 `0.252206 m`，`Shoulder_PreRot`（`0.10 m`）与 `Shoulder_Helper`（`0.07 m`）占位长不变，下游骨骼刚性跟随。
7. **g. 小臂长度（`0.330296 -> 0.271229 m`）**：沿原 `L/R_Elbow` 方向缩短至 `0.271229 m`，`Elbow_Helper`（`0.07 m`）与 `Wrist_Rot`（`0.08 m`）占位长不变，手部刚性跟随。
8. **h & i. 手掌长宽（`0.074334 -> 0.085731 m`、`0.051034 -> 0.056143 m`）**：以 `Wrist.head` 为原点建立手掌局部正交基（纵轴 `Wrist -> 四指根中点`、横轴正交化 `2a -> 5a`、法向 `e_long × e_wid`），对 `1a..5a.head` 及 `Wrist.tail` 沿纵轴缩放 `1.153321x`、沿横轴缩放 `1.100042x`、沿法向缩放均值 `1.126681x`。
9. **j. 手指长度（`3a: 0.035450 -> 0.038292 m`、`3b: 0.023788 -> 0.025917 m`）**：保持每根指骨原指向与拇指解剖 Roll 不变，2~5 指及拇指第 1 节（`*a`）统一乘 `1.080168x`，第 2 节（`*b`）及第 3 末梢节（`*c`）统一乘 `1.089524x`。

---

## 四、XPS 对齐流程修订已确认结论（[align_xps_to_goh.py](tools/PyScripts/align_xps_to_goh.py) / [XPS_BoneAlignment.md](XPS_BoneAlignment.md)）

1. **原流程骨盆使用核查结论**：确认当前对齐流程全程未直接读取或变换 `"pelvis"` 骨骼本身，所有骨盆相关操作此前均施加于 `"root hips"`。
2. **Stage 1b 改写为单轴俯仰对齐根骨骼**：取消原 Stage 1b 对 `"root hips"` 施加的骨盆偏航与倾角旋转，改为计算 `大腿根部中点 -> 肩膀中点` 向量，**仅绕人物左右俯仰轴 `goh_lr` 单轴**旋转根骨骼 **`"root ground"`** 进行前后倾斜对齐。
3. **Stage 3a 骨盆平移锚定保留**：确认 Stage 3a（将 `"root hips"` 按 `goh_hip_mid - xps_hip_mid` 平移，使双大腿根部中点对齐目标骨架）为全流程唯一保留的骨盆相关操作，维持不变。

---

## 五、核心 IK 与动画映射落地已确认结论（[ik_core.md](tools/PyScripts/docs/ik_core.md) / [anim_mapper.md](tools/PyScripts/docs/anim_mapper.md)）

1. **成熟方案参数体系**：全局求解沿用 Unreal Engine 5 `FRigUnit_PBIK` 经典默认值（`MaxAngle = 30.0°`、`OverRelaxation = 1.3`、`MassMultiplier = 1.0`、`iterations = 24`、`PreferredAngles` 肘 `8°`/膝 `4°`），配合 Andy Nicholas Soft-IK（以全链长 $D$ 为渐近线、$S = 0.008\text{ m}$ 避免静息站立腿被过度缩短）与 Casiez (2012) 双向零相移 1€ 滤波（`min_cutoff = 2.5 Hz`、`beta = 0.05`、`d_cutoff = 1.0 Hz` + 10 轮末端抛光）。
2. **解剖局部参考基与两段式铰链对齐**：基于 `GOH_Ref_Skeleton_V2` 实测（正面 `-Y`、左 `+X`、上 `+Z`、上肢 A-Pose 外展 ~55°、下肢微外翻 ~2°），在每个节点构造右手正交解剖基 `[e_flex, e_lat, e_twist]`；肢体求解采用“余弦定理铰链弯折 + 最短弧摆动对齐 + 目标弦轴极向量引导”，同时 Bottom-Up 拉伸直接使用未截断原始目标，使 `Clavicle` 与 `M_Spine_1/2` 能真实响应超伸；末端扭转残差仅沿肩/髋轴向上耦合，严格保持 `Position > Rotation`。
3. **阶段 2 拆解与物理后处理验证**：`PreRot`（Swing+Twist）与 `Rot`（Twist+Swing）拆解零误差；8 根 `*_Helper` 空间对齐 50% SLERP 偏差 `<= 0.0154°`；`L/R_Breast_P` 与 `L/R_Butt_P` 在全序列支持 `"zero"`（`0.35 s` 余弦归零）与 `"loop"`（4 遍预热周期稳态）边界模式且严格保持 `Roll = 0°`。
4. **三种工作模式与严格零动画缩放边界**：`CorePBIKSolver` 已扩展支持 `"full_body"`、`"joint_angle"` 与 `"aim_ik"`（基于上胸 `M_Spine_2` 旋转系与锁骨中点物理偏移精修持枪手位）；同时确认 **IK 全流程严禁对输入动画做任何比例缩放**（模型尺度仅在骨骼对齐阶段统一）。
5. **深蹲防跳变与 `Pelvis`/脊柱预配准锚定**：将 `L/R_Knee` 最大屈曲扩至 `160°`，引入去俯仰水平偏航腿极向量（`_compute_level_foot_pole_hint`）、Smoothstep 连续权重渐变及大弯曲衰减 Twist 耦合；并在 `"full_body"` 中内置等权 4 末端闭式质心平移 + 矢状面脊柱/骨盆额外屈伸预配准（脊柱 `+27°/-18°`、骨盆 `+22.5°/-15°`，零侧倾、`M_Head` 保世界朝向），求解出的新 `Pelvis` 直接作为不回拉新锚点（继续保留 `3 cm / 5°` 精细微调）。

---

## 六、少女参考骨架（`GOH_Ref_Skeleton_V2_Small`）均值比例调整已确认结论

基于 [Models_20261117_BoneDist_Teen.csv](Models_20261117_BoneDist_Teen.csv) 的少女组 **`均值`**（确认以**均值**而非中位数为标准；以各自大腿长度为 `1.0` 归一化），对 4 个少女模型核算均值距离后，确认 **`agf_weipulei_少前2少女`**（[GirlsFrontline VepleyDefault.pmx](20261117整理/agf_weipulei_少前2少女/GirlsFrontline%20VepleyDefault.pmx)）整体最接近均值（`L2 = 0.050793`、`L1 = 0.135637`），以其为位置与原始尺度基准（保持大腿长 `0.348454 m` 与各段指向不变、零缩放），构建 [assets/GOH_Ref_Skeleton_V2_Small.blend](assets/GOH_Ref_Skeleton_V2_Small.blend)：

1. **逐段调整结论**（与成女 `V2` 同构流程，10 项比例最大偏差 `7e-06`）：
   - **大腿与髋距**：固定 `L/R_Thigh` 长 `0.348454 m`，下肢及 `L/R_Butt_P` 内收使 `hip_spacing = 0.126569 m`（`0.363229x`）；
   - **小腿**：沿原向调整 `L/R_Knee` 至 `0.348089 m`（`0.998953x`，`Foot.z = 0.104568 m`、`Toe.z = 0.028624 m`）；
   - **躯干、肩宽与锁骨**：`M_Spine_1` / `M_Spine_2` 沿原方向等比伸长使 `|Shoulder中点 - Thigh中点| = 0.315578 m`（`0.905652x`），`L/R_Shoulder.x` 收窄至 `±0.089101 m`（肩宽 `0.511410x`），`L/R_Clavicle` 同步缩放且保持指向不变；`L/R_Breast_P` 与 `L/R_Butt_P` 按 `V2` 相对比例置入躯干/骨盆内；
   - **上肢、手掌与手指**：`L/R_Shoulder` `0.186072 m`（`0.533994x`）、`L/R_Elbow` `0.183516 m`（`0.526658x`）、手掌长宽 `0.060222 m / 0.041571 m`（`0.172825x / 0.119302x`）、指骨 `*a` 与 `*b/*c` 分别对齐 `0.076097x` 与 `0.057379x`（`L_Finger_5b = 0.01201 m`）。
2. **带蒙皮示例资产**：以 [Asset_MMD_XH/珊瑚宫心海.pmx](Asset_MMD_XH/珊瑚宫心海.pmx) 经 `align_mmd_to_goh`（整体高度缩放 `0.8995x`）→ `bake_aligned_rig_to_rest_pose` → `convert_mmd_to_goh` 生成 [assets/GOH_Ref_Skeleton_V2_Small_Skin_Example.blend](assets/GOH_Ref_Skeleton_V2_Small_Skin_Example.blend)（保留 `63` 个面部形态键，`57` 根目标骨权重总和偏差 `2.98e-08`），并通过 70 骨全量审计与 `TC0–TC6` + `FullBodyAnimMapper` 回归。

---

## 七、场景交互动画时空轨迹优化方案（[tools/GOHTrajOpt/](tools/GOHTrajOpt/README.md)）已确认设计

针对 GOH 低质量源动画向 `V2`（成女）与 `V2_Small`（少女）迁移时“需尽量贴合场景交互位置（如载具/火炮装填）、同时修复不合理关节角度并消除单帧 IK 跳变”的需求，确立了以下纯 `NumPy + SciPy` 离线优化方案（运行于 Conda `MMP_env`，`Python 3.10.15` + `SciPy 1.14.1`）：

1. **只去孤立毛刺，不过度平滑**：Stage 0 使用基于二阶差分与测地线中点的滑动窗口 Hampel/MAD 过滤孤立异常峰，保留正常发力与快速挥臂锐度。
2. **不依赖静态接触检测**：放弃依赖零速度假设的接触点检测（因载具手脚交互点常同步运动，且 1,500+ 动画无法逐一手工标注）。
3. **基于整体肢体平面的三维帧推理**：Stage 1 从源三关节三角面提取连续**弯折平面法向 $\mathbf{n}_{\text{limb}}$ + 正交极向量 $\mathbf{u}_{\text{pole}}$**（解决仅约束法向时第 `0` 帧单膝跪地出现“倒 V 字膝盖穿地”多解的问题）。
4. **全连续光滑优化目标（减少硬分段与硬约束）**：
   - 使用 `jac_sparsity` 稀疏 TRF 求解器联合求解全序列 `32` 维核心体节自由度，AAOS 限位直接作边界，远端腕/踝/头颈随后解耦求解以严格保证 `Position > Rotation`；
   - 地面防穿地统一采用 $C^\infty$ 光滑 `softplus` 势能同时覆盖双脚踝（`ref_ankle_z`）与双膝（`knee_min_z_m = 0.045 m`）；
   - 解剖舒适区采用光滑连续四次方加权势能（结合 $\tanh$ 过渡非对称限位），不使用硬分段或硬阈值开关。
5. **无四肢末端世界定位的旋转转移模式（`mode="joint_angle"`）三步解耦确认设计**：
   - **Step 1（纯旋转稀疏轨迹优化）**：固定 `Pelvis` 平移为 `0`，不计算世界高度也不引入防穿地约束；仅在活跃关节自由度上约束骨段单位方向、铰链角、3D 肢体帧、远端超限扭转耦合（`ja_w_distal_rot_couple`）与时空二阶平滑（半身叠加动画锁死 `Pelvis` 与下肢为 Rest Pose）；
   - **Step 2（后置 `Pelvis` 平移对齐）**：`2a` 对齐双脚踝中点 `XY`；`2b` 按源动画**最低脚踝侧**做同侧 `Z` 对齐（严禁跨脚对齐），当左右脚高度差小于 `ja_z_blend_band_m`（默认 `1.5 cm`）时平滑过渡；且所有锚点计算与 `min_fz` 地面基准对齐均在**异常峰清洗之后**执行；
   - **Step 3（方案 3A · 14 DOF 轻量防穿地与 Z 平滑）**：锁死上身（零改动），仅允许 `Pelvis + L/R_Thigh + L/R_Knee` 在高姿态保持权重下执行轻量稀疏 TRF，使用偏移 `softplus` 消除穿地并平滑左右支撑脚切换时的 `Z` 阶跃。
