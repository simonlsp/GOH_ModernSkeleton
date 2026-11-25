# IK 与物理模拟参数表

本文档独立存储 [MainDoc.md](MainDoc.md) 对应算法方案的所有可调参数、当前取值及数值来源。
来源标记约定：
* **讨论确认**：双方讨论已拍板的硬性规则或指定初值；
* **权威来源**：参考生物力学与医学标准（AAOS 美国骨科医师学会 / AMA 关节活动度 ROM 标准 / Norkin & White《Measurement of Joint Motion》/ OpenSim 人体模型）；
* **临时值**：工程初始参考值，需在后续 Blender 实际骨架上试跑微调并升级为**试验确定**。

---

## 一、PBIK 全局求解与微调约束

| 参数名 | 适用对象 | 当前数值 | 来源与说明 |
| :--- | :--- | :--- | :--- |
| `ik_mode` | `CorePBIKSolver` 工作模式 | `"full_body"`（全骨骼 IK，默认） / `"joint_angle"`（纯关节夹角重定向） / `"aim_ik"`（瞄准专用混合模式） | **讨论确认**（支持全骨骼 PBIK、纯关节角 FK 重定向、以及“关节角转移 + 上胸/锁骨中点相对手位 IK 微调”的瞄准模式） |
| `input_animation_scale` | 全模式输入动画与 `aim_ik` 偏移 | **严格锁定 `1.0`（禁止在 IK 中缩放动画）** | **讨论确认（硬性约束）**（IK 目的是还原人物与场景真实交互位置，严禁按目标骨骼腿长/臂长对输入动画做任何缩放；模型缩放只发生在骨骼对齐阶段） |
| `aim_ik_iterations` / `aim_clavicle_assist` | `aim_ik` 上肢局部微调 | `12` 轮 / 锁骨协同 `0.45` | **试验确定**（锁定躯干与下肢，仅微调 `Clavicle->Shoulder->Elbow->Wrist` 收敛至不变的相对瞄准手位） |
| `pelvis_spine_prealign` | `full_body` 4 点前瞻预配准 | `enable = True`（等权 `(1,1,1,1)`）；脊柱额外前屈/后伸 `+27.0° / -18.0°`、骨盆配合前倾/后仰 `+22.5° / -15.0°`、`reg = 0.002` | **讨论确认**（以 `joint_angle` 4 末端闭式质心平移 + 矢状面弯曲搜优重定 `Pelvis`/`Spine_2` 新锚点，再围绕新锚点按 `3 cm / 5°` 微调） |
| `pelvis_max_pos_offset` | `Pelvis` | `0.03 m` (`3 cm`) | **讨论确认**（相对当前 `Pelvis` 锚点的微调上限） |
| `pelvis_max_rot_offset` | `Pelvis` | `5.0°` | **讨论确认**（用户指定微调上限） |
| `spine2_max_rot_offset` | `M_Spine_2` | `5.0°` | **讨论确认**（用户指定微调上限） |
| `effector_priority` | 手 / 脚末端 | `Position > Rotation`（`pos_alpha=1.0`, `rot_alpha=0.85`） | **讨论确认 + 成熟方案**（Position 优先） |
| `warm_start_prev_frame` | 逻辑全身骨架 | `True` | **讨论确认**（从上一帧结果出发） |
| `one_euro_filter` | 全身离线零相移平滑 | `min_cutoff=2.5 Hz`, `beta=0.05`, `d_cutoff=1.0 Hz` | **权威/成熟方案**（Casiez 2012 1€ Filter `d_cutoff=1.0 Hz` 默认值 + 零相移双向滤波 + 10 轮末端抛光） |
| `pbik_max_iterations` | PBIK 求解器 | `24`（UE5 默认 `20`，推荐 `16~32`） | **成熟方案 + 试验确定**（Unreal Engine `FRigUnit_PBIK`） |
| `pbik_max_angle_deg` | 单步单关节限转 | `30.0°` | **成熟方案**（Unreal Engine `FRigUnit_PBIK.MaxAngle` 默认值 `30.0°`） |
| `pbik_over_relaxation` | 位置间隙松弛系数 | `1.3` | **成熟方案**（Unreal Engine `FRigUnit_PBIK.OverRelaxation` 默认值 `1.3`） |
| `pbik_mass_multiplier` | 全局质量乘子 | `1.0` | **成熟方案**（Unreal Engine `FRigUnit_PBIK.MassMultiplier` 默认值 `1.0`） |
| `preferred_bend_angles` | `L/R_Elbow` / `L/R_Knee` | 肘 `8.0°`、膝 `4.0°` | **成熟方案**（Unreal PBIK `PreferredAngles` 防直臂/直膝奇异） |
| `soft_ik_softness_m` | 四肢（肩-腕 / 髋-踝） | `0.008 m`（以全链长 $D$ 为渐近线，$D - 0.008\text{ m}$ 起步衰减） | **成熟方案 + 试验确定**（Andy Nicholas Soft-IK 指数衰减，避免静息站立腿被过度缩短） |

---

## 二、PBIK 分级刚度与多节链偏好权重

> 注：刚度取值范围约定为 `[0.0, 1.0]`，数值越高表示该骨骼在迭代中越倾向保持当前/输入/偏好姿态、越不容易被末端拉动。具体数值高度依赖骨长比例，当前均标记为**临时值**。

| 骨骼 / 逻辑链 | `stiffness`（刚度） | 特殊偏好 / 分轴规则 | 来源与说明 |
| :--- | :--- | :--- | :--- |
| `Pelvis` | `0.98` | 极高刚度锚点 + 3cm / 5° 硬钳位 | **临时值**（高刚度锚定策略） |
| `M_Spine_2` | `0.92` | 极高刚度锚点 + 5° 硬钳位 | **临时值** |
| `M_Spine_1` | `0.80` | 与 `M_Spine_2` 共同承担脊椎目标时，初始比例倾向 `0.45 : 0.55` | **临时值**（符合下腰略硬、胸段略柔的常见设定） |
| `M_Neck` | `0.75` | 与 `M_Head` 比例倾向 `0.40 : 0.60`；`M_Neck` 的 Roll 权重降为 `0.20` | **临时值**（歪头主要由头部承担） |
| `M_Head` | `0.50` | 优先对齐头部旋转输入 | **临时值** |
| `L/R_Clavicle` | `0.85` | 中高刚度（日常微动、高举/远伸时自动介入），Roll 锁定为 `0°` | **临时值**（借鉴 PBIK 锁骨高于肩臂的分级思路） |
| `L/R_Thigh`（逻辑） | `0.55` | 配合膝关节偏好角与 `Foot` 朝向承担主要髋部扭转 | **临时值** |
| `L/R_Shoulder`（逻辑） | `0.45` | — | **临时值** |
| `L/R_Knee` | `0.30` | 带单轴偏好弯曲角（防止完全伸直时向后反折） | **临时值** |
| `L/R_Elbow` | `0.25` | 带单轴偏好弯曲角（防止奇异锁死） | **临时值** |
| `L/R_Foot`（逻辑） | `0.20` | 末端对齐，位置优先于旋转 | **临时值** |
| `L/R_Wrist`（逻辑） | `0.15` | 末端对齐，位置优先于旋转 | **临时值** |

---

## 三、解剖学关节限位（Swing-Twist / 单轴）

> 球窝关节统一采用 **Swing-Twist 分离限位**（Swing 用椭圆锥限制四个主方向最大偏转，Twist 限制绕自身骨轴自转）；铰链关节仅允许单轴弯曲。

| 关节 / 骨骼组 | 限位类型 | 当前限制范围 | 来源与说明 |
| :--- | :--- | :--- | :--- |
| `M_Spine_1 + M_Spine_2`（合计） | Swing-Twist | 前屈 `80°`、后伸 `30°`、侧弯 `±30°`、Twist `±40°` | **权威来源**（AAOS / AMA 胸腰椎 ROM 参考区间，按比例分配到两节） |
| `M_Neck + M_Head`（合计） | Swing-Twist | 前屈 `50°`、后伸 `60°`、侧弯 `±45°`、Twist（左右转头）`±75°` | **权威来源**（AAOS / AMA 颈椎 ROM 参考区间） |
| `L/R_Clavicle` | Swing（无 Roll） | 上抬 `30°`、下压 `8°`、前引 `20°`、后缩 `20°`、Twist `0°` | **权威来源**（胸锁/肩胛带生物力学 ROM） |
| `L/R_Shoulder_PreRot + Shoulder` | Swing-Twist | 相对垂臂：前屈/外展 `175°`、后伸 `55°`、水平内收 `130°`；相对 V2 A-Pose（外展约 `55°`）：上举 `135°`、内收 `85°`、前 `130°`/后 `55°`；Twist `-90° ~ +70°`（左）/ `-70° ~ +90°`（右） | **权威来源**（AAOS / OpenSim 肩关节 ROM，已按 V2 A-Pose 基准折算） |
| `L/R_Elbow` | 单轴铰链 | 屈曲 `0° ~ 145°`（禁止过伸负角、侧摆、自转） | **权威来源**（AAOS / AMA 肘关节 ROM） |
| `L/R_Wrist_Rot` | 仅 Twist（小臂轴） | `-85° ~ +85°` | **权威来源**（AAOS 前臂旋前/旋后 ROM） |
| `L/R_Wrist` | 仅 Swing | 掌屈/背伸 `±75°`、桡偏 `20°`、尺偏 `35°` | **权威来源**（AAOS 腕关节 ROM） |
| `L/R_Thigh_PreRot + Thigh` | Swing-Twist | 前屈 `120°`、后伸 `25°`、外展 `45°`、内收 `25°`；Twist `±45°` | **权威来源**（AAOS / OpenSim 髋关节 ROM） |
| `L/R_Knee` | 单轴铰链 | 屈曲 `0° ~ 160°`（禁止过伸、侧摆、自转） | **讨论确认 + 权威来源**（AAOS / 全屈深蹲范围，从 `140°` 放宽至 `160°`） |
| `L/R_Foot` | Swing-Twist | 背屈（勾脚）`20°`、跖屈（绷脚）`50°`、内翻 `30°`、外翻 `20°`；脚尖水平偏航（小腿轴 Twist）`±15°` | **权威来源 + 临时值**（俯仰与内外翻取自 AAOS 踝/距下关节 ROM；水平偏航为临时收紧值，使大幅脚尖转向主要由髋部承担） |
| `L/R_Toe` | 单轴折弯 | 上下折弯 `±45°`（屏蔽侧摆与滚转） | **讨论确认 / 临时值**（用户指定暂定上下 45°） |

---

## 四、物理模拟参数（`L/R_Butt_P`、`L/R_Breast_P`）

| 参数名 | 当前数值 | 来源与说明 |
| :--- | :--- | :--- |
| `physics_boundary_mode` | `"zero"`（归零） / `"loop"`（循环）可选 | **讨论确认**（用户指定需支持两种模式参数） |
| `breast_spring_freq_hz` | `3.5 Hz`（固有频率） | **临时值**（待按角色体态试验确定） |
| `breast_damping_ratio` | `0.35`（阻尼比） | **临时值**（待试验确定） |
| `butt_spring_freq_hz` | `4.5 Hz` | **临时值**（臀部肌肉刚性通常略高于胸部，待试验确定） |
| `butt_damping_ratio` | `0.45` | **临时值**（待试验确定） |
| `max_deflection_angle` | `25°`（胸部）/ `18°`（臀部） | **临时值**（防止剧烈加速导致虚拟球飞过根部引起 180° 翻转） |
| `zero_mode_fade_seconds` | `0.35 s` | **临时值**（仅 `"zero"` 模式下，末尾平滑归零过渡窗口时长） |
| `physics_substeps` | `4` | **成熟方案 / 试验确定**（每帧 4 子步 ODE 积分，保证 `4.5 Hz` 下数值稳定） |
| `loop_warmup_passes` | `4` | **试验确定**（仅 `"loop"` 模式下，周期预热收敛遍数） |

---

## 五、手指弯曲映射参数（已基于 V2 参考骨架自动标定）

| 参数名 | 当前数值（`curl = 1.0`） | 来源与说明 |
| :--- | :--- | :--- |
| `thumb_curl_angles_1a_1b_1c` | `35° / 55° / 65°`（局部 `-X` 屈曲轴） | **权威来源 + 试验确定**（`calibrate_finger_curl_template` 在 `GOH_Ref_Skeleton_V2` 自动试探标定） |
| `finger_curl_angles_2_to_5` | `*a: 85°`、`*b: 100°`、`*c: 70°`（局部 `-X` 屈曲轴）<br>`*a` 握拳内收并拢（`2..5`）：`+4° / 0° / -4° / -8°`（`L: +Z` / `R: -Z`） | **权威来源 + 试验确定**（AAOS 指骨屈曲 ROM + `GOH_Ref_Skeleton_V2` 自动标定验证） |
