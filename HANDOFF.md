# 会话交接指南（GOH 70 骨标准化、核心全身 IK 与动画映射管线）

本文档汇总当前工作区进度、目录规范、已验证资产/脚本与下一步待办任务，便于新会话直接续接开发（核心全身 PBIK 与动画映射/物理模拟均已在 `GOH_Ref_Skeleton_V2.blend` 上开发并验证通过，下一会话可接入真实动画数据接口或带蒙皮角色联调）。

---

## 一、目录结构与约束

- **工作区根目录**：
  - 核心规范与 IK 设计文档：[MainDoc.md](MainDoc.md)（70 骨规范定义）、[Discussion.md](Discussion.md)（IK 设计讨论 + 新参考骨架、XPS 对齐与核心 IK/映射落地结论）、[IK_Params.md](IK_Params.md)（成熟方案参数/刚度/限位/物理参数与标定模板表）
  - 映射与对齐文档：[BoneAlignment.md](BoneAlignment.md)、[MMD_BoneCast.md](MMD_BoneCast.md)、[MMD_BoneAlignment.md](MMD_BoneAlignment.md)、[XPS_BoneCast.md](XPS_BoneCast.md)、[XPS_BoneAlignment.md](XPS_BoneAlignment.md)
  - 比例测定数据：[XPS_GOH_SKE_LEN.md](XPS_GOH_SKE_LEN.md)、[Models_20261117_BoneDist_Adult.csv](Models_20261117_BoneDist_Adult.csv)、[Models_20261117_BoneDist_Teen.csv](Models_20261117_BoneDist_Teen.csv)
- **参考资产**：
  - [assets/GOH_Ref_Skeleton.blend](assets/GOH_Ref_Skeleton.blend)（初版 70 骨参考对象 `GOH_Ref_Skeleton`，地面基准 `Z = 0.0`）
  - [assets/GOH_Ref_Skeleton_V2.blend](assets/GOH_Ref_Skeleton_V2.blend)（**新版 70 骨参考骨架**，以 `20261117整理/agf_weimaxina_少前2成女` 为位置基础并按 [Models_20261117_BoneDist_Adult.csv](Models_20261117_BoneDist_Adult.csv) 成女均值调整比例，保持原指向与零缩放，已通过 70 骨全量审计）
  - [assets/GOH_Ref_Skeleton_V2_Skin_Example.blend](assets/GOH_Ref_Skeleton_V2_Skin_Example.blend)（**带蒙皮 70 骨示例资产**，由 `Asset_MMD_XH/珊瑚宫心海.pmx` 经 `align_mmd_to_goh.py` → `bake_aligned_rig_to_rest_pose` → `convert_mmd_to_goh.py` 生成，保留 63 个面部形态键并已通过 70 骨全量审计与 IK 初始化验证）
- **测试模型库**：`20261117整理/`（含 2 个 PMX 与 6 个 FBX 成女/少女模型）
- **可复用脚本与分文档**：[tools/PyScripts/README.md](tools/PyScripts/README.md)（总索引，含 [ik_core.md](tools/PyScripts/docs/ik_core.md) 与 [anim_mapper.md](tools/PyScripts/docs/anim_mapper.md)）
- **Blender 实时桥接插件**：[tools/blender_bridge/blender_live_bridge.py](tools/blender_bridge/blender_live_bridge.py)（`http://127.0.0.1:9876`）。**约束：该目录仅保留插件本体，禁止存放任何测试脚本或中间文件。**
- **临时文件约定**：[tools/TempScripts/README.md](tools/TempScripts/README.md)。所有后续临时脚本、桥接请求 JSON 与中间报告一律写入 `tools/TempScripts/`；当前保留有阶段 1/2 IK 回归测试脚本与量化报告（`test_ik_core.py`、`test_anim_mapper.py`、`ik_core_test_report.json`、`anim_mapper_test_report.json` 等，可按需清理）。

---

## 二、已完成模块与验证状态

| 模块 | 文件路径 | 状态与要点 |
| :--- | :--- | :--- |
| **公共工具与通用精简** | [_rig_utils.py](tools/PyScripts/_rig_utils.py)、[TrimSkeleton.py](tools/PyScripts/TrimSkeleton.py) | 按输入白名单 `keep_bones` 移除表外骨骼并将权重自底向上传递至最近保留祖先；见 [trim_skeleton.md](tools/PyScripts/docs/trim_skeleton.md) |
| **MMD 对齐与转换管线** | [align_mmd_to_goh.py](tools/PyScripts/align_mmd_to_goh.py)、[convert_mmd_to_goh.py](tools/PyScripts/convert_mmd_to_goh.py)、[MMD_BoneAlignment.md](MMD_BoneAlignment.md)、[MMD_BoneCast.md](MMD_BoneCast.md) | 显式决策树结构分类（Spine/Breast/Twist）+ 前置精简清约束 + 四阶段对齐至 V2 + Shape Key 烘焙 + 70 骨转换（含 `UpperBody3` 与 `BreastUpper2_*` 兼容）；见 [mmd_pipeline.md](tools/PyScripts/docs/mmd_pipeline.md) |
| **骨架审计与权重分析** | [audit_goh_skeleton.py](tools/PyScripts/audit_goh_skeleton.py)、[inspect_rig_weights.py](tools/PyScripts/inspect_rig_weights.py) | 70 骨层级/零约束/对称/关节重合审计及多网格权重分析；见 [audit_and_inspect.md](tools/PyScripts/docs/audit_and_inspect.md) |
| **8 模型比例统计与 V2 参考骨架** | [Models_20261117_BoneDist_Adult.csv](Models_20261117_BoneDist_Adult.csv)、[Models_20261117_BoneDist_Teen.csv](Models_20261117_BoneDist_Teen.csv)、[GOH_Ref_Skeleton_V2.blend](assets/GOH_Ref_Skeleton_V2.blend) | 无预对齐测定 11 项骨骼节点距离并按各自大腿长归一化；V2 骨架按成女均值调整完成，70 骨方向偏差 `0.0°`、零缩放，已通过 `audit_goh_skeleton.py` 全量审计（详见 [Discussion.md](Discussion.md) 第三节） |
| **XPS 映射与四阶段对齐** | [XPS_BoneCast.md](XPS_BoneCast.md)、[align_xps_to_goh.py](tools/PyScripts/align_xps_to_goh.py)、[XPS_BoneAlignment.md](XPS_BoneAlignment.md) | Stage 1b 已改写为绕 `goh_lr` 单轴旋转根骨骼 `"root ground"` 对齐 `髋中点 -> 肩中点`，Stage 3a 保留 `"root hips"` 髋中点平移锚定（全流程唯一骨盆相关操作）；`align_xps_to_goh.py` 默认 `DEFAULT_REF_BLEND` 已切换至 `GOH_Ref_Skeleton_V2.blend` |
| **核心全身 PBIK 求解器** | [goh_ik_core.py](tools/PyScripts/goh_ik_core.py)、[ik_core.md](tools/PyScripts/docs/ik_core.md) | 33 骨合并为 19 逻辑节点；支持三种 `ik_mode`：**`"full_body"`**（默认全骨骼 PBIK + Step 1–2 等权 4 点脊柱/骨盆矢状面预配准 `spine +27°/-18°`、`pelvis +22.5°/-15°` 并以新 `Pelvis` 为不回拉锚点 + Soft-IK + AAOS 限位 + 1€ 平滑 + 10 轮抛光）、**`"joint_angle"`**（纯关节夹角重定向 + 双踝中点/Root 锚定）与 **`"aim_ik"`**（瞄准专用：`joint_angle` 转移后，基于 `M_Spine_2` 旋转系与锁骨中点物理偏移对上肢做 IK 精修维持握距）；已在 V2 与蒙皮示例资产上跑通 `TC0–TC6` 及 `.anm` 回归测试（[ik_core_test_report.json](tools/TempScripts/ik_core_test_report.json)、[joint_angle_mode_report.json](tools/TempScripts/joint_angle_mode_report.json)、[aim_ik_mode_report.json](tools/TempScripts/aim_ik_mode_report.json)） |
| **动画映射与物理模拟** | [goh_anim_mapper.py](tools/PyScripts/goh_anim_mapper.py)、[anim_mapper.md](tools/PyScripts/docs/anim_mapper.md) | `PreRot`/`Rot` Swing-Twist 拆解（零残余误差）、空间对齐 `Helper` 50% SLERP（误差 `<= 0.0154°`）、`Toe`（`±45°`）与 V2 自动标定手指 `0-1` 模板、`Breast_P`/`Butt_P` 零滚转弹簧球棍物理（`"zero"`/`"loop"` 双模式），已在 Blender 5.1 全 70 骨烘焙验证（[anim_mapper_test_report.json](tools/TempScripts/anim_mapper_test_report.json)） |
| **GOH `.anm` 读取与 IK 适配** | [tools/GOHAnimReader/](tools/GOHAnimReader/README.md) | 纯 NumPy `EANM` (`0x60000`/`0x60001` `FRM2`) 解析/插值/FK/写回库（`z_up_rh` / `blender` / `legacy_goh`）；`GOHToIKAdapter` 自动扣除各骨参考朝向、**严格零动画比例缩放**（`extra_scale = 1.0`，仅固定 `0.05 m/unit` 单位换算与刚体地面锚定，尺度统一只由骨骼对齐阶段承担）、提取 `"aim_ik"` 所需的锁骨中点相对手腕物理偏移，并已修复半身叠加缺失 `body` 的世界朝向与 `left/right_hand` 挂点旋转回退问题；已在 [GOH_Ref_Skeleton_V2_Skin_Example.blend](assets/GOH_Ref_Skeleton_V2_Skin_Example.blend) 上通过 Live Bridge 预览跑步（`joint_angle`）、蹲姿瞄准（`aim_ik`）与 `cannon_small_charger2_reload.anm`（`full_body`） |

---

## 三、当前已知事项与环境提示

1. **V2 参考骨架与旧版对齐差异备忘**：
   - [assets/GOH_Ref_Skeleton_V2.blend](assets/GOH_Ref_Skeleton_V2.blend) 保持 Voymastina 原始下肢高度定位（`L_Thigh = 0.475082 m`、`L_Toe.z = 0.044384 m`、`Pelvis.z = 1.173777 m`），`L_Knee` 按 `0.9870x` 缩短至 `0.480685 m` 且 `Foot/Toe` 随之上移约 `6.32 mm`（`Toe.z ≈ 0.0507 m`），上身、肩宽、上/小臂与手掌/手指均匹配成女均值。
   - 此前测试 XPS 模型在旧版 `GOH_Ref_Skeleton.blend` 上的实测数据见 [XPS_GOH_SKE_LEN.md](XPS_GOH_SKE_LEN.md)；若后续将 `align_xps_to_goh.py` 切换至 `GOH_Ref_Skeleton_V2.blend`，需通过 `args.ref_blend_path` 传入或更新 `DEFAULT_REF_BLEND`。
2. **Blender 环境与桥接注意点**：
   - 当前主力环境为 **Blender 5.1.0**（`C:\Program Files\Blender Foundation\Blender 5.1\blender.exe` / Python `...\5.1\python\bin\python.exe`；系统 `python` 为 Store 别名在沙箱内不可直接访问）；向 `127.0.0.1:9876/exec` 发请求在沙箱内受 `WinError 10013` 阻断时需使用 `BypassSandbox: true`。
   - `blender_live_bridge.py` 执行外部脚本时 `globals()` 中不含 `__file__`，脚本需用 `WORKSPACE` 兜底路径解析；且常驻 Blender 会话会缓存已导入模块，调试更新 `PyScripts` / `GOHAnimReader` 后测试脚本需调用 `importlib.reload(...)`。
   - `GOHRef`（V2）实测几何约定：正面朝 **`-Y`**，左为 **`+X`**，上为 **`+Z`**；上肢 Rest Pose 为外展约 `55°` 的 A-Pose 且肘部共线笔直，下肢存在约 `2°` 轻微外翻（`goh_ik_core.py` 已自动构造解剖局部基并兼容处理）。
   - **IK 严格零缩放原则与 `L/R_Thigh` 扭转正负号约定**：[MainDoc.md](MainDoc.md) / [Discussion.md](Discussion.md) 已明确规定所有 IK 计算与 `.anm` 适配严禁对输入动画做任何比例缩放；`L/R_Knee` 屈曲上限已放宽至 `160°`；`L/R_Thigh` 解剖基的 `e_twist` 均朝下 `-Z`，因此 **`R_Thigh +Twist = 右髋外旋（膝/脚尖外撇）、-Twist = 右髋内旋`**，而 **`L_Thigh` 镜像相反（`+Twist = 左髋内旋、-Twist = 左髋外旋`）**，调整髋部限位时需注意左右镜像。
   - **已部署的防跳变与深蹲缓解机制**：`goh_ik_core.py` 已接入去俯仰水平偏航极向量（`_compute_level_foot_pole_hint`）、Smoothstep 连续极向量权重渐变（替代原 `0.25` 硬开关）、深弯曲下的 Step 5 Twist 耦合衰减（`bend_align`），以及 `full_body` 模式的 **Step 1–2 等权 4 点脊柱/骨盆矢状面预配准**（脊柱 `+27°/-18°`、骨盆 `+22.5°/-15°`，以新 `Pelvis` 为不回拉锚点）。
   - 切勿在运行中的 Blender 会话里用新建临时 `Scene` 调用 `bpy.data.libraries.write`（曾导致崩溃）；离线导出 `.blend` 请使用无头模式 `blender.exe -b <base.blend> --python <script.py>` + `bpy.ops.wm.save_as_mainfile`。
   - `bone.inherit_scale = "NONE"` 仅隔离子骨对父骨的缩放继承，仍继承 `Armature` 对象整体缩放。

---

## 四、下一会话待办（Suggested Next Steps）

1. **主线：深度测试各动作样本、防死锁细节与导出适配**：
   - 观察并评估 `cannon_small_charger2_reload.anm` 当前已消除 `45–55 / 60–70 / 90–100` 腿部跳变后的全片视觉观感，按需进一步检查第 `38–39` 帧上肢 `24.8°` 快速挥臂、以及深蹲异常动画下是否需在 Step 5 剥离脚踝超限背屈俯仰残差或保护 `L/R_Thigh` 高屈曲边界；
   - 在更多半身叠加/转身/换弹/装具`.anm` 样本与不同体型转换角色（MMD / XPS 70 骨模型）上测试 `full_body` / `joint_angle` / `aim_ik` 三种模式表现，必要时基于实测观感微调 [IK_Params.md](IK_Params.md)（如 `prealign_*` 幅度、`aim_clavicle_assist`、手指握持模板与胸臀物理阻尼/刚度）；
   - 确认目标资产导回游戏引擎所需的动作导出管线（写回 GOH `.anm` / 导出 FBX 等）及批量重映射工具脚本；
   - 确认后续是否需要处理极少数缺失 `ik_leftright` 仅有 `ik_updown` 的特殊 `.anm` 文件（如载具/炮位/倒地姿态，约 23/1580 个）或其余外部格式接口（JSON/CSV/BVH）。
2. **并行/资产管线衔接项**：
   - 对改写后的 [align_xps_to_goh.py](tools/PyScripts/align_xps_to_goh.py) 结合 `GOH_Ref_Skeleton_V2.blend` 进行实时对齐回归验证；
   - 编写独立的 XPS 转换脚本 `tools/PyScripts/convert_xps_to_goh.py`（79 骨精简 → 形变烘焙与 Rest Pose 应用 → [XPS_BoneCast.md](XPS_BoneCast.md) 权重重铸与 `0.50:0.50` 滚转拆分 → 对齐 70 骨原点与对称轴向 → `audit_goh_skeleton.py` 全量审计）。
