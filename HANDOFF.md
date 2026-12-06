# 会话交接指南（GOH 70 骨标准化、双体型参考骨架、IK 与时空轨迹优化管线）

本文档汇总当前工作区进度、目录规范、已验证资产/脚本与下一步待办任务，便于新会话直接续接开发（已完成成女 `V2` 与少女 `V2_Small` 两套 70 骨标准骨架及带蒙皮示例资产，并新增纯 `NumPy + SciPy` 全局时空轨迹优化模块 `tools/GOHTrajOpt/`）。

---

## 一、目录结构与约束

- **工作区根目录**：
  - 核心规范与 IK 设计文档：[MainDoc.md](MainDoc.md)（70 骨规范定义）、[Discussion.md](Discussion.md)（IK 设计讨论 + 成女 `V2` / 少女 `V2_Small` 比例结论 + `GOHTrajOpt` 时空优化共识）、[IK_Params.md](IK_Params.md)（成熟方案参数/刚度/限位/物理参数与标定模板表）
  - 映射与对齐文档：[BoneAlignment.md](BoneAlignment.md)、[MMD_BoneCast.md](MMD_BoneCast.md)、[MMD_BoneAlignment.md](MMD_BoneAlignment.md)、[XPS_BoneCast.md](XPS_BoneCast.md)、[XPS_BoneAlignment.md](XPS_BoneAlignment.md)
  - 比例测定数据：[XPS_GOH_SKE_LEN.md](XPS_GOH_SKE_LEN.md)、[Models_20261117_BoneDist_Adult.csv](Models_20261117_BoneDist_Adult.csv)、[Models_20261117_BoneDist_Teen.csv](Models_20261117_BoneDist_Teen.csv)
- **参考资产**：
  - [assets/GOH_Ref_Skeleton.blend](assets/GOH_Ref_Skeleton.blend)（初版 70 骨参考对象 `GOH_Ref_Skeleton`，地面基准 `Z = 0.0`）
  - [assets/GOH_Ref_Skeleton_V2.blend](assets/GOH_Ref_Skeleton_V2.blend)（**成女版 70 骨参考骨架**，以 `20261117整理/agf_weimaxina_少前2成女` 为基础并按 [Models_20261117_BoneDist_Adult.csv](Models_20261117_BoneDist_Adult.csv) 成女均值调整比例，保持原指向与零缩放，已通过 70 骨全量审计）
  - [assets/GOH_Ref_Skeleton_V2_Skin_Example.blend](assets/GOH_Ref_Skeleton_V2_Skin_Example.blend)（**成女带蒙皮 70 骨示例资产**，由 `Asset_MMD_XH/珊瑚宫心海.pmx` 对齐烘焙转换生成，保留 63 个面部形态键并已通过全量审计与 IK 初始化验证）
  - [assets/GOH_Ref_Skeleton_V2_Small.blend](assets/GOH_Ref_Skeleton_V2_Small.blend)（**少女版 70 骨参考骨架**，基于 [Models_20261117_BoneDist_Teen.csv](Models_20261117_BoneDist_Teen.csv) 少女**均值**选取最接近模型 `20261117整理/agf_weipulei_少前2少女` 为基准调整比例，`max_ratio_err = 7e-06`，保持原指向与零缩放，已通过 70 骨全量审计与 IK/AnimMapper 初始化验证）
  - [assets/GOH_Ref_Skeleton_V2_Small_Skin_Example.blend](assets/GOH_Ref_Skeleton_V2_Small_Skin_Example.blend)（**少女带蒙皮 70 骨示例资产**，由 `Asset_MMD_XH/珊瑚宫心海.pmx` 经 `0.8995x` 对齐至 `GOH_Ref_Skeleton_V2_Small.blend` 并烘焙转换生成，保留 63 个面部形态键、57 根加权骨，已通过 70 骨全量审计与 `TC0–TC6` + `FullBodyAnimMapper` 回归验证）
- **测试模型库**：`20261117整理/`（已部署于工作区根目录，含 2 个 PMX 与 6 个 FBX 成女/少女模型）
- **可复用脚本与独立库**：
  - [tools/PyScripts/README.md](tools/PyScripts/README.md)（Blender 可复用脚本总索引，含 [ik_core.md](tools/PyScripts/docs/ik_core.md) 与 [anim_mapper.md](tools/PyScripts/docs/anim_mapper.md)）
  - [tools/GOHAnimReader/README.md](tools/GOHAnimReader/README.md)（纯 NumPy `.anm` 读取与 `GOHToIKAdapter` 适配库）
  - [tools/GOHTrajOpt/README.md](tools/GOHTrajOpt/README.md)（**新增独立库**：纯 `NumPy + SciPy` 全局稀疏时空轨迹优化求解器，含 `skel_specs.json`、`export_skel_specs.py` 与 `blender_preview.py`）
- **Blender 实时桥接插件**：[tools/blender_bridge/blender_live_bridge.py](tools/blender_bridge/blender_live_bridge.py)（`http://127.0.0.1:9876`）。**约束：该目录仅保留插件本体，禁止存放任何测试脚本或中间文件。**
- **临时文件约定**：[tools/TempScripts/README.md](tools/TempScripts/README.md)。所有临时脚本、桥接请求 JSON 与中间报告统一写入 `tools/TempScripts/`；已完成全目录彻底清理（清除全部历史一次性 `req_*.json`、探查/诊断脚本、视口预览脚本、原始转储 JSON 与 `.npz`/`.blend1` 中间产物），当前仅保留核心可复现资产构建与文档索引的回归验证脚本/报告（详见 [tools/TempScripts/README.md](tools/TempScripts/README.md)）。

---

## 二、已完成模块与验证状态

| 模块 | 文件路径 | 状态与要点 |
| :--- | :--- | :--- |
| **公共工具与通用精简** | [_rig_utils.py](tools/PyScripts/_rig_utils.py)、[TrimSkeleton.py](tools/PyScripts/TrimSkeleton.py) | 按输入白名单 `keep_bones` 移除表外骨骼并将权重自底向上传递至最近保留祖先；已修复 `get_bridge_args()` 支持经调用栈 `sys._getframe(1)` 读取 Live Bridge `ARGS`；见 [trim_skeleton.md](tools/PyScripts/docs/trim_skeleton.md) |
| **MMD 对齐与转换管线** | [align_mmd_to_goh.py](tools/PyScripts/align_mmd_to_goh.py)、[convert_mmd_to_goh.py](tools/PyScripts/convert_mmd_to_goh.py)、[MMD_BoneAlignment.md](MMD_BoneAlignment.md)、[MMD_BoneCast.md](MMD_BoneCast.md) | 显式决策树结构分类（Spine/Breast/Twist）+ 前置精简清约束 + 四阶段对齐 + Shape Key 烘焙 + 70 骨转换（含 `UpperBody3` 与 `BreastUpper2_*` 兼容）；见 [mmd_pipeline.md](tools/PyScripts/docs/mmd_pipeline.md) |
| **骨架审计与权重分析** | [audit_goh_skeleton.py](tools/PyScripts/audit_goh_skeleton.py)、[inspect_rig_weights.py](tools/PyScripts/inspect_rig_weights.py) | 70 骨层级/零约束/对称/关节重合审计及多网格权重分析；见 [audit_and_inspect.md](tools/PyScripts/docs/audit_and_inspect.md) |
| **8 模型比例统计与 V2/V2_Small 参考骨架** | [Models_20261117_BoneDist_Adult.csv](Models_20261117_BoneDist_Adult.csv)、[Models_20261117_BoneDist_Teen.csv](Models_20261117_BoneDist_Teen.csv)、[GOH_Ref_Skeleton_V2.blend](assets/GOH_Ref_Skeleton_V2.blend)、[GOH_Ref_Skeleton_V2_Small.blend](assets/GOH_Ref_Skeleton_V2_Small.blend) | 成女 `V2` 与少女 `V2_Small`（基于 `agf_weipulei_少前2少女`，保持 `L_Thigh = 0.348454 m`，10 项均值比偏差 `<= 7e-06`）均已通过 70 骨全量审计；`V2_Small_Skin_Example` 已通过 `TC0–TC6` 与 `FullBodyAnimMapper` 回归（[v2_small_build_report.json](tools/TempScripts/v2_small_build_report.json)、[v2_small_skin_example_build_report.json](tools/TempScripts/v2_small_skin_example_build_report.json)、[v2_small_regression_report.json](tools/TempScripts/v2_small_regression_report.json)） |
| **XPS 映射与四阶段对齐** | [XPS_BoneCast.md](XPS_BoneCast.md)、[align_xps_to_goh.py](tools/PyScripts/align_xps_to_goh.py)、[XPS_BoneAlignment.md](XPS_BoneAlignment.md) | Stage 1b 已改写为绕 `goh_lr` 单轴旋转根骨骼 `"root ground"` 对齐 `髋中点 -> 肩中点`，Stage 3a 保留 `"root hips"` 髋中点平移锚定；`DEFAULT_REF_BLEND` 已切换至 `GOH_Ref_Skeleton_V2.blend` |
| **核心全身 PBIK 求解器** | [goh_ik_core.py](tools/PyScripts/goh_ik_core.py)、[ik_core.md](tools/PyScripts/docs/ik_core.md) | 33 骨合并为 19 逻辑节点；支持 `"full_body"`、`"joint_angle"`（纯关节角重定向）与 `"aim_ik"`（瞄准握距精修）三种模式；已在 `V2` 与 `V2_Small` 蒙皮示例资产上验证通过 |
| **全局稀疏时空轨迹优化（独立库）** | [tools/GOHTrajOpt/](tools/GOHTrajOpt/README.md) | 纯 `NumPy + SciPy` 离线优化求解器（零 `bpy` 依赖），现已支持双模式：<br>① **`"full_body"`（末端对齐）**：Hampel/MAD 异常峰清洗（前置至 `min_fz` 基准前）+ 整体肢体 3D 帧推理 + `jac_sparsity` 稀疏 TRF（`softplus` 膝/踝防穿地 + 四次方舒适区 + Pseudo-Huber）+ 远端解耦；在 `cannon_small_charger2_reload.anm` 上 `v2_adult`（`4.44 s`）与 `v2_small_skin`（`4.74 s`）均消除第 0 帧膝穿地与第 47 帧 `57.35°` 跳变（[traj_opt_cannon_report.json](tools/TempScripts/traj_opt_cannon_report.json)）；<br>② **`"joint_angle"`（旋转转移三步模式，不含四肢末端定位）**：Step 1 纯旋转稀疏 TRF（半身动作锁死下肢与 `Pelvis`）→ Step 2 后置 `Pelvis` 对齐（`2a` 踝中点 `XY` + `2b` 源动画最低脚踝侧同侧 `Z` 平滑过渡）→ Step 3 方案 3A（锁死上身，14 DOF `Pelvis+下肢` 防穿地与 `Z` 切换平滑）；在 `anim_run_empty_all.anm`（`1.41–1.46 s`，均值骨段误差 `0.424°–0.511°`，零穿地，Blender 烘焙偏差 `0.006773 mm`）与 `anim_sprint_gun_2hand_up.anm`（`1.47 s`，`Pelvis`/下肢 `0.0` 漂移）上通过验证并已 Live Bridge 实机演示（[traj_opt_joint_angle_report.json](tools/TempScripts/traj_opt_joint_angle_report.json)） |
| **动画映射与物理模拟** | [goh_anim_mapper.py](tools/PyScripts/goh_anim_mapper.py)、[anim_mapper.md](tools/PyScripts/docs/anim_mapper.md) | `PreRot`/`Rot` Swing-Twist 拆解（零残余误差）、空间对齐 `Helper` 50% SLERP、`Toe` 与 `0-1` 手指模板自动标定（`V2` 与 `V2_Small` 均全自动标定为局部 `-X` 屈曲轴）、`Breast_P`/`Butt_P` 零滚转弹簧球棍物理 |
| **GOH `.anm` 读取与 IK 适配** | [tools/GOHAnimReader/](tools/GOHAnimReader/README.md) | 纯 NumPy `EANM` (`0x60000`/`0x60001` `FRM2`) 解析/插值/FK/写回库与 `GOHToIKAdapter`（严格零动画缩放 `extra_scale = 1.0`） |

---

## 三、当前已知事项与环境提示

1. **双标准参考骨架几何参数对比**：
   - 成女 [assets/GOH_Ref_Skeleton_V2.blend](assets/GOH_Ref_Skeleton_V2.blend)：`L_Thigh = 0.475082 m`、`Pelvis.z = 1.173777 m`、`L_Foot.z = 0.139469 m`、`L_Toe.z = 0.050702 m`、`M_Head.tail.z = 1.779816 m`。
   - 少女 [assets/GOH_Ref_Skeleton_V2_Small.blend](assets/GOH_Ref_Skeleton_V2_Small.blend)：`L_Thigh = 0.348454 m`、`Pelvis.z = 0.873264 m`、`L_Foot.z = 0.104568 m`、`L_Toe.z = 0.028624 m`、`L_Shoulder.z = 1.112945 m`、`M_Head.tail.z = 1.348508 m`（最短骨 `L_Finger_5b = 0.01201 m`）。
2. **双 Python 运行环境注意点**：
   - **Blender 5.1.0**（`C:\Program Files\Blender Foundation\Blender 5.1\blender.exe` / 内置 `Python 3.13.9` + `numpy 2.3.4`，无 `scipy`）；Live Bridge 运行于 `http://127.0.0.1:9876`，沙箱内访问需 `BypassSandbox: true`。`blender_live_bridge.py` 执行外部脚本时不含 `__file__`，调试更新 `PyScripts` / `GOHAnimReader` / `GOHTrajOpt` 后需调用 `importlib.reload(...)`。
   - **Conda `MMP_env`**（`C:\Users\simon\anaconda3\envs\MMP_env\python.exe`，`Python 3.10.15` + `numpy 1.26.4` + `scipy 1.14.1`）：用于运行 `tools/GOHTrajOpt/` 离线求解测试。**硬性约束：禁止在该 Conda 环境内安装或移除任何包。**
3. **几何约定与防坑备忘**：
   - 世界坐标约定：正面 **`-Y`**，左 **`+X`**，上 **`+Z`**；上肢 Rest Pose 为外展约 `55°` 的 A-Pose。
   - 严格零缩放原则：所有 IK（含 `GOHTrajOpt`）均严禁对输入动画做比例缩放（`extra_scale = 1.0`）。
   - 切勿在运行中的 Blender 会话里用新建临时 `Scene` 调用 `bpy.data.libraries.write`；离线导出 `.blend` 请用无头模式 + `bpy.ops.wm.save_as_mainfile`。

---

## 四、下一会话待办（Suggested Next Steps）

1. **主线：`GOHTrajOpt` 扩展至第三个模式 `"aim_ik"` 与多场景泛化验证**：
   - 将旧版 `"aim_ik"`（下肢/骨盆/脊柱沿用 `"joint_angle"` 三步框架 + 上肢基于 `M_Spine_2` 与锁骨中点动态重建严格零缩放 `chest_offset` 握持目标）接入 `GOHTrajOpt`，统一收口 `"full_body"` / `"joint_angle"` / `"aim_ik"` 三种模式。
   - 在更多典型场景交互/载具/火炮/掩体与走跑跳/瞄准 `.anm` 上批量运行 `GOHTrajOpt`（同时覆盖 `V2` 与 `V2_Small`），并决定最终融合形态：（a）为 Blender Python 引入 `scipy` 并合入 [goh_ik_core.py](tools/PyScripts/goh_ik_core.py) 作为正式模式；或（b）保持 `MMP_env` 离线批处理解算 `.npz` + [blender_preview.py](tools/GOHTrajOpt/blender_preview.py) 回传烘焙的自动化流水线。
2. **动作导出与批量迁移管线**：
   - 确认目标资产导回游戏引擎所需的动作导出格式（写回 GOH `.anm` / 导出 FBX）并编写批量重映射脚本。
3. **并行/资产管线衔接项**：
   - 对 [align_xps_to_goh.py](tools/PyScripts/align_xps_to_goh.py) 结合 `V2` / `V2_Small` 进行实时对齐回归验证；
   - 编写独立的 XPS 转换脚本 `tools/PyScripts/convert_xps_to_goh.py`（79 → 70 骨转换与审计闭环）。
