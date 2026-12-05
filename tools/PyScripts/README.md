# `tools/PyScripts` 可复用脚本库与文档索引

本目录存放从前期原型验证中沉淀下来的**可复用 Blender Python 脚本**（用于通用骨架精简、XPS 对齐、模型转换、权重分析与 70 骨规范审计）。当前项目整体进度与跨会话交接说明见 [HANDOFF.md](../../HANDOFF.md)。

---

## 一、目录分工与临时文件规范（重要）

| 目录 | 用途与约束 |
| :--- | :--- |
| [tools/blender_bridge/](../blender_bridge/) | **仅保留 [blender_live_bridge.py](../blender_bridge/blender_live_bridge.py) 插件本体**，禁止存放任何测试脚本或中间文件。 |
| `tools/PyScripts/` | 存放经过整理、参数化、可复用的正式 Blender 工具脚本、公共工具模块与对应文档。 |
| [tools/GOHAnimReader/](../GOHAnimReader/README.md) | 独立纯 NumPy 库：GOH `.anm` (`EANM`) 读取、插值、FK、写回与 IK 输入适配层。 |
| [tools/GOHTrajOpt/](../GOHTrajOpt/README.md) | 独立纯 NumPy + SciPy 库：面向场景交互与低质量源动画的全局稀疏时空轨迹优化求解器（含离线解算与 Blender 烘焙预览脚本）。 |
| [tools/TempScripts/](../TempScripts/) | **所有后续创建的临时 Python 脚本、桥接请求载荷（如 `req.json`）及中间输出文件（JSON / TXT 报告等）必须统一放在此目录**，用完可随时安全清理。 |

---

## 二、文档与脚本总索引

### 分模块文档
- **[通用骨骼精简指南](docs/trim_skeleton.md)**：说明基于保留白名单的通用精简脚本 [TrimSkeleton.py](TrimSkeleton.py)（MMD 与 XPS 保留列表后续分别从 [MMD_BoneCast.md](../../MMD_BoneCast.md) 与 [XPS_BoneCast.md](../../XPS_BoneCast.md) 读取）。
- **[XPS 骨架对齐指南](docs/xps_alignment.md)**：说明与转换分离的 XPS 骨架四阶段姿态/尺度对齐脚本 [align_xps_to_goh.py](align_xps_to_goh.py)（涵盖滚转补偿、6:1:1 脊椎分摊及 5 步手部/手指对齐）。
- **[MMD 骨架对齐与转换指南](docs/mmd_pipeline.md)**：说明英文骨名 MMD 模型的显式结构分类、四阶段姿态/尺度对齐脚本 [align_mmd_to_goh.py](align_mmd_to_goh.py)（详见 [MMD_BoneAlignment.md](../../MMD_BoneAlignment.md)）及 70 骨规范转换脚本（对应规则见 [MMD_BoneCast.md](../../MMD_BoneCast.md)）。
- **[骨架审计与权重分析指南](docs/audit_and_inspect.md)**：说明 70 骨目标骨架的对称/轴向/约束核查，以及任意骨架的权重空间分析工具。
- **[核心全身 PBIK 算法文档](docs/ik_core.md)**：说明 33→19 逻辑节点分组、UE5 PBIK/Soft-IK/AAOS 限位/1€ 滤波算法与 TC0–TC6 实测验证。
- **[动画映射与物理模拟文档](docs/anim_mapper.md)**：说明 Swing-Twist 拆解、`Helper` 空间对齐回填、手指/脚趾标定与胸臀弹簧球棍模拟。

### 脚本一览表

| 脚本 | 职责 | 详细文档 |
| :--- | :--- | :--- |
| [_rig_utils.py](_rig_utils.py) | 公共工具：自动解析活动骨架与关联网格、安全传权删骨、清理 MMD 约束/刚体与读取桥接参数 | 各分文档共享依赖 |
| [TrimSkeleton.py](TrimSkeleton.py) | 通用骨骼精简：仅输入要保留的骨骼列表 `keep_bones`，移除表外骨骼并向上传递权重、重设子骨父级 | [trim_skeleton.md](docs/trim_skeleton.md) |
| [align_xps_to_goh.py](align_xps_to_goh.py) | XPS 四阶段姿态与尺度对齐：全局/骨盆/下肢预对齐、脚底置地与全身缩放、脊椎/锁骨分摊、上下肢及五步手部手指对齐 | [xps_alignment.md](docs/xps_alignment.md) |
| [align_mmd_to_goh.py](align_mmd_to_goh.py) | MMD 显式结构分类、前置精简清约束与四阶段姿态/尺度对齐（含 Twist 链滚转分摊与缺失脚趾回退） | [mmd_pipeline.md](docs/mmd_pipeline.md) |
| [convert_mmd_to_goh.py](convert_mmd_to_goh.py) | 将英文骨名 MMD 骨架与多网格一次性转换为 [MainDoc.md](../../MainDoc.md) 70 骨规范骨架 | [mmd_pipeline.md](docs/mmd_pipeline.md) |
| [audit_goh_skeleton.py](audit_goh_skeleton.py) | 70 骨骨架全量审计：校验层级、零约束/锁定、中线对齐、L/R 镜像对称与关节重合度 | [audit_and_inspect.md](docs/audit_and_inspect.md) |
| [inspect_rig_weights.py](inspect_rig_weights.py) | 通用权重与空间分析：统计多网格顶点组数量、加权质心、包围盒、共现权重与轴向投影分布 | [audit_and_inspect.md](docs/audit_and_inspect.md) |
| [goh_ik_core.py](goh_ik_core.py) | **核心全身 PBIK 求解器**：33→19 逻辑节点映射、UE5 PBIK/Soft-IK/AAOS 限位/1€ 零相移平滑 | [ik_core.md](docs/ik_core.md) |
| [goh_anim_mapper.py](goh_anim_mapper.py) | **动画映射与物理模拟**：Swing-Twist 拆解（`PreRot`/`Rot`）、空间对齐 `Helper` 50% SLERP、`Toe`/手指映射与胸臀弹簧球棍模拟 | [anim_mapper.md](docs/anim_mapper.md) |

---

## 三、通过 GOH Live Bridge 调用示例

在 [tools/TempScripts/](../TempScripts/) 下创建请求文件 `req.json`（无需改动 `PyScripts` 源码），例如：

```json
{
  "file": "d:\\Develop\\GOH_NEW_SKE\\tools\\PyScripts\\TrimSkeleton.py",
  "read_only": false,
  "args": {
    "keep_bones": ["Pelvis", "M_Spine_1", "M_Spine_2", "M_Neck", "M_Head"]
  },
  "undo_message": "Trim Skeleton",
  "workspace": "d:\\Develop\\GOH_NEW_SKE"
}
```

然后向运行中的 Blender 发送请求即可；若脚本开启了 `write_report: true`，生成的 JSON 中间文件会自动写入 [tools/TempScripts/](../TempScripts/)。
