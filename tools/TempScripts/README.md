# `tools/TempScripts` 临时脚本与可复现回归资产目录

本目录用于存放开发与调试期间生成的**临时 Python 脚本**、Live Bridge 请求 JSON（如 `req.json`）以及各类分析输出的**中间报告文件**（JSON / TXT 等）。

- **当前已清理全部一次性探查、诊断、桥接请求 JSON、视口预览及大体积中间缓存**；
- 仅保留下列**可复现资产构建脚本与核心回归验证脚本/报告**（供各技术文档直接索引与回归复测）：
  - 资产构建：[build_skin_example_blend.py](build_skin_example_blend.py)（`V2_Skin_Example`）、[build_v2_small_skeleton.py](build_v2_small_skeleton.py)（`V2_Small`）、[build_v2_small_skin_example.py](build_v2_small_skin_example.py)（`V2_Small_Skin_Example`）及对应 `*_build_report.json`；
  - IK 与映射回归：[test_ik_core.py](test_ik_core.py)、[test_ik_modes.py](test_ik_modes.py)、[test_joint_angle_mode.py](test_joint_angle_mode.py)、[test_aim_ik_mode.py](test_aim_ik_mode.py)、[test_anim_mapper.py](test_anim_mapper.py)、[check_finger_and_loop.py](check_finger_and_loop.py)、[test_v2_small_regression.py](test_v2_small_regression.py)、[test_traj_opt_cannon.py](test_traj_opt_cannon.py)、[test_traj_opt_joint_angle.py](test_traj_opt_joint_angle.py) 及对应 `*_report.json`。
- 长期可复用的正式脚本与独立库请参见 [tools/PyScripts/README.md](../PyScripts/README.md)、[tools/GOHAnimReader/README.md](../GOHAnimReader/README.md) 与 [tools/GOHTrajOpt/README.md](../GOHTrajOpt/README.md)。
- [tools/blender_bridge/](../blender_bridge/) 下仅保留插件本体 [blender_live_bridge.py](../blender_bridge/blender_live_bridge.py)。
