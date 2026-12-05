# `GOHAnimReader` — GOH `.anm` (`EANM`) 动画读取与 IK 输入适配库

本目录独立封装用于读取 Men of War / Call to Arms - Gates of Hell（GOH）引擎 `.anm` 二进制动画文件的纯 NumPy 库（**零 `scipy` 依赖，可直接运行于 Blender 5.1 内置 Python**），并提供将原动画转换至 [goh_ik_core.py](../PyScripts/goh_ik_core.py) 与 [goh_anim_mapper.py](../PyScripts/goh_anim_mapper.py) 所需输入接口的适配层。

---

## 一、目录结构

| 文件 | 职责 |
| :--- | :--- |
| [__init__.py](__init__.py) | 对外统一导出 `GOHAnim`、`GOHToIKAdapter`、`extract_ik_sequence_from_anm` 与层级表 |
| [goh_skeleton_defs.py](goh_skeleton_defs.py) | 复用自 `SL_GOH_SKE_Lib.py` 的 GOH 施工/修改层级字典（支持标准骨与 `GAN_` 前缀双骨架） |
| [goh_anim.py](goh_anim.py) | `GOHAnim` 完整解析/插值/FK/导出/写回实现（纯 NumPy 三次样条 + Squad 球面样条） |
| [ik_adapter.py](ik_adapter.py) | `GOHToIKAdapter`：参考朝向扣除、尺度自适应、地面锚定与 `IKFrameInput` / `EndEffectorExtras` 构造 |

---

## 二、`.anm` 文件格式与坐标/旋转实际含义（核查结论）

基于 `GOHAnimation.py`、`SL_GOH_SKE_Lib.py`、`MainMDL/human.mdl` 及样本 `.anm`（`anim_idle_02.anm`、`anim_run_empty_all.anm` 等实测）：

### 1. 二进制格式（`EANM`）
- **文件头**：`b"EANM"` + `uint32 FileVer` + `b"FRMS"` + `uint32 FrameCount` + `b"BMAP"` + `uint32 BoneCount` + `BoneCount` 个 `(uint32 len + latin-1 name)`。
- **版本分布**（实测 1586 个游戏原版 `.anm`）：
  - `0x00060000`（851 个）与 `0x00060001`（729 个）均使用 `FRM2` 稀疏帧块；
  - `0x00040000`（5 个）与 `0x00050000`（1 个）不使用 `FRM2`，本库在遇到非 `FRM2` 时显式抛出 `NotImplementedError`。
  - 写回自检（`anim_run_empty_all.anm`）：`GOHAnim.write()` 写回后再读取，位置最大偏差 `< 1e-4 m`、四元数最小点积 `> 0.99999`。
- **帧块数据**：每个 `FRM2` 块按 `BoneID` 存储相对父骨的 **Local Position (`3f`)** 与 **Local Quaternion 虚部 `(qx, qy, qz)` (`3f`)**，实部 $w = \sqrt{\max(0, 1 - q_x^2 - q_y^2 - q_z^2)} \ge 0$。
- **半身叠加动画**：部分动画（如 `anim_sprint_gun_2hand_up.anm`）仅包含上半身/枪械骨骼而不包含 `body` / `foot*`；可通过 `anm.has_full_body()` 区分。

### 2. 原 `GOHAnimation.py` 坐标/旋转的真实空间含义
- **单位尺度**：引擎位置单位约 `1 unit ≈ 0.05 m`（`5 cm`：站立时 `body.z ≈ 19.77`、`head.z ≈ 30.34`、`foot3l.z ≈ 1.49`、大腿 `9.38`、小腿 `9.20`）。
- **为什么原 `GOHAnimation.py` 输出会出现 `Z` 为负值（人物倒悬）？**
  - 原脚本在读取局部数据时调用 `PositionFromLeftHandToRightHand(x, y, z) = (x, y, -z)` 和 `LeftQuaternionXYZToRightHandQuaternionXYZW(x, y, z) = (-x, -y, z, w)`，等效于施加了 $Z \to -Z$ 平面镜像 $S = \text{diag}(1, 1, -1)$；
  - 因此原 `GOHAnimation.py` 的 `self.Pos` / `self.Rot`（即 `After.csv` 所处空间）实际为 **`+X = 人物正面`、`+Y = 人物左侧`、`+Z = 朝下`**（头顶 `Z ≈ -30.3`、地面 `Z ≈ 0`，属于 Z 朝下的镜像空间，导致 `DebugLoadAnimCSV.py` 直接加载进 Blender 时角色倒置）。
- **本库提供的三种 `coord_space` 模式**：
  1. `"z_up_rh"` *(默认)*：不施加 `Z` 取反镜像（直接取 `(x, y, z)` 与 `(x, y, z, w)`），实测步态（如 `anim_run_empty_all.anm`）满足 **`+X = 人物正面`、`+Y = 人物左侧`、`+Z = 朝上`**，满足 $X \times Y = Z$ 正交右手系（`det(R) = +1.0`）。
  2. `"blender"`：在 `"z_up_rh"` 基础上绕 `+Z` 轴旋转 **`-90°`** 并乘以 `scale_m_per_unit`，直接对齐 Blender `GOH_Ref_Skeleton_V2` 世界约定（**`-Y = 人物正面`、`+X = 人物左侧`、`+Z = 朝上`**，米制）。
  3. `"legacy_goh"`：100% 复现原 `GOHAnimation.py` 的 `(x, y, -z)` / `(-x, -y, z, w)` 空间，便于对照历史 CSV/脚本。

### 3. `Rot[Bone, Frame]` 的实际物理语义（与 IK 接口的关键差异）
- `.anm` 经 FK 累乘后的 `GlobalRot[Bone, Frame]` 表示 **GOH 原骨架（`human.mdl`）该骨骼自身局部坐标系在当前帧下的绝对世界朝向**，而非相对 Rest Pose 的增量四元数。
- 实测 `human.mdl` / `anim_idle_02.anm` 中各核心骨在 `"z_up_rh"`（`+X=前, +Y=左, +Z=上`）下的局部轴定义各不相同，甚至左右脚踝存在镜像翻转：
  - `body`（骨盆）：`X=上, Y=右, Z=前`
  - `ik_updown`（胸椎）：`X=前, Y=上, Z=右`
  - `head`（头部）：`X=前, Y=左, Z=上`
  - `foot3l`（左踝）：`X=前, Y=右, Z=下`（与右踝局部 `Y/Z` 相反）
  - `foot3r`（右踝）：`X=前, Y=左, Z=上`
  - `hand_rot1l`（左腕）：`-Y=指尖方向, -X=拇指/前侧, +Z=手背`
  - `hand_rot1r`（右腕）：`-Y=指尖方向, -X=拇指/前侧, -Z=手背`（`+Z=掌心`）

---

## 三、IK 所需信息提取设计（`GOHToIKAdapter`）

[ik_adapter.py](ik_adapter.py) 将 `GOHAnim(..., coord_space="blender")` 转为 `CorePBIKSolver` 与 `FullBodyAnimMapper` 的标准输入：
1. **末端与核心节点映射**：
   - `Pelvis` ← `body`（位置 + 旋转）
   - `M_Spine_2` ← `ik_updown`（旋转）
   - `M_Head` ← `head`（旋转）
   - `L/R_Wrist` ← `hand_rot1l` / `hand_rot1r`（位置支持回退 `hand3l/r`、`left_hand`/`right_hand`；仅当存在 `hand_rot1*` / `hand3*` 时启用 `has_l_wrist_rot` / `has_r_wrist_rot`，回退至武器挂点 `left_hand`/`right_hand` 时跳过未标定腕部旋转，防止反向拧偏前臂）
   - `L/R_Foot` ← `foot3l` / `foot3r`（位置 + 旋转）
   - `L/R_Toe` 折弯角 ← `bone07` / `bone05` 局部俯仰角（若 `.anm` 不含脚趾骨则默认 `0.0°`）
   - 四指 `0-1` 弯曲度 ← `palm3l` / `palm3r` 相对 `palm2` 的局部 Z 轴屈曲角归一化（支持 `finger_curl_override` / `thumb_curl_override` 覆盖）
2. **Rest Pose 基准扣除与半身叠加方向修复**：
   - `GOHRestReference.for_arm_directions` 按目标骨架（如 `GOH_Ref_Skeleton_V2` 的 `55°` A-Pose）构造各骨的 GOH 参考世界朝向 $Q_{\text{ref}}^{\text{anm}}(b)$；
   - 输入四元数统一计算为 $q_{\text{input}}(b, t) = q_{\text{world}}^{\text{blender}}(b, t) \cdot \left(Q_{\text{ref}}^{\text{anm}}(b)\right)^{-1}$，保证目标骨架处于 Rest Pose 时 $q_{\text{input}} = I$；
   - 当 `.anm` 为**半身叠加动画**（缺失 `body` 但包含 `ik_leftright`）时，`GOHAnim` 会把 `ik_leftright` 当作 `z_up_rh` 根骨求 FK 而丢失 `body` 的 Rest 朝向；`GOHToIKAdapter` 自动通过 `_upper_body_world_fix = pelvis_rot_xyzw * _Q_Z_POS90_XYZW`（经 `_upper_grot` / `_upper_gpos`）将上半身位置与朝向还原至 Blender 竖直世界系。
3. **瞄准上胸相对偏移提取（供 `"aim_ik"` 模式使用）**：
   - `_compute_chest_wrist_offset_seq` 在扣除 Rest 后的 `ik_updown` 局部旋转系内，记录手腕相对**左右锁骨头中点 `0.5 * (clavicle_left + clavicle_right)`** 的三维偏移（`l_wrist_chest_offset` / `r_wrist_chest_offset`）；若个别动画缺锁骨则回退到 `ik_updown` 内固定肩线偏移 `[0.0, 0.007, 0.306] m`；
   - 锚定于锁骨中点而非 `ik_updown` 原点，可规避 GOH 上胸高度（`~0.306 m`）与目标骨架 `M_Spine_2` 高度（`~0.21–0.23 m`）的约 `8 cm` 落差。
4. **【硬性约束】严格零缩放与地面刚体锚定**：
   - **禁止缩放输入动画**：IK 的职责是还原人物与场景的真实交互位置，而统一不同来源角色的尺度只在**骨骼对齐阶段**完成；因此 `GOHToIKAdapter` **严禁根据目标骨架腿长/臂长比例对动画坐标或偏移进行任何缩放**（`extra_scale` 恒为 `1.0`，仅保留固定的引擎物理单位换算 `1 unit = 0.05 m`）。
   - **刚体平移锚定**：以左右髋中点 `foot1l/r` 叠加目标骨架 `Pelvis - HipMid` 旋转偏移得到 `Pelvis` 目标；`anchor_mode="pelvis_xy_ground_z"` 仅做刚体平移（第 0 帧骨盆 XY 居中至原点，并按全序列最低脚踝高度对齐至目标骨架 `Foot.z` 基准高度）。

---

## 四、使用示例

```python
import sys
sys.path.insert(0, r"d:\Develop\GOH_ModernSkeleton\tools")
sys.path.insert(0, r"d:\Develop\GOH_ModernSkeleton\tools\PyScripts")

from GOHAnimReader import extract_ik_sequence_from_anm
from goh_ik_core import CorePBIKSolver, LogicalSkeleton
from goh_anim_mapper import FullBodyAnimMapper, bake_mapped_sequence_to_armature

skel = LogicalSkeleton(arm_obj)
ik_inputs, extras_list = extract_ik_sequence_from_anm(
    r"D:\...\anim_run_empty_all.anm",
    target_skel=skel,
)
solver = CorePBIKSolver(skel)
ik_results = solver.solve_sequence(ik_inputs)

mapper = FullBodyAnimMapper(skel)
mapped = mapper.map_sequence(ik_results, extras_list=extras_list)
bake_mapped_sequence_to_armature(arm_obj, mapped)
```
