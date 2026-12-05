# `GOHTrajOpt` — 全局稀疏时空轨迹优化 IK 求解库

本目录独立封装用于**场景交互类动画**（如载具操作、炮位装填、掩体交互及跨体型位置还原）的纯 `NumPy + SciPy` 离线轨迹优化求解器（**零 `bpy` / `mathutils` 依赖**），可在独立 Conda 环境（如 `MMP_env`，`Python 3.10.15` + `NumPy 1.26.4` + `SciPy 1.14.1`）中直接运行并导出标准 19 逻辑节点轨迹 `.npz`，再由 Blender 端的 [goh_anim_mapper.py](../PyScripts/goh_anim_mapper.py) 完成全 70 骨拆解与烘焙。

---

## 一、目录结构

| 文件 | 职责 |
| :--- | :--- |
| [__init__.py](__init__.py) | 对外统一导出 `PureLogicalSkeleton`、`TrajOptConfig`、`solve_trajectory_opt` 等核心接口 |
| [traj_opt_solver.py](traj_opt_solver.py) | 核心 4 阶段纯 NumPy/SciPy 求解实现（Stage 0 去毛刺 → Stage 1 肢体帧推理 → Stage 2 全局稀疏 TRF 优化 → Stage 3 远端舒适平滑） |
| [skel_specs.json](skel_specs.json) | 从标准 `.blend` 导出的 19 逻辑节点几何与 AAOS 限位规格（含 `v2_adult`、`v2_small`、`v2_small_skin`） |
| [export_skel_specs.py](export_skel_specs.py) | Blender 脚本：从任意 70 骨 `.blend` 导出最新规格至 `skel_specs.json` |
| [blender_preview.py](blender_preview.py) | Blender 脚本：读取离线求解 `.npz`，通过 `FullBodyAnimMapper` 烘焙至 70 骨并校验depsgraph位置一致性 |

---

## 二、设计原则与算法流程

针对传统逐帧 PBIK（[goh_ik_core.py](../PyScripts/goh_ik_core.py) `"full_body"`）在低质量 GOH `.anm` 与跨体型少女骨架上暴露的“单帧贪心撕裂、4 末端等权拉扯、单帧极向量跳变、硬限位摩擦弹跳”问题，`GOHTrajOpt` 采用**全局连续时空联合优化**：

### Stage 0 · 孤立异常峰清洗（Outlier-Only Spike Cleaning）
- **绝不施加全域低通滤波**，保证正常快速挥臂、顿挫与发力动作不被软化；
- 对位置轨迹采用二阶差分（`p[t] - 0.5*(p[t-1] + p[t+1])`）滑动窗口 Hampel/MAD 检测，对四元数采用测地线中点角偏差 Hampel/MAD 检测，仅替换超过阈值（默认位置 `>= 2.5 cm` 且 `> 4.0 * MAD`，旋转 `>= 20°` 且 `> 4.0 * MAD`）的孤立尖峰。

### Stage 1 · 基于整体肢体平面的三维帧推理（Whole-Limb 3D Frame）
- 从源动画四条肢体（`Shoulder-Elbow-Wrist`、`Thigh-Knee-Foot`）提取完整的三维参考帧：
  1. **弯折平面法向 $\mathbf{n}_{\text{limb}}(t)$**：$\text{norm}((p_{\text{mid}} - p_{\text{root}}) \times (p_{\text{end}} - p_{\text{mid}}))$；
  2. **正交极向量 $\mathbf{u}_{\text{pole}}(t)$**：由髋-踝/肩-腕弦向量垂直指向膝/肘关节凸起方向（解决仅约束法向时出现的平面内“倒 V 字膝盖穿地”多解问题）；
- 仅在接近伸直的弱置信度区间（$\sin\theta_{\text{bend}} < 0.30$）跨越奇异区进行双向测地线桥接；同时在 AAOS 限位内计算 `joint_angle` 初始姿态种子 `x_ja(t)`（优化直接从源人类姿态起步，不做人工 pre-shift）。

### Stage 2 · 全局稀疏 TRF 联合优化（32 DOF/帧）
- **核心优化自由度**（共 `32` 维/帧，全序列 $T$ 帧联合求解）：
  - `Pelvis`（6 DOF：相对源骨盆平滑位移 delta 与旋转向量）
  - `M_Spine_1/2`（3+3 DOF）、`L/R_Clavicle`（2+2 DOF）、`L/R_Shoulder`（3+3 DOF）、`L/R_Thigh`（3+3 DOF）、`L/R_Elbow/Knee`（各 1 DOF 铰链角）
- **全连续光滑目标函数（无硬阶跃、无硬分段）**：
  1. **末端位置跟踪（Pseudo-Huber 鲁棒核）**：$\delta = 0.05\text{ m}$ 下对可达误差保持强二次收敛，对跨体型不可达差距平滑呈线性饱和，引导 `Pelvis` 与躯干自然协同；
  2. **三维肢体帧对齐**：同步约束 $\mathbf{n}_{\text{sol}} \approx \mathbf{n}_{\text{limb}}$ 与 $\mathbf{u}_{\text{pole,sol}} \approx \mathbf{u}_{\text{pole}}$；
  3. **$C^\infty$ `softplus` 软地面防穿地**：同时覆盖双脚踝（`ref_ankle_z`，`w = 50.0`）与双膝（`knee_min_z_m = 0.045 m`，`w = 24.0`），防止单膝跪地/深蹲时膝盖或脚踝穿入地面；
  4. **连续加权舒适区势能**：用 $\tanh$ 光滑过渡非对称限位半径 $r_{\text{norm}}$，以连续四次方能量（`w_comfort_zone * r * u`）形成加权舒适区——中段正常动作几乎零拉扯，接近极限自动渐强拉回；配合 `softplus` 椭球圆锥与最小弯折角缓冲；
  5. **二阶时空平滑**：对帧间速度（`d1`）和加速度/Jerk（`d2`）施加联合惩罚，直接消除单帧突跳。
- **性能**：利用帧内块对角 + 帧间三对角稀疏结构构造 `jac_sparsity`（`scipy.optimize.least_squares(..., method='trf')`），100 帧（`3,200` 变量）实测约 **`4.4–5.1 s`**（`14–19` 次函数评估）即可收敛。

### Stage 3 · 远端旋转解耦求解（严格 `Position > Rotation`）
- `L/R_Wrist`、`L/R_Foot`、`M_Neck/Head` 在父骨位置锁死后在解剖局部空间带限位、舒适回归与三对角二阶平滑单独求解，从数学结构上杜绝腕/踝旋转把肘/膝或脚底拉偏。

---

## 三、已验证实测数据（`cannon_small_charger2_reload.anm`，100 帧极端单膝跪地深蹲装填，严格零缩放）

| 骨架与方案 | 耗时 / 迭代 | `L_Wrist` 最大(均值) | `R_Wrist` 最大(均值) | `L_Foot` 最大(均值) | `R_Foot` 最大(均值) | 第 0 帧右膝高度 | 最大跳变 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **成女 `V2` · 原 `full_body`** | - | `129.07 mm` | `163.36 mm` | `79.83 mm` | `25.77 mm` | - | `24.80°`（f39） |
| **成女 `V2` · `GOHTrajOpt`** | `4.42 s` / `14` | **`41.28`** (`11.42`) mm | **`85.09`** (`29.14`) mm | **`70.10`** (`32.85`) mm | **`21.22`** (`11.28`) mm | **`+5.50 cm`** | **`16.09°`**（f37 挥臂） |
| **少女 `V2_Small_Skin` · 原 `full_body`** | - | `135.35 mm` | `198.57 mm` | `325.65 mm` | `16.94 mm` | - | **`57.35°`**（f47 左膝突跳） |
| **少女 `V2_Small_Skin` · `GOHTrajOpt`** | `4.52 s` / `19` | **`58.78`** (`29.04`) mm | **`138.09`** (`85.55`) mm | **`36.74`** (`22.20`) mm | **`26.43`** (`15.13`) mm | **`+5.98 cm`** | **`18.79°`**（f37 挥臂） |

- **Blender 端烘焙**：70 骨拆解误差 `0.0°`，Blender 评估骨头世界坐标与优化解最大偏差 **`0.006442 mm`**，全程 `min R_Knee.z = +0.0285 m`（零穿地）。

---

## 四、使用示例

### 1. 在 `MMP_env` 中离线解算并保存 `.npz`

```python
import json, sys, numpy as np
sys.path.insert(0, r"d:\Develop\GOH_ModernSkeleton\tools")

from GOHAnimReader.goh_anim import COORD_SPACE_BLENDER, GOHAnim
from GOHTrajOpt import PureLogicalSkeleton, TrajOptConfig, solve_trajectory_opt

with open(r"d:\Develop\GOH_ModernSkeleton\tools\GOHTrajOpt\skel_specs.json", "r", encoding="utf-8") as f:
    specs = json.load(f)

skel = PureLogicalSkeleton.from_spec_dict(specs["v2_small_skin"])
anm = GOHAnim(r"D:\...\cannon_small_charger2_reload.anm", coord_space=COORD_SPACE_BLENDER, scale_m_per_unit=0.05)
out = solve_trajectory_opt(anm, skel, cfg=TrajOptConfig(fps=30.0))

np.savez(
    r"d:\Develop\GOH_ModernSkeleton\tools\TempScripts\solved_traj.npz",
    pos_nodes=out["pos_nodes"],
    q_nodes_wxyz=out["q_nodes_wxyz"],
    **out["extras"],
)
```

### 2. 在 Blender 中加载并烘焙 70 骨（通过 Live Bridge）

发送至 `http://127.0.0.1:9876/exec`：
```json
{
  "file": "d:\\Develop\\GOH_ModernSkeleton\\tools\\GOHTrajOpt\\blender_preview.py",
  "read_only": false,
  "workspace": "d:\\Develop\\GOH_ModernSkeleton",
  "args": {
    "npz_path": "d:\\Develop\\GOH_ModernSkeleton\\tools\\TempScripts\\solved_traj.npz",
    "blend_path": "d:\\Develop\\GOH_ModernSkeleton\\assets\\GOH_Ref_Skeleton_V2_Small_Skin_Example.blend",
    "fps": 30.0,
    "physics_boundary_mode": "zero"
  }
}
```
