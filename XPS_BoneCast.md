# Xnalara (XPS) 模型到目标骨架权重映射表（`XPS_BoneCast`）

本文档记录将 Xnalara (XPS) 人形模型映射至 [MainDoc.md](MainDoc.md) 规范 70 骨目标骨架的完整规则与权重分配表。

---

## 一、映射原则（基于权重分布与身体相对位置）

1. **以实际蒙皮权重与身体相对位置为准，而非仅按名称/拓扑**：
   - 在实测 XPS 模型中，`leg * thigh` 权重集中在大腿远端近膝处，`leg * thigh ctr` 才位于近髋处；`arm * shoulder 2` 权重集中在上臂远端近肘处，`arm * shoulder 2 ctr` 才位于近肩处。映射必须反映这一滚转（Twist）区分。
2. **仅在存在对应滚转过渡骨时使用 `PreRot` / `Rot`**：
   - 当某段肢体存在三根滚转分段（`0%` 端、`50%` 中段 `ctr 2`、`100%` 端）时，中段 `ctr 2` 按 **`0.50 : 0.50`** 分配给两侧端点，以维持 `0% → 50% → 100%` 的连续滚转梯度。
   - 若遇到仅有两端、无中段 `ctr 2` 的同类模型，则无需拆分；若完全没有滚转分段，全量归原始骨。
3. **不强行拆解 `Helper`**：
   - 仅将天然对应关节外侧/过渡区的 `leg * thigh ctr 3`、`leg * knee ctr`、`arm * elbow ctr` 一对一映射到对应 `Helper`；目标骨架中的 **`L/R_Shoulder_Helper`** 因原骨架无独立肩外侧骨，保持 **`0` 权重**（不从 `shoulder 2 ctr` 强行拆分，避免近端 40% 上臂抬臂滞后）。
4. **左右手腕统一合并**：
   - 同时将 `wrist`、`hand root`、`metacarpal` 映射至 `L/R_Wrist`，兼容左右不对称权重导出情况。
5. **所有骨骼全覆盖**：
   - `root ground → Root`、`root hips → Pelvis`，保证清理后的全部 79 根骨骼均有明确归属。

---

## 二、预处理清理规则（映射前执行）

在执行下表映射前，按“自底向上将权重累加传递至父骨骼、子骨骼重设父级为原父骨骼”的原则移除以下骨骼：
1. **头发相关骨骼**：`unused ta root ground` 子树下全部 `hair *` 与 `accessory attach hair *`。
2. **面部表情相关骨骼**：`unused head neck upper attached_head root ground` 子树下全部 `head face root *`、`eyebrow`、`eyelid`、`eyeball`、`lip`、`cheek`、`nose`、`forehead`、`jaw`、`tongue`、`accessory attach glasses`（权重全部汇总至 `head neck upper`）。
3. **衣物 / 附件挂点骨骼**：`accessory attach ankle left/right`、`accessory attach wrist left/right`（及任何衣物物理链）。
4. **胸/臀子骨骼**：`breast left/right a~r` 合并入 `breast left/right base`；`leg left/right butt ctr *` 合并入 `leg left/right butt base`。
5. **大腿软组织物理散点骨骼**：`leg left/right thigh adj a~f` 合并入 `leg left/right thigh`。

*(若其他 XPS 模型存在上述以外的装饰/物理/表情骨骼，同样按表外预清理规则向上合并至最近保留祖先骨。)*

---

## 三、完整映射表（79 根清理后源骨 → 70 根目标骨）

### 1. 根、躯干、头颈、胸与臀

| XPS 源骨骼 | 目标骨骼与比例 | 映射类型与说明 |
| :--- | :--- | :--- |
| `root ground` | `Root: 1.00` | 结构根（`0` 权重） |
| `root hips` | `Pelvis: 1.00` | 多对一合并（`0` 权重虚父骨） |
| `pelvis` | `Pelvis: 1.00` | 多对一合并（骨盆主体） |
| `spine lower` | `M_Spine_1: 1.00` | 一对一 |
| `spine upper` | `M_Spine_2: 1.00` | 一对一 |
| `head neck lower` | `M_Neck: 1.00` | 一对一 |
| `head neck upper` | `M_Head: 1.00` | 一对一（含已合并的头发与面部权重） |
| `breast left base` / `breast right base` | `L_Breast_P: 1.00` / `R_Breast_P: 1.00` | 一对一（胸部物理骨） |
| `leg left butt base` / `leg right butt base` | `L_Butt_P: 1.00` / `R_Butt_P: 1.00` | 一对一（臀部物理骨） |

### 2. 下肢（`side` = `left`/`right` 对应 `L`/`R`）

| XPS 源骨骼 | 目标骨骼与比例 | 映射类型与说明 |
| :--- | :--- | :--- |
| `leg {side} thigh ctr 3` | `{L/R}_Thigh_Helper: 1.00` | 一对一（挂于 `pelvis` 下的髋关节过渡骨） |
| `leg {side} thigh ctr` | `{L/R}_Thigh_PreRot: 1.00` | 大腿近端（0% 滚转） |
| `leg {side} thigh ctr 2` | `{L/R}_Thigh_PreRot: 0.50`<br>`{L/R}_Thigh: 0.50` | **一对多**：大腿中段 50% 滚转过渡骨 |
| `leg {side} thigh` | `{L/R}_Thigh: 1.00` | 大腿远端（100% 大腿滚转） |
| `leg {side} knee ctr` | `{L/R}_Knee_Helper: 1.00` | 一对一（膝前外侧过渡骨） |
| `leg {side} knee` | `{L/R}_Knee: 1.00` | 一对一（小腿） |
| `leg {side} ankle` | `{L/R}_Foot: 1.00` | 一对一（足部） |
| `leg {side} toes` | `{L/R}_Toe: 1.00` | 一对一（脚趾） |

### 3. 上肢、手腕与手指（`side` = `left`/`right` 对应 `L`/`R`）

| XPS 源骨骼 | 目标骨骼与比例 | 映射类型与说明 |
| :--- | :--- | :--- |
| `arm {side} shoulder 1` | `{L/R}_Clavicle: 1.00` | 一对一（锁骨） |
| `arm {side} shoulder 2 ctr` | `{L/R}_Shoulder_PreRot: 1.00` | 上臂近端（0% 滚转） |
| `arm {side} shoulder 2 ctr 2` | `{L/R}_Shoulder_PreRot: 0.50`<br>`{L/R}_Shoulder: 0.50` | **一对多**：上臂中段 50% 滚转过渡骨 |
| `arm {side} shoulder 2` | `{L/R}_Shoulder: 1.00` | 上臂远端（100% 上臂滚转） |
| `arm {side} elbow ctr` | `{L/R}_Elbow_Helper: 1.00` | 一对一（肘后鹰嘴外侧过渡骨） |
| `arm {side} elbow` | `{L/R}_Elbow: 1.00` | 肘与前臂近端（0% 小臂滚转） |
| `arm {side} elbow ctr 2` | `{L/R}_Elbow: 0.50`<br>`{L/R}_Wrist_Rot: 0.50` | **一对多**：前臂中段 50% 小臂滚转过渡骨 |
| `arm {side} wrist ctr` | `{L/R}_Wrist_Rot: 1.00` | 前臂远端（100% 小臂滚转） |
| `arm {side} wrist` | `{L/R}_Wrist: 1.00` | **多对一**：与 `hand root`、`metacarpal` 统一合并 |
| `arm {side} hand root` | `{L/R}_Wrist: 1.00` | **多对一**：解决左右权重分布不对称 |
| `arm {side} metacarpal` | `{L/R}_Wrist: 1.00` | **多对一**：掌骨权重并入手腕 |
| `arm {side} finger {1..5}{a..c}` | `{L/R}_Finger_{1..5}{a..c}: 1.00` | 全部 30 根严格一对一 |

---

## 四、目标骨架零权重保留项

在无手动补刷权重的情况下，70 根目标骨架中有 3 根为 `0` 权重结构占位骨：
- `Root`（`root ground` 无权重）
- `L_Shoulder_Helper`、`R_Shoulder_Helper`（无对应独立肩外侧源骨）
