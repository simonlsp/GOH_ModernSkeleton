# MMD 模型到目标骨架权重映射表（`MMD_BoneCast`）

本文档记录将标准英文骨名（`mmd_tools` Internal Dictionary 导入）的人形 MMD 模型映射至 [MainDoc.md](MainDoc.md) 规范 70 骨目标骨架的规则与权重分配表，对应实现脚本见 [convert_mmd_to_goh.py](tools/PyScripts/convert_mmd_to_goh.py)。

---

## 一、核心设计原则

1. **不强行拆分 `Helper` 与非真实存在的物理骨**：
   - `Helper`（`Shoulder_Helper`、`Elbow_Helper`、`Thigh_Helper`、`Knee_Helper`）专用于关节外侧过渡。在无对应外侧源骨时，**不按比例从主肢体拆权重给 `Helper`**（避免将内侧皮肤与整段肢体滞后化），所有 `Helper` 保持 `0` 权重结构占位。
   - `Butt_P` 与 `Breast_P` 仅在源骨架确实存在对应臀部/胸部骨骼时接收权重；无对应骨时保持 `0` 权重。
2. **仅在存在可拆解滚转的骨骼时使用 `PreRot` / `Rot`**：
   - 当源骨架存在 `ArmTwist*`（含 `ArmTwist`、`ArmTwist1/2/3`）时，利用 `Shoulder_PreRot`（0% Roll）与 `Shoulder`（100% Roll）共享关节原点的混叠特性精确还原 `0% / 25% / 50% / 75% / 100%` 上臂渐进滚转；否则全量归 `Shoulder`。
   - 当源骨架存在 `HandTwist*` 时，同理在 `Elbow`（0% Roll）与 `Wrist_Rot`（100% Roll）间还原前臂渐进滚转；否则全量归 `Elbow`。
   - MMD 大腿无滚转拆解骨（`Leg2` 为膝近端微量随动骨，非 Twist 骨），故全量归 `Thigh`，`Thigh_PreRot` 保持 `0` 权重。
3. **兼容 D 骨模式与常规直接蒙皮模式**：
   - 自动检测是否存在 `LegD_{L/R}`：存在时保留并映射 `LegD/KneeD/AnkleD/LegTipEX`（清理 `Leg/Knee/Ankle/ToeTip`）；不存在时直接映射 `Leg/Knee/Ankle/ToeTip`。
4. **表外骨骼白名单自动清理**：
   - 任何不在映射表中的骨骼（服装/头发物理、`mmd_tools` `_dummy_*`/`_shadow_*`、IK 骨、抵消骨、`Tongue*`、`EyeTip_*`、`DownTeeth`/`UpTeeth` 等）均自底向上将权重传递至最近保留祖先骨并移除。
   - 网格上的非骨骼功能顶点组（如 `mmd_edge_scale`、`mmd_vertex_order`）保持原样不删、不混入骨骼权重计算。

---

## 二、完整映射表（标准英文骨名 → 70 根目标骨）

### 1. 躯干、头颈与胸部

| MMD 源骨骼 | 存在性 | 目标骨骼与比例 | 说明 |
| :--- | :--- | :--- | :--- |
| `LowerBody` | 必选 | `Pelvis: 1.00` | 骨盆核心 |
| `UpperBody` | 必选 | `M_Spine_1: 1.00` | 下腰段 |
| `UpperBody1` / `UpperBody3` | 可选 | `M_Spine_1: 0.50`<br>`M_Spine_2: 0.50` | **选项 A（已确认）**：3 节脊椎中段平分（兼容 `UpperBody1` 与 `UpperBody3`）；2 节脊椎模型跳过 |
| `UpperBody2` | 必选 | `M_Spine_2: 1.00` | 上胸段 |
| `Neck` | 必选 | `M_Neck: 1.00` | 颈部 |
| `Head` | 必选 | `M_Head: 1.00` | 头部（白名单外 `Tongue*` / `EyeTip_*` 等自动合并至此） |
| `Breast_{L/R}`、`Breast1_{L/R}`、`Breast2_{L/R}`、`BreastUpper2_{L/R}` | 可选 | `{L/R}_Breast_P: 1.00` | 多对一直接合并；无胸骨模型跳过（`Breast_P` 保持 `0` 权重） |

### 2. 上肢、手腕与手指（`L` / `R` 对称）

| MMD 源骨骼 | 存在性 | 目标骨骼与比例 | 说明 |
| :--- | :--- | :--- | :--- |
| `Shoulder_{L/R}` | 必选 | `{L/R}_Clavicle: 1.00` | 一对一（MMD `Shoulder` 对应锁骨） |
| `Arm_{L/R}` | 必选 | 存在 `ArmTwist*` 时：`{L/R}_Shoulder_PreRot: 1.00`<br>无 `ArmTwist*` 时：`{L/R}_Shoulder: 1.00` | 有滚转拆解骨时由 `PreRot` 承担 0% Roll |
| `ArmTwist1_{L/R}` | 可选 | `{L/R}_Shoulder_PreRot: 0.75`<br>`{L/R}_Shoulder: 0.25` | **一对多**：25% 上臂渐进滚转 |
| `ArmTwist2_{L/R}` | 可选 | `{L/R}_Shoulder_PreRot: 0.50`<br>`{L/R}_Shoulder: 0.50` | **一对多**：50% 上臂渐进滚转 |
| `ArmTwist3_{L/R}` | 可选 | `{L/R}_Shoulder_PreRot: 0.25`<br>`{L/R}_Shoulder: 0.75` | **一对多**：75% 上臂渐进滚转 |
| `ArmTwist_{L/R}` | 可选 | `{L/R}_Shoulder: 1.00` | 100% 上臂滚转 |
| `Elbow_{L/R}` | 必选 | `{L/R}_Elbow: 1.00` | 肘关节（0% 前臂滚转） |
| `HandTwist1_{L/R}` | 可选 | `{L/R}_Elbow: 0.75`<br>`{L/R}_Wrist_Rot: 0.25` | **一对多**：25% 前臂渐进滚转 |
| `HandTwist2_{L/R}` | 可选 | `{L/R}_Elbow: 0.50`<br>`{L/R}_Wrist_Rot: 0.50` | **一对多**：50% 前臂渐进滚转 |
| `HandTwist3_{L/R}` | 可选 | `{L/R}_Elbow: 0.25`<br>`{L/R}_Wrist_Rot: 0.75` | **一对多**：75% 前臂渐进滚转 |
| `HandTwist_{L/R}` | 可选 | `{L/R}_Wrist_Rot: 1.00` | 100% 前臂滚转 |
| `Wrist_{L/R}` | 必选 | `{L/R}_Wrist: 1.00` | 一对一 |
| `Thumb0_{L/R}` / `Thumb1_{L/R}` / `Thumb2_{L/R}` | 必选 | `{L/R}_Finger_1a/1b/1c: 1.00` | 拇指三节 |
| `IndexFinger1..3_{L/R}` | 必选 | `{L/R}_Finger_2a/2b/2c: 1.00` | 食指三节 |
| `MiddleFinger1..3_{L/R}` | 必选 | `{L/R}_Finger_3a/3b/3c: 1.00` | 中指三节 |
| `RingFinger1..3_{L/R}` | 必选 | `{L/R}_Finger_4a/4b/4c: 1.00` | 无名指三节 |
| `LittleFinger1..3_{L/R}` | 必选 | `{L/R}_Finger_5a/5b/5c: 1.00` | 小指三节 |

### 3. 下肢（`L` / `R` 对称，兼容 D 骨与普通模式）

| MMD 源骨骼 | 存在性 | 目标骨骼与比例 | 说明 |
| :--- | :--- | :--- | :--- |
| `LegD_{L/R}` *(或 `Leg_{L/R}`)* | 必选 | `{L/R}_Thigh: 1.00` | 大腿主体（无大腿 Twist 拆解骨，不拆至 `PreRot`） |
| `Leg2_{L/R}` | 可选 | `{L/R}_Thigh: 1.00` | 多对一合并入大腿 |
| `KneeD_{L/R}` *(或 `Knee_{L/R}`)* | 必选 | `{L/R}_Knee: 1.00` | 一对一（小腿） |
| `AnkleD_{L/R}` *(或 `Ankle_{L/R}`)* | 必选 | `{L/R}_Foot: 1.00` | 一对一（足部） |
| `LegTipEX_{L/R}` *(或 `ToeTip_{L/R}`)* | 可选 | `{L/R}_Toe: 1.00` | 一对一（脚趾） |

---

## 三、目标骨架零权重保留项（当前测试模型）

在当前无独立外侧/臀部源骨的 MMD 模型中，以下目标骨骼仅保留结构与轴向占位（`0` 权重）：
- `Root`
- `L/R_Shoulder_Helper`、`L/R_Elbow_Helper`、`L/R_Thigh_Helper`、`L/R_Knee_Helper`
- `L/R_Thigh_PreRot`
- `L/R_Butt_P`
