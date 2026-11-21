# `Step2_BoneAlignmentForGAN_FK.py` 骨骼对齐流程总结

本文档总结自 [Step2_BoneAlignmentForGAN_FK.py](file:///d:/Develop/GOH_NEW_SKE/GFA_Model_Weight_Transfer/Step2_BoneAlignmentForGAN_FK.py)（3ds Max Python `pymxs` 脚本），并结合 [README.md](file:///d:/Develop/GOH_NEW_SKE/GFA_Model_Weight_Transfer/README.md) 梳理其整体目标、核心工具函数与分阶段对齐流程。

---

## 一、脚本定位与前置假设

- **核心目的**：在权重传递（`Step3_TransferWeight*`）之前，将已导入 3ds Max 的 MMD 骨架（`GAN_arm` / `GAN_mesh`）通过**整体/局部缩放、平面投影旋转、关键关节平移与断链归一化**，对齐到目标骨架（`GFA_MWT_SKE_*`，来自 `TargetSkeleton.max`）的体型比例与默认姿态（Rest/T/A-Pose 含自然微屈手指与腕角），使两套蒙皮网格在空间上重合。
- **坐标系约定**（L435）：双方均约定朝向 `+X`、头朝 `+Z`、脚底贴地 `Z = 0`；开启 `MMD_ShoeIsBottom = True`（计算身高校准时扣除 `MMD_Mesh.min.z` 鞋底高度偏移）。

---

## 二、核心几何与变换工具函数（L1–430）

1. **双平面投影旋转对齐**（`GetProjectedRotationOfPos`、`ApplyRotationOnPlane`、`AlignBoneRotationOnPlaneBySequence`）
   - 将源骨段 `(Start → End)` 与目标骨段在指定正交平面（`"XY"` / `"YZ"` / `"XZ"`）做 2D 投影，用 `atan2` 求角度差 `TargetAngle - SourceAngle`；
   - 按平面施加对应欧拉旋转：`"XY" → +Z`、`"YZ" → +X`、`"XZ" → -Y`；
   - 按顺序在两个正交平面依次对齐（如 `["YZ", "XZ"]` 或 `["XY", "YZ"]`），完成三维骨向量的定向对齐。
2. **主轴缩放与正交体积补偿**（`ApplyScaleOnLocalAxis`、`AlignBoneLength`）
   - 计算骨段长度比 `LengthRatio = (|TargetVec| / |SourceVec|) * LengthRatioToTarget`；
   - 在局部坐标系沿主轴（`MainLocalAxis`）缩放 `LengthRatio`，其余两轴按 `LengthRatio ** OtherAxisScaleFactor`（默认 `0.5`，大腿用 `1/3`，小腿用 `1/4`）缩放以缓解粗细畸变。
3. **几何平均缩放归一化与断链**（`NormalizeScaleBreakLink`、`NormalizeScaleBreakLinkEvenScale`）
   - 先置 `parent = None` 断开父子层级（防止非均匀缩放继续向子孙骨传递或扭曲），取三轴缩放几何平均值 `(|sx * sy * sz|)^(1/3)` 重置为等比缩放（保留符号）；
   - `NormalizeScaleBreakLinkEvenScale` 对一组骨骼（如 `["Wrist_L", "Wrist_R"]`）联合求几何平均，保证左右手腕缩放一致。
4. **试探旋转自动选轴弯曲手指**（`GetExpectedRotationAxis`、`AutoRotateFinger`）
   - 在骨骼前方放置临时 `Dummy`（沿 `FrontAxis` 偏移 `±30`），对骨骼局部 `X/Y/Z` 三轴分别正负试转 `±45°`，筛选使 `Dummy` 沿目标弯曲方向（`UpAxis`，如 `["-", "Z"]`）位移最大的 `(符号, 局部轴)`，再删除 `Dummy`；
   - 对指骨链前段施加 `RotationAng`，末节施加 `RotationAng * 0.75`。

---

## 三、主流程分步详解（L434–803）

### 步骤 1：粗朝向对齐（L447–476）
1. **上下轴对齐**：比较 `GFA_MWT_SKE_foot3L/R → GFA_MWT_SKE_Hand1L/R` 与 `Ankle_L/R → Arm_L/R` 的主轴方向；若主轴名称或正负不一致，绕世界正交轴旋转 `MMD_Root` `90°` / `180°`。
2. **左右轴对齐**：比较 `Hand1L → Hand1R` 与 `Arm_L → Arm_R` 的主轴方向；若不一致，绕上述对齐后的头顶轴旋转 `MMD_Root` `90°` / `180°`。

### 步骤 2：下肢预对齐（整体缩放前，L478–515）
- 在 `["YZ", "XZ"]` 平面序列上依次对齐：
  - 大腿：`Leg_L/R → Knee_L/R`、`LegD_L/R → KneeD_L/R` 对齐到 `foot1L/R → foot2L/R`；
  - 小腿：`Knee_L/R → Ankle_L/R`、`KneeD_L/R → AnkleD_L/R` 对齐到 `foot2L/R → foot3L/R`。

### 步骤 3：全身整体缩放与主干倾角对齐（L517–553）
1. **整体高度缩放**：按肩高比 `OverallScale = GOH_ShoulderHeight / (MMD_ShoulderHeight - MMD_Mesh.min.z)` 统一缩放 `MMD_Root`。
2. **躯干俯仰（`XZ` 平面）对齐**：比较 `Ankle → (肩 + 颈)` 整体向量方向差 `BodyDirectionDiff`，旋转 `MMD_Root`；随后对 `Leg_L/R`、`LegD_L/R` 反向旋转 `-BodyDirectionDiff`，抵消对下肢预对齐的影响。

### 步骤 4：上身非等比体格匹配与肩部定位（L554–610）
1. **校验结构假设**：断言 `ShoulderP_L.parent.name == "UpperBody2"`。
2. **体格宽高比缩放**：分别计算躯干高度比 `UpperBodyHeightScale`（肩与髋高度差之比）和肩宽比 `UpperBodyWidthScale`（`Hand1L-Hand1R` 与 `ShoulderC_L-ShoulderC_R` 间距之比），对 `MMD_Root` 施加 `(sqrt(Width * Height), Width, Height)` 缩放。
3. **整体平移定位**：平移 `MMD_Root` 使 MMD 髋中点（`Leg_L/R`）与 GOH 髋中点（`foot1L/R`）重合。
4. **肩胸分步平移与吸附**：
   - 将肩部三维整体偏差 `ShoulderOffset` 平分加到 `UpperBody2` 与 `ShoulderP_L/R`；
   - 将左右肩 Y 向偏差各平分加到 `ShoulderP_L/R` 与 `ShoulderC_L/R`；
   - 对 `ShoulderC_L/R`、`Neck`、`Leg_L/R`、`LegD_L/R` 执行 `NormalizeScaleBreakLink`（断链并等比化缩放）；
   - 将 `ShoulderC_L/R.pos` 精确吸附到 `GFA_MWT_SKE_Hand1L/R.pos`。

### 步骤 5：下肢长度对齐与脚部定型（L612–650）
1. **大腿长度缩放**：沿局部 `Y` 轴（`OtherAxisScaleFactor = 1/3`）将 `Leg/LegD → Knee/KneeD` 缩放到与 `foot1 → foot2` 等长。
2. **小腿接地缩放**：按膝盖高度到地面（扣除 `MMD_Mesh.min.z`）的比例沿局部 `Z` 轴缩放 `Knee/KneeD`（其余两轴按 `1/4` 次方补偿）。
3. **整腿重对准脚踝**：用 `Leg/LegD → Ankle/AnkleD` 在 `YZ`、`XZ` 平面重新对齐 `Leg → GFA_MWT_SKE_foot3`。
4. **脚踝归一化**：对 `Ankle_L/R`、`AnkleD_L/R` 执行 `NormalizeScaleBreakLink`。

### 步骤 6：上肢、手腕与手指姿态对齐（L652–803）
1. **大臂（UpperArm）**：沿局部 `Y` 轴将 `Arm → Elbow` 缩放到 `Hand1 → Hand2` 等长，再按 `["XY", "YZ"]` 平面序列对齐方向。
2. **小臂（LowerArm）**：
   - 长度以 `Elbow → MiddleFinger2` 对齐 `Hand2 → Palm4_hide`（避开原模型手腕端局部不对称）；
   - 方向以 `Elbow → Wrist` 按 `["YZ", "XY"]` 序列对齐 `Hand2 → Hand_rot1`。
3. **大臂二次修正与手腕缩放归一化**：
   - 以整体 `Arm → Wrist` 向量按 `["XY", "YZ"]` 再次对齐 `Arm → Hand_rot1`，并在 `YZ` 平面分别做 `±2.0°` 微调（左 `+2°`、右 `-2°`）；
   - 对 `["Wrist_L", "Wrist_R"]` 执行 `NormalizeScaleBreakLinkEvenScale`。
4. **手指对齐与微屈姿态匹配**：
   - **拇指**：用 `AutoRotateFinger` 向 `-Z` 方向弯曲 `20°`（末节 `15°`）；
   - **四指（食/中/无名/小指）**：先将前两段指骨在 `["XY", "YZ"]` 平面拉直对齐到同侧小臂 `Elbow → Wrist`，再通过 `AutoRotateFinger` 向 `-Z` 分别弯曲 `25°` × `[1.0, 1.3, 1.4, 1.375]`；
   - **手腕最终旋转微调**：对 `Wrist_L/R` 依次施加 `XY`（`-35° / +35°`）、`YZ`（`+5° / -5°`）、`XZ`（`-15° / -15°`）旋转，使其与目标骨架手掌静息姿态一致。

---

## 四、附：与本项目的工程差异说明（供参考）

- **目标不同**：该脚本用于**静态权重传递前的网格/骨架形态对齐**（允许非均匀缩放骨段并在关键节点用 `NormalizeScaleBreakLink` 打断父子链接）；而本项目目前在 Blender 中处理的是**保持完整骨架层级用于离线 PBIK 与动画重建**。
- **可借鉴点**：其中的“**两步正交平面投影对齐**”与“**基于试探旋转自动判定手指弯曲局部轴（`GetExpectedRotationAxis`）**”的思路，非常适合后续在 [IK_Params.md](file:///d:/Develop/GOH_NEW_SKE/IK_Params.md#L82-L87) 中自动标定不同模型的**手指 `0-1` 弯曲旋转模板**。

