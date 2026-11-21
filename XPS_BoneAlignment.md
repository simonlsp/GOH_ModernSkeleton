# `align_xps_to_goh.py` XPS 骨骼对齐流程总结

本文档全面梳理 [align_xps_to_goh.py](tools/PyScripts/align_xps_to_goh.py)（Blender 5.2 Python 脚本）的整体定位、核心工具函数、四阶段对齐流水线及关键可调设计点，格式与 [BoneAlignment.md](BoneAlignment.md) 保持一致，便于审阅与后续修改。

---

## 一、脚本定位与前置假设

- **核心目的**：在保持骨架原始层级不断链的前提下，将已完成 79 骨精简（规则见 [XPS_BoneCast.md](XPS_BoneCast.md)）的 XPS 骨架（默认对象名 `Armature`）通过 `PoseBone` 旋转、平移与局部/全局缩放，逐阶段对齐至参考骨架（当前默认 [assets/GOH_Ref_Skeleton.blend](assets/GOH_Ref_Skeleton.blend) 中的 `GOH_Ref_Skeleton`），作为后续独立网格烘焙与 70 骨转换的前置步骤。
- **职责边界**：本脚本**仅操作 `Armature` 对象变换与 `PoseBone` 变换**（外加少量局部属性 `use_connect = False` 与 `inherit_scale = "NONE"`），不删除骨骼、不合并权重、不应用网格修改器。
- **动态指向原则**：所有 Swing 对齐旋转、分段长度计算均实时取骨骼及其功能下游关节的 `head` 世界坐标差（仅 `leg * toes`、`arm * finger *c` 等末梢骨使用 `head -> tail`），不依赖资产内自带的 `bone.tail` 朝向。
- **骨骼基准与依赖假设**：
  - 源骨架默认包含核心骨：`root ground`（根骨骼）、`root hips`、`spine lower`、`spine upper`、`head neck lower`、`leg {side} thigh/knee/ankle/toes`（可选 `thigh ctr` / `thigh ctr 2`）、`arm {side} shoulder 1/2`（可选 `shoulder 2 ctr` / `shoulder 2 ctr 2`）、`arm {side} elbow`（可选 `elbow ctr 2`）、`arm {side} wrist`（可选 `wrist ctr`）、`arm {side} finger {1..5}{a..c}`。
  - **注意**：当前流程**全程未使用 `"pelvis"` 骨骼的坐标或直接变换**；Stage 1b 已改为旋转根骨骼 `"root ground"`，骨盆相关操作目前仅剩 **Stage 3a 对 `"root hips"` 的平移锚定**（使 `"pelvis"` 与 `"spine lower"` 连同双腿整体随动）。

---

## 二、核心几何与变换工具函数（L24–200）

1. **参考骨架加载与 Pose 重置**（`ensure_goh_reference` L24–48、`reset_xps_pose` L51–85）
   - 若场景中不存在 `ref_name`（默认 `GOH_Ref_Skeleton`），则从 `ref_blend_path` 追加并放入隐藏集合 `GOH_Reference`。
   - 将 `arm_obj` 位置/旋转/缩放归零复位；对需要分摊位移的骨骼（`spine upper`、`arm left shoulder 2`、`arm right shoulder 2`）在 Edit Mode 置 `use_connect = False`；将全部骨骼恢复 `inherit_scale = "FULL"`、旋转模式 `QUATERNION`、局部变换归单位。
2. **世界空间 PoseBone 旋转与平移**（`world_head`、`world_tail`、`rotate_pbone_world`、`translate_pbone_world` L88–112）
   - 基于 `arm_obj.matrix_world @ pb.matrix` 分解 `(loc, rot, scale)`，围绕骨骼当前 `head` 施加世界空间四元数旋转或平移，再反乘 `arm_obj.matrix_world.inverted()` 回写 `pb.matrix`。
3. **带过渡骨反向补偿的绕轴滚转**（`signed_angle_around_axis`、`apply_compensated_roll` L115–145）
   - 先求两向量在垂直于 `axis` 平面上的投影有符号夹角；
   - 对 `main_bone` 施加 `+1.0 * angle` 滚转，同时对 `ctr1_bone` 施加 `-1.0 * angle`、对 `ctr2_bone` 施加 `-0.5 * angle`（用于保持皮肤 Twist 渐变不断裂）。
4. **足底加权最低点计算**（`compute_foot_sole_z` L148–179）
   - 在当前 Evaluated Depsgraph 下遍历关联网格顶点，仅统计对 `leg left/right ankle` 或 `leg left/right toes` 权重 `>= 0.01` 的顶点世界 `Z` 最小值，屏蔽低垂衣摆或长发的干扰。
5. **缩放隔离与主轴识别**（`set_bone_inherit_scale`、`scale_pbone_local`、`find_closest_local_axis_index` L182–199）
   - 设置 `bone.inherit_scale = "NONE"` 仅隔离子骨对父骨缩放的继承，**仍会继承 `Armature` 对象的全局缩放**；
   - 通过对比 PoseBone 世界空间旋转矩阵的三列找出与目标向量最共线的局部轴索引（`0=X / 1=Y / 2=Z`），用于施加纵向缩放。

---

## 三、主流程四阶段详解（`align_xps_to_goh`，L202–659）
## 三、主流程四阶段详解（`align_xps_to_goh`，L202–660）

### Stage 1：全局朝向 → 根骨骼前后俯仰 → 下肢直立与滚转预对齐（L213–290）
### Stage 1：全局朝向 → 根骨骼前后俯仰 → 下肢直立与滚转预对齐（L213–291）

> **目的**：在测量脚底高度与缩放之前，先将歪斜/趴卧/分腿/屈膝的原始骨架摆正为统一朝向与直立腿型。

1. **1a. 全局粗朝向对齐（作用对象：`arm_obj`，L214–233）**：
   - 计算 `xps_up = mid(shoulder 2) - mid(ankle)`、`goh_up = mid(L/R_Shoulder) - mid(L/R_Foot)`，先旋转 `arm_obj` 对齐上下轴；
   - 计算 `xps_lr = L_shoulder_2 - R_shoulder_2`、`goh_lr = L_Shoulder - R_Shoulder`，绕 `goh_up` 求偏航角误差 `yaw_err` 并旋转 `arm_obj` 对齐左右朝向。
2. **1b. 躯干矢状面俯仰对齐（作用对象：根骨骼 `root ground`，L235–253）**：
2. **1b. 躯干矢状面俯仰对齐（作用对象：根骨骼 `root ground`，L235–254）**：
   - 计算大腿根部中点（`leg left/right thigh` 中点）指向肩膀中点（`arm left/right shoulder 2` 中点）的向量 `u_torso_xps`，以及参考骨架 `GOH` 对应向量 `u_torso_goh`；
   - **仅绕人物左右轴 `goh_lr`（即前后俯仰单一轴向）**计算有符号夹角 `pitch_ang`；
   - 旋转根骨骼 **`"root ground"`**（若不存在则回退至首根无父级骨骼）对齐该俯仰角，不再对 `"root hips"` 施加骨盆偏航或骨盆倾角旋转。
3. **1c. 大腿/小腿旋转预对齐（L255–290）**：
3. **1c. 大腿/小腿旋转预对齐（L256–291）**：
   - 对左右侧依次执行：
     - **大腿指向（Swing）**：旋转 `leg {side} thigh`，使 `thigh -> knee` 对齐 `GOH_Thigh -> GOH_Knee`；
     - **大腿滚转（Roll + 补偿）**：取当前足部水平方向 `ankle -> toes` 与 `GOH_Foot -> GOH_Toe` 绕 `u_th_dst` 的夹角 `roll_ang`，通过 `apply_compensated_roll` 对 `thigh` 施加 `+1.0`、对 `thigh ctr` 施加 `-1.0`、对 `thigh ctr 2` 施加 `-0.5`；
     - **小腿指向（Swing）**：旋转 `leg {side} knee`（不加 Roll），使 `knee -> ankle` 对齐 `GOH_Knee -> GOH_Foot`。

---

### Stage 2：足底置地与全局等比缩放（L289–321）
### Stage 2：足底置地与全局等比缩放（L294–326）

1. **初次置地（L290–295）**：计算 `sole_z_before`（`foot_bones` 权重 `>= 0.01` 的最低顶点 `Z`），令 `arm_obj.location.z -= sole_z_before`，使脚底贴合 `Z = 0.0`。
2. **肩高基准全局等比缩放（L297–311）**：
1. **初次置地（L295–300）**：计算 `sole_z_before`（`foot_bones` 权重 `>= 0.01` 的最低顶点 `Z`），令 `arm_obj.location.z -= sole_z_before`，使脚底贴合 `Z = 0.0`。
2. **肩高基准全局等比缩放（L302–316）**：
   - 计算缩放比 `s_height = goh_sh_mid_z / xps_sh_mid_z`（`L/R_Shoulder` 中点高度比）；
   - 将 `arm_obj.scale` 设为 `(s_height, s_height, s_height)`（同时记录缩放前肩宽比 `s_width` 到 `metrics` 仅作日志）。
3. **二次置地（L312–314）**：缩放后重新计算 `sole_z_after`，再次调整 `arm_obj.location.z -= sole_z_after`。
3. **二次置地（L317–319）**：缩放后重新计算 `sole_z_after`，再次调整 `arm_obj.location.z -= sole_z_after`。

---

### Stage 3：髋部锚定 → 脊椎 `6:1:1` 分摊 → 锁骨/肩膀分摊（L324–385）
### Stage 3：髋部锚定 → 脊椎 `6:1:1` 分摊 → 锁骨/肩膀分摊（L329–390）

1. **3a. 髋部中点锚定（作用对象：`root hips`，L325–328）**：
1. **3a. 髋部中点锚定（作用对象：`root hips`，L330–333）**：
   - 平移 `root hips` 偏移量 `goh_hip_mid - xps_hip_mid`，使左右 `thigh` 中点严格重合于 `GOH` 双髋中点。
2. **3b. 脊椎链 `6:1:1` 加权分摊（作用对象：`["spine lower", "spine upper"]`，L330–358）**：
2. **3b. 脊椎链 `6:1:1` 加权分摊（作用对象：`["spine lower", "spine upper"]`，L335–363）**：
   - 定义上身加权锚点：`anchor = (6 * head_neck_lower + 1 * shoulder_2_L + 1 * shoulder_2_R) / 8`（目标对应 `6 * M_Neck + 1 * L_Shoulder + 1 * R_Shoulder`）；
   - **Pass 1（分摊指向 Swing）**：依次对 `spine lower`（取 `1/2`）和 `spine upper`（取剩余全部 `1/1`）向目标锚点施加部分 Swing 旋转；
   - **Pass 2（分摊平移残差）**：依次对 `spine lower`（取 `1/2`）和 `spine upper`（取剩余 `1/1`）施加世界空间平移残差 `delta / rem`（消除躯干长度差）。
3. **3c. 锁骨与肩膀分摊对齐（L360–385）**：
3. **3c. 锁骨与肩膀分摊对齐（L365–390）**：
   - 对左右侧依次执行：
     - 旋转 `arm {side} shoulder 1`（锁骨），使 `shoulder 1 -> shoulder 2` 对齐 `shoulder 1 -> GOH_Shoulder`；
     - 计算 `err = GOH_Shoulder - shoulder 2.head`，先将 `err * 0.5` 平移施加给 `shoulder 1`（锁骨），再将剩余残差 `rem_err` 施加给 `shoulder 2`（上臂起点），使 `shoulder 2.head` 精确落于 `GOH_Shoulder.head`（误差 `0.0 m`）。
   - *(注：颈部 `head neck lower` 与头部 `head neck upper` 在本阶段后不再做额外旋转或缩放。)*

---

### Stage 4a：下肢纵向缩放、整腿重瞄与脚/脚趾朝向（L389–450）
### Stage 4a：下肢纵向缩放、整腿重瞄与脚/脚趾朝向（L394–455）

对左右侧依次执行：
1. **缩放隔离（L401–402）**：置 `leg {side} knee` 和 `leg {side} ankle` 的 `inherit_scale = "NONE"`。
2. **大腿与小腿纵向缩放 + 正交体积补偿（L405–423）**：
1. **缩放隔离（L406–407）**：置 `leg {side} knee` 和 `leg {side} ankle` 的 `inherit_scale = "NONE"`。
2. **大腿与小腿纵向缩放 + 正交体积补偿（L410–428）**：
   - **大腿 (`thigh`)**：纵轴缩放 `r_th = l_th_dst / l_th_src`，其余两正交轴按 `r_th ** (1/3)` 补偿；
   - **小腿 (`knee`)**：纵轴缩放 `r_kn = l_kn_dst / l_kn_src`，其余两正交轴按 `r_kn ** 0.25` 补偿；
   - **脚踝 (`ankle`)**：显式置本地缩放为 `(1.0, 1.0, 1.0)`（仅受全局 `arm_obj.scale` 影响）。
3. **整腿重瞄（L426–428）**：旋转 `thigh`，使整条腿弦向量 `thigh.head -> ankle.head` 对齐 `thigh.head -> GOH_Foot.head`，确保 `ankle` 精确落于 `GOH_Foot`（注：若此前未调整脚踝高度，此处不会再重移 `root`，因此鞋底最终高度随模型本身踝高产生微小浮动）。
4. **脚掌与脚趾对齐（L431–445）**：
3. **整腿重瞄（L431–433）**：旋转 `thigh`，使整条腿弦向量 `thigh.head -> ankle.head` 对齐 `thigh.head -> GOH_Foot.head`，确保 `ankle` 精确落于 `GOH_Foot`（注：若此前未调整脚踝高度，此处不会再重移 `root`，因此鞋底最终高度随模型本身踝高产生微小浮动）。
4. **脚掌与脚趾对齐（L436–450）**：
   - 旋转 `ankle`，使 `ankle -> toes` 对齐 `GOH_Foot -> GOH_Toe`；
   - 仅在水平 `XY` 平面内对 `toes` 施加 `Z` 轴偏航旋转，对齐 `GOH_Toe` 水平前向，避免把鞋头向上翘起。

---

### Stage 4b：上肢与五步手部 / 手指 / 拇指对齐（L452–653）
### Stage 4b：上肢与五步手部 / 手指 / 拇指对齐（L457–658）

对左右侧依次执行：
1. **Step 1a：按手宽算全局手部缩放 `s_hand` 并逐级预分配（L467–490）**：
1. **Step 1a：按手宽算全局手部缩放 `s_hand` 并逐级预分配（L472–495）**：
   - 计算手宽比 `s_hand = |2a - 5a|_GOH / |2a - 5a|_XPS`，取 `s_step = s_hand ** (1/3)`；
   - 置 `elbow` 与 `wrist` 的 `inherit_scale = "NONE"`；
   - 预置基础缩放：`shoulder 2 = s_step`、`elbow = s_step^2`、`wrist = s_hand`（若原骨段共线且各指后续跟随，手部整体先按手宽等比匹配）。
2. **Step 1b：上臂指向 + 肘弯折面 Roll + 纵向缩放（L492–513）**：
2. **Step 1b：上臂指向 + 肘弯折面 Roll + 纵向缩放（L497–518）**：
   - 旋转 `shoulder 2` 对齐 `GOH_Shoulder -> GOH_Elbow`；
   - 计算当前上下臂叉积法向 `n_src = u_up_dst × u_lo_cur` 与目标 `n_dst = u_up_dst × u_lo_dst` 的绕上臂轴夹角 `bend_roll`，通过 `apply_compensated_roll` 施加到 `shoulder 2 / ctr / ctr 2`；
   - 沿上臂主轴叠加纵向倍率 `r_up`（`sc_up[ax_up] = s_step * r_up`）。
3. **Step 1c：小臂指向 + 纵向缩放（L515–525）**：
3. **Step 1c：小臂指向 + 纵向缩放（L520–530）**：
   - 旋转 `elbow` 对齐 `GOH_Elbow -> GOH_Wrist`；
   - 沿小臂主轴叠加纵向倍率 `r_lo`（`sc_lo[ax_lo] = s_elb_cross * r_lo`）。
4. **Step 2：手腕指向 + 显式前臂 Roll + 仅掌长缩放（L527–576）**：
4. **Step 2：手腕指向 + 显式前臂 Roll + 仅掌长缩放（L532–581）**：
   - 取 `palm_vec = mean(2a..5a) - wrist` 作为手掌指向向量，先预估旋转并检测手掌法向 Roll 是否超过前臂限位 `max_forearm_roll = 35°`；若超限，则把超出部分 `excess_roll` 回推给上臂 `apply_compensated_roll` 并重对齐 `elbow`；
   - 旋转 `wrist` 对齐手掌指向 `p_wri_dst`；
   - 计算 `2a -> 5a` 宽度连线绕 `p_wri_dst` 的剩余滚转角 `palm_roll`，显式施加：`wrist` `1.0`、`wrist ctr` `1.0`、`elbow ctr 2` `0.5`；
   - 隔离全部 5 根手指根部 `finger 1a..5a`（`inherit_scale = "NONE"`，本地统一置为 `s_wri_uniform = s_hand`）；
   - 计算掌长比 `r_palm`，**仅沿手腕最接近掌向的局部轴**乘以 `r_palm`（保持手掌宽度不变）。
5. **Step 3：四指根直接平移（L578–582）**：
5. **Step 3：四指根直接平移（L583–587）**：
   - 直接将 `finger 2a..5a` 世界空间平移至 `GOH_Finger_2a..5a.head`。
6. **Step 4：2~5 指逐节定向与纵轴缩放（L584–618）**：
6. **Step 4：2~5 指逐节定向与纵轴缩放（L589–623）**：
   - 隔离 `b`、`c` 节（`inherit_scale = "NONE"`，统一置截面缩放 `s_hand`）；
   - 依次对 `a`（`a->b`）、`b`（`b->c`）和末节 `c`（`head->tail`）执行指向旋转 + 仅沿指节主轴纵向缩放。
7. **Step 5：拇指仅做指向旋转对齐（L620–634）**：
7. **Step 5：拇指仅做指向旋转对齐（L625–639）**：
   - 隔离 `1b`、`1c` 保持统一缩放 `s_hand`，仅依次对 `1a`、`1b`、`1c` 施加指向旋转对齐，**不缩放拇指各节长度**。

---

## 四、后续最常修改 / 评估的耦合设计点清单

若您后续需要调整对齐策略（尤其是切换至新的参考骨架如 [GOH_Ref_Skeleton_V2.blend](assets/GOH_Ref_Skeleton_V2.blend) 或修正上下身比例差异），重点可调整以下位置：

1. **默认参考骨架路径**（L19–21）：当前硬编码为 `assets/GOH_Ref_Skeleton.blend`。
2. **Stage 3a 的骨盆驱动骨（全流程唯一残余骨盆操作）**（L329–332）：Stage 1b 已改为旋转根骨骼 `root ground`；目前全流程仅剩 Stage 3a 以 `leg left/right thigh` 中点为基准对 `root hips` 施加平移，使双髋中点对齐 `GOH` 双髋中点（全流程依然未直接读取或操作 `"pelvis"` 骨骼本身）。
3. **Stage 2 全局缩放基准**（L301–307）：当前严格使用 `肩高比 = goh_sh_mid_z / xps_sh_mid_z` 作为全身等比缩放系数，当模型上下身比例与参考骨架差异较大时，会导致下肢或躯干需要更大跨度的非均匀补偿；可改为髋高比、总高比或加权比。
4. **Stage 3b 脊椎锚点权重 `6:1:1` 与平均分摊**（L335–362）：当前用 `6 * neck + 1 * sh_L + 1 * sh_R`，且 `spine lower` / `spine upper` 各分摊 50% 旋转与位移；可根据脊椎两节真实长度比例加权分摊。
5. **Stage 3c 锁骨与上臂分摊比例 `0.5 / 0.5`**（L377–380）：当前默认由锁骨承担 50% 残余偏移、上臂起点 `shoulder 2` 平移承担剩余 50%；若希望完全不平移 `shoulder 2` 或改锁骨比例可直接改此处。
6. **Stage 4a 脚底最终接地处理**（L429–450）：Stage 4a 缩短/拉长小腿与重瞄脚踝时固定 `thigh.head` 不动，因此若源模型踝高与参考骨架不同，最终脚底会离开 Stage 2 设定的 `Z = 0`（此前测试模型为 `final_sole_z = 0.0323 m`）；如需最终贴地，可在 Stage 4 末尾按 `final_sole_z` 平移或改 Stage 4a 踝长策略。
7. **Stage 4a/4b 体积补偿幂次与前臂最大滚转阈值**（L414、L424、L481、L545）：大腿正交补偿 `^(1/3)`、小腿 `^0.25`、手臂截面逐节 `s_hand^(1/3)`、前臂滚转上限 `35°`，均可按需微调。
2. **Stage 3a 的骨盆驱动骨（全流程唯一残余骨盆操作）**（L330–333）：Stage 1b 已改为旋转根骨骼 `root ground`；目前全流程仅剩 Stage 3a 以 `leg left/right thigh` 中点为基准对 `root hips` 施加平移，使双髋中点对齐 `GOH` 双髋中点（全流程依然未直接读取或操作 `"pelvis"` 骨骼本身）。
3. **Stage 2 全局缩放基准**（L302–308）：当前严格使用 `肩高比 = goh_sh_mid_z / xps_sh_mid_z` 作为全身等比缩放系数，当模型上下身比例与参考骨架差异较大时，会导致下肢或躯干需要更大跨度的非均匀补偿；可改为髋高比、总高比或加权比。
4. **Stage 3b 脊椎锚点权重 `6:1:1` 与平均分摊**（L336–363）：当前用 `6 * neck + 1 * sh_L + 1 * sh_R`，且 `spine lower` / `spine upper` 各分摊 50% 旋转与位移；可根据脊椎两节真实长度比例加权分摊。
5. **Stage 3c 锁骨与上臂分摊比例 `0.5 / 0.5`**（L378–381）：当前默认由锁骨承担 50% 残余偏移、上臂起点 `shoulder 2` 平移承担剩余 50%；若希望完全不平移 `shoulder 2` 或改锁骨比例可直接改此处。
6. **Stage 4a 脚底最终接地处理**（L430–451）：Stage 4a 缩短/拉长小腿与重瞄脚踝时固定 `thigh.head` 不动，因此若源模型踝高与参考骨架不同，最终脚底会离开 Stage 2 设定的 `Z = 0`（此前测试模型为 `final_sole_z = 0.0323 m`）；如需最终贴地，可在 Stage 4 末尾按 `final_sole_z` 平移或改 Stage 4a 踝长策略。
7. **Stage 4a/4b 体积补偿幂次与前臂最大滚转阈值**（L415、L425、L482、L546）：大腿正交补偿 `^(1/3)`、小腿 `^0.25`、手臂截面逐节 `s_hand^(1/3)`、前臂滚转上限 `35°`，均可按需微调。
