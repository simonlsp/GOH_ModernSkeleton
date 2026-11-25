# 项目文档
## 项目任务
在Blender中设计一个IK算法，从每帧的输入信息重建整个骨骼的动画。
## IK输入说明
* **【硬性约束】严禁对输入动画进行任何缩放**：所有的 IK 计算（包括 `.anm` 读取适配与所有 `ik_mode` 求解器）**均不得根据目标骨架尺寸对输入动画做任何比例缩放**（仅允许固定的物理单位换算，如 GOH 引擎 `1 unit = 0.05 m`）。IK 的目的是严格还原人物与场景/道具的真实交互位置；角色尺度缩放**仅允许在骨骼对齐阶段进行**（统一不同来源的模型到同一参考骨骼）。
* 每帧均有输入，可提供的输入包括：
* 根节点Pelvis：位置、旋转（基本对齐输入，配合全身 IK 允许极小幅度微调，阈值见 [IK_Params.md](IK_Params.md)）
* 手：位置、旋转（要求尽量接近输入，位置优先）
* 手指：“弯曲程度”（0-1，0：伸直，1：握拳），拇指和四指分两个数值输入
* 脚：位置、旋转（要求尽量接近输入，位置优先）
* 脚趾：单个角度数值（相对脚掌无折弯状态的差值，只允许上下折弯，具体角度限位见 [IK_Params.md](IK_Params.md)）
* 脊椎链：最后一节脊椎（M_Spine_2）的总旋转量（配合锁骨联动 / FBIK 推理时允许极小幅度微调，阈值见 [IK_Params.md](IK_Params.md)）
* 头：旋转（不需要位置对齐）
## 项目骨骼说明
### 骨骼前缀
* L：左
* R：右
* M：中
### 骨骼后缀
* Helper: 权重绑定在蒙皮对应"关节外侧的部分"，旋转为对应同名骨骼的50%（但Shoulder_Helper和Thigh_Helper分别对应的是Shoulder_PreRot和Thigh_PreRot，而非Shoulder和Thigh）
* PreRot：负责“滚转外旋转”的骨骼。
  * 例如：肩膀的旋转拆解为“俯仰、偏航、滚转”之后，将“俯仰、偏航”由Shoulder_PreRot负责，而“滚转”由Shoulder负责。
* Rot：负责“滚转”的骨骼：
  * 注意与PreRot相比，Rot在对应骨骼前，这影响旋转的拆解顺序。
  * 例如：Wrist_Rot在Wrist前，所以手腕的旋转拆解为“滚转、俯仰、偏航”之后，将“滚转”由Wrist_Rot负责，而“俯仰、偏航”由Wrist负责。（具体拆解统一基于四元数 Swing-Twist 实现）
  * 对于PreRot和Rot而言，“原始名称”的骨骼总是在链条末尾，进行了关节所有旋转的骨骼。
* P：由物理模拟负责的骨骼：
  * Butt和Breast不受IK约束，不发生任何滚转；在全身IK解算完成后，每帧由其在世界空间内移动速度导出的加速度来决定其俯仰与偏航。
  * 算法层面使用弹簧球棍模型：模拟在此骨骼前部使用弹簧悬挂一个球（无重力），加入弹簧阻尼与最大偏转角限位后让骨骼指向这个球的位置；同时支持“归零 / 循环”边界模式参数，利用全动画离线计算保证动画开始和结束状态符合预期（归零模式下首尾均处于未旋转状态）。注意这只是算法原理的简述，而非应该在Blender中进行这样的物理模拟。
### 骨骼结构
* Root
  * Pelvis
    * L_Thigh_Helper
      * L_Butt_P
    * L_Thigh_PreRot
      * L_Thigh
        * L_Knee_Helper
        * L_Knee
          * L_Foot
            * L_Toe
    * R_Thigh_Helper
      * R_Butt_P
    * R_Thigh_PreRot
      * R_Thigh
        * R_Knee_Helper
        * R_Knee
          * R_Foot
            * R_Toe
    * M_Spine_1
      * M_Spine_2
        * L_Breast_P
        * R_Breast_P
        * M_Neck
          * M_Head
        * L_Clavicle
          * L_Shoulder_Helper
          * L_Shoulder_PreRot
            * L_Shoulder
              * L_Elbow_Helper
              * L_Elbow
                * L_Wrist_Rot
                  * L_Wrist
                    * L_Finger_1a - L_Finger_1b - L_Finger_1c
                    * L_Finger_2a - L_Finger_2b - L_Finger_2c
                    * L_Finger_3a - L_Finger_3b - L_Finger_3c
                    * L_Finger_4a - L_Finger_4b - L_Finger_4c
                    * L_Finger_5a - L_Finger_5b - L_Finger_5c
        * R_Clavicle
          * R_Shoulder_Helper
          * R_Shoulder_PreRot
            * R_Shoulder
              * R_Elbow_Helper
              * R_Elbow
                * R_Wrist_Rot
                  * R_Wrist
                    * R_Finger_1a - R_Finger_1b - R_Finger_1c
                    * R_Finger_2a - R_Finger_2b - R_Finger_2c
                    * R_Finger_3a - R_Finger_3b - R_Finger_3c
                    * R_Finger_4a - R_Finger_4b - R_Finger_4c
                    * R_Finger_5a - R_Finger_5b - R_Finger_5c