---
name: sbf-field-rules
description: Crazy-Car 推箱子(SBF)关卡的场地规则与目标/任务约定
metadata:
  type: project
---

推箱子小车竞赛(Algorithm_Processor/SBF.c 模块)的场地规则，规划算法必须据此设计：

1. **目的地可通行**：target 格子小车可正常经过，不是障碍。
2. **箱子到达即消失**：箱子被推到目的地后，箱子和目的地**一起消失**，该格变为空地(可通行)。
   因此已完成的箱子不会挡路——挡路的只有「尚未推走的其他箱子」和原始障碍物。
   多箱子编排(`SBF_PlanAll`/`SBF_SolveStep`)不把已完成箱子当障碍。
3. **数量随机**：箱子和目的地数量随机，需支持多箱子。
4. **推完返回发车区**：所有箱子推到目的地后，小车需返回发车区(=小车初始位置)。
   由 `SBF_PlanAll` 记录 homePos/finalCar，`SBF_GetReturnPath` 算返程。

两种关卡：`SBF_LEVEL_DIRECT`(直接推到目的地) / `SBF_LEVEL_MARKED`(先车头朝向箱子、
识别箱子种类与目的地、再把箱子推到同标记目的地)。识别功能暂不实现，只用标记机制
(`SBF_MarkBox`)占位，后续接入视觉识别 `identify_box_kind()`。详见 [[sbf-algorithm-design]]。
