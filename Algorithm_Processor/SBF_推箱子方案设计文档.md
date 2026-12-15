# RT1064 智能车推箱子 (Sokoban) 方案设计文档

> 版本: 1.0 | 日期: 2026-06-07 | 作者: RT1064

---

## 目录

1. [需求概述](#1-需求概述)
2. [系统架构](#2-系统架构)
3. [核心模块设计](#3-核心模块设计)
4. [数据流与执行流程](#4-数据流与执行流程)
5. [API 接口参考](#5-api-接口参考)
6. [关卡设计](#6-关卡设计)
7. [当前状态与待办](#7-当前状态与待办)
8. [关键设计决策](#8-关键设计决策)

---

## 1. 需求概述

### 1.1 项目背景

RT1064 (Cortex-M7 @ 600MHz) 智能车在 16×12 网格地图上执行推箱子 (Sokoban) 任务：

- **关卡一 (直接配对)**: 任意箱子可推到任意目的地，箱子压上目的地即消失
- **关卡二 (标志配对)**: 箱子和目的地各有标志 (label)，同标志才可配对送达

### 1.2 硬件平台

| 项目 | 规格 |
|------|------|
| MCU | NXP RT1064 (Cortex-M7, 600MHz) |
| 内存 | 1MB OCRAM + 32MB SDRAM |
| 底盘 | O 型麦克纳姆轮 × 4 |
| 编码器 | 4 路增量编码器 |
| IMU | IMU660RB 六轴陀螺仪 |
| OS | FreeRTOS |
| 编译器 | IAR EWARM |

### 1.3 核心需求

1. **路径规划**: 计算全部箱子到目的地的最优推动序列 + 返回发车区路径
2. **运动执行**: 将规划结果转换为小车电机控制指令
3. **航向保持**: 行驶中锁定车头方向，不旋转
4. **到位检测**: 精准判断每格移动是否完成
5. **关卡示例**: 提供关卡一/二的完整演示流程

---

## 2. 系统架构

### 2.1 模块分层

```
┌─────────────────────────────────────────────────┐
│  application/App_FreeRTOS.c                      │
│  Sokoban_Task (优先级 3, 一次性任务)              │
│  ├─ CalcPushSequence → ExecutePushSequence       │
│  └─ Demo_Run_Level1 / Level2                     │
├─────────────────────────────────────────────────┤
│  Algorithm_Processor/SBF_Car_Interface.c         │
│  桥接层: 算法规划 → 小车运动                       │
│  ├─ SBF_CalcPushSequence / ExecutePushSequence   │
│  ├─ SBF_GridMove_Start / Update / Wait           │
│  └─ SBF_WalkTo (BFS 逐格行走)                    │
├──────────────────┬──────────────────────────────┤
│  Algorithm_Processor/SBF.c (纯算法)               │
│  ├─ SBF_SolveAll     关卡一: 贪心多箱规划         │
│  ├─ SBF_SolveLabeled 关卡二: 标志固定配对         │
│  ├─ SBF_SolvePush    Dijkstra 单箱最优解          │
│  ├─ SBF_FindWalkPath BFS 自由行走最短路           │
│  └─ SBF_BuildFacingSequence 识别朝向序列          │
├──────────────────┴──────────────────────────────┤
│  adapt/Motion/Motor.c          adapt/Control/PID.c                │
│  Car_Forward/Backward   Cascade_PID_Calculate    │
│  Car_Left/Right         Fuzzy_PID_Is_Locked      │
├─────────────────────────────────────────────────┤
│  adapt/Control/IMU660RB.c                                 │
│  Heading_Lock / Update / Unlock                  │
│  Heading_Rotate (原地旋转)                        │
└─────────────────────────────────────────────────┘
```

### 2.2 FreeRTOS 任务架构

| 任务 | 优先级 | 栈 (words) | 周期 | 职责 |
|------|--------|-----------|------|------|
| Start_Task | 1 | 128 | 一次性 | 创建其余任务后自删除 |
| Motor_Task | 2 | 256 | 10ms | 双模式: SBF 控制 / 正常级联 PID |
| Sokoban_Task | 3 | 1024 | 一次性 | 推箱子规划 + 执行 |
| Speed_Task | 3 | 256 | 100ms | 传感器打印 |
| Wifi_Task | 4 | 1028 | 100ms | WiFi 通信 |

### 2.3 Motor_Task 双模式设计

```
Motor_Task (10ms 周期)
  │
  ├─ if (SBF_MOVE_RUNNING):
  │    SBF_GridMove_Update()
  │    ├─ Heading_Update()            ← IMU 航向积分 + PID
  │    ├─ Cascade_PID_Calculate(0xFF) ← 串级 PID
  │    ├─ Drive_All_Motor()           ← PWM 输出
  │    └─ 四轮 Fuzzy_PID_Is_Locked? → IDLE
  │
  └─ else (正常模式):
       Heading_Update()
       Cascade_PID_Calculate(0xFF)
       Cascade_PID_Drive_All_Motor()
```

---

## 3. 核心模块设计

### 3.1 SBF 路径规划算法 (`Algorithm_Processor/SBF.c`)

#### 3.1.1 状态空间

单箱求解的 Dijkstra 状态空间：

```
状态 = (箱子位置, 小车所在侧)
     = 16 × 12 × 4  = 768 个状态
```

小车只能在箱子的 4 个相邻格之一（推动反方向），推箱子需要小车站在推动反方向邻格。

#### 3.1.2 单箱求解 `SBF_SolvePush()`

```
输入: 网格, carStart, box
算法: Dijkstra on (box_pos, car_side) state space
每步"推动"代价 = BFS 绕行到推动站位步数 + 1 (推一格)
目标: 箱子到达"任一剩余目的地"
输出: push序列, 代价(小车总行驶格数), 实际送达目的地
```

#### 3.1.3 多箱贪心规划 `SBF_SolveAll()`

```
① 扫描网格: 收集所有箱子 + 目的地坐标

② 贪心循环 (while 未全部送达):
   for 每个未送达箱子:
     构建工作图 (其他箱子→障碍, 剩余目的地→目标)
     SBF_SolvePush() → 得到 cost
   选 cost 最小的 (箱子, 目的地) 对
   ├─ 追加 push[] 到总规划
   ├─ 记录 deliverOrder[]
   ├─ 更新 carPos = 送达后小车位置
   └─ 标记箱子+目的地已消费

③ 全部送达后:
   BFS 纯墙体地图 → returnPath[] → 发车区

④ 输出完整 SokobanPlan (一次性, ~5.5KB)
```

**关键特性**: 规划是一次性的——`SBF_SolveAll()` 返回后，全部推动步骤 + 返回路径已完整生成。执行层只做"回放"，不再规划。

#### 3.1.4 关卡二 `SBF_SolveLabeled()`

与 `SBF_SolveAll()` 的区别：
- 配对固定: label=k 的箱子 → label=k 的目的地
- 其他目的地可通行（箱子路过不消失）
- 需要先通过 `SBF_RecognizeScene()` 获取带标志的箱子/目的地

#### 3.1.5 识别朝向序列 `SBF_BuildFacingSequence()`

关卡二识别阶段：小车停在 carStart 原地，按由近到远顺序依次将车头朝向每个箱子和目的地各一次。每项给出：
- 目标格坐标
- 粗略 4 向 (DIR_UP/DOWN/LEFT/RIGHT)
- 精确航向角 (0°~360°, 顺时针)

### 3.2 桥接层 (`Algorithm_Processor/SBF_Car_Interface.c`)

#### 3.2.1 网格单格移动

```
SBF_GridMove_Start(dir):
  ① Clear_Motor_Position(0xFF)          ← 清零 4 路编码器 + PID
  ② SBF_DirToCarMove(dir) → CarMove     ← 方向映射
  ③ Car_*(GRID_CELL_SIZE)               ← 位置指令 (2346 脉冲)
  ④ s_moveState = RUNNING

SBF_GridMove_Update():                   ← Motor_Task 每 10ms 调用
  ① Heading_Update()
  ② Cascade_PID_Calculate(0xFF)
  ③ Cascade_PID_Drive_All_Motor()
  ④ 四轮 Fuzzy_PID_Is_Locked? → IDLE    ← ±40 脉冲 × 5 周期确认

SBF_GridMove_Wait():                     ← Sokoban_Task 阻塞等待
  while (IDLE != RUNNING) vTaskDelay(10ms)
```

#### 3.2.2 方向映射表

```
s_dirToCarMove[4] = {
    CAR_MOVE_FORWARD,    ← DIR_UP    (网格上方 = 车头前进)
    CAR_MOVE_BACKWARD,   ← DIR_DOWN
    CAR_MOVE_LEFT,       ← DIR_LEFT
    CAR_MOVE_RIGHT       ← DIR_RIGHT
}
```

#### 3.2.3 推动序列执行 `SBF_ExecutePushSequence()`

```
① 复制输入网格 → s_runtimeGrid (运行时副本)

② SBF_SolveAll(grid, carStart, launchZone=carStart, &s_plan)
   ↑ 规划全部推动 + 返回路径 (一次性)

③ Heading_Lock()  锁定航向

④ for k = 0..pushCount-1:
   ├─ WalkTo(push[k].carStand)    ← BFS 走到推动站位
   ├─ Push(push[k].pushDir)       ← 推 1 格
   └─ 更新 s_runtimeGrid          ← 箱子移动/消失

⑤ 沿 s_plan.returnPath[] 返回发车区

⑥ Heading_Unlock()
```

#### 3.2.4 规划缓存机制

```
s_planCached 标志:
  CalcPushSequence() 调用 SBF_SolveAll → 填充 s_plan, 置 s_planCached=1
  ExecutePushSequence() 检测 s_planCached → 跳过重复规划, 直接执行

SBF_InvalidatePlanCache() → s_planCached=0  手动失效
```

### 3.3 IMU 航向控制 (`adapt/Control/IMU660RB.c`)

#### 3.3.1 航向锁定（直线保持）

```
Heading_Lock():   记录当前航向为参考 → 航向 PID 使能
Heading_Update(): 陀螺 Z 积分 → 航向误差 → 航向 PID → yaw_offset
                  yaw_offset 叠加到速度环目标: 左轮-, 右轮+
Heading_Unlock(): 停止修正
```

#### 3.3.2 原地旋转 `Heading_Rotate()`

```c
Heading_Rotate(angle_deg):   // 非阻塞
  目标航向 = 当前航向 + angle_deg
  正值 → 俯视顺时针 (右转)
  负值 → 俯视逆时针 (左转)

while (IMU660RB_Is_Rotating())  // 等待完成
  vTaskDelay(pdMS_TO_TICKS(10));
```

> 该函数已实现，可用于关卡二的 `Car_Turn_To_Heading()` 原地转身。

### 3.4 级联 PID 到位检测

```
Fuzzy_PID (外环位置 PID):
  死区: ±40 编码器脉冲
  进区条件: 连续 5 个控制周期 (50ms) 误差在死区内
  出区条件: 误差超过 ±80 脉冲
  锁定后: 内环速度 PID 强制归零, 电机自然停止

到位判定: 四轮 (L1, L2, R1, R2) 全部 Fuzzy_PID_Is_Locked == true
```

---

## 4. 数据流与执行流程

### 4.1 完整时序图

```
Sokoban_Task                          Motor_Task (10ms)
    │                                      │
    ├─ vTaskDelay(3000ms)                   │  系统稳定
    │                                      │
    ├─ SBF_GridInit(grid)                   │
    ├─ SBF_SetBox / SBF_SetTarget          │
    │                                      │
    ├─ SBF_CalcPushSequence(grid, ...)     │
    │   └─ SBF_SolveAll() → s_plan        │
    │      (768状态 Dijkstra × N轮贪心)     │
    │                                      │
    ├─ SBF_ExecutePushSequence(grid, ...)  │
    │   ├─ Heading_Lock() ─────────────────┤
    │   │                                  │
    │   for each PushStep:                 │
    │   ├─ WalkTo(carStand)               │
    │   │   for each grid cell:            │
    │   │   ├─ Start(dir) ────────────────→│ 编码器清零 + PID启动
    │   │   ├─ Wait() ← ─ ─ ─ ─ ─ ─ ─ ─ ┤ 每10ms Update 直到 IDLE
    │   │   │                              │
    │   ├─ Push(pushDir)                   │
    │   │   ├─ Start(dir) ────────────────→│
    │   │   └─ Wait() ← ─ ─ ─ ─ ─ ─ ─ ─ ┤
    │   └─ 更新 s_runtimeGrid              │
    │                                      │
    │   沿 returnPath[] 返回发车区          │
    │   ├─ Heading_Unlock() ──────────────┤
    │                                      │
    └─ printf("SUCCESS") + vTaskDelete    │
```

### 4.2 关键常量

| 常量 | 值 | 含义 |
|------|-----|------|
| GRID_WIDTH_MAX | 16 | 网格列数 (x) |
| GRID_HEIGHT_MAX | 12 | 网格行数 (y) |
| GRID_CELL_SIZE | 2346 | 1 格对应编码器脉冲数 |
| SBF_MAX_BOXES | 24 | 最大箱子数 |
| SBF_MAX_PUSHES | 300 | 最大推动步数 |
| SBF_MAX_PATH | 220 | 最大路径格数 |
| FUZZY_DEADBAND | ±40 | 到位死区 (脉冲) |
| FUZZY_CONFIRM_CYCLES | 5 | 到位确认周期数 |
| SOKOBAN_TASK_STACK_SIZE | 1024 words | 推箱子任务栈 |
| Motor_Task 周期 | 10ms | 控制周期 |

---

## 5. API 接口参考

### 5.1 SBF 规划算法 API

```c
/* 地图编辑 */
void SBF_GridInit(grid);         // 清为空地
uint8_t SBF_SetObstacle(grid, p); // 设置墙体
uint8_t SBF_SetTarget(grid, p);   // 设置目的地
uint8_t SBF_SetBox(grid, p);      // 放置箱子
uint8_t SBF_ClearCell(grid, p);   // 清为空地

/* 核心求解 */
uint8_t SBF_SolveAll(grid, w, h, carStart, launchZone, plan);      // 关卡一
uint8_t SBF_SolveLabeled(grid, w, h, carStart, launchZone, scene, plan); // 关卡二
uint8_t SBF_SolvePush(grid, w, h, carStart, box, push, cnt, ...);  // 单箱求解
uint8_t SBF_FindWalkPath(grid, w, h, start, target, path, len);    // BFS 行走

/* 方向判断 */
Direction SBF_GetHeading(from, to);   // 相邻格移动方向
CarMove SBF_DirToCarMove(dir);        // 网格方向→机体平移命令
const char* SBF_HeadingName(dir);     // 方向中文名

/* 关卡二识别 */
uint8_t SBF_RecognizeScene(out);       // 识别场景 (用户实现)
uint8_t SBF_BuildFacingSequence(...);  // 生成朝向序列
float SBF_FacingAngleDeg(car, item);   // 计算朝向角
```

### 5.2 桥接层运动 API

```c
/* 网格移动 (Motor_Task 调用) */
SBF_MoveState_t SBF_GridMove_Get_State(void);  // 获取移动状态
uint8_t         SBF_GridMove_Is_Done(void);    // 是否移动完成
void            SBF_GridMove_Update(void);     // 周期更新 (Motor_Task)
void            SBF_GridMove_Wait(void);       // 阻塞等待完成

/* 推动序列 (Sokoban_Task 调用) */
uint8_t SBF_CalcPushSequence(grid, w, h, carStart, boxStart, target,
                              sequence, seqLen);           // 仅规划
uint8_t SBF_ExecutePushSequence(grid, carStart, boxStart, target); // 规划+执行
void    SBF_InvalidatePlanCache(void);                     // 清除规划缓存

/* 关卡示例 */
void SBF_Demo_Run_Level1(void);   // 关卡一: 任意配对
void SBF_Demo_Run_Level2(void);   // 关卡二: 标志配对
```

### 5.3 IMU 航向 API

```c
void Init_IMU660RB(void);                // IMU 初始化 (main.c 调用一次)
float IMU660RB_Get_Heading(void);         // 获取当前航向角 [0°,360°)
void Heading_Lock(void);                  // 锁定当前航向 (直线保持)
void Heading_Unlock(void);                // 解除航向锁定
void Heading_Update(void);                // 航向更新 + PID (Motor_Task 每 10ms)
void Heading_Rotate(float angle_deg);     // 原地旋转 (非阻塞)
uint8_t IMU660RB_Is_Rotating(void);       // 旋转是否进行中
float IMU660RB_Get_Yaw_Offset(void);      // 获取航向修正速度偏移
```

### 5.4 电机运动 API

```c
void Car_Forward(int32 pulses);    // 前进 pulses 编码器脉冲
void Car_Backward(int32 pulses);   // 后退
void Car_Left(int32 pulses);       // 左平移
void Car_Right(int32 pulses);      // 右平移
void Clear_Motor_Position(uint8_t mask); // 清零编码器 + PID 内部状态
```

---

## 6. 关卡设计

### 6.1 关卡一: 直接配对

**布局** (16×12 网格，同 SBF 使用文档 §7):

```
列: 0  1  2  3  4  5  6  7  8  9 10 11 12 13 14 15
行 ┌─────────────────────────────────────────────────┐
 0 │ .  .  .  .  .  .  .  .  .  .  .  .  .  .  .  . │
 1 │ .  .  .  .  .  .  .  .  .  .  .  .  .  .  .  . │
 2 │ .  .  .  .  .  .  C  .  .  .  .  .  .  .  .  . │  C=小车(6,2)
 3 │ .  .  .  .  .  .  .  .  .  .  B  .  .  .  .  . │  B=箱子3(10,3)
 4 │ .  .  .  .  .  .  B  .  .  .  .  .  .  .  .  . │  B=箱子1(6,4)
 5 │ .  .  .  .  .  #  #  .  .  .  .  .  .  .  .  . │  #=墙体
 6 │ .  .  .  .  .  #  #  .  .  .  .  .  .  .  .  . │  #=墙体
 7 │ .  .  .  .  .  .  .  .  .  T  .  .  .  .  .  . │  T=目的地1(9,7)
 8 │ .  .  B  .  .  .  .  .  .  .  .  .  .  .  .  . │  B=箱子2(2,8)
 9 │ .  .  .  .  .  .  .  .  .  .  .  .  .  .  .  . │
10 │ .  .  .  .  .  .  .  .  .  .  .  .  .  .  .  . │
11 │ .  .  .  .  .  .  .  .  .  .  .  .  .  .  .  . │
   └─────────────────────────────────────────────────┘
目的地2=(3,2), 目的地3=(13,9)
```

**规则**: 任意箱子可推到任意目的地，压上即消失。算法自动分配最优配对。

### 6.2 关卡二: 标志配对

**布局**: 与关卡一相同的墙体，但箱子和目的地各有标志 (label 1/2/3)。

**流程**:
```
① 建墙体地图
② 识别阶段: 小车原地按由近到远依次朝向每个箱子/目的地
   逐项 Car_Turn_To_Heading(angleDeg) + 视觉识别标志
③ SBF_SolveLabeled (固定配对规划)
④ 执行推动 (推动阶段航向锁定)
⑤ 返回发车区
```

**注意**: 识别阶段的原地转向 `Car_Turn_To_Heading()` 需用户实现，核心 API `Heading_Rotate()` 已就绪:

```c
void Car_Turn_To_Heading(float target_deg)
{
    float curr = IMU660RB_Get_Heading();
    float diff = target_deg - curr;
    // 归一化到 [-180, 180]
    while (diff > 180.0f)  diff -= 360.0f;
    while (diff < -180.0f) diff += 360.0f;

    Heading_Rotate(diff);
    while (IMU660RB_Is_Rotating())
        vTaskDelay(pdMS_TO_TICKS(10));
}
```

---

## 7. 当前状态与待办

### 7.1 已完成

| 模块 | 文件 | 状态 |
|------|------|------|
| SBF 路径规划算法 | `Algorithm_Processor/SBF.h/.c` | ✅ 完成 |
| 桥接层头文件 | `Algorithm_Processor/SBF_Car_Interface.h` | ✅ 完成 (~120 行) |
| 桥接层实现 | `Algorithm_Processor/SBF_Car_Interface.c` | ✅ 完成 (~500 行) |
| FreeRTOS 应用层 | `application/App_FreeRTOS.c/.h` | ✅ 完成 |
| main.c FreeRTOS 启动 | `user/src/main.c` | ✅ 修复 |
| IAR 工程配置 | `iar/program/rt1064.ewp` | ✅ 添加 application 组 |
| IMU 航向锁定 | `adapt/Control/IMU660RB.c` | ✅ 完成 |
| IMU 原地旋转 | `adapt/Control/IMU660RB.c:534` | ✅ 完成 |
| 级联 PID | `adapt/Control/PID.c` | ✅ 完成 |

### 7.2 待办

| 项目 | 优先级 | 说明 |
|------|--------|------|
| **IAR 编译验证** | 🔴 高 | 项目应可编译，需实际编译验证 |
| **实车单格测试** | 🔴 高 | `Car_Forward(2346)` 到位精度 ±40 脉冲 |
| **`Car_Turn_To_Heading()`** | 🟡 中 | 关卡二识别阶段原地转身，核心 API 已有 |
| **`SBF_RecognizeScene()` 实车实现** | 🟡 中 | 用强符号覆盖 `__weak` 桩，接入真实视觉 |
| **实车关卡一测试** | 🟡 中 | 完整推箱子流程验证 |
| **实车关卡二测试** | 🟢 低 | 需先完成视觉识别 |
| **异常处理** | 🟢 低 | 轮胎打滑/碰撞偏移时无在线重规划 |

### 7.3 调试输出示例

```
[Sokoban] ===== 推箱子演示开始 =====
[Sokoban] 网格: 16x12, 1格=2346脉冲
[Sokoban] 箱子: (6,4) → 目标: (9,7)
[Sokoban] 小车: (6,2)
[Sokoban] 推动计划: 5 步
  第1步: 箱在(6,4) 推向上
  第2步: 箱在(6,3) 推向...
[Sokoban] 开始执行推箱子...
[Sokoban] SUCCESS: 箱子已成功推到目标位置 (9,7)!
[Sokoban] ===== 演示结束 =====
```

---

## 8. 关键设计决策

### 8.1 为什么一次性规划而非逐步规划？

| 方面 | 一次性规划 (当前方案) | 逐步规划 |
|------|---------------------|---------|
| 确定性 | 执行前已知总步数 | 每步后重评估 |
| 效率 | 规划与执行分离 | 可处理异常 |
| 复杂度 | 简单 | 需在线重规划 |
| 适用场景 | 已知地图 | 动态环境 |

选择一次性规划是因为地图已知，不需要在线调整。若需处理执行异常，可在 `SBF_ExecutePushSequence` 中增加重规划逻辑。

### 8.2 为什么使用贪心策略？

- **计算量**: N 个箱子全排列 N! 种顺序，枚举不可行
- **贪心近似**: 每轮选代价最小的先送，实践中结果接近最优
- **自然处理遮挡**: 被挡箱子在挡路的送完后才可解

### 8.3 为什么航向锁定而非随动转向？

- **麦克纳姆轮特性**: O 型安装可全向平移，行驶时不需旋转车头
- **简化控制**: 航向锁定后仅做机体平移，避免旋转+平移耦合
- **到位置精度**: 航向 PID 在到位锁定后自动停修，不干扰定位

### 8.4 内存策略

- 全部静态数组，无动态内存分配 (嵌入式要求)
- `SokobanPlan` ~5.5KB (static 存储)，不放在任务栈
- 任务栈: Sokoban_Task 1024 words (~4KB)，足够容纳 `PushAction[220]` + 调用链

### 8.5 坐标系约定

```
网格坐标: x=列(0..15), y=行(0..11)
方向: UP(y-1), DOWN(y+1), LEFT(x-1), RIGHT(x+1)
车头: Forward = 网格上方 (y 减小方向)
航向角: 0°=发车初始车头, 顺时针增大 (俯视), [0°,360°)
映射: DIR_UP → CAR_MOVE_FORWARD (可改 s_dirToCarMove[] 表适配不同发车朝向)
```
