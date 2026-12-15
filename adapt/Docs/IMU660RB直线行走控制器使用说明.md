# 麦克纳姆小车精准直线行走控制器 — 完整使用说明

> 适用代码版本：`Straight_Drive.c v2`（并联/级联双模式）  
> 最后更新：2026-05-16

---

## 目录

1. [系统总体架构](#1-系统总体架构)
2. [控制模式选择：级联 vs 并联](#2-控制模式选择级联-vs-并联)
3. [硬件连接](#3-硬件连接)
4. [软件模块说明](#4-软件模块说明)
5. [完整初始化流程](#5-完整初始化流程)
6. [标准调用方式](#6-标准调用方式)
7. [参数调整指引](#7-参数调整指引)
8. [故障诊断](#8-故障诊断)
9. [历史 Bug 记录与修复](#9-历史-bug-记录与修复)
10. [文件清单](#10-文件清单)

---

## 1. 系统总体架构

小车采用**三环控制**实现从 A 点精准直线行进至 B 点：

```
外环 (位置/横向)    中环 (速度)       内驱动
─────────────────   ──────────────   ──────────
前向位置 PID  ──→  vy ─┐
横向修正 PI   ──→  vx ─┤ 逆运动学  →  L1/R1/L2/R2  →  Speed_PID  →  PWM  →  电机
航向 PID(IMU) ──→  ω  ─┘ (Mecanum)
              └── 三轴并联 ──────────────────────────────────────── 速度级联 ─┘
```

**三环分工：**

| 环 | 输入 | 输出 | 消除的误差 |
|---|---|---|---|
| 前向位置 PID | 编码器四轮平均累计量 | vy（前进速度指令） | 未到/超过目标距离 |
| 横向修正 PI | 编码器麦克纳姆横向分量 | vx（侧向修正速度） | 横向漂移（偏离直线路径） |
| 航向 PID（IMU） | IMU 陀螺仪积分偏航角 | ω（差速修正） | 航向偏转（车头方向偏转） |
| 速度 PID（内环） | 各轮编码器即时速度 | PWM 占空比 | 轮速跟踪误差 |

---

## 2. 控制模式选择：级联 vs 并联

通过 `Straight_Drive_Start()` 的第二个参数选择：

```c
Straight_Drive_Start(40960, STRAIGHT_MODE_PARALLEL);  // 推荐：并联模式
Straight_Drive_Start(40960, STRAIGHT_MODE_CASCADE);   // 简单场景：级联模式
```

### 2.1 级联模式（CASCADE）

```
四轮各自追踪 target_pos = 40960
  L1_pos_pid → 速度目标 ─→ L1_speed_pid → PWM_L1
  L2_pos_pid → 速度目标 ─→ L2_speed_pid → PWM_L2
  R1_pos_pid → 速度目标 ─→ R1_speed_pid → PWM_R1   + IMU 差速叠加
  R2_pos_pid → 速度目标 ─→ R2_speed_pid → PWM_R2
```

**特点：**
- 实现简单，各轮独立闭环
- **缺陷：** 无法区分"因前进产生的编码器计数"与"因横向漂移产生的编码器计数"
- 适用：路面摩擦均匀、无外部侧向扰动的简单场景

### 2.2 并联模式（PARALLEL）— 推荐

```
麦克纳姆正运动学分解（正交保证三轴互不干扰）：
  前向位置 = (L1 + R1 + L2 + R2) / 4     ← 纯前进量，横向漂移不影响此值
  横向位置 = (-L1 + R1 + L2 - R2) / 4    ← 纯侧移量，前进不影响此值
  偏航角度 = IMU 积分

三路并联 PID → Mecanum 逆运动学 → 各轮速度目标 → 速度 PID（内环）→ PWM
```

**侧偏修正逻辑（以右偏为例）：**

```
车向右漂移
  → L1减少，R1增加，L2增加，R2减少（O型Mecanum运动学）
  → 横向位置 = (-L1+R1+L2-R2)/4 > 0        检测到右偏 ✓
  → 横向误差 = 0 - 横向位置 < 0
  → vx = Kp × 横向误差 < 0                  产生左向修正指令
  → 逆运动学：L1 = vy - vx - ω             L1增大（左轮加速）
               R1 = vy + vx + ω             R1减小（右轮减速）
  → 车体向左修正 → 回到直线路径 ✓
```

**对比总结：**

| 特性 | 级联 | 并联（推荐） |
|---|:---:|:---:|
| 前向距离精确到达 | ✅ | ✅ |
| 航向偏转修正 | ✅（IMU） | ✅（IMU） |
| 横向漂移检测 | ❌ | ✅ |
| 横向漂移修正（回到原路径） | ❌ | ✅ |
| 实现复杂度 | 低 | 中 |

---

## 3. 硬件连接

### 3.1 IMU660RB 引脚（默认 SPI4）

| IMU660RB 引脚 | RT1064 引脚 | 功能 |
|---|---|---|
| SCL / SPC | C23 | SPI4 时钟 |
| SDA / DSI | C22 | SPI4 MOSI |
| SA0 / SDO | C21 | SPI4 MISO |
| CS | C20 | 片选 |
| VCC | 3.3V | 电源 |
| GND | GND | 地 |

> 如需软件 IIC，修改 `libraries/zf_device/zf_device_imu660rb.h` 中 `IMU660RB_USE_SOFT_IIC = 1` 并配置引脚。

### 3.2 电机与编码器引脚

| 通道 | 方向引脚 | PWM 引脚 | 位置 |
|---|---|---|---|
| L1（左前） | C9 | C8（PWM2_MOD1_CHA） | 左前轮 |
| L2（左后） | D2 | D3（PWM2_MOD3_CHB） | 左后轮 |
| R1（右前） | C7 | C6（PWM2_MOD0_CHA） | 右前轮 |
| R2（右后） | C10 | C11（PWM2_MOD2_CHB） | 右后轮 |

### 3.3 调试串口

| 引脚 | 功能 | 波特率 |
|---|---|---|
| B12 (TX) | printf 输出 | 115200 |
| B13 (RX) | 接收（保留） | 115200 |

---

## 4. 软件模块说明

### 4.1 模块文件关系

```
Straight_Drive.c / .h    ← 用户入口：直线行走状态机
        │
        ├── PID.c / .h          级联PID（外环模糊PD + 内环速度PID）
        │       └── Fuzzy_Pid.c / .h   模糊位置PD外环
        │       └── Speed_PID.c / .h   速度PID内环（并联模式直接使用）
        │
        └── IMU660RB.c / .h     航向PID + 陀螺积分
```

### 4.2 各模块职责

| 模块 | 职责 | 关键函数 |
|---|---|---|
| `Straight_Drive` | 状态机入口，整合三环控制 | `Straight_Drive_Start`, `Straight_Drive_Update`, `Straight_Drive_Is_Done` |
| `IMU660RB` | 陀螺积分 + 航向PID → ω修正量 | `Init_IMU660RB`, `Heading_Lock`, `Heading_Update`, `IMU660RB_Get_Yaw_Offset` |
| `PID`（级联用） | 模糊PD外环 → 速度PID内环 | `Cascade_PID_Init`, `Cascade_PID_Calculate`, `IMU660RB_Apply_Yaw_Correction` |
| `Fuzzy_Pid` | 模糊规则整定Kp/Kd，位置PD外环 | `Fuzzy_PID_Calculate`, `Fuzzy_PID_Is_Locked` |
| `Speed_PID` | 增量式速度PID，并联模式直接驱动 | `Speed_PID_Calculate` |

---

## 5. 完整初始化流程

```c
#include "Straight_Drive.h"
#include "IMU660RB.h"
#include "PID.h"
#include "Motor.h"
#include "Encoder.h"
#include "PWM.h"

int main(void)
{
    clock_init(SYSTEM_CLOCK_600M);
    debug_init();           // 串口调试 (B12/B13, 115200)

    /* ─── 硬件初始化（顺序不能错）─── */
    Motor_Init();           // 电机方向GPIO初始化
    Encoder_Init();         // 编码器硬件初始化
    MyPWM_Init();           // PWM 通道初始化
    Cascade_PID_Init();     // 外环模糊PD + 内环速度PID 初始化，并强制PWM=0

    /* ─── IMU 初始化（小车必须静止！）─── */
    Init_IMU660RB();        // SPI初始化 + 200ms稳定等待 + 100次采样零偏校准
                            // 串口输出: "[IMU] Init OK" + "[IMU] Gyro Z offset: x.xxx dps"
                            // 零偏应在 ±5 dps 以内，否则检查IMU安装或静止状态

    /* ─── 直线行走模块初始化 ─── */
    Straight_Drive_Init();  // 复位状态机

    APP_FreeRTOS_Start();   // 启动 FreeRTOS
    while (1);
}
```

> **初始化顺序要求：**  
> `Motor_Init` → `Encoder_Init` → `MyPWM_Init` → `Cascade_PID_Init` → `Init_IMU660RB` → `Straight_Drive_Init`

---

## 6. 标准调用方式

### 6.1 Motor_Task（10ms 控制任务）

```c
void Motor_Task(void *param)
{
    vTaskDelay(pdMS_TO_TICKS(2000));  // 等待系统稳定

    /* ─── 仅调用一次：启动直线行走 ─── */
    Straight_Drive_Start(40960, STRAIGHT_MODE_PARALLEL);  // 并联模式，目标40960计数

    while (1)
    {
        /* Straight_Drive_Update 内部自动完成：
         *   ① Encoder_Speed_PID_Update()      编码器读取
         *   ② Heading_Update()                IMU积分 + 航向PID
         *   ③ 前向PID + 横向PI + IMU航向PID   三轴并联外环
         *   ④ Mecanum 逆运动学                三轴→四轮速度目标
         *   ⑤ Speed_PID_Calculate × 4         内环速度PID
         *   ⑥ Motor_Set × 4                   驱动电机
         *   ⑦ 到位检测                        确认停车
         */
        Straight_Drive_Update();

        if (Straight_Drive_Is_Done())
        {
            /* 已精确到达B点 */
            // 可在此执行下一步任务
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(10));  // 10ms 控制周期
    }
}
```

### 6.2 级联模式调用（简单场景）

```c
Straight_Drive_Start(40960, STRAIGHT_MODE_CASCADE);

// 级联模式内部调用顺序：
// ① Encoder_Speed_PID_Update()
// ② Heading_Update()
// ③ Cascade_PID_Calculate(0xFF)    外环模糊PD + 内环速度PID（含IMU差速叠加）
// ④ IMU660RB_Apply_Yaw_Correction() 读内环输出 → Motor_Set
// ⑤ 四轮死区检测 → 停车
```

### 6.3 直接使用底层接口（高级用法）

如果不使用 `Straight_Drive` 模块，也可手动组合调用：

```c
// 在任务开始时调用一次
Cascade_PID_Clear_Position(0xFF);     // 清零编码器和PID状态
Cascade_PID_Set_Target(CASCADE_CH_L1, 40960);  // 设置各轮目标
Cascade_PID_Set_Target(CASCADE_CH_L2, 40960);
Cascade_PID_Set_Target(CASCADE_CH_R1, 40960);
Cascade_PID_Set_Target(CASCADE_CH_R2, 40960);
Heading_Lock();                        // 锁定航向

// 在 10ms 循环中每周期调用
while (!arrived)
{
    Encoder_Speed_PID_Update();        // ① 编码器
    Heading_Update();                  // ② 航向
    Cascade_PID_Calculate(0xFF);       // ③ 级联PID（内含IMU差速叠加）
    IMU660RB_Apply_Yaw_Correction();   // ④ 驱动电机

    vTaskDelay(pdMS_TO_TICKS(10));
}
Heading_Unlock();
```

### 6.4 诊断信息读取（调试用）

```c
StraightDriveInfo_t info;
Straight_Drive_Get_Info(&info);

// 串口打印关键诊断量
printf("fwd_err=%.0f  lat_pos=%d  vy=%.1f  vx=%.1f  omega=%.1f\n",
       info.fwd_error, info.lat_pos,
       info.vy, info.vx, info.omega);

// lat_pos 重点观察：
//   lat_pos ≈ 0   → 无侧偏，沿直线
//   lat_pos > 0   → 向右偏移（计数单位）
//   lat_pos < 0   → 向左偏移
```

---

## 7. 参数调整指引

### 7.1 航向 PID 参数（`IMU660RB.c` 顶部宏）

| 宏 | 当前值 | 作用 | 调参方向 |
|---|---|---|---|
| `HEADING_KP_FAST` | 20.0 | 大误差区比例增益（>SETTLE_EXIT） | 偏航修正慢→增大；蛇形摆动→减小 |
| `HEADING_KP_SLOW` | 6.0 | 小误差区比例增益（<SETTLE_ENTER） | 稳态有残差→增大；稳态抖动→减小 |
| `HEADING_KI` | 2.0 | 积分增益（消除稳态偏航） | 持续偏航不收敛→增大；回调过冲→减小 |
| `HEADING_KD_FAST` | 15.0 | 大误差区微分阻尼 | 过冲→增大；高频振荡→减小 |
| `HEADING_KD_SLOW` | 6.0 | 小误差区微分阻尼 | 稳态低频抖动→增大 |
| `HEADING_DEADBAND` | 0.5° | 航向死区，小于此误差不修正 | 静止抖动→增大；精度不足→减小 |
| `HEADING_OUTPUT_MAX` | 3000 | 航向PID最大输出（内部单位） | 一般不修改 |
| `HEADING_OUTPUT_RATE_MAX` | 180 | 输出变化率限幅（每周期最大变化） | 修正抖动→减小；响应太慢→增大 |
| `HEADING_D_FILTER_ALPHA` | 0.25 | D项低通滤波系数（越大越快） | 振荡→减小；D响应慢→增大 |
| `HEADING_SETTLE_ENTER` | 6° | 变增益切换：进入小误差区 | — |
| `HEADING_SETTLE_EXIT` | 12° | 变增益切换：退出小误差区 | — |
| `YAW_SPEED_SCALE` | 0.65 | 航向PID输出→轮速差的缩放 | 修正无力→增大；蛇形→减小 |
| `GYRO_DT` | 0.05 | 陀螺积分步长（秒），**必须匹配实际采样周期** | — |

### 7.2 并联模式前向 PID 参数（`Straight_Drive.h` 宏）

| 宏 | 当前值 | 作用 | 调参方向 |
|---|---|---|---|
| `FWD_KP` | 0.15 | 前向比例增益 | 响应慢→增大；超调→减小 |
| `FWD_KD` | 0.50 | 前向微分阻尼 | 超调→增大；响应迟钝→减小 |
| `FWD_KI` | 0.003 | 前向积分（近目标消静差） | 停在死区外→增大；停车振荡→减小 |
| `FWD_VY_MAX` | 250 | 最大前进速度（脉冲/周期） | 需要更快→增大（注意稳定性） |
| `FWD_VY_MIN` | 8 | 最小驱动速度（防失速） | 接近目标仍蠕动→减小 |
| `FWD_I_RANGE` | 300 | 积分激活范围（计数） | 静差消不掉→增大；近目标过冲→减小 |
| `FWD_DONE_COUNTS` | 25 | 到位死区（计数），25计数≈微小位移 | 精度不够→减小；频繁误判停车→增大 |

### 7.3 并联模式横向修正 PI 参数（`Straight_Drive.h` 宏）

| 宏 | 当前值 | 作用 | 调参方向 |
|---|---|---|---|
| `LAT_KP` | 0.35 | 横向修正比例增益 | 侧偏修正慢→增大；车体横向摆动→减小 |
| `LAT_KI` | 0.012 | 横向积分（消除持续侧偏） | 有残余横向误差→增大 |
| `LAT_VX_MAX` | 80 | 最大横向修正速度（脉冲/周期） | 修正力不足→增大；横向摆动→减小 |

### 7.4 到位确认参数

| 宏/位置 | 当前值 | 说明 |
|---|---|---|
| `FWD_DONE_COUNTS`（`Straight_Drive.h`） | 25 | 前向误差进入此范围视为到位 |
| `STRAIGHT_DONE_HOLD_CYCLES`（`Straight_Drive.h`） | 5 | 连续此周期数在死区内才确认停车 |
| `FUZZY_DB_ENTER`（`Fuzzy_Pid.h`，级联模式） | 40 | 各轮进入死区的编码器阈值 |
| `FUZZY_DB_EXIT`（`Fuzzy_Pid.h`，级联模式） | 80 | 各轮退出死区的编码器阈值 |

### 7.5 调参步骤建议

**第一步：验证航向修正有效性**
```c
// 仅锁定航向，手推车偏转后观察是否自动回正
Heading_Lock();
// 打印 uart4_printf 数据查看 I2（误差）是否趋近 0
```

**第二步（并联模式）：验证横向修正**
```c
// 启动行走，手推车横向偏移后观察是否回到原路径
// 打印 info.lat_pos 观察横向误差收敛情况
Straight_Drive_Get_Info(&info);
printf("lat=%d\n", info.lat_pos);
```

**第三步：精确停车调试**
```c
// 检查停车时的前向误差
// 正常应 < FWD_DONE_COUNTS (25 计数)
printf("fwd_err=%.1f\n", info.fwd_error);
```

---

## 8. 故障诊断

| 现象 | 可能原因 | 解决方案 |
|---|---|---|
| 小车走直线明显偏航（朝一侧弯） | `HEADING_KP_FAST` 太小 | 增大到 22～25 |
| 小车蛇形左右摆动 | `HEADING_KP_FAST` 太大 或 `YAW_SPEED_SCALE` 太大 | 先降 `YAW_SPEED_SCALE` 至 0.50，再降 Kp |
| 小车到达目标后仍缓慢漂移 | `HEADING_KI` 不足 或 `FWD_KI` 不足 | 分别增大对应积分 |
| 小车停车超过目标后回弹 | `FWD_KD` 不足 或 积分过大 | 增大 `FWD_KD`，减小 `FWD_KI` |
| 并联模式横向不修正 | `LAT_KP` 太小 | 增大到 0.5～0.8 |
| 并联模式横向来回摆动 | `LAT_KP` 太大 或 `LAT_VX_MAX` 太大 | 减小 `LAT_KP` 至 0.2，`LAT_VX_MAX` 至 50 |
| 小车到位确认太慢/不停车 | `FWD_DONE_COUNTS` 太小 | 增大到 40～60 |
| IMU 初始化失败 `[IMU] Init FAILED` | SPI 接线错误或电源不稳 | 检查 C20/21/22/23 接线，IMU 供电 3.3V |
| 陀螺零偏 `> ±5 dps` | 校准时小车未静止 | 重启时保持小车完全静止 |
| 串口无输出 | 串口初始化顺序错误 | 确保 `debug_init()` 在 `Init_IMU660RB()` 之前调用 |
| 级联模式停车时某轮仍转动 | 原 `Cascade_PID_Drive_Motor` Bug（已修复） | 确认使用修复后的 `PID.c` |
| 四轮同步停机不触发 | 原 `sync_stop` 逻辑取反 Bug（已修复） | 确认使用修复后的 `Fuzzy_Pid.c` |

---

## 9. 历史 Bug 记录与修复

### Bug 1：`Fuzzy_Pid.c` — 同步停机条件逻辑取反（已修复）

**位置：** `fuzzy_update_sync_stop_state()`，第 248 行附近

**描述：**  
条件为 `if (!fuzzy_all_wheels_in_deadband())` 但注释和意图均为"四轮都进死区时计数"，导致：
- 四轮全部进入死区时 **不计数**（条件为假）
- 至少有一轮未进死区时反而计数
- 结果：`sync_stop.all_locked` 永远无法被置 1，四轮同步停机永远不触发

**修复：** 移除 `!`，改为 `if (fuzzy_all_wheels_in_deadband())`

---

### Bug 2：`PID.c` — 单轮到位时清除所有轮子状态（已修复）

**位置：** `Cascade_PID_Drive_Motor()`，第 440 行附近

**描述：**  
当某一通道（如 L1）到位（`Fuzzy_PID_Is_Locked(L1) == 1`）时，代码调用：
```c
Cascade_PID_Clear_Position(0xFF);  // 清除全部四轮编码器计数和PID状态！
```
导致：
- L1 到位 → 清除 L2/R1/R2 的状态和目标 → 其他轮子立即停止
- 四轮无法正常的先后到位收敛

**修复：** 删除 `Cascade_PID_Clear_Position(0xFF)` 调用，改为仅清零当前通道的内环输出：
```c
if (inner != NULL) inner->output = 0.0f;
```

---

### Bug 3：并联模式死区确认期蠕动（已修复）

**位置：** `Straight_Drive.c`，`update_parallel()` 的到位确认段

**描述：**  
进入 `FWD_DONE_COUNTS` 死区确认期间，vy 仍由 PID 计算为非零小值（如 vy≈3），  
导致小车微小蠕动、反复穿越死区边界、`g_done_hold_count` 被重置，永远无法确认到达。

**修复：** 在死区确认期间显式将 `vy = 0`：
```c
float vy = 0.0f;
if (!in_deadband) {
    vy = (fwd_error > 0.0f) ? compute_vy(fwd_error) : 0.0f;
}
```

---

## 10. 文件清单

| 文件 | 类型 | 说明 |
|---|---|---|
| `adapt/Motion/Straight_Drive.h` | 头文件 | 直线行走模块接口，模式枚举，所有可调参数宏 |
| `adapt/Motion/Straight_Drive.c` | 实现 | 级联/并联双模式状态机，三轴PID，Mecanum运动学 |
| `adapt/Control/IMU660RB.h` | 头文件 | 航向PID接口声明 |
| `adapt/Control/IMU660RB.c` | 实现 | IMU初始化，陀螺积分，变增益航向PID，速度环叠加输出 |
| `adapt/Control/PID.h` | 头文件 | 级联PID接口（通道ID定义，函数声明） |
| `adapt/Control/PID.c` | 实现 | 外环→内环级联计算，IMU差速叠加，电机驱动 |
| `adapt/Control/Fuzzy_Pid.h` | 头文件 | 模糊PD参数宏（死区、增益范围等） |
| `adapt/Control/Fuzzy_Pid.c` | 实现 | 模糊规则表，位置PD外环，同步停机机制 |
| `adapt/Control/Speed_PID.h` | 头文件 | 速度PID结构体定义 |
| `adapt/Control/Speed_PID.c` | 实现 | 增量式速度PID，零目标静默衰减 |
| `adapt/Motion/Motor.h/.c` | 驱动 | 电机GPIO，Mecanum运动分解，`Motor_Set` |
| `adapt/Hardware/Encoder.h/.c` | 驱动 | 编码器初始化，`Encoder_Speed_PID_Update`，累计量维护 |
| `adapt/Hardware/PWM.h/.c` | 驱动 | PWM通道初始化 |
| `libraries/.../zf_device_imu660rb.c/.h` | 底层 | 逐飞IMU660RB SPI驱动 |

---

## 附录：API 速查

```c
/* ── 初始化 ─────────────────────────── */
void Init_IMU660RB(void);           // IMU初始化+校准，小车必须静止
void Cascade_PID_Init(void);        // 级联PID初始化，PWM清零
void Straight_Drive_Init(void);     // 状态机复位

/* ── 启动行走 ──────────────────────── */
void Straight_Drive_Start(int32 target_counts, StraightMode_t mode);
// mode: STRAIGHT_MODE_PARALLEL（推荐）或 STRAIGHT_MODE_CASCADE

/* ── 控制周期（10ms中断中调用）─────── */
void Straight_Drive_Update(void);   // 内部完成全部计算和驱动

/* ── 状态查询 ──────────────────────── */
uint8 Straight_Drive_Is_Done(void);                    // 1=已到达
StraightState_t Straight_Drive_Get_State(void);        // IDLE/RUNNING/DONE
void Straight_Drive_Get_Info(StraightDriveInfo_t *p); // 完整诊断信息

/* ── 航向控制（底层，通常由Straight_Drive内部调用）── */
void Heading_Lock(void);            // 锁定当前航向为参考
void Heading_Unlock(void);          // 解除航向锁定
void Heading_Update(void);          // 每周期更新IMU+计算航向PID
float IMU660RB_Get_Heading(void);   // 读取当前航向角 [0°, 360°)
float IMU660RB_Get_Yaw_Offset(void);// 读取ω修正量（脉冲/周期）

/* ── 位置管理（底层）──────────────── */
void Cascade_PID_Clear_Position(uint8 id);          // 清零编码器和PID
void Cascade_PID_Set_Target(uint8 id, int32 pos);   // 设置位置目标
```
