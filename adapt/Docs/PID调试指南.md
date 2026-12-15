# 麦克纳姆小车 PID 调试指南

> 适用：并联模式直线行走 (`STRAIGHT_MODE_PARALLEL`)
> 工具：VOFA+（串口波形工具），波特率 115200

---

## 一、调试前必查清单

在上电开始调试前，逐项确认：

| # | 检查项 | 正常状态 |
|---|---|---|
| 1 | 小车上电时**完全静止、放平** | IMU 零偏校准需静止环境 |
| 2 | 串口工具连接 B12（TX）、B13（RX），115200 8N1 | VOFA+ 能看到数据流 |
| 3 | `[IMU] Gyro Z offset: x.xxx dps` 打印值 **< ±5** | 超出则重启或检查安装 |
| 4 | `[IMU] Init OK` 出现（约 1 秒后） | 否则检查 IMU SPI 接线 |
| 5 | 手动转动小车，VOFA+ 中 I1(当前航向) 跟随变化 | 陀螺方向正确 |
| 6 | 手动推动小车前进，VOFA+ 中 I1(前向位置)增加 | 编码器方向正确 |
| 7 | 四个编码器单独测试，PWM 正转时各轮计数均**为正** | 否则调整 Motor_Set 方向 |

---

## 二、串口调试通道配置

**规则：每次只激活一组，多组同时开会导致数据混叠。**

### 快速切换方法

在对应代码行删除 `//` 取消注释 → 重新编译烧录 → VOFA+ 观察波形。

```
文件：IMU660RB.c   函数：Heading_Update()      → 组 A / B
文件：IMU660RB.c   函数：Apply_Yaw_Correction() → 组 C
文件：Straight_Drive.c  函数：update_parallel() → 组 D / E / F / G / H / I
```

### 通道分配总表

| 组 | 文件 | I0 | I1 | I2 | I3 | 调试目标 |
|---|---|---|---|---|---|---|
| **A** | IMU660RB.c | 参考航向(°) | 当前航向(°) | 航向误差(°) | omega输出 | 航向环 |
| B | IMU660RB.c | 航向误差(°) | omega_pwm | yaw_offset | — | 缩放系数 |
| C | IMU660RB.c | L1_PWM | L2_PWM | R1_PWM | R2_PWM | 最终驱动 |
| **D** | Straight_Drive.c | 目标计数 | 前向位置 | 前向误差 | vy指令 | 前向位置环 |
| **E** | Straight_Drive.c | 横向偏移 | 横向误差 | vx修正 | vy参考 | 横向修正 |
| F | Straight_Drive.c | vy | vx | omega | 前向误差 | 三轴综合 |
| G | Straight_Drive.c | L1目标速 | R1目标速 | L2目标速 | R2目标速 | 逆运动学 |
| H | Straight_Drive.c | L1_PWM | R1_PWM | L2_PWM | R2_PWM | 内环速度 |

---

## 三、分阶段调试流程（顺序不能跳步）

```
第 1 步  →  第 2 步  →  第 3 步  →  第 4 步
航向环        前向位置      横向修正      内环速度
(组 A)        (组 D)        (组 E)        (组 H)
```

---

## 四、第1步：航向环调试（组 A）

### 激活打印

`IMU660RB.c` `Heading_Update()` 中，**组 A 已默认激活**（无需修改）：

```c
uart4_printf("%.3f,%.3f,%.3f,%.3f\n",
    g_ref_heading, g_heading, heading_error, g_omega_pwm);
```

### 正常波形特征

```
I0 (参考航向)  ────────────────── 水平直线（锁定后不变）
I1 (当前航向)  ─── 微小波动 ────── 跟踪I0，差值<0.5°
I2 (航向误差)  ──── 趋近0 ──────── 手推偏转后逐渐回到0
I3 (omega输出) ─── 有修正时非0 ─── 误差越大幅值越大
```

### 参数修改位置

文件：`adapt/Control/IMU660RB.c` 第 61–73 行

```c
// ── 核心三参数 ──────────────────────────────────────────────────────
#define HEADING_KP_FAST    20.0f   // 大误差区(>12°)比例增益
#define HEADING_KP_SLOW    7.0f    // 小误差区(<6°)比例增益
#define HEADING_KI         2.5f    // 积分增益（全程一致）
#define HEADING_KD_FAST    14.0f   // 大误差区微分增益
#define HEADING_KD_SLOW    5.0f    // 小误差区微分增益

// ── 辅助参数 ────────────────────────────────────────────────────────
#define HEADING_DEADBAND        0.3f    // 死区(°)：误差小于此值不修正
#define HEADING_OUTPUT_RATE_MAX 180.0f  // 输出变化率上限（每周期最大变化量）
#define HEADING_D_FILTER_ALPHA  0.25f   // D项滤波（0=最慢，1=最快）
#define HEADING_SETTLE_ENTER    6.0f    // 进入小误差区的阈值(°)
#define HEADING_SETTLE_EXIT     12.0f   // 离开小误差区的阈值(°)
#define YAW_SPEED_SCALE         0.65f   // omega输出→轮速差的缩放（在同文件第77行）
```

### 调参步骤

**步骤 1.1 — 先将 KP、KI、KD 全部归零，只看陀螺是否工作：**
```c
#define HEADING_KP_FAST  0.0f
#define HEADING_KP_SLOW  0.0f
#define HEADING_KI       0.0f
#define HEADING_KD_FAST  0.0f
#define HEADING_KD_SLOW  0.0f
```
手转小车 → I1（当前航向）应随转动变化 → 确认陀螺正常。

**步骤 1.2 — 只开 KP_FAST，KI/KD 保持 0，观察是否能修正：**
```c
#define HEADING_KP_FAST  10.0f   // 从小值开始
```
启动行走 → 手推偏转 → 观察 I2（误差）能否回到 0 → 能回但慢则增大，
有振荡则减小。目标：`10 ~ 20`。

**步骤 1.3 — 加 KD 抑制振荡：**
```c
#define HEADING_KD_FAST  8.0f    // 从 KP_FAST 的一半开始
```
若回正时有超调来回摆，增大 KD。若响应变迟钝，减小 KD。目标：`8 ~ 15`。

**步骤 1.4 — 加 KI 消除静差：**
```c
#define HEADING_KI  1.5f    // 从小值开始
```
若停车后 I2 有 ±1°以上持续偏差，则增大 KI。若有振荡则减小。目标：`1.5 ~ 3`。

**步骤 1.5 — 调 YAW_SPEED_SCALE：**
```c
#define YAW_SPEED_SCALE  0.65f   // 修改此文件第77行
```
切换到组 B 观察 I2（yaw_offset）：
- 小车直线时 yaw_offset 应接近 0
- 偏转时 yaw_offset 应有明显值（≥20）
- 蛇形摆动 → 减小（0.65 → 0.50）
- 修正无力 → 增大（0.65 → 0.80）

### 航向环问题对照

| 波形现象（组A） | 原因 | 调整 |
|---|---|---|
| I2 偏转后无法归零，永远在一侧 | KP 太小 | KP_FAST +5 |
| I2 归零后左右摆动（等幅） | KP 太大 或 KD 不足 | KD_FAST +2，或 KP_FAST -3 |
| I2 归零但有持续小偏差（±0.5°） | KI 不足 | KI +0.5 |
| I2 归零后来回振荡（衰减） | KD 不足 | KD_FAST +3 |
| I3（omega）剧烈跳变，高频噪声 | D_FILTER_ALPHA 太大 | 减小至 0.15 |
| 手推偏转后 I2 长时间才归零 | OUTPUT_RATE_MAX 太小 | 180 → 250 |

---

## 五、第2步：前向位置环调试（组 D）

### 激活打印

`Straight_Drive.c` `update_parallel()` 中取消 组D 注释：

```c
uart4_printf("%d,%d,%.1f,%.1f\n",
    g_target_counts, fwd_pos, fwd_error, vy);
```

### 正常波形特征

```
I0 (目标计数)   ────── 40960 水平直线 ──────────────────────
I1 (实际位置)   ──── 从0缓慢爬升 ──── 逼近40960后平稳停止 ──
I2 (前向误差)   ── 从40960下降 → 到位后趋近0（±25以内）────
I3 (vy速度指令) ── 较大 → 逐渐减小 → 到位后→0 ───────────
```

### 参数修改位置

文件：`adapt/Motion/Straight_Drive.h` 第 97–116 行

```c
// ── 前向位置 PID ──────────────────────────────────────────────────────
#define FWD_KP       0.15f   // 比例：误差×KP→vy（大→响应快但超调）
#define FWD_KD       0.50f   // 微分：阻尼误差变化（大→防超调，过大→响应迟钝）
#define FWD_KI       0.003f  // 积分：仅在 |误差|<I_RANGE 时累积，消除停车静差
#define FWD_VY_MAX   250.0f  // vy最大值（速度上限，脉冲/周期）
#define FWD_VY_MIN   8.0f    // vy最小值（防止接近目标时失速）
#define FWD_I_RANGE  300     // 积分激活范围（脉冲），超出此范围不累积积分
#define FWD_DONE_COUNTS  25  // 到位死区（计数），|误差|<此值视为到达
```

### 调参步骤

**步骤 2.1 — 先只调 KP，确认能到达目标：**
```c
#define FWD_KP    0.10f   // 从较小值开始
#define FWD_KD    0.0f    // 暂时关闭D
#define FWD_KI    0.0f    // 暂时关闭I
```
观察 I1（实际位置）能否追上 I0（目标）→ 若太慢增大 KP，若有超调减小 KP。

**步骤 2.2 — 加 KD 抑制超调：**
```c
#define FWD_KD    0.30f   // 从 KP 的2倍开始
```
若 I1 到达目标后继续前冲（I2 变负），增大 KD；若响应变迟缓减小 KD。

**步骤 2.3 — 加 KI 消除停车静差：**
```c
#define FWD_KI    0.002f  // 从极小值开始
```
若停车时 I2 稳定在 ±5~25（但不满足 FWD_DONE_COUNTS=25），增大 KI。
若停车有振荡，减小 KI 或减小 FWD_I_RANGE。

**步骤 2.4 — 调整 FWD_VY_MAX（速度上限）：**
```c
#define FWD_VY_MAX  200.0f  // 速度太快→易超调，太慢→到达时间长
```
正常行走速度 150~250 脉冲/周期。

### 前向位置环问题对照

| 波形现象（组D） | 原因 | 调整 |
|---|---|---|
| I1 爬升很慢，花很长时间才到 | KP 太小 或 VY_MAX 太小 | KP +0.03，或 VY_MAX +30 |
| I1 超过 I0，I2 变为负数 | KP 太大 或 KD 不足 | KD +0.2，或 KP -0.03 |
| I1 到达I0附近后来回振荡 | KP 太大且 KD 不足 | 先减 KP，再加 KD |
| I2 稳定在 ±30~100 的静差 | KI 不足 或 KI_RANGE 太小 | KI +0.001，或 I_RANGE 增大 |
| 小车走到目标前突然停止 | FWD_DONE_COUNTS 太大 | 减小至 15~20 |
| 已超过目标但不停止 | FWD_DONE_COUNTS 太小 | 增大至 30~40 |

---

## 六、第3步：横向修正 PI 调试（组 E）

### 激活打印

`Straight_Drive.c` `update_parallel()` 中取消 组E 注释：

```c
uart4_printf("%d,%.1f,%.1f,%.1f\n",
    lat_pos, lat_error, vx, vy);
```

### 正常波形特征

```
I0 (横向偏移)   ── 正常直线时近0 ─── 手推横向后偏离 → 修正后回到0 ──
I1 (横向误差)   ── = -lat_pos ────── 与I0反号
I2 (vx修正速度) ── 有侧偏时有值 ──── 与I1同方向（正侧偏→负vx）
I3 (vy参考)     ── 前进时持续正值 ── 参考，观察侧修正对前进的影响
```

### 参数修改位置

文件：`adapt/Motion/Straight_Drive.h` 第 108–111 行

```c
// ── 横向修正 PI ──────────────────────────────────────────────────────
#define LAT_KP       0.35f   // 比例：侧偏→vx修正（大→修正快，过大→蛇形）
#define LAT_KI       0.012f  // 积分：消除持续侧偏残差（过大→横向振荡）
#define LAT_VX_MAX   80.0f   // vx最大修正速度（脉冲/周期），过大→蛇形
#define LAT_I_LIMIT  200.0f  // 横向积分累积上限
```

### 调参步骤

**步骤 3.1 — 先只调 LAT_KP，关闭 KI：**
```c
#define LAT_KP   0.20f   // 从较小值开始
#define LAT_KI   0.0f    // 暂时关闭
```
手推小车侧偏约 100 计数 → 观察 I2(vx) 是否有修正输出 → 小车能否回到直线。

**步骤 3.2 — 加 LAT_KI 消除持续侧偏：**
```c
#define LAT_KI   0.008f  // 从小值开始
```
若小车前进时有稳定的轻微侧偏（I0 稳定在 ±50 以上），加 KI 消除。
若出现横向摆动，减小 KI。

**步骤 3.3 — 调整 LAT_VX_MAX（横向修正上限）：**
```c
#define LAT_VX_MAX  60.0f  // 小车蛇形摆动时减小
```

### 横向修正问题对照

| 波形现象（组E） | 原因 | 调整 |
|---|---|---|
| I0 手推后不回零，持续偏离 | LAT_KP 太小 | LAT_KP +0.10 |
| 小车前进时左右蛇形摆动 | LAT_KP 太大 或 LAT_VX_MAX 太大 | LAT_KP -0.08，LAT_VX_MAX -20 |
| I0 来回振荡（等幅，不衰减） | LAT_KP+KI 共同引起极限环 | LAT_KI 减半 |
| I0 有小幅持续偏差 ±20~50 | LAT_KI 不足 | LAT_KI +0.004 |
| 横向修正干扰前进（vy 变化大） | LAT_VX_MAX 超过 vy 的 40% | LAT_VX_MAX 减小 |

---

## 七、第4步：内环速度 PID 调试（组 H）

### 激活打印

`Straight_Drive.c` `update_parallel()` 中取消 组H 注释：

```c
uart4_printf("%.0f,%.0f,%.0f,%.0f\n",
    Speed_PID_L1.output, Speed_PID_R1.output,
    Speed_PID_L2.output, Speed_PID_R2.output);
```

### 正常波形特征

```
I0 (L1_PWM)  ─────── 与 I1~I3 基本一致 ──── 差异表示轮间不均衡
I1 (R1_PWM)  ─────── 与 I0 对称 ────────── L/R 差大→车偏
I2 (L2_PWM)  ─────── 与 I0 相近 ───────────
I3 (R2_PWM)  ─────── 与 I1 相近 ───────────
```

### 参数修改位置

文件：`adapt/Control/Speed_PID.c` 第 23–34 行（并联模式使用 `Speed_PID_L1` 等公开实例）

```c
Speed_PID Speed_PID_L1 = {
    .Kp = 2.0f,   // 比例（大→跟踪快，过大→速度振荡）
    .Ki = 0.2f,   // 积分（消除稳态速度误差，过大→低速振荡）
    .Kd = 2.0f,   // 微分（阻尼速度变化，过大→高频抖动）
    .Pwm_Max_Out = 8000,      // PWM 最大输出（保护）
    // ... 其余保持默认
};
// Speed_PID_L2, R1, R2 同上，参数相同
```

### 调参步骤

**速度 PID 通常只需确认 Kp 即可，Ki 和 Kd 使用默认值：**

```c
// 若速度跟踪迟缓（目标速度 100 但实际只有 60）→ Kp +0.5
// 若速度振荡（高频抖动）→ Kp -0.5 或 Kd -0.5
// 若低速停不住 → Ki -0.05
Speed_PID_L1.Kp = 2.0f;  // 直接在代码中修改初始化值
Speed_PID_L1.Ki = 0.15f;
Speed_PID_L1.Kd = 1.5f;
```

---

## 八、参数修改位置速查

所有参数集中在**两个文件**，修改后重新编译即可，无需修改算法代码。

### 文件 1：`adapt/Control/IMU660RB.c`（第 61–77 行）

```
航向 PID 参数（变增益，共5个增益）：
  HEADING_KP_FAST    大误差区比例  → 当前: 20.0
  HEADING_KP_SLOW    小误差区比例  → 当前: 7.0
  HEADING_KI         积分          → 当前: 2.5
  HEADING_KD_FAST    大误差区微分  → 当前: 14.0
  HEADING_KD_SLOW    小误差区微分  → 当前: 5.0

航向 PID 辅助参数：
  HEADING_DEADBAND        死区(°)       → 当前: 0.3
  HEADING_OUTPUT_MAX      输出上限       → 当前: 3000
  HEADING_OUTPUT_RATE_MAX 变化率上限    → 当前: 180
  HEADING_D_FILTER_ALPHA  D滤波速度     → 当前: 0.25
  HEADING_SETTLE_ENTER    小误差区入口  → 当前: 6.0°
  HEADING_SETTLE_EXIT     小误差区出口  → 当前: 12.0°

速度转换系数（第77行）：
  YAW_SPEED_SCALE   航向→轮速差  → 当前: 0.65
```

### 文件 2：`adapt/Motion/Straight_Drive.h`（第 97–116 行）

```
前向位置 PID：
  FWD_KP         比例           → 当前: 0.15
  FWD_KD         微分           → 当前: 0.50
  FWD_KI         积分           → 当前: 0.003
  FWD_VY_MAX     最大前进速度   → 当前: 250.0
  FWD_VY_MIN     最小驱动速度   → 当前: 8.0
  FWD_I_RANGE    积分激活范围   → 当前: 300计数
  FWD_DONE_COUNTS 到位死区      → 当前: 25计数

横向修正 PI：
  LAT_KP         比例           → 当前: 0.35
  LAT_KI         积分           → 当前: 0.012
  LAT_VX_MAX     最大修正速度   → 当前: 80.0

到位确认：
  STRAIGHT_DONE_HOLD_CYCLES  持续周期数 → 当前: 5（即50ms）
```

---

## 九、常见问题波形快速判断

### 问题1：走直线但整体偏向一侧（不走S形）

```
组A: I2 航向误差稳定在 +2° 或 -2°（不为0）
组E: I0 横向偏移稳定增大（不回零）
```
**原因：** 航向 KI 不足，有稳态偏航  
**解决：** `HEADING_KI` 从 2.5 → 3.0，或增大 `YAW_SPEED_SCALE`

---

### 问题2：S 形蛇形前进

```
组A: I2 航向误差来回振荡（等幅，不衰减）
组E: I0 横向偏移也来回振荡
```
**原因：** 航向 KP 过大，或 YAW_SPEED_SCALE 过大  
**解决：** `HEADING_KP_FAST` 从 20 → 16，`YAW_SPEED_SCALE` 从 0.65 → 0.50

---

### 问题3：到目标位置前刹停（停早了）

```
组D: I1(前向位置) 在 40600 附近停止，I2 约 360，未达到 25 以内
```
**原因：** `FWD_DONE_COUNTS` 设置太大，或 `FWD_VY_MIN` 太小导致电机不转  
**解决：** 确认 `FWD_DONE_COUNTS = 25`，检查 `FWD_VY_MIN = 8` 是否足以克服摩擦

---

### 问题4：冲过目标位置不停

```
组D: I1 超过 40960，I2 变为负数，但小车没有停止
```
**原因：** `FWD_KD` 不足无法抑制惯性冲过，`FWD_DONE_COUNTS` 可能太小  
**解决：** `FWD_KD` 从 0.50 → 0.80，`FWD_VY_MAX` 从 250 → 180

---

### 问题5：小车到达目标后持续抖动（停不稳）

```
组D: I2 在 ±30 来回振荡，未进入 FWD_DONE_COUNTS 死区
组H: 四轮PWM有小幅持续输出
```
**原因：** 前向 KI 过大在死区边缘积分振荡  
**解决：** `FWD_KI` 从 0.003 → 0.001，或增大 `FWD_DONE_COUNTS` 到 35

---

### 问题6：偏出直线路径后无法修正回来

```
组E: I0(横向偏移) 持续增大，I2(vx) 有非零值但小车没有回正
```
**原因：** `LAT_KP` 太小，或 `YAW_SPEED_SCALE` 抢占了横向修正的控制权  
**解决：** `LAT_KP` 从 0.35 → 0.55，`LAT_VX_MAX` 确认在 80 以上

---

## 十、注意事项汇总

1. **每次修改参数必须重新编译烧录**，宏定义在编译时展开
2. **每次调试前小车必须完全静止上电**，否则 IMU 零偏校准失效
3. **只能激活一组打印**，多组同时激活会导致 UART 缓冲区溢出、数据丢失
4. **组 A 默认激活**，在调试其他环时先注释掉组 A 再激活其他组
5. **速度 PID 参数在 Speed_PID.c 的结构体初始化中修改**（L1/L2/R1/R2 分别修改）
6. **调参顺序不可颠倒**：航向 → 前向位置 → 横向修正 → 内环速度，每步确认后再进下一步
7. **变增益航向 PID** 中，FAST 参数作用于 `|误差| > SETTLE_EXIT`，SLOW 作用于 `|误差| < SETTLE_ENTER`，先调 FAST 再调 SLOW
8. **横向偏移量的符号含义**：`lat_pos > 0` = 向右偏移，`lat_pos < 0` = 向左偏移
9. `FWD_DONE_COUNTS = 25` 对应约 ±1.5mm（4096计数/圈，轮径约50mm时），可根据精度要求调整
10. 若调试时发现四轮 PWM 不对称（组H），先检查编码器方向和电机方向，而不是调PID参数
