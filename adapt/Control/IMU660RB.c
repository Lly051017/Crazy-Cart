/**
 * @file    IMU660RB.c
 * @brief   IMU660RB 陀螺仪航向闭环控制器 — 实现 (速度环叠加模式)
 *
 * ────────────────────────────────────────────────────────────
 *  控制架构 (速度环叠加模式)
 *
 *   本模块使用逐飞底层驱动 (zf_device_imu660rb.c) 读取 IMU660RB
 *   的原始陀螺仪数据，通过 Z 轴角速度积分得到航向角，再构建航向 PID
 *   闭环修正 yaw offset 值。
 *
 *   yaw offset 在速度环层面叠加到内环速度PID的 target_speed 上:
 *    左轮(L1/L2): target_speed -= yaw_offset
 *    右轮(R1/R2): target_speed += yaw_offset
 *
 *   与位置环的数学正交性:
 *     位置环输出 — 平移分量 (四轮平均速度)
 *     航向环输出 — 旋转分量 (左右轮速差)
 *     两者在麦轮运动学中独立, 叠加后互不干扰。
 *     当位置环锁定 (到位) 时, cascade_step 提前 return, 航向修正也停止。
 *
 *   调用顺序 (10ms Motor_Task):
 *     Heading_Lock();                    // ① 调用一次, 锁定参考航向
 *     Heading_Update();                  // ② 航向更新 + 航向PID -> 缓存 yaw offset
 *     Cascade_PID_Calculate(0xFF);       // ③ 串级PID (内部叠加航向偏移到速度环)
 *     IMU660RB_Apply_Yaw_Correction();   // ④ 驱动电机 (无额外PWM修正)
 *
 *   使用方式:
 *     Heading_Lock();    // 锁定当前航向为参考, 使能航向修正
 *     Heading_Unlock();  // 解除航向锁定, 停止修正
 *
 *  核心数据结构:
 *     g_heading         — 陀螺 Z 轴积分航向角 [0°, 360°)
 *     g_gyro_z_offset   — 陀螺零偏(静止时采集 100 次平均)
 *     g_heading_pid     — 航向 PID 控制器
 *     g_omega_pwm       — 航向PID原始输出, 供速度环叠加转换
 *     g_heading_locked  — 航向锁定标志
 *     g_ref_heading     — 参考航向角
 *
 *  主要宏 (调参入口):
 *     HEADING_KP/Ki/Kd          — 航向 PID 增益
 *     HEADING_OUTPUT_MAX        — omega 输出上限
 *     YAW_SPEED_SCALE           — omega → 速度目标偏移转换系数
 * ────────────────────────────────────────────────────────────
 */

#include "IMU660RB.h"
#include "wifi.h"            /* debug_config.h (DEBUG_PRINTF) */
#include "zf_device_imu660rb.h"
#include "Fuzzy_Pid.h"
#include "PID.h"
#include "Motor.h"
#include "PWM.h"
#include <math.h>
#include <stdio.h>

/* =====================================================================
 *  可调参数宏 (调参入口)
 *
 *  修改此处宏并重新编译即可调整航向修正性能, 无需修改代码逻辑。
 * ===================================================================== */
#define HEADING_KP_FAST             14.0f   /**< 快速响应区Kp: 8→14, 大幅提升大误差响应, 配合更强D阻尼防超调 */
#define HEADING_KP_SLOW             5.0f    /**< 平稳收敛区Kp: 2.5→5, 提高小误差推力, 缩短尾段收敛时间 */
#define HEADING_KI                  0.4f    /**< 积分增益: 0.15→0.4, 加速消除静差, 配合放宽分离阈值 */
#define HEADING_KD_FAST             18.0f   /**< 快速响应区Kd: 12→18, 同步增大保持阻尼比, 防Kp提升后超调 */
#define HEADING_KD_SLOW             8.0f    /**< 平稳收敛区Kd: 5→8, 强化近零点阻尼防稳态振荡    */
#define HEADING_KB                  1.0f    /**< 反算抗饱和增益: 标准值                          */
#define HEADING_DEADBAND            0.5f    /**< 航向死区(°): 1.0→0.5, 提高稳态精度, 死区内硬归零消除残余振荡 */
#define HEADING_OUTPUT_MAX          800.0f  /**< 航向PID最大输出: 保持800                        */
#define HEADING_OUTPUT_RATE_MAX     200.0f  /**< 输出变化率限幅: 100→200, 放开限制让大误差时PID能快速堆出力 */
#define HEADING_INTEGRAL_LIMIT      300.0f  /**< 积分上限: 150→300, 配合提高Ki和放宽分离阈值, 防积分项被截顶 */
#define HEADING_INTEGRAL_SEP        15.0f   /**< 积分分离阈值(°): 3→15, ★核心修改★ 放开大误差时的积分工作 */
#define HEADING_D_FILTER_ALPHA      0.75f   /**< 微分滤波系数: 0.80→0.75, 略降滤波保留D响应速度  */
#define HEADING_SETTLE_ENTER        2.0f    /**< 变增益快速区下界(°): 5→2, 让快速区Kp更早起作用 */
#define HEADING_SETTLE_EXIT         6.0f    /**< 变增益快速区上界(°): 10→6, 缩短过渡区, 5°+误差直接用大Kp */
#define HEADING_DT                  0.01f   /**< 控制周期(s), 10ms                              */
#define CALIB_SAMPLES               100     /**< 陀螺零偏校准采样次数(100 次≈1秒)           */
#define GYRO_DT                     0.05f   /**< 陀螺积分步长(秒), 匹配 50ms 采集数据周期    */
#define YAW_SPEED_SCALE         0.7f    /**< omega→速度环偏移: 0.35→0.7, ★核心修改★ 修正力度翻倍 */
#define YAW_PWM_SCALE           5.0f    /**< omega(脉冲/周期) → PWM修正转换系数 (保留, 速度环模式不使用) */

/* =====================================================================
 *  原地旋转 (Rotate-In-Place) 参数
 *
 *  小车到达位置目标后, 调用 Heading_Rotate(angle) 可原地旋转指定角度
 *  (例如 90°)。旋转期间复用航向PID驱动左右轮差速, 同时旁路位置环
 *  (见 PID.c cascade_step 的旋转分支), 从而消除旋转引起的编码器变化
 *  对位置环的干扰。旋转到位后位置环被重新基准化, 不会试图回退。
 * ===================================================================== */
#define ROTATE_DONE_DEADBAND    1.5f    /**< 旋转到位误差死区(°): |目标航向-当前航向|<此值视为接近到位 */
#define ROTATE_DONE_CYCLES      15      /**< 到位稳定判定周期数(Heading_Update调用周期), 防止穿越误判 */

/* =====================================================================
 *  YAW_SPEED_SCALE 使用说明 (速度环叠加模式):
 *
 *  本宏将航向PID输出的 omega 转换为内环速度PID的 target_speed 偏移量。
 *  偏移量在 cascade_step() 中被叠加到速度目标上, 由速度PID自然跟踪。
 *
 *  转换关系:
 *    yaw_offset = g_omega_pwm × YAW_SPEED_SCALE ∈ 脉冲/周期
 *
 *  物理含义:
 *    航向误差 → heading_pid → omega × YAW_SPEED_SCALE = 左右轮速差
 *    左轮 target -= offset, 右轮 target += offset
 *
 *  数值参考:
 *    内环速度目标范围约 ±480 脉冲/周期 (FUZZY_PWM_MAX_OUT × CASCADE_SPEED_SCALE)
 *    建议航向偏移不超过 ±200 脉冲/周期 (约速度目标的 40%)
 *    g_omega_pwm 满幅 ±800 × 0.7 = ±560 → 偏大但有 OUTPUT_RATE_MAX 限速保护
 *    调小 YAW_SPEED_SCALE → 航向修正更温和, 响应更慢
 *    调大 YAW_SPEED_SCALE → 航向修正更激烈, 可能蛇形振荡
 *
 *  YAW_PWM_SCALE 使用说明 (PWM叠加模式, 保留不删除):
 *
 *  本宏将航向PID输出的omega(脉冲/周期)转换为直接叠加在电机PWM上
 *  的修正量。不干扰串级PID位置环, 响应快。
 *
 *  调参:
 *    蛇形振荡(YAW_PWM_SCALE过大) → 减小
 *    航向修正不到位(偏航持续增大) → 增大
 * ===================================================================== */

/* =====================================================================
 *  静态全局变量
 *
 *  作用域仅限本文件, 外部通过函数接口访问。
 * ===================================================================== */
static float g_heading = 0.0f;          /**< 当前航向角(°), [0°, 360°), 由陀螺Z轴积分得到 */
static float g_gyro_z_offset = 0.0f;    /**< 陀螺Z轴零偏(°/s), Init_IMU660RB 时校准        */
static Heading_PID g_heading_pid;       /**< 航向PID控制器实例                              */
static uint8 g_calibrated = 0;          /**< 校准完成标志: 0=未校准, 1=已校准                */
static float g_omega_pwm = 0.0f;        /**< 航向PID输出omega, 供PWM叠加修正使用             */
static uint8 g_heading_locked = 0;      /**< 航向锁定标志: 0=未锁定, 1=已锁定(使能PWM修正)   */
static float g_ref_heading = 0.0f;      /**< 参考航向角(°), Heading_Lock 时记录              */
static uint8  g_rotating = 0;           /**< 原地旋转进行中标志: 0=否, 1=正在旋转            */
static float  g_rotate_target = 0.0f;   /**< 原地旋转目标航向角(°), [0°,360°)               */
static uint16 g_rotate_done_cnt = 0;    /**< 旋转到位连续周期计数, 达到 ROTATE_DONE_CYCLES 判定完成 */
static uint8  g_yaw_hold = 0;           /**< 航向修正抑制标志: 1=到位附近冻结omega(不影响陀螺积分/旋转) */

/* =====================================================================
 *  内部函数
 * ===================================================================== */

/*
 * @brief  复位航向 PID 内部状态
 * 清零积分累加器和上一周期误差
 * 在 Heading_Lock 时调用, 防止旧航向锁定的 PID 累积状态
 * (如积分项)影响新航向锁定的启动瞬态
 */
static void heading_pid_reset(void)
{
    /* 积分项清零: 避免旧运动的积分残留导致新运动启动时输出偏置 */
    g_heading_pid.integral = 0.0f;
    /* 误差与测量值历史清零: 使微分项首次计算时为 0, 避免启动瞬间微分跳变 */
    g_heading_pid.error_last = 0.0f;
    g_heading_pid.measurement_last = 0.0f;
    /* 微分滤波双级清零: 避免旧噪声残留 */
    g_heading_pid.d_filtered = 0.0f;
    g_heading_pid.d_filtered2 = 0.0f;
    /* 输出历史清零 */
    g_heading_pid.output_last = 0.0f;
}

/**
 * @brief  航向 PID 单步计算
 *
 * 输入航向误差, 输出 omega 修正量。
 *
 * 算法: 位置式 PID
 *   output = Kp × error + Ki × Σerror + Kd × (error - error_last)
 *
 * 航向误差预处理:
 *   将误差归入 [-180°, +180°] 以处理 359° → 0° 的跳变。
 *   例如: ref=10°, current=350° → error = 10-350 = -340°
 *         → 归入 ±180° → -340 + 360 = 20° (正确偏航方向)
 *
 * @param error  航向误差(°)
 *         - 正: 当前航向落后参考(需右转追上)
 *         - 负: 当前航向超前参考(需左转退回)
 *         - 调用前已在 Heading_Update 中归入 ±180°
 *
 * @return float omega 修正量(脉冲/周期)
 *         - 正: 左转修正 (L1/R2 轮加速, L2/R1 轮减速)
 *         - 负: 右转修正 (L1/R2 轮减速, L2/R1 轮加速)
 *         - 范围: [-output_max, +output_max]
 *
 * @note 积分项在 error 持续非零时累积, 用于对抗系统静差(如底盘重心偏置)。
 *       积分限幅 integral_limit 防止 windup。
 */
static float heading_pid_calculate(float error, float measurement)
{
    /* --- 航向误差归入 ±180° ---
     * 陀螺航向为 [0°,360°), 两个角度相减可能产生 -359° ~ +359° 的范围。
     * 归入 ±180° 后, 340° → -20°, 修正方向正确。           */
    if (error > 180.0f)  error -= 360.0f;
    if (error < -180.0f) error += 360.0f;

    float abs_err = (error > 0.0f) ? error : -error;

    /* --- 死区处理 (稳态防抖 + 渐变衰减 + 硬归零) ---
     * 误差在死区内: 冻结积分累积, 微分清零, 输出渐变衰减到0
     * 0.1衰减系数: 比0.2更快归零, 消除死区边缘来回修正的残余振荡
     * 硬归零: |output|<5 时直接置0, 彻底停掉电机微振 */
    if (abs_err < HEADING_DEADBAND) {
        g_heading_pid.error_last = error;
        g_heading_pid.measurement_last = measurement;
        g_heading_pid.d_filtered = 0.0f;
        g_heading_pid.d_filtered2 = 0.0f;
        /* 输出渐变衰减(每周期×0.1), 更快归零 */
        float output_decay = g_heading_pid.output_last * 0.1f;
        /* 硬归零: 输出已很小时直接置0, 消除残余微振 */
        if (output_decay > -5.0f && output_decay < 5.0f) {
            output_decay = 0.0f;
        }
        g_heading_pid.output_last = output_decay;
        return output_decay;
    }

    /* --- 连续变增益 (Continuous Gain Scheduling) ---
     * 用误差大小连续插值 Kp 和 Kd, 彻底消除硬切换跳变。
     * blend=0: 完全平稳区 (|error| ≤ ENTER)
     * blend=1: 完全快速区 (|error| ≥ EXIT)
     * 中间: 线性过渡, Kp/Kd 连续变化无跳变                */
    float blend;
    if (abs_err <= HEADING_SETTLE_ENTER) {
        blend = 0.0f;
    } else if (abs_err >= HEADING_SETTLE_EXIT) {
        blend = 1.0f;
    } else {
        blend = (abs_err - HEADING_SETTLE_ENTER) /
                (HEADING_SETTLE_EXIT - HEADING_SETTLE_ENTER);
    }

    float kp_eff = HEADING_KP_SLOW + blend * (HEADING_KP_FAST - HEADING_KP_SLOW);
    float kd_eff = HEADING_KD_SLOW + blend * (HEADING_KD_FAST - HEADING_KD_SLOW);
    float ki_eff = HEADING_KI;  /* 积分增益全程一致 */

    /* --- P: 比例项 --- */
    float p = kp_eff * error;

    /* --- D: 微分项 (对测量值微分 + 一阶低通滤波) ---
     * 1. 对测量值微分 (Derivative on Measurement):
     *    raw_d = -Kd × (measurement - measurement_last)
     *    避免设定值突变引起微分 kick
     * 2. 单级一阶低通滤波: 时间常数≈8ms (alpha=0.55, T=10ms)
     *    原二阶串联时间常数≈16ms > 振荡周期, D项相位严重滞后反而加剧振荡
     *    改为单级: 相位滞后减半, D项可有效参与阻尼 */
    float measurement_delta = measurement - g_heading_pid.measurement_last;
    float raw_d = -kd_eff * measurement_delta;

    /* 单级低通滤波 */
    g_heading_pid.d_filtered = HEADING_D_FILTER_ALPHA * raw_d +
                               (1.0f - HEADING_D_FILTER_ALPHA) * g_heading_pid.d_filtered;
    float d = g_heading_pid.d_filtered;

    g_heading_pid.error_last = error;
    g_heading_pid.measurement_last = measurement;

    /* --- I: 积分项 (积分分离 + 变速累积 + 反算抗饱和) ---
     * 积分分离: |error| > HEADING_INTEGRAL_SEP(3°) 时完全冻结积分。
     *   这是消除大误差阶段超调的最关键措施:
     *   大误差时只有P+D工作, 响应快且无积分惯性冲过头。
     *   小误差(|error|<3°)时积分恢复, 逐步消除静差。
     * 变速积分:
     *   快速区(blend=1): accel=1, 自然累积
     *   平稳区(blend=0): accel=1.3, 适度加速消静差
     * 反算抗饱和: 输出饱和时将超调量反馈到积分项, 抑制 windup */
    float i = 0.0f;
    /* 变速系数: 在积分分离判断前计算, 供正向积分和反算抗饱和共用 */
    float accel = 1.0f + 0.3f * (1.0f - blend);
    if (abs_err < HEADING_INTEGRAL_SEP) {
        g_heading_pid.integral += error * HEADING_DT * accel;
        if (g_heading_pid.integral >  g_heading_pid.integral_limit)
            g_heading_pid.integral =  g_heading_pid.integral_limit;
        if (g_heading_pid.integral < -g_heading_pid.integral_limit)
            g_heading_pid.integral = -g_heading_pid.integral_limit;
        i = ki_eff * g_heading_pid.integral;
    }
    /* else: |error| >= HEADING_INTEGRAL_SEP, 积分完全冻结, i=0 */

    /* --- 合成输出 --- */
    float output = p + i + d;

    /* --- 输出限幅 --- */
    float saturated_output;
    if (output > g_heading_pid.output_max) {
        saturated_output = g_heading_pid.output_max;
    } else if (output < -g_heading_pid.output_max) {
        saturated_output = -g_heading_pid.output_max;
    } else {
        saturated_output = output;
    }

    /* --- 反算抗饱和: 饱和时将超调量反馈到积分项 ---
     * 使用与正向积分相同的变速系数, 保持算法一致性      */
    if (saturated_output != output) {
        g_heading_pid.integral += HEADING_KB * (saturated_output - output) * HEADING_DT * accel;
        if (g_heading_pid.integral >  g_heading_pid.integral_limit)
            g_heading_pid.integral =  g_heading_pid.integral_limit;
        if (g_heading_pid.integral < -g_heading_pid.integral_limit)
            g_heading_pid.integral = -g_heading_pid.integral_limit;
        /* 重新计算积分项并合成输出 */
        i = ki_eff * g_heading_pid.integral;
        output = p + i + d;
        if (output > g_heading_pid.output_max) output = g_heading_pid.output_max;
        if (output < -g_heading_pid.output_max) output = -g_heading_pid.output_max;
    }

    /* --- 输出变化率限制 (Output Rate Limiting) ---
     * 限制每周期输出最大变化量, 抑制控制信号高频抖动
     * 避免电机/机械系统因PWM突变产生振荡和磨损        */
    float output_delta = output - g_heading_pid.output_last;
    if (output_delta > HEADING_OUTPUT_RATE_MAX) {
        output = g_heading_pid.output_last + HEADING_OUTPUT_RATE_MAX;
    } else if (output_delta < -HEADING_OUTPUT_RATE_MAX) {
        output = g_heading_pid.output_last - HEADING_OUTPUT_RATE_MAX;
    }

    g_heading_pid.output_last = output;
    return output;
}

/* =====================================================================
 *  初始化与航向更新
 * ===================================================================== */

/**
 * @brief  初始化 IMU660RB 模块 (完整流程)
 *
 * 步骤说明:
 *   ① imu660rb_init() — 逐飞底层驱动:
 *      配置 SPI4 引脚 (SCK=C23, MOSI=C22, MISO=C21, CS=C20)
 *      设置陀螺仪量程 ±2000°/s, 加速度计量程 ±8G
 *      开启数字低通滤波器
 *
 *   ② 延时 200ms — 等待陀螺仪 MEMS 传感器上电稳定,
 *      消除上电瞬间的不稳定输出。
 *
 *   ③ 零偏校准 — 采集 CALIB_SAMPLES 次陀螺 Z 轴数据:
 *      小车必须静止在水平面上。
 *      静止时陀螺理论输出为 0°/s, 实际因工艺偏差有固定偏置。
 *      取 100 次平均可有效降低噪声, 得到稳定零偏值。
 *      零偏值存入 g_gyro_z_offset, 后续 IMU660RB_Update 中减去。
 *
 *   ④ 航向角归零 — g_heading = 0°
 *
 *   ⑤ 航向 PID 默认参数 — 写入宏定义值 (HEADING_KP 等)
 *
 *   ⑥ 航向锁定状态 — 初始未锁定, g_omega_pwm=0
 */
void Init_IMU660RB(void)
{
    /* ① 逐飞底层初始化 (SPI 通信 + IMU 寄存器配置) */
    uint8 ret = imu660rb_init();
    if (ret) {
        /* 初始化失败: 通常为 SPI 通信超时 (WHO_AM_I 寄存器读取失败) */
        DEBUG_PRINTF("[IMU] Init FAILED - check SPI wiring and power\n");
        return;
    }
    DEBUG_PRINTF("[IMU] Init OK\n");

    /* ② 等待陀螺仪上电稳定 */
    system_delay_ms(200);

    /* ③ 陀螺 Z 轴零偏校准
     * 算法: 采集 CALIB_SAMPLES 次陀螺 Z 轴数据,
     *       经 transition 转为 °/s, 累加后取平均。
     *       平均值即为静态零偏, 后续每周期从读数中减去。   */
    g_gyro_z_offset = 0.0f;
    for (int i = 0; i < CALIB_SAMPLES; i++) {
        imu660rb_get_gyro();                                       /* 读取原始陀螺数据(更新全局变量) */
        g_gyro_z_offset += imu660rb_gyro_transition(imu660rb_gyro_z); /* 转 °/s 并累加 */
        system_delay_ms(10);                                       /* 10ms 间隔采样 */
    }
    g_gyro_z_offset /= CALIB_SAMPLES;                              /* 取平均 = 零偏 */
    DEBUG_PRINTF("[IMU] Gyro Z offset: %.3f dps\n", g_gyro_z_offset);

    /* ④ 航向角归零 */
    g_heading = 0.0f;
    g_calibrated = 1;                                              /* 校准完成 */

    /* ⑤ 航向 PID 参数 (默认值, 实际运行时连续变增益动态计算) */
    g_heading_pid.Kp = HEADING_KP_FAST;
    g_heading_pid.Ki = HEADING_KI;
    g_heading_pid.Kd = HEADING_KD_FAST;
    g_heading_pid.output_max = HEADING_OUTPUT_MAX;
    g_heading_pid.integral_limit = HEADING_INTEGRAL_LIMIT;
    heading_pid_reset();

    /* ⑥ 航向锁定状态初始化为未锁定 */
    g_heading_locked = 0;
    g_omega_pwm = 0.0f;
    DEBUG_PRINTF("[IMU] Ready\n");
}

/**
 * @brief  更新 IMU 航向角 (每控制周期调用)
 *
 * 航向积分公式:
 *   heading(k) = heading(k-1) + (ω_z_raw - offset) × Δt
 *
 * 其中:
 *   ω_z_raw — 陀螺 Z 轴原始读数, 经 transition 转为 °/s
 *   offset   — 零偏, Init_IMU660RB 时校准
 *   Δt       — GYRO_DT = 0.05s (匹配 50ms 采集周期)
 *
 * 积分误差来源:
 *   ① 零偏残余: 校准后仍有 ±0.5 °/s 以内的残余零偏,
 *      每秒积分误差约 ±0.5°, 数分钟内可接受。
 *   ② 温度漂移: 陀螺零偏随温度变化(约 ±0.1 °/s/°C),
 *      长时间运行后航向逐渐漂移。
 *   ③ 量化噪声: 经过 transition 和低通滤波后影响较小。
 *
 * 本版本暂未融合加速度计/磁力计进行长时间校准,
 * 对于数秒至数分钟的单次直线行走, 精度足够。
 */
void IMU660RB_Update(void)
{
    if (!g_calibrated) return;

    /* 调用逐飞底层函数读取原始陀螺数据 (更新全局变量 imu660rb_gyro_z) */
    imu660rb_get_gyro();

    /* 将原始ADC值转为 °/s, 减去零偏 */
    float gyro_z = imu660rb_gyro_transition(imu660rb_gyro_z);

    /* 积分: 角度增量 = 角速度 × 时间步长 */
    g_heading += gyro_z * GYRO_DT;
    // printf("%f\n", g_heading); 

    /* 航向角归入 [0°, 360°), 保持角度范围一致性 */
    if (g_heading >= 360.0f) 
    {
        g_heading -= 360.0f;
    }
    if (g_heading < 0.0f)    
    {
        g_heading += 360.0f;
    }
}

/**
 * @brief  获取当前航向角
 *
 * @return float 当前航向角 (°), 范围 [0, 360)
 *         - 0° = 车头在 Init_IMU660RB 或 Reset_Heading 时的方向
 *         - 90° = 顺时针右转 90°
 *         - 180° = 掉头
 *         - 270° = 顺时针右转 270° (即逆时针 90°)
 */
float IMU660RB_Get_Heading(void)
{
    return g_heading;
}

/**
 * @brief  重置航向角为 0°
 *
 * 将内部航向 g_heading 设为 0, 零偏和PID参数不受影响。
 * 常用于在已知方向上建立新参考系。
 */
void IMU660RB_Reset_Heading(void)
{
    g_heading = 0.0f;
}

/* =====================================================================
 *  航向锁定 API — Lock/Unlock/Update
 * ===================================================================== */

/**
 * @brief  锁定当前航向为参考方向, 使能 PWM 航向修正
 *
 * 记录初始化完成后 g_gyro_z_offset 作为 g_ref_heading,
 * 复位航向 PID 状态, 设置锁定标志。
 *
 * 调用后:
 *   Heading_Update() 每周期计算航向误差 → PID → g_omega_pwm
 *   IMU660RB_Apply_Yaw_Correction() 在 PWM 层面叠加修正
 *
 * 小车将自动保持当前航向行驶, 直到 Heading_Unlock() 被调用。
 */
void Heading_Lock(void)
{
    g_ref_heading = g_gyro_z_offset;//不修改
    heading_pid_reset();
    g_heading_locked = 1;
}

/**
 * @brief  解除航向锁定, 停止 PWM 航向修正
 *
 * 清除锁定标志, g_omega_pwm 归零。
 * 调用后 IMU660RB_Apply_Yaw_Correction() 退化为
 * 直接输出串级PID计算的PWM, 无航向修正叠加。
 */
void Heading_Unlock(void)
{
    g_heading_locked = 0;
    g_omega_pwm = 0.0f;
    g_rotating = 0;           /* 解除锁定同时取消任何进行中的旋转 */
    g_rotate_done_cnt = 0;
    g_yaw_hold = 0;           /* 兜底清除航向修正抑制, 防止残留影响后续普通模式 */
}

/**
 * @brief  查询当前航向是否处于锁定状态
 * @return uint8  1 = 已锁定 (航向修正使能); 0 = 未锁定
 */
uint8 Heading_Is_Locked(void)
{
    return g_heading_locked;
}

/**
 * @brief  设置/解除航向修正抑制 (到位停稳专用)
 *
 * 背景: 小车接近段目标、本应停稳时, 航向 PID 输出 omega 仍在持续
 * 微调四轮速度目标, 反复把轮子位置误差推出停稳容差, 导致到位判据
 * (SegmentReached 的 s_nearCount) 反复清零、单段耗时 2s~13s 不定。
 *
 * 行为 (仅普通锁定模式生效):
 *   on=1: Heading_Update() 冻结 omega=0 并复位航向PID历史,
 *         让位置环安静收敛; 解除后 omega 由 0 渐增, 平滑恢复
 *         (与 Heading_Rotate 启动时的 heading_pid_reset 先例一致)。
 *   on=0: 恢复正常航向修正。
 *
 * 安全性:
 *   - 不影响陀螺积分: g_heading 由 Timer2 中断的 IMU660RB_Update()
 *     持续积分, 抑制期间产生的航向偏差在解除后仍会被修正, 不丢失。
 *   - 不影响原地旋转: g_rotating=1 时抑制自动失效(旋转必须靠 omega 差速)。
 *   - Heading_Unlock() 会自动清除本标志, 防止残留。
 *
 * 调用方: SBF_GridMove_Update (四轮误差都进停稳容差时置 1, 离开时清 0)。
 */
void Heading_Suppress(uint8 on)
{
    g_yaw_hold = (on != 0) ? 1u : 0u;
}

/**
 * @brief  启动原地旋转, 旋转指定角度后停止 (非阻塞)
 *
 * 以当前航向为基准, 设定旋转目标航向 = 当前航向 + angle_deg, 并进入
 * 旋转模式。此后每个控制周期:
 *   ① Heading_Update() 以旋转目标航向为基准计算航向PID → g_omega_pwm
 *   ② PID.c 的 cascade_step 检测到 IMU660RB_Is_Rotating()=1, 旁路位置环,
 *      仅用航向PID输出驱动左右轮差速, 实现原地旋转
 *   ③ 航向误差进入死区并稳定后, Heading_Update 判定旋转完成, 自动:
 *        - 退出旋转模式, 以新朝向继续保持航向
 *        - 重新基准化位置环(清编码器累计与目标), 消除旋转引起的
 *          编码器变化对位置环的干扰, 防止位置环把角度"纠"回去
 *
 * 典型用法 (到位后原地右转90°):
 * @code
 *     Car_Forward(40960);          // 前进到 40960 脉冲
 *     Heading_Lock();
 *     // ... Motor_Task 循环中等待到位 (Fuzzy_PID_Is_Locked 全部为真) ...
 *     Heading_Rotate(90.0f);       // 原地右转 90°, 期间位置环不干扰
 *     // ... 继续 Motor_Task 循环, 旋转完成后自动以新朝向保持 ...
 * @endcode
 *
 * @param angle_deg 旋转角度(°), 符号与 g_heading 增长方向一致:
 *                  正值 → 航向角增大方向旋转 (俯视顺时针 / 右转)
 *                  负值 → 航向角减小方向旋转 (俯视逆时针 / 左转)
 *
 * @note 本函数为非阻塞调用, 仅设置旋转目标后立即返回。
 *       实际旋转由 Motor_Task 的周期性 Heading_Update + Cascade_PID_Calculate
 *       完成。可用 IMU660RB_Is_Rotating() 查询旋转是否仍在进行。
 * @note 必须在 Init_IMU660RB() 完成校准后调用。
 */
void Heading_Rotate(float angle_deg)
{
    /* 目标航向 = 当前航向 + 旋转角, 归入 [0°,360°) */
    g_rotate_target = g_heading + angle_deg;
    while (g_rotate_target >= 360.0f) g_rotate_target -= 360.0f;
    while (g_rotate_target <  0.0f)   g_rotate_target += 360.0f;

    g_rotate_done_cnt = 0;
    g_rotating = 1;
    g_heading_locked = 1;        /* 旋转复用航向PID, 必须使能锁定 */
    heading_pid_reset();         /* 清积分/微分历史, 旋转从干净状态启动, omega 由0渐增 */

    /* 解除位置环死区锁定:
     * 小车到位后位置环 db_active=1, Cascade_PID_Drive_Motor 会因锁定强制
     * 内环输出与电机PWM归零, 阻断旋转差速。旋转期间不再调用
     * Fuzzy_PID_Calculate, 故 Force_Unlock 后 db_active 保持 0,
     * 旋转差速可正常驱动电机。*/
    Fuzzy_PID_Force_Unlock(0xFF);
}

/**
 * @brief  查询原地旋转是否正在进行
 *
 * @return uint8  1 = 正在旋转 (位置环被旁路)
 *                0 = 未旋转 (正常位置/航向控制)
 *
 * 供 PID.c 的 cascade_step 判断是否旁路位置环, 也可在应用层用于
 * 等待旋转完成:
 * @code
 *     Heading_Rotate(90.0f);
 *     while (IMU660RB_Is_Rotating()) {
 *         // Motor_Task 周期持续执行控制
 *         vTaskDelay(pdMS_TO_TICKS(10));
 *     }
 * @endcode
 */
uint8 IMU660RB_Is_Rotating(void)
{
    return g_rotating;
}

/**
 * @brief  航向更新与 PID 计算 (每 10ms 控制周期调用)
 *
 * 替代原 StraightCtrl_Update(), 在 Motor_Task 中
 * 于 Cascade_PID_Calculate() 之前调用。
 *
 * 执行流程:
 *   ① IMU660RB_Update() — 读陀螺 Z 轴, 积分更新航向角
 *   ② 若 g_heading_locked=1:
 *        计算航向误差 = ref_heading - current_heading
 *        航向 PID → g_omega_pwm
 *      否则:
 *        g_omega_pwm = 0 (无修正)
 *
 * @note g_omega_pwm 后续由 IMU660RB_Apply_Yaw_Correction()
 *       在 PWM 层面叠加到串级PID内环输出上。
 */
void Heading_Update(void)
{
    if (g_heading_locked)
    {
        /* ── 到位停稳抑制: 四轮已贴近段目标时冻结航向修正 ──
         * omega 清零 + PID 历史复位, 让位置环安静收敛进停稳容差;
         * 解除后 omega 由 0 渐增(同 Heading_Rotate 先例), 平滑恢复。
         * g_heading 积分在 Timer2 中断持续进行, 偏差不丢失。
         * !g_rotating: 原地旋转必须靠 omega 差速, 抑制绝不生效。 */
        if (g_yaw_hold && !g_rotating)
        {
            g_omega_pwm = 0.0f;
            heading_pid_reset();
            return;
        }

        /* 误差参考航向:
         *   旋转模式(g_rotating=1) — 以旋转目标航向 g_rotate_target 为基准,
         *                            航向PID自动驱动左右轮差速完成旋转。
         *   普通模式             — 以锁定参考航向 g_ref_heading 为基准, 保持朝向。*/
        float reference = g_rotating ? g_rotate_target : g_ref_heading;

        /* 航向误差 = 当前航向 - 参考航向, 并归入 [-180°, +180°]
         * 处理 0°/360° 边界跨越:
         *   例: ref=320°, current=350° → error=30° (右转30°即可对齐)
         *   例: ref=10°,  current=350° → error=340° → 归入 -20° (左转20°)
         *   例: ref=350°, current=10°  → error=-340° → 归入 +20° (右转20°) */
        float heading_error = g_heading - reference;
        if (heading_error > 180.0f)  heading_error -= 360.0f;
        if (heading_error < -180.0f) heading_error += 360.0f;

        g_omega_pwm = heading_pid_calculate(heading_error, g_heading);

        /* ── 旋转到位判定与收尾 ───────────────────────────────────────
         * 旋转期间位置环被旁路(见 PID.c cascade_step 旋转分支), 编码器
         * 持续累积变化但不进入位置环。当航向误差进入死区并连续稳定
         * ROTATE_DONE_CYCLES 个周期, 判定旋转完成, 执行收尾:
         *   ① 清旋转标志, 恢复普通航向锁定(保持新朝向)
         *   ② 参考航向更新为旋转目标 → 之后以旋转后的新朝向保持
         *   ③ 重新基准化位置环: Cascade_PID_Clear_Position 清零编码器累计
         *      与位置目标, 使位置环以"旋转后的当前位姿"为新零点,
         *      ★ 这是消除旋转引起编码器变化干扰位置环的关键 ★ —
         *      否则解除旋转旁路后, 位置环会发现编码器偏离旧目标而反向
         *      驱动, 把刚转好的角度又"纠"回去。
         *   ④ 复位航向PID历史, 平滑切回保持模式。*/
        if (g_rotating)
        {
            float abs_err = (heading_error > 0.0f) ? heading_error : -heading_error;
            if (abs_err < ROTATE_DONE_DEADBAND)
            {
                g_rotate_done_cnt++;
                if (g_rotate_done_cnt >= ROTATE_DONE_CYCLES)
                {
                    g_rotating = 0;
                    g_rotate_done_cnt = 0;
                    g_ref_heading = g_rotate_target;   /* 新朝向作为保持基准 */
                    Cascade_PID_Clear_Position(0xFF);  /* 位置环重新基准化(关键) */
                    heading_pid_reset();               /* 清PID历史, 平滑切回保持 */
                }
            }
            else
            {
                g_rotate_done_cnt = 0;  /* 误差离开死区, 重新计数 */
            }
        }

        /* ================================================================
         *  调试打印 — 选择一组取消注释，其余保持注释
         *
         *  VOFA+ 使用: 波特率115200，协议"简单字符串"，换行触发帧
         *  通道命名: 软件左侧 I0 I1 I2 ... 从上到下对应打印顺序
         * ================================================================ */

        /* ── 组A: 航向环四要素（最常用，调航向PID时使用）──────────────
         *  I0=参考航向(°)  I1=当前航向(°)  I2=航向误差(°)  I3=PID输出(omega)
         *  观察要点: I1跟踪I0→收敛正常; I2趋近0→稳态好; I3幅值→修正力度  */
        // printf("%.3f,%.3f,%.3f,%.3f\n",
        //     g_ref_heading, g_heading, heading_error, g_omega_pwm);

        /* ── 组B: 航向环 + 速度转换（调 YAW_SPEED_SCALE 时使用）─────────
         *  I0=航向误差(°)  I1=omega_pwm(PID原始)  I2=yaw_offset(速度单位)
         *  观察要点: I1与I2比例即YAW_SPEED_SCALE; I2过大→蛇形; 过小→修正无力 */
        // uart4_printf("%.3f,%.3f,%.3f\n",
        //     heading_error, g_omega_pwm, g_omega_pwm * 0.65f); /* 0.65f=YAW_SPEED_SCALE */
    }
    else
    {
        g_omega_pwm = 0.0f;
    }
}

/**
 * @brief  获取航向修正的角速度偏移量 (速度环叠加用)
 *
 * 在 Heading_Update() 中每周期由航向PID计算 g_omega_pwm,
 * 本函数将其乘以 YAW_SPEED_SCALE 转换为内环速度PID可用的目标速度偏移。
 *
 * 调用方 (PID.c 的 cascade_step) 负责按通道施加正确的符号:
 *   左轮(L1/L2): inner->target_speed -= yaw_offset
 *   右轮(R1/R2): inner->target_speed += yaw_offset
 *
 * @return float 速度偏移量 (脉冲/控制周期)
 *         - 正值: 左转修正 (左轮减速, 右轮加速)
 *         - 负值: 右转修正 (左轮加速, 右轮减速)
 *         - 0.0:  航向未锁定, 无修正
 */
float IMU660RB_Get_Yaw_Offset(void)
{
    if (!g_heading_locked) return 0.0f;
    return g_omega_pwm * YAW_SPEED_SCALE;
}

/* =====================================================================
 *  IMU660RB_Apply_Yaw_Correction — 电机驱动函数 (速度环叠加模式)
 *
 *  功能:
 *    在 Cascade_PID_Calculate() 完成 (航向修正在速度环层面已叠加) 后,
 *    读取各电机内环速度PID的输出PWM值并直接写入电机驱动。
 *    不再在PWM层面额外叠加航向修正。
 *
 *  调用位置:
 *    必须在 Cascade_PID_Calculate(0xFF) 之后、vTaskDelay 之前调用。
 *
 *  当 g_heading_locked=0 时:
 *    IMU660RB_Get_Yaw_Offset() 返回 0, 退化为纯位置串级PID控制。
 * 
  ===================================================================== */
void IMU660RB_Apply_Yaw_Correction(void)
{
    if (!g_calibrated) 
    {
        return;
    }

    /* 航向修正已在 Cascade_PID_Calculate() 内部速度环层面完成,
     * 此处仅读取内环PWM输出并驱动电机 */

    int32 pwm_l1 = (int32)Cascade_PID_Get_Inner_Output(CASCADE_CH_L1);
    int32 pwm_l2 = (int32)Cascade_PID_Get_Inner_Output(CASCADE_CH_L2);
    int32 pwm_r1 = (int32)Cascade_PID_Get_Inner_Output(CASCADE_CH_R1);
    int32 pwm_r2 = (int32)Cascade_PID_Get_Inner_Output(CASCADE_CH_R2);

    /* PWM幅值限幅 [-8000, 8000], 保护电机驱动器 */
    #define PWM_CLAMP(v)  do { \
        if ((v) >  8000) (v) =  8000; \
        if ((v) < -8000) (v) = -8000; \
    } while(0)

    PWM_CLAMP(pwm_l1);
    PWM_CLAMP(pwm_l2);
    PWM_CLAMP(pwm_r1);
    PWM_CLAMP(pwm_r2);

    #undef PWM_CLAMP

    /* 写入电机驱动 */
    Motor_Set(MOTOR_L1_DIR, PWM_CH1_L1, pwm_l1);
    Motor_Set(MOTOR_L2_DIR, PWM_CH3_L2, pwm_l2);
    Motor_Set(MOTOR_R1_DIR, PWM_CH2_R1, pwm_r1);
    Motor_Set(MOTOR_R2_DIR, PWM_CH4_R2, pwm_r2);

    /* ── 组C: 四轮实际PWM输出（调速度内环 或 观察轮速均衡性时使用）────
     *  I0=L1_PWM  I1=L2_PWM  I2=R1_PWM  I3=R2_PWM  (范围±8000)
     *  观察要点: 四轮在直线行走时应基本一致; L/R差值大→航向偏转; 前/后差值大→前后不均衡
     *  注意: 与组A同时激活会导致串口数据翻倍，建议二选一 */
    // uart4_printf("%d,%d,%d,%d\n", pwm_l1, pwm_l2, pwm_r1, pwm_r2);
}
