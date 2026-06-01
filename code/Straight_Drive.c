#if 0
/**
 * @file  Straight_Drive.c
 * @brief 麦克纳姆车精准直线定点行驶 — 双模式实现
 *
 * ═══════════════════════════════════════════════════════════════
 *  并联模式核心数学推导
 * ═══════════════════════════════════════════════════════════════
 *
 *  O型麦克纳姆轮逆运动学 (已在 Motor.c 中验证):
 *    V_L1 = vy - vx - omega   (左前轮)
 *    V_R1 = vy + vx + omega   (右前轮)
 *    V_L2 = vy + vx - omega   (左后轮)
 *    V_R2 = vy - vx + omega   (右后轮)
 *
 *  正运动学 (从轮速推导体速, 用于从编码器提取轴分量):
 *    vy = ( L1 + R1 + L2 + R2) / 4   ← 四轮平均 = 前向位移
 *    vx = (-L1 + R1 + L2 - R2) / 4   ← 对角差   = 横向位移
 *   omega= (-L1 + R1 - L2 + R2) / 4  ← 另一对角差 = 偏航 (IMU更精确)
 *
 *  正交性证明:
 *    改变 vy 时: L1=L2=R1=R2 → lat_pos = (-V+V+V-V)/4 = 0 ✓
 *    改变 vx 时: L1=R2=-V,R1=L2=+V → fwd_pos = (-V+V+V-V)/4 = 0 ✓
 *    三轴完全解耦, 互不干扰
 *
 *  侧偏修正逻辑:
 *    小车向右漂移(vx>0): L1减少，R1增加，L2增加，R2减少
 *    lat_pos = (-L1+R1+L2-R2)/4 > 0  → 检测到右偏
 *    横向误差 e_vx = 0 - lat_pos < 0  → 产生负vx指令
 *    负vx叠加到逆运动学: L1=-vx>0更大，R1=+vx<0更小
 *    → 修正向左 → 回到直线路径 ✓
 */

#include "Straight_Drive.h"
#include "PID.h"
#include "Fuzzy_Pid.h"
#include "Speed_PID.h"
#include "IMU660RB.h"
#include "Encoder.h"
#include "Motor.h"
#include "PWM.h"
#include "UART.h"    /* uart4_printf 调试打印 */
#include <math.h>

/* =====================================================================
 *  外部变量声明
 * ===================================================================== */
/* 编码器累计位置 (由 Encoder_Speed_PID_Update 每周期更新) */
extern int32 Ecoder_Total_L1;
extern int32 Ecoder_Total_L2;
extern int32 Ecoder_Total_R1;
extern int32 Ecoder_Total_R2;

/* 编码器当前速度 (脉冲/控制周期) */
extern int16 Encoder_Current_L1;
extern int16 Encoder_Current_L2;
extern int16 Encoder_Current_R1;
extern int16 Encoder_Current_R2;

/* 并联模式专用内环速度PID实例 (与级联模式的 cas_spid_Lx 相互独立) */
extern Speed_PID Speed_PID_L1;
extern Speed_PID Speed_PID_L2;
extern Speed_PID Speed_PID_R1;
extern Speed_PID Speed_PID_R2;

/* =====================================================================
 *  模块静态变量
 * ===================================================================== */
static StraightMode_t   g_mode            = STRAIGHT_MODE_PARALLEL;
static StraightDir_t    g_dir             = STRAIGHT_DIR_FORWARD;
static StraightState_t  g_state           = STRAIGHT_IDLE;
static int32            g_target_counts   = 0;  /**< 已含符号: BACKWARD为负, RIGHT为负 */
static uint8            g_done_hold_count = 0;

/* 主轴位置PID状态 (前进/后退时=前向轴; 左移/右移时=横向轴) */
static float g_pri_error_last  = 0.0f;
static float g_pri_integral    = 0.0f;

/* 副轴稳定PI状态 (主轴对面的轴, 稳定在0附近) */
static float g_sec_integral    = 0.0f;

/* 诊断信息缓存 (供 Get_Info 读取) */
static float g_diag_vy    = 0.0f;
static float g_diag_vx    = 0.0f;
static float g_diag_omega = 0.0f;
static float g_diag_fwd_error = 0.0f;
static float g_diag_lat_error = 0.0f;

/* =====================================================================
 *  通用内部函数
 * ===================================================================== */

static void hard_stop(void)
{
    Motor_Set(MOTOR_L1_DIR, PWM_CH1_L1, 0);
    Motor_Set(MOTOR_L2_DIR, PWM_CH3_L2, 0);
    Motor_Set(MOTOR_R1_DIR, PWM_CH2_R1, 0);
    Motor_Set(MOTOR_R2_DIR, PWM_CH4_R2, 0);
}

static float clampf(float v, float lo, float hi)
{
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}

/* =====================================================================
 *  级联模式 (CASCADE) 内部函数
 * ===================================================================== */

static uint8 cascade_all_locked(void)
{
    return Fuzzy_PID_Is_Locked(CASCADE_CH_L1) &&
           Fuzzy_PID_Is_Locked(CASCADE_CH_L2) &&
           Fuzzy_PID_Is_Locked(CASCADE_CH_R1) &&
           Fuzzy_PID_Is_Locked(CASCADE_CH_R2);
}

/**
 * @brief  级联模式更新: 四轮独立位置环 + IMU航向叠加
 *
 * 使用现有 Cascade_PID_Calculate (模糊PD外环 + 速度内环)，
 * 航向修正通过 cascade_step 内部叠加到速度目标上。
 *
 * 局限: 无横向漂移检测和修正能力。
 */
static void update_cascade(void)
{
    Encoder_Speed_PID_Update();
    Heading_Update();
    Cascade_PID_Calculate(0xFF);
    IMU660RB_Apply_Yaw_Correction();

    if (cascade_all_locked()) 
    {
        g_done_hold_count++;
        if (g_done_hold_count >= STRAIGHT_DONE_HOLD_CYCLES) 
        {
            hard_stop();
            Heading_Unlock();
            g_state = STRAIGHT_DONE;
        }
    } 
    else 
    {
        g_done_hold_count = 0;
    }
}

/* =====================================================================
 *  并联模式 (PARALLEL) 内部函数
 * ===================================================================== */

/**
 * @brief  麦克纳姆正运动学: 从编码器累计计数提取前向位移
 * pos_vy = (L1 + R1 + L2 + R2) / 4
 */
static int32 get_fwd_pos(void)
{
    return (Ecoder_Total_L1 + Ecoder_Total_R1 +
            Ecoder_Total_L2 + Ecoder_Total_R2) / 4;
}

/**
 * @brief  麦克纳姆正运动学: 从编码器累计计数提取横向位移
 * pos_vx = (-L1 + R1 + L2 - R2) / 4
 *
 * 推导: 纯右移(vx>0)时: L1=-vx,R1=+vx,L2=+vx,R2=-vx
 *   pos_vx = (-(-vx)+vx+vx-(-vx))/4 = 4vx/4 = vx > 0 (右偏为正) ✓
 *
 * 正交验证: 纯前进(vy>0)时: L1=R1=L2=R2=vy
 *   pos_vx = (-vy+vy+vy-vy)/4 = 0 (前进不产生横向计数) ✓
 */
static int32 get_lat_pos(void)
{
    return (-Ecoder_Total_L1 + Ecoder_Total_R1 +
             Ecoder_Total_L2 - Ecoder_Total_R2) / 4;
}

/**
 * @brief  主轴位置PID — 双向通用 (前/后/左/右四方向复用)
 *
 * 与原 compute_vy 的区别: 支持正负双向误差
 *   error > 0: 目标在正方向, 输出正值 (向正方向驱动)
 *   error < 0: 目标在负方向, 输出负值 (向负方向驱动)
 *
 * 算法: 双向PID + 近目标积分 + 最小驱动 (两方向均有)
 *
 * @param error         主轴误差 = target - actual_pos (含符号)
 * @param p_error_last  [in/out] 上周期误差指针 (D项使用)
 * @param p_integral    [in/out] 积分累加器指针
 * @return  速度指令 ∈ [-FWD_VY_MAX, +FWD_VY_MAX]
 */
static float compute_axis_pid(float error, float *p_error_last, float *p_integral)
{
    float d_err = error - *p_error_last;
    *p_error_last = error;

    float abs_err = error > 0.0f ? error : -error;

    /* 积分: 仅在接近目标时累积 (防大误差段windup) */
    if (abs_err < (float)FWD_I_RANGE) {
        *p_integral += error;
        float i_max = FWD_VY_MAX / FWD_KI;
        *p_integral = clampf(*p_integral, -i_max, i_max);
    } else {
        /* 离目标较远时缓慢衰减积分, 防止方向切换时积分反冲 */
        *p_integral *= 0.95f;
    }

    float output = FWD_KP * error + FWD_KD * d_err + FWD_KI * (*p_integral);
    output = clampf(output, -FWD_VY_MAX, FWD_VY_MAX);

    /* 最小驱动保证 (正负方向均有效), 防止临近目标时电机因输出太小而失速 */
    if (abs_err > (float)FWD_DONE_COUNTS) {
        if (output > 0.0f && output <  FWD_VY_MIN) output =  FWD_VY_MIN;
        if (output < 0.0f && output > -FWD_VY_MIN) output = -FWD_VY_MIN;
    }

    return output;
}

/**
 * @brief  副轴稳定PI — 保持正交轴位移趋近0
 *
 * 前进/后退时: 副轴 = 横向 (防止侧偏)
 * 左移/右移时: 副轴 = 前向 (防止前后漂移)
 *
 * 输出幅值限制较小, 不干扰主轴运动。
 *
 * @param error      副轴误差 = 0 - actual_pos (正值=偏向负方向, 需正向修正)
 * @param p_integral [in/out] 积分累加器指针
 * @return  稳定速度指令 ∈ [-LAT_VX_MAX, +LAT_VX_MAX]
 */
static float compute_stabilizer(float error, float *p_integral)
{
    *p_integral += error;
    *p_integral = clampf(*p_integral, -LAT_I_LIMIT, LAT_I_LIMIT);

    float output = LAT_KP * error + LAT_KI * (*p_integral);
    return clampf(output, -LAT_VX_MAX, LAT_VX_MAX);
}

/**
 * @brief  重置并联模式专用内环速度PID (防止上次运动残留影响新启动)
 */
static void reset_parallel_speed_pids(void)
{
    Speed_PID *pids[4] = {&Speed_PID_L1, &Speed_PID_L2,
                          &Speed_PID_R1, &Speed_PID_R2};
    for (int i = 0; i < 4; i++) {
        pids[i]->target_speed           = 0.0f;
        pids[i]->output                 = 0.0f;
        pids[i]->error_last             = 0.0f;
        pids[i]->error_prev2            = 0.0f;
        pids[i]->error_current          = 0.0f;
        pids[i]->actual_speed_filt      = 0.0f;
        pids[i]->actual_speed_filt_last = 0.0f;
        pids[i]->actual_speed_filt_p2   = 0.0f;
        pids[i]->integral_sum           = 0.0f;
        pids[i]->zero_target_count      = 0;
        pids[i]->first_cycle            = 1;
    }
}

/**
 * @brief  并联模式更新 — 完整三轴控制周期
 *
 *  ① 编码器更新 (Encoder_Speed_PID_Update)
 *  ② IMU航向更新 (Heading_Update)
 *  ③ 读取三轴反馈值: fwd_pos, lat_pos, heading
 *  ④ 并联三路控制器:
 *       vy   = 前向位置PID(target - fwd_pos)
 *       vx   = 横向修正PI (0 - lat_pos)
 *       omega = IMU航向PID输出 (由 Heading_Update 计算)
 *  ⑤ 麦克纳姆逆运动学合成各轮目标速度:
 *       L1 = vy - vx - omega
 *       R1 = vy + vx + omega
 *       L2 = vy + vx - omega
 *       R2 = vy - vx + omega
 *  ⑥ 内环速度PID (Speed_PID_Calculate)
 *  ⑦ 电机驱动 (Motor_Set)
 *  ⑧ 到位检测: |fwd_error| < FWD_DONE_COUNTS 持续 N 周期
 */
static void update_parallel(void)
{
    /* ── ① 编码器更新 ─────────────────────────────────────────── */
    Encoder_Speed_PID_Update();

    /* ── ② IMU航向更新 ───────────────────────────────────────────
     * 内部: IMU660RB_Update → g_heading 积分更新
     *       heading_pid_calculate → g_omega_pwm 航向修正量
     * 后续通过 IMU660RB_Get_Yaw_Offset() 读取 omega */
    Heading_Update();

    /* ── ③ 读取编码器两轴位移 ──────────────────────────────────── */
    int32 fwd_pos = get_fwd_pos();
    int32 lat_pos = get_lat_pos();

    /* ── ④ 主轴/副轴分配 ───────────────────────────────────────────
     * 前进/后退: 主轴=前向(fwd), 副轴=横向(lat)稳定在0
     * 左移/右移: 主轴=横向(lat), 副轴=前向(fwd)稳定在0
     *
     * g_target_counts 含符号: FORWARD=+counts, BACKWARD=-counts,
     *                          LEFT=+counts, RIGHT=-counts          */
    uint8 fwd_is_primary = (g_dir == STRAIGHT_DIR_FORWARD ||
                            g_dir == STRAIGHT_DIR_BACKWARD);

    float primary_error, secondary_error;
    if (fwd_is_primary) {
        primary_error   = (float)(g_target_counts - fwd_pos);  /* 前向: 正=还未到 */
        secondary_error = (float)(0 - lat_pos);                /* 横向: 保持在0  */
    } else {
        primary_error   = (float)(g_target_counts - lat_pos);  /* 横向: 含符号  */
        secondary_error = (float)(0 - fwd_pos);                /* 前向: 保持在0  */
    }

    g_diag_fwd_error = fwd_is_primary ? primary_error   : secondary_error;
    g_diag_lat_error = fwd_is_primary ? secondary_error : primary_error;

    /* ── ⑤ 到位检测 (仅检查主轴误差) ─────────────────────────────
     * 在驱动前判断: 若主轴已到位则停车, 不再施加控制输出 */
    float abs_pri = primary_error > 0.0f ? primary_error : -primary_error;
    uint8 in_deadband = (abs_pri < (float)FWD_DONE_COUNTS);
    if (in_deadband) {
        g_done_hold_count++;
        if (g_done_hold_count >= STRAIGHT_DONE_HOLD_CYCLES) {
            hard_stop();
            Heading_Unlock();
            g_state = STRAIGHT_DONE;
            return;
        }
    } else {
        g_done_hold_count = 0;
    }

    /* ── ⑥ 并联三路控制器 ─────────────────────────────────────────
     *  主轴速度: 双向PID (FWD_KP/KD/KI), 到位死区内强制为0防止蠕动
     *  副轴速度: 稳定PI (LAT_KP/KI), 保持副轴位移趋近0
     *  omega:    IMU航向PID输出, 四方向均使用航向锁定              */
    float primary_v   = in_deadband ? 0.0f :
                        compute_axis_pid(primary_error,
                                         &g_pri_error_last, &g_pri_integral);
    float secondary_v = compute_stabilizer(secondary_error, &g_sec_integral);
    float omega       = IMU660RB_Get_Yaw_Offset();

    float vy, vx;
    if (fwd_is_primary) {
        vy = primary_v;    /* 前进/后退: 主轴=vy */
        vx = secondary_v;  /* 稳定横向 */
    } else {
        vx = primary_v;    /* 左移/右移: 主轴=vx */
        vy = secondary_v;  /* 稳定前向 */
    }

    g_diag_vy    = vy;
    g_diag_vx    = vx;
    g_diag_omega = omega;

    /* ── 调试打印 (选择一组取消注释) ─────────────────────────────
     * 组D: 主轴位置跟踪 | 组E: 副轴稳定 | 组F: 三轴综合           */
    // uart4_printf("%d,%d,%.1f,%.1f\n", g_target_counts,
    //     fwd_is_primary ? fwd_pos : lat_pos, primary_error, primary_v); /* 组D */
    // uart4_printf("%d,%.1f,%.1f\n",
    //     fwd_is_primary ? lat_pos : fwd_pos, secondary_error, secondary_v); /* 组E */
    // uart4_printf("%.1f,%.1f,%.1f,%.1f\n", vy, vx, omega, primary_error); /* 组F */

    /* ── ⑦ 麦克纳姆逆运动学: 三轴→四轮目标速度 ──────────────────
     *   L1 = vy - vx - omega   R1 = vy + vx + omega
     *   L2 = vy + vx - omega   R2 = vy - vx + omega
     *
     * 物理含义:
     *   vy>0: 四轮同向等速前进
     *   vx>0: 对角轮差速, 产生右向平移
     *   omega>0: 左轮减速/右轮加速, 产生顺时针偏转修正
     */
    float spd_L1 = vy - vx - omega;
    float spd_R1 = vy + vx + omega;
    float spd_L2 = vy + vx - omega;
    float spd_R2 = vy - vx + omega;

    /* ── ⑦ 内环速度PID: 追踪合成目标速度 ───────────────────────
     * 增量式PID:  output(k) = output(k-1) + ΔP + ΔI + ΔD
     * 速度反馈: Encoder_Current_Lx (脉冲/周期)
     */
    Speed_PID_L1.target_speed = spd_L1;
    Speed_PID_L2.target_speed = spd_L2;
    Speed_PID_R1.target_speed = spd_R1;
    Speed_PID_R2.target_speed = spd_R2;

    Speed_PID_Calculate(&Speed_PID_L1, (float)Encoder_Current_L1);
    Speed_PID_Calculate(&Speed_PID_L2, (float)Encoder_Current_L2);
    Speed_PID_Calculate(&Speed_PID_R1, (float)Encoder_Current_R1);
    Speed_PID_Calculate(&Speed_PID_R2, (float)Encoder_Current_R2);

    /* ── ⑧ 驱动电机 ─────────────────────────────────────────────
     * PWM输出已在 Speed_PID_Calculate 内部限幅到 ±Pwm_Max_Out
     */
    Motor_Set(MOTOR_L1_DIR, PWM_CH1_L1, (int32)Speed_PID_L1.output);
    Motor_Set(MOTOR_L2_DIR, PWM_CH3_L2, (int32)Speed_PID_L2.output);
    Motor_Set(MOTOR_R1_DIR, PWM_CH2_R1, (int32)Speed_PID_R1.output);
    Motor_Set(MOTOR_R2_DIR, PWM_CH4_R2, (int32)Speed_PID_R2.output);
}

/* =====================================================================
 *  公开接口实现
 * ===================================================================== */

void Straight_Drive_Init(void)
{
    g_mode            = STRAIGHT_MODE_PARALLEL;
    g_dir             = STRAIGHT_DIR_FORWARD;
    g_state           = STRAIGHT_IDLE;
    g_target_counts   = 0;
    g_done_hold_count = 0;
    g_pri_error_last  = 0.0f;
    g_pri_integral    = 0.0f;
    g_sec_integral    = 0.0f;
    g_diag_vy = g_diag_vx = g_diag_omega = 0.0f;
    g_diag_fwd_error = g_diag_lat_error = 0.0f;
}

/**
 * @brief  四方向通用启动接口
 *
 * @param counts  行驶距离的编码器计数 (始终为正整数)
 * @param dir     行驶方向 (FORWARD/BACKWARD/RIGHT/LEFT)
 * @param mode    控制模式 (推荐 STRAIGHT_MODE_PARALLEL)
 *
 * 内部符号映射:
 *   FORWARD:  g_target = +counts (fwd_pos 追踪正值)
 *   BACKWARD: g_target = -counts (fwd_pos 追踪负值)
 *   RIGHT:    g_target = -counts (lat_pos 追踪负值，因右移lat变负)
 *   LEFT:     g_target = +counts (lat_pos 追踪正值)
 */
void Straight_Drive_Start_Dir(int32 counts, StraightDir_t dir, StraightMode_t mode)
{
    g_mode = mode;
    g_dir  = dir;
    g_done_hold_count = 0;

    /* 根据方向确定目标符号 */
    switch (dir) {
        case STRAIGHT_DIR_FORWARD:  g_target_counts = +counts; break;
        case STRAIGHT_DIR_BACKWARD: g_target_counts = -counts; break;
        case STRAIGHT_DIR_RIGHT:    g_target_counts = -counts; break; /* lat目标为负 */
        case STRAIGHT_DIR_LEFT:     g_target_counts = +counts; break;
        default:                    g_target_counts = +counts; break;
    }

    /* D项预置为满误差, 防止首周期微分冲击 */
    g_pri_error_last = (float)g_target_counts;
    g_pri_integral   = 0.0f;
    g_sec_integral   = 0.0f;

    /* 清零编码器累计值和外环PID状态 */
    Cascade_PID_Clear_Position(0xFF);

    if (mode == STRAIGHT_MODE_CASCADE) {
        /* 级联模式仅支持前向, 四轮同目标 */
        int32 cas_target = (dir == STRAIGHT_DIR_BACKWARD) ? -counts : counts;
        Cascade_PID_Set_Target(CASCADE_CH_L1, cas_target);
        Cascade_PID_Set_Target(CASCADE_CH_L2, cas_target);
        Cascade_PID_Set_Target(CASCADE_CH_R1, cas_target);
        Cascade_PID_Set_Target(CASCADE_CH_R2, cas_target);
    } else {
        reset_parallel_speed_pids();
    }

    Heading_Lock();
    g_state = STRAIGHT_RUNNING;
}

/**
 * @brief  启动前进 (向后兼容旧接口)
 * 等价于 Straight_Drive_Start_Dir(target_counts, STRAIGHT_DIR_FORWARD, mode)
 */
void Straight_Drive_Start(int32 target_counts, StraightMode_t mode)
{
    Straight_Drive_Start_Dir(target_counts, STRAIGHT_DIR_FORWARD, mode);
}

void Straight_Drive_Update(void)
{
    if (g_state != STRAIGHT_RUNNING) return;

    if (g_mode == STRAIGHT_MODE_CASCADE) {
        update_cascade();
    } else {
        update_parallel();
    }
}

uint8 Straight_Drive_Is_Done(void)
{
    return (g_state == STRAIGHT_DONE) ? 1u : 0u;
}

StraightState_t Straight_Drive_Get_State(void)
{
    return g_state;
}

void Straight_Drive_Get_Info(StraightDriveInfo_t *info)
{
    if (info == NULL) return;
    info->mode           = g_mode;
    info->state          = g_state;
    info->target_counts  = g_target_counts;
    info->fwd_pos        = get_fwd_pos();
    info->lat_pos        = get_lat_pos();
    info->fwd_error      = g_diag_fwd_error;
    info->lat_error      = g_diag_lat_error;
    info->vy             = g_diag_vy;
    info->vx             = g_diag_vx;
    info->omega          = g_diag_omega;
    info->done_hold_count = g_done_hold_count;
}

#endif /* 0 */