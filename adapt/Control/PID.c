/**
 * @file  PID.c
 * @brief 级联PID控制器实现 — 外环模糊位置PID + 内环速度PID
 *
 * ─────────────────────────────────────────────────────────────────
 *  控制结构 (每路电机独立):
 *
 *   目标位置 [脉冲数]
 *        │
 *        ▼
 *   ┌─────────────────────────────────────────────────────────┐
 *   │ 外环: 模糊位置PID  (Fuzzy_Pid.c / Fuzzy_Pid.h)          │
 *   │   输入: target_position, actual_position (编码器累计)   │
 *   │   算法: 模糊规则整定 Kp/Kd + 条件积分 + 前馈 + 死区锁存 │
 *   │   输出: 目标速度原始值 ∈ [-FUZZY_PWM_MAX_OUT, +...]     │
 *   └─────────────────────────────────────────────────────────┘
 *        │  × CASCADE_SPEED_SCALE  (外环输出 → 内环速度目标)
 *        ▼
 *   目标速度 [脉冲/控制周期]
 *        │
 *        ▼
 *   ┌─────────────────────────────────────────────────────────┐
 *   │ 内环: 速度PID  (Speed_PID.c / Speed_PID.h)              │
 *   │   输入: target_speed, actual_speed (Encoder_Current)    │
 *   │   算法: 增量式 PID + 误差滤波 + 输出限幅               │
 *   │   输出: PWM ∈ [-8000, +8000]                           │
 *   └─────────────────────────────────────────────────────────┘
 *        │
 *        ▼
 *   Motor_Set() → 方向GPIO + PWM占空比 → RC380电机
 * ─────────────────────────────────────────────────────────────────
 *
 *  标准调用顺序 (定时中断，推荐周期 5~20 ms):
 *
 *    void pit0_isr(void)
 *    {
 *        Encoder_Speed_PID_Update();      // ① 先更新编码器
 *        Cascade_PID_Calculate(0xFF);     // ② 再执行级联PID (外环→内环)
 *        Cascade_PID_Drive_All_Motor();   // ③ 最后驱动电机
 *    }
 *
 * ─────────────────────────────────────────────────────────────────
 *  关键参数调整指引:
 *
 *  CASCADE_SPEED_SCALE — 外环输出到内环目标速度的缩放系数
 *    外环最大输出 = FUZZY_PWM_MAX_OUT = 1000
 *    内环目标速度单位 = Encoder_Current (脉冲/周期)
 *    scale = 0.5 → 外环满幅时内环目标速度 ±500 脉冲/周期
 *    若实际电机在满PWM时 Encoder_Current 峰值约 ±N:
 *      推荐 scale = N / FUZZY_PWM_MAX_OUT
 *
 *  内环速度PID参数 (cas_spid_Lx 初始值):
 *    Kp 过小 → 速度响应慢，跟踪外环命令迟滞
 *    Kp 过大 → 速度振荡，影响位置精度
 *    Ki 过大 → 低速积分饱和，导致超调
 *    Kd 适当 → 抑制速度突变，配合编码器噪声调整
 *
 *  外环模糊位置PID参数请参见 Fuzzy_Pid.h 中的调参指引。
 * ─────────────────────────────────────────────────────────────────
 */

#include "PID.h"
#include "Encoder.h"
#include "Motor.h"
#include "PWM.h"
#include "IMU660RB.h"

/* =====================================================================
 *  级联比例系数  [v8: 1.0 → 0.3]
 *
 *  将外环位置PID输出 (量纲: 等效PWM强度, ±FUZZY_PWM_MAX_OUT=±1000)
 *  转换为内环速度PID的目标速度 (量纲: 脉冲/控制周期, 与 Encoder_Current 一致)
 *
 *  v8 改为 0.3 的理由:
 *    旧版 1.0 表示外环满输出时内环目标速度 1000 脉冲/周期,
 *    远超 RC380 + 1024线编码器实际可达速度(约 200~500),
 *    导致内环误差永远很大、PWM 长期饱和,这是上电瞬间冲到最大的
 *    根因之一。0.3 为保守值,实测时:
 *      固定 PWM=8000 单方向跑,记录 Encoder_Current 峰值 N
 *      令 CASCADE_SPEED_SCALE = N / FUZZY_PWM_MAX_OUT = N / 1000
 * ===================================================================== */
#define CASCADE_SPEED_SCALE 0.3f

/* =====================================================================
 *  外部变量声明
 *
 *  Encoder_Current_Lx/Rx 定义于 Encoder.c，由 Encoder_Speed_PID_Update()
 *  每周期写入，代表本周期编码器脉冲增量，即当前实际速度。
 * ===================================================================== */
extern int16 Encoder_Current_L1;
extern int16 Encoder_Current_L2;
extern int16 Encoder_Current_R1;
extern int16 Encoder_Current_R2;

extern Fuzzy_Sync_Stop_State sync_stop;

/* =====================================================================
 *  内环速度PID实例 (级联专用，与 Speed_PID.c 中的全局实例相互独立)
 *
 *  output_dead_zone 设为 0:
 *    外环位置PID已内置死区锁存机制 (FUZZY_DB_ENTER/EXIT)，当位置到位时
 *    外环输出为 0，内环目标速度自然趋零。若内环再加大死区，会导致
 *    小速度指令无法执行，影响位置精度。
 *
 *  integral_limit:
 *    限制增量式PID的输出累积上限，防止积分饱和。
 * ===================================================================== */
static Speed_PID cas_spid_L1 = {
    .Kp = 2.0f, .Ki = 0.05f, .Kd = 1.5f, /* [v8] Ki: 0.15→0.05 (级联架构内环不需强 I) */
    .target_speed = 0.0f,
    .Pwm_Max_Out = 8000.0f,
    .integral_sum = 0.0f,
    .integral_limit = 10000.0f,
    .output_dead_zone = 0.0f,
    .actual_speed_filt = 0.0f,      /* [v8] */
    .actual_speed_filt_last = 0.0f, /* [v8] */
    .actual_speed_filt_p2 = 0.0f,   /* [v8] */
    .first_cycle = 1,               /* [v8] 上电首周期跳过输出 */
    .zero_target_count = 0,         /* [v9] */
    .output_decay_rate = 80.0f,     /* [v9] 静默衰减速率(PWM/周期) */
    .zero_target_threshold = 0.15f  /* [v10: 0.5→0.15] 避免吞噬外环小修正 */
};

static Speed_PID cas_spid_L2 = {
    .Kp = 2.0f, .Ki = 0.05f, .Kd = 1.5f, /* [v8] */
    .target_speed = 0.0f,
    .Pwm_Max_Out = 8000.0f,
    .integral_sum = 0.0f,
    .integral_limit = 10000.0f,
    .output_dead_zone = 0.0f,
    .actual_speed_filt = 0.0f,
    .actual_speed_filt_last = 0.0f,
    .actual_speed_filt_p2 = 0.0f,
    .first_cycle = 1,
    .zero_target_count = 0,        /* [v9] */
    .output_decay_rate = 80.0f,    /* [v9] */
    .zero_target_threshold = 0.15f /* [v9] */
};

static Speed_PID cas_spid_R1 = {
    .Kp = 2.0f, .Ki = 0.05f, .Kd = 1.5f, /* [v8] */
    .target_speed = 0.0f,
    .Pwm_Max_Out = 8000.0f,
    .integral_sum = 0.0f,
    .integral_limit = 10000.0f,
    .output_dead_zone = 0.0f,
    .actual_speed_filt = 0.0f,
    .actual_speed_filt_last = 0.0f,
    .actual_speed_filt_p2 = 0.0f,
    .first_cycle = 1,
    .zero_target_count = 0,        /* [v9] */
    .output_decay_rate = 80.0f,    /* [v9] */
    .zero_target_threshold = 0.15f /* [v9] */
};

static Speed_PID cas_spid_R2 = {
    .Kp = 2.0f, .Ki = 0.05f, .Kd = 1.5f, /* [v8] */
    .target_speed = 0.0f,
    .Pwm_Max_Out = 8000.0f,
    .integral_sum = 0.0f,
    .integral_limit = 10000.0f,
    .output_dead_zone = 0.0f,
    .actual_speed_filt = 0.0f,
    .actual_speed_filt_last = 0.0f,
    .actual_speed_filt_p2 = 0.0f,
    .first_cycle = 1,
    .zero_target_count = 0,        /* [v9] */
    .output_decay_rate = 80.0f,    /* [v9] */
    .zero_target_threshold = 0.15f /* [v9] */
};

static Speed_PID *get_inner_pid(uint8 id)
{
    if (id == CASCADE_CH_L1)
        return &cas_spid_L1;
    else if (id == CASCADE_CH_L2)
        return &cas_spid_L2;
    else if (id == CASCADE_CH_R1)
        return &cas_spid_R1;
    else if (id == CASCADE_CH_R2)
        return &cas_spid_R2;
    return NULL;
}

static int16 get_actual_speed(uint8 id)
{
    if (id == CASCADE_CH_L1)
        return Encoder_Current_L1;
    else if (id == CASCADE_CH_L2)
        return Encoder_Current_L2;
    else if (id == CASCADE_CH_R1)
        return Encoder_Current_R1;
    else if (id == CASCADE_CH_R2)
        return Encoder_Current_R2;
    return 0;
}

/**
 * @brief 重置单个内环速度PID的误差历史和输出
 *
 * 在设置新的位置目标或系统复位时调用，防止历史积分/误差
 * 在下次运动开始时造成PWM突跳。
 *
 * @param pid 目标速度PID实例指针
 */
static void reset_inner_pid(Speed_PID *pid)
{
    pid->target_speed = 0.0f;
    pid->Actual_speed = 0.0f;
    pid->error_current = 0.0f;
    pid->error_last = 0.0f;
    pid->error_prev2 = 0.0f;
    pid->output = 0.0f;
    pid->integral_sum = 0.0f;

    /* [v8] 重置速度滤波状态和首周期标志:
     *   每次 reset (含 Set_Target/Clear_Position) 都视为"重新开始",
     *   下一周期作为首周期跳过输出,保证不会产生突变 PWM */
    pid->actual_speed_filt = 0.0f;
    pid->actual_speed_filt_last = 0.0f;
    pid->actual_speed_filt_p2 = 0.0f;
    pid->first_cycle = 1;

    /* [v9] 重置零目标计数器,保留 decay_rate 和 threshold (调参参数) */
    pid->zero_target_count = 0;
}

/**
 * @brief 单通道级联计算核心
 *
 * 执行流程:
 *   ① 调用外环模糊位置PID (Fuzzy_PID_Calculate)，内部自动从编码器
 *      读取 actual_position，并经模糊推理输出 output
 *   ② 外环输出 × CASCADE_SPEED_SCALE → 内环目标速度
 *   ③ 读取当前实际速度 (Encoder_Current_Lx)
 *   ④ 内环速度PID计算 (Speed_PID_Calculate)，输出最终PWM
 *
 * @param id          电机通道
 * @param inner       对应的内环速度PID实例
 * @param actual_spd  当前实际速度 (脉冲/控制周期)
 */
static void cascade_step(uint8 id, Speed_PID *inner, int16 actual_spd)
{
    /* ──────────────────────────────────────────────────────────────────
     * 原地旋转模式 (Rotate-In-Place) — 旁路位置环
     *
     * 当 IMU660RB_Is_Rotating()=1 时, 小车正在执行 Heading_Rotate() 的
     * 原地旋转, 此处直接旁路外环位置PID:
     *   ① 不调用 Fuzzy_PID_Calculate — 旋转期间左右轮反向运动使编码器
     *      持续变化, 若让位置环参与, 它会把这些变化误判为"偏离目标"并
     *      反向驱动, 干扰旋转 (这正是要消除的位置环干扰)。
     *   ② 平移目标速度置 0, 仅叠加航向PID的旋转差速:
     *        左轮(L1/L2): target_speed = -yaw_offset
     *        右轮(R1/R2): target_speed = +yaw_offset
     *      (Heading_Update 已以旋转目标航向为基准计算 g_omega_pwm)
     *   ③ 由内环速度PID跟踪该差速目标, 驱动小车原地旋转。
     *
     * 旋转到位后 (Heading_Update 内判定), 退出旋转模式并调用
     * Cascade_PID_Clear_Position 重新基准化位置环, 编码器累积清零,
     * 位置环以旋转后的当前位姿为新零点, 不会回退角度。
     * ──────────────────────────────────────────────────────────────────*/
    if (IMU660RB_Is_Rotating())
    {
        float rot_offset = IMU660RB_Get_Yaw_Offset();
        if (id == CASCADE_CH_L1 || id == CASCADE_CH_L2)
        {
            inner->target_speed = -rot_offset;
        }
        else  /* CASCADE_CH_R1, CASCADE_CH_R2 */
        {
            inner->target_speed =  rot_offset;
        }

        Speed_PID_Calculate(inner, (float)actual_spd);
        return;
    }

    /* ① 外环: 模糊位置PID计算 */
    Fuzzy_PID_Calculate(id);

    /* ──────────────────────────────────────────────────────────────────
     * [v11] 死区硬切断: 外环位置环锁定 → 整条链路熄火
     *
     *   设计理由 (v10 实测教训):
     *     v10 在内环用"软静默"机制(target_speed 接近0时衰减 output),
     *     但级联架构下外环对小残差(±100~400脉冲)持续输出 ±300~1000,
     *     这些非零指令进入内环后,无法被内环静默机制识别,
     *     最终 PWM 长期残留 ±300 左右,电机持续消耗能量,
     *     位置稳态偏差也无法收敛到位。
     *
     *   v11 改用"硬切断":
     *     外环 db_active=1 时,内环目标速度直接置 0,output 也直接置 0,
     *     不再做任何 PID 计算。配合 FUZZY_DB_ENTER=40 的更宽容差,
     *     系统一旦进入 ±40 脉冲范围,PWM 立即归 0,电机彻底熄火。
     *
     *   只要外环 |e| 仍 > FUZZY_DB_EXIT(80脉冲),db_active=0,
     *   会自动重新激活整条链路开始追踪 → 不影响响应能力。
     * ──────────────────────────────────────────────────────────────────*/
    if (Fuzzy_PID_Is_Locked(id))
    {
        inner->target_speed = 0.0f;
        inner->output = 0.0f;     /* 强制清零内环输出 */
        inner->error_last = 0.0f; /* 锁住误差历史,解锁瞬间不产生跳变 */
        inner->error_prev2 = 0.0f;
        inner->error_current = 0.0f;
        inner->actual_speed_filt_last = inner->actual_speed_filt;
        inner->actual_speed_filt_p2 = inner->actual_speed_filt;

        return; /* 跳过内环 PID 计算 */
    }

    /* ② 外环输出转换为内环目标速度
     *    Fuzzy_PID_Get_Output().speed_out ∈ [-FUZZY_PWM_MAX_OUT, +FUZZY_PWM_MAX_OUT]
     *    × CASCADE_SPEED_SCALE → 脉冲/周期目标速度 */
    float outer_output = Fuzzy_PID_Get_Output(id).speed_out;
    inner->target_speed = outer_output * CASCADE_SPEED_SCALE;

    /* ──────────────────────────────────────────────────────────────────
     * 航向修正叠加 (速度环层面)
     *
     * 航向PID输出通过 IMU660RB_Get_Yaw_Offset() 转换为速度目标偏移量,
     * 叠加到内环速度PID的 target_speed 上:
     *   左轮(L1/L2): target_speed -= yaw_offset  (左转时减速)
     *   右轮(R1/R2): target_speed += yaw_offset  (左转时加速)
     *
     * 解耦原理:
     *   位置环输出 — 平移分量 (四轮同速)
     *   航向环输出 — 旋转分量 (左右轮差速)
     *   两者在麦轮运动学中数学正交, 叠加后互不干扰。
     *
     *   当位置环锁定 (Fuzzy_PID_Is_Locked) 时, cascade_step 提前 return,
     *   航向修正也随之停止, 不影响位置精度。
     * ──────────────────────────────────────────────────────────────────*/
    float yaw_offset = IMU660RB_Get_Yaw_Offset();
    if (id == CASCADE_CH_L1 || id == CASCADE_CH_L2)
    {
        inner->target_speed -= yaw_offset;
    }
    else  /* CASCADE_CH_R1, CASCADE_CH_R2 */
    {
        inner->target_speed += yaw_offset;
    }

    /* ③ 内环: 速度PID计算 */
    Speed_PID_Calculate(inner, (float)actual_spd);
}

/* =====================================================================
 *  公开接口实现
 * ===================================================================== */

/**
 * @brief 初始化级联PID控制器 (外环 + 内环)
 *
 * ① 调用 Fuzzy_PID_Init() 初始化全部4路外环模糊位置PID
 * ② 重置全部4路内环速度PID的误差状态
 *
 * 调用要求: 必须在 Motor_Init()、Encoder_Init()、MyPWM_Init() 之后调用。
 */
void Cascade_PID_Init(void)
{
    /* [v12] 上电首先强制所有 PWM=0,防止驱动器/PWM寄存器上电默认值导致瞬时输出。
     *   这一步必须在任何PID计算之前执行。 */
    Motor_Set(MOTOR_L1_DIR, PWM_CH1_L1, 0);
    Motor_Set(MOTOR_L2_DIR, PWM_CH3_L2, 0);
    Motor_Set(MOTOR_R1_DIR, PWM_CH2_R1, 0);
    Motor_Set(MOTOR_R2_DIR, PWM_CH4_R2, 0);

    /* 外环: 模糊位置PID初始化 */
    Fuzzy_PID_Init();

    /* 内环: 速度PID状态清零 (Kp/Ki/Kd 已在声明时写入，无需重设) */
    reset_inner_pid(&cas_spid_L1);
    reset_inner_pid(&cas_spid_L2);
    reset_inner_pid(&cas_spid_R1);
    reset_inner_pid(&cas_spid_R2);
}

/* 设置指定电机的目标位置 (绝对脉冲数)*/
void Cascade_PID_Set_Target(uint8 id, int32 target_pos)
{
    /* 外环目标设置 (含微分冲击抑制) */
    Fuzzy_PID_Set_Target(id, target_pos);

    /* 内环状态重置: 避免旧误差历史在新目标段产生初始脉冲 */
    Speed_PID *inner = get_inner_pid(id);
    if (inner != NULL)
    {
        reset_inner_pid(inner);
    }
}

/**
 * @brief 清零指定电机的位置计数器及全部PID内部状态
 *
 * 外环: 调用 Clear_Motor_Position()，清零编码器累计值和外环误差历史
 * 内环: 调用 reset_inner_pid()，清零速度误差历史和输出
 *
 * @param id 电机通道 或 0xFF (清零全部4路)
 *
 * 注意: 清零后 target_position 不变，需重新调用 Cascade_PID_Set_Target()。
 */
void Cascade_PID_Clear_Position(uint8 id)
{
    /* 外环位置清零 */
    Clear_Motor_Position(id);

    /* 内环状态清零 */
    if (id == CASCADE_CH_L1 || id == 0xFF)
        reset_inner_pid(&cas_spid_L1);
    if (id == CASCADE_CH_L2 || id == 0xFF)
        reset_inner_pid(&cas_spid_L2);
    if (id == CASCADE_CH_R1 || id == 0xFF)
        reset_inner_pid(&cas_spid_R1);
    if (id == CASCADE_CH_R2 || id == 0xFF)
        reset_inner_pid(&cas_spid_R2);
}

/**
 * @brief 级联PID主计算函数，必须在定时中断中周期调用
 *
 * 对每个选中通道依次执行 cascade_step():
 *   外环模糊位置PID → 目标速度 → 内环速度PID → 存入 cas_spid_Lx.output
 *
 * 计算结果通过 Cascade_PID_Drive_Motor() 或 Cascade_PID_Get_Inner_Output()
 * 获取和使用。
 *
 * @param id 电机通道 (CASCADE_CH_L1/L2/R1/R2) 或 0xFF (全部4路)
 *
 * 注意: 必须在 Encoder_Speed_PID_Update() 之后调用，否则读到上周期旧值。
 */
void Cascade_PID_Calculate(uint8 id)
{
    if (id == CASCADE_CH_L1 || id == 0xFF)
        cascade_step(CASCADE_CH_L1, &cas_spid_L1, Encoder_Current_L1);

    if (id == CASCADE_CH_L2 || id == 0xFF)
        cascade_step(CASCADE_CH_L2, &cas_spid_L2, Encoder_Current_L2);

    if (id == CASCADE_CH_R1 || id == 0xFF)
        cascade_step(CASCADE_CH_R1, &cas_spid_R1, Encoder_Current_R1);

    if (id == CASCADE_CH_R2 || id == 0xFF)
        cascade_step(CASCADE_CH_R2, &cas_spid_R2, Encoder_Current_R2);
}

/**
 * @brief 获取指定通道内环速度PID的最新输出 (不触发重新计算)
 *
 * @param id 电机通道 (CASCADE_CH_L1/L2/R1/R2)
 * @return   float PWM输出值，范围 [-8000, +8000]
 *           正值=正转，负值=反转。传入无效 id 返回 0.0f。
 */
float Cascade_PID_Get_Inner_Output(uint8 id)
{
    Speed_PID *inner = get_inner_pid(id);
    if (inner == NULL)
        return 0.0f;
    return inner->output;
}

/**
 * @brief 将内环PID输出写入单路电机 (方向GPIO + PWM)
 *
 * 读取 cas_spid_Lx.output，调用 Motor_Set():
 *   output > 0 → 方向引脚置高(正转) + PWM = output
 *   output < 0 → 方向引脚置低(反转) + PWM = |output|
 *   output = 0 → PWM = 0，电机停止
 *
 * @param id 电机通道 (CASCADE_CH_L1/L2/R1/R2)
 *
 * 注意: 必须在本周期 Cascade_PID_Calculate() 之后调用。
 */
void Cascade_PID_Drive_Motor(uint8 id)
{
    /* 当前通道到位(死区锁定): 该通道输出0, 不影响其他未到位通道。
     * 原版调用 Cascade_PID_Clear_Position(0xFF) 会清除全部通道,
     * 导致第一个到位的轮子强制停止所有轮子 —— 此为设计Bug已修复。
     * 全局统一停车由 sync_stop.all_locked (四轮都进死区) 机制负责。 */
    int32 pwm;
    Speed_PID *inner = get_inner_pid(id);
    if (Fuzzy_PID_Is_Locked(id))
    {
        if (inner != NULL) inner->output = 0.0f;
        pwm = 0;
    }
    else
    {
        pwm = (int32)Cascade_PID_Get_Inner_Output(id);
    }

    if (id == CASCADE_CH_L1)
    {
        Motor_Set(MOTOR_L1_DIR, PWM_CH1_L1, pwm);
    }
    else if (id == CASCADE_CH_L2)
    {
        Motor_Set(MOTOR_L2_DIR, PWM_CH3_L2, pwm);
    }
    else if (id == CASCADE_CH_R1)
    {
        Motor_Set(MOTOR_R1_DIR, PWM_CH2_R1, pwm);
    }
    else if (id == CASCADE_CH_R2)
    {
        Motor_Set(MOTOR_R2_DIR, PWM_CH4_R2, pwm);
    }
}

/**
 * @brief 驱动全部4路电机 (4次 Cascade_PID_Drive_Motor 的简化封装)
 *
 * 依次读取内环速度PID输出并写入各电机驱动器。
 * 必须在 Cascade_PID_Calculate(0xFF) 之后调用。
 */
void Cascade_PID_Drive_All_Motor(void)
{
    Cascade_PID_Drive_Motor(CASCADE_CH_L1);
    Cascade_PID_Drive_Motor(CASCADE_CH_L2);
    Cascade_PID_Drive_Motor(CASCADE_CH_R1);
    Cascade_PID_Drive_Motor(CASCADE_CH_R2);
}
