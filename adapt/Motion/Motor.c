
#include "Motor.h"
#include "PWM.h"
#include "PID.h"
#include "Speed_PID.h"       /* 调试航向环时使用 */
#include "IMU660RB.h"        /* Heading_Lock / Heading_Unlock 航向锁定 */
#include "Fuzzy_Pid.h"       /* sync_stop.all_locked 四轮同步进死区标志 */

extern Speed_PID Speed_PID_L1, Speed_PID_L2, Speed_PID_R1, Speed_PID_R2; // 用于调式航向环使用

/* =====================================================================
 *  底层航向自动锁定逻辑 (无需上层手动调用 Heading_Lock/Unlock):
 *    ① Mecanum_Move 收到非零运动指令(开始运动) → 若当前未锁定则 Heading_Lock()
 *    ② 四轮全部进入位置死区 (sync_stop.all_locked=1, 小车停稳)
 *       → Motor_Heading_AutoUpdate() 调用 Heading_Unlock() 解除锁定
 *
 *  锁定状态直接读取 Heading_Is_Locked() (IMU 模块真实标志), 不再维护独立
 *  状态变量, 因此与 SBF 等上层自行调用 Heading_Lock/Unlock 天然同步, 不会失步。
 * ===================================================================== */

/*********************************************************************************************************************
 * 函数名称: Motor_Init
 * 函数功能: 初始化4个电机的方向控制GPIO引脚
 * 参数说明: 无
 * 返回值:   无
 *
 * 说明:
 *   将 L1/L2/R1/R2 四个电机的 DIR 引脚初始化为推挽输出, 默认低电平 (停止状态)。
 *   调用此函数前必须先完成系统时钟初始化。
 ********************************************************************************************************************/
void Motor_Init(void)
{
    gpio_init(MOTOR_L1_DIR, GPO, 0, GPO_PUSH_PULL);
    gpio_init(MOTOR_L2_DIR, GPO, 0, GPO_PUSH_PULL);
    gpio_init(MOTOR_R1_DIR, GPO, 0, GPO_PUSH_PULL);
    gpio_init(MOTOR_R2_DIR, GPO, 0, GPO_PUSH_PULL);
}

/*********************************************************************************************************************
 * 函数名称: Motor_Set
 * 函数功能: 设置单个电机的转速和方向
 ********************************************************************************************************************/
void Motor_Set(gpio_pin_enum dir_pin, pwm_channel_enum pwm_pin, int32 pwm)
{
    if (pwm > 0)
    {
        gpio_set_level(dir_pin, 1);
        pwm_set_duty(pwm_pin, (uint32)pwm);
    }
    else if (pwm < 0)
    {
        gpio_set_level(dir_pin, 0);
        pwm_set_duty(pwm_pin, (uint32)(-pwm));
    }
    else
    {
        /* pwm == 0: 仅关闭 PWM，不改变方向引脚状态 */
        pwm_set_duty(pwm_pin, 0);
    }
}

/*********************************************************************************************************************
 * 函数名称: Mecanum_Move
 * 函数功能: 麦克纳姆轮全向运动控制 (核心函数)
 *
 *  参数均为目标位置的编码器脉冲数（非速度）:
 *    target_vx    = 横向目标位移 (脉冲), 正值=左移, 负值=右移
 *    target_vy    = 前向目标位移 (脉冲), 正值=前进, 负值=后退
 *    target_omega = 旋转目标位移 (脉冲), 正值=逆时针, 负值=顺时针
 *
 *  内部通过 Cascade_PID_Set_Target 设置各轮位置目标,
 *  由 Motor_Task 10ms 周期的 Cascade_PID_Calculate 闭环执行。
 *
 *  运动学公式 (麦克纳姆轮逆运动学, O型安装):
 *    L1 = vy - vx - omega    (左前轮)
 *    R1 = vy + vx + omega    (右前轮)
 *    L2 = vy + vx - omega    (左后轮)
 *    R2 = vy - vx + omega    (右后轮)
 ********************************************************************************************************************/
void Mecanum_Move(int32 target_vx, int32 target_vy, int32 target_omega)
{
    /* ==================== 底层航向自动锁定 (开始运动一次) ==================== */
    /* 收到非零运动指令视为"开始运动": 若当前尚未锁定, 立即以当前航向为基准
     * 锁定一次, 使小车在本段运动中自动保持直线/朝向。
     * 解锁由 Motor_Heading_AutoUpdate() 在小车停稳进死区后完成。 */
    if ((target_vx != 0 || target_vy != 0 || target_omega != 0) && !Heading_Is_Locked())
    {
        Heading_Lock();
    }

    /* ==================== 逆运动学计算 (O型安装) ==================== */
    int32 pos_L1 = target_vy - target_vx - target_omega; /* 左前轮 */
    int32 pos_R1 = target_vy + target_vx + target_omega; /* 右前轮 */
    int32 pos_L2 = target_vy + target_vx - target_omega; /* 左后轮 */
    int32 pos_R2 = target_vy - target_vx + target_omega; /* 右后轮 */

    // /* ==================== 等比例缩放 ==================== */
    // /* 找到四个轮速的绝对值最大值 */
    // int32 abs_L1 = (speed_L1 >= 0) ? speed_L1 : -speed_L1;
    // int32 abs_R1 = (speed_R1 >= 0) ? speed_R1 : -speed_R1;
    // int32 abs_L2 = (speed_L2 >= 0) ? speed_L2 : -speed_L2;
    // int32 abs_R2 = (speed_R2 >= 0) ? speed_R2 : -speed_R2;

    // int32 max_speed = abs_L1;
    // if (abs_R1 > max_speed) max_speed = abs_R1;
    // if (abs_L2 > max_speed) max_speed = abs_L2;
    // if (abs_R2 > max_speed) max_speed = abs_R2;

    /* ==================== 设置各轮位置目标 ==================== */
    Cascade_PID_Set_Target(CASCADE_CH_L1, pos_L1);
    Cascade_PID_Set_Target(CASCADE_CH_L2, pos_L2);
    Cascade_PID_Set_Target(CASCADE_CH_R1, pos_R1);
    Cascade_PID_Set_Target(CASCADE_CH_R2, pos_R2);
}

/*********************************************************************************************************************
 * 函数名称: Motor_Stop
 * 函数功能: 紧急停车, 所有电机PWM置零
 * 参数说明: 无
 * 返回值:   无
 ********************************************************************************************************************/
void Motor_Stop(void)
{
    Mecanum_Move(0, 0, 0);
}

/*********************************************************************************************************************
 * 函数名称: Motor_Heading_AutoUpdate
 * 函数功能: 底层航向自动锁定管理 (每个控制周期调用一次)
 *
 * 说明:
 *   与 Mecanum_Move 的自动锁定配套使用, 完成"停下来后进入死区就解锁"的逻辑。
 *   当四轮全部进入位置死区 (sync_stop.all_locked=1, 小车已停稳) 且当前处于
 *   航向锁定状态时, 调用 Heading_Unlock() 解除航向锁定。解锁后 Heading_Is_Locked()
 *   返回 0, 使下一次 Mecanum_Move 运动可重新触发 Heading_Lock()。
 *
 *   必须在 Motor_Task 的 10ms 控制周期中调用 (在 Cascade_PID_Calculate 之后),
 *   以便 sync_stop.all_locked 已被本周期的模糊位置PID更新。
 *
 *   ★ 必须排除原地旋转 (IMU660RB_Is_Rotating):
 *     Heading_Rotate() 同样在底层置 g_heading_locked=1 锁定航向, 而旋转期间
 *     cascade_step 旁路位置环、不调用 Fuzzy_PID_Calculate, sync_stop.all_locked
 *     保持旋转前的旧值(常为1)。若不排除, 旋转一启动就会被本函数误解锁,
 *     连带 g_rotating 被清零、旋转中止。旋转完成后 g_rotating=0, 小车停稳进
 *     死区时才允许正常解锁。
 ********************************************************************************************************************/
void Motor_Heading_AutoUpdate(void)
{
    if (Heading_Is_Locked() && sync_stop.all_locked && !IMU660RB_Is_Rotating())
    {
        Heading_Unlock();
    }
}

/*********************************************************************************************************************
 * 函数名称: Car_Forward
 * 函数功能: 前进 (目标编码器脉冲数)
 * 参数说明: pulses = 正向位移目标 (编码器脉冲, 正值)
 *          内部调用 Mecanum_Move → Cascade_PID_Set_Target
 ********************************************************************************************************************/
void Car_Forward(int32 pulses)
{
    Mecanum_Move(0, pulses, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_Backward
 * 函数功能: 后退 (目标编码器脉冲数)
 ********************************************************************************************************************/
void Car_Backward(int32 pulses)
{
    Mecanum_Move(0, -pulses, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_Right
 * 函数功能: 纯右平移 (目标编码器脉冲数)
 * 车头方向不变, 整车右移
 ********************************************************************************************************************/
void Car_Right(int32 pulses)
{
    Mecanum_Move(-pulses, 0, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_Left
 * 函数功能: 纯左平移 (目标编码器脉冲数)
 * 车头方向不变, 整车左移
 ********************************************************************************************************************/
void Car_Left(int32 pulses)
{
    Mecanum_Move(pulses, 0, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_FrontLeft
 * 函数功能: 左前方 45° 斜移
 ********************************************************************************************************************/
void Car_FrontLeft(int32 pulses)
{
    Mecanum_Move(-pulses, pulses, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_FrontRight
 * 函数功能: 右前方 45° 斜移
 ********************************************************************************************************************/
void Car_FrontRight(int32 pulses)
{
    Mecanum_Move(pulses, pulses, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_RearLeft
 * 函数功能: 左后方 45° 斜移
 ********************************************************************************************************************/
void Car_RearLeft(int32 pulses)
{
    Mecanum_Move(-pulses, -pulses, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_RearRight
 * 函数功能: 右后方 45° 斜移
 ********************************************************************************************************************/
void Car_RearRight(int32 pulses)
{
    Mecanum_Move(pulses, -pulses, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_Rotate_CCW
 * 函数功能: 原地逆时针旋转 (俯视)
 ********************************************************************************************************************/
void Car_Rotate_CCW(int32 pulses)
{
    Mecanum_Move(0, 0, pulses);
}

/*********************************************************************************************************************
 * 函数名称: Car_Rotate_CW
 * 函数功能: 原地顺时针旋转 (俯视)
 ********************************************************************************************************************/
void Car_Rotate_CW(int32 pulses)
{
    Mecanum_Move(0, 0, -pulses);
}

/**
 * @brief   根据航向PID输出的角速度修正值，设置四轮速度环目标值实现航向修正
 *
 * 将 omega 分配为左右轮差速目标：左轮取负、右轮取正，
 * 使小车绕中心产生偏航力矩，从而修正航向偏差。
 * 该函数仅修改速度环目标，不直接驱动电机。
 *
 * @param   omega  航向PID输出的角速度修正量(PWM单位)，
 *                 正值对应右转修正，负值对应左转修正
 */
void headingPidOmegaMove(float omega)
{
    float speedL1 = -omega;
    float speedR1 = omega;
    float speedL2 = -omega;
    float speedR2 = omega;

    setSpeedPidTarget(&Speed_PID_L1, speedL1);
    setSpeedPidTarget(&Speed_PID_L2, speedL2);
    setSpeedPidTarget(&Speed_PID_R1, speedR1);
    setSpeedPidTarget(&Speed_PID_R2, speedR2);
}

#if 0
/* =====================================================================
 *  四方向直线定点移动实现
 *
 *  编码器轴向约定 (O型麦克纳姆正运动学):
 *    前向位移 = (L1+R1+L2+R2) / 4    → 前进为正, 后退为负
 *    横向位移 = (-L1+R1+L2-R2) / 4   → 左移为正, 右移为负
 *
 *  控制策略 (STRAIGHT_MODE_PARALLEL):
 *    前进/后退: 主轴PID控制前向位移 → vy, 副轴PI稳定横向位移 → vx
 *    左移/右移: 主轴PID控制横向位移 → vx, 副轴PI稳定前向位移 → vy
 *    全程 IMU 航向锁定 → omega, 防止行驶中车头偏转
 *    Mecanum逆运动学: L1=vy-vx-ω, R1=vy+vx+ω, L2=vy+vx-ω, R2=vy-vx+ω
 *
 *  注意: 这四个函数为非阻塞调用, 仅设置运动目标后返回。
 *  调用方必须在 10ms 控制任务中持续执行以下代码直到到达:
 *
 *    Car_Forward_To(40960);
 *    while (!Straight_Drive_Is_Done()) {
 *        Straight_Drive_Update();
 *        vTaskDelay(pdMS_TO_TICKS(10));
 *    }
 * ===================================================================== */

void Car_Forward_To(int32 counts)
{
    Straight_Drive_Start_Dir(counts, STRAIGHT_DIR_FORWARD, STRAIGHT_MODE_PARALLEL);
}

void Car_Backward_To(int32 counts)
{
    Straight_Drive_Start_Dir(counts, STRAIGHT_DIR_BACKWARD, STRAIGHT_MODE_PARALLEL);
}

void Car_Right_To(int32 counts)
{
    /* 右移: lat_pos 向负方向累积, 内部目标 = -counts */
    Straight_Drive_Start_Dir(counts, STRAIGHT_DIR_RIGHT, STRAIGHT_MODE_PARALLEL);
}

void Car_Left_To(int32 counts)
{
    /* 左移: lat_pos 向正方向累积, 内部目标 = +counts */
    Straight_Drive_Start_Dir(counts, STRAIGHT_DIR_LEFT, STRAIGHT_MODE_PARALLEL);
}

#endif /* 0 */
