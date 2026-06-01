
#include "Motor.h"
#include "PWM.h"
#include "PID.h"
#include "Speed_PID.h"       /* 调试航向环时使用 */

extern Speed_PID Speed_PID_L1, Speed_PID_L2, Speed_PID_R1, Speed_PID_R2; // 用于调式航向环使用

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
void Motor_Set(gpio_pin_enum dir_pin, pwm_channel_enum pwm_pin, int32 speed)
{

    if (speed > 0)
    {
        gpio_set_level(dir_pin, 1);
        pwm_set_duty(pwm_pin, (uint32)speed);
    }
    else if (speed < 0)
    {
        gpio_set_level(dir_pin, 0);
        pwm_set_duty(pwm_pin, (uint32)(-speed));
    }
    else
    {
        /* speed == 0: 仅关闭 PWM，不改变方向引脚状态
         * 避免在零速时翻转 DIR 引脚导致驱动器瞬间产生反向电流脉冲 */
        pwm_set_duty(pwm_pin, 0);
    }
}

/*********************************************************************************************************************
 * 函数名称: Mecanum_Move
 * 函数功能: 麦克纳姆轮全向运动控制 (核心函数)
 * 运动学公式 (麦克纳姆轮逆运动学, O型安装):
 *   V_L1 = vy - vx - omega    (左前轮)
 *   V_R1 = vy + vx + omega    (右前轮)
 *   V_L2 = vy + vx - omega    (左后轮)
 *   V_R2 = vy - vx + omega    (右后轮)
 *
 ********************************************************************************************************************/
void Mecanum_Move(int32 vx, int32 vy, int32 omega)
{

    /* ==================== 逆运动学计算 (O型安装) ==================== */
    int32 speed_L1 = vy - vx - omega; /* 左前轮 */
    int32 speed_R1 = vy + vx + omega; /* 右前轮 */
    int32 speed_L2 = vy + vx - omega; /* 左后轮 */
    int32 speed_R2 = vy - vx + omega; /* 右后轮 */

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

    /* ==================== 设置各电机速度 ==================== */
    // Motor_Set(MOTOR_L1_DIR, PWM_CH1_L1, speed_L1);
    // Motor_Set(MOTOR_R1_DIR, PWM_CH2_R1, speed_R1);
    // Motor_Set(MOTOR_L2_DIR, PWM_CH3_L2, speed_L2);
    // Motor_Set(MOTOR_R2_DIR, PWM_CH4_R2, speed_R2);

    Cascade_PID_Set_Target(CASCADE_CH_L1, speed_L1);
    Cascade_PID_Set_Target(CASCADE_CH_L2, speed_L2);
    Cascade_PID_Set_Target(CASCADE_CH_R1, speed_R1);
    Cascade_PID_Set_Target(CASCADE_CH_R2, speed_R2);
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
 * 函数名称: Car_Forward
 * 函数功能: 前进
 ********************************************************************************************************************/
void Car_Forward(int32 speed)
{
    Mecanum_Move(0, speed, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_Backward
 * 函数功能: 后退
 ********************************************************************************************************************/
void Car_Backward(int32 speed)
{
    Mecanum_Move(0, -speed, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_Right
 * 函数功能: 纯右平移 (车头方向不变, 整车向左平移)
 * 轮速分析 (vx=-speed, vy=0, omega=0):
 *   L1 = +speed (正转)    R1 = -speed (反转)
 *   L2 = -speed (反转)    R2 = +speed (正转)
 *   对角轮同向, 相邻轮反向 → 纯左平移
 ********************************************************************************************************************/
void Car_Right(int32 speed)
{
    Mecanum_Move(-speed, 0, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_Left
 * 函数功能: 纯左平移 (车头方向不变, 整车向右平移)
 * 参数说明:
 * 轮速分析 (vx=+speed, vy=0, omega=0):
 *   L1 = -speed (反转)    R1 = +speed (正转)
 *   L2 = +speed (正转)    R2 = -speed (反转)
 *   对角轮同向, 相邻轮反向 → 纯右平移
 ********************************************************************************************************************/
void Car_Left(int32 speed)
{
    Mecanum_Move(speed, 0, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_FrontLeft
 * 函数功能: 左前方 45° 斜移
 * 参数说明:
 * 轮速分析 (vx=-speed, vy=+speed, omega=0):
 *   L1 = speed + speed = 2·speed (正转)    R1 = -speed + speed = 0
 *   L2 = -speed + speed = 0                R2 = speed + speed = 2·speed (正转)
 *   R1和L2停止, L1和R2正转 → 左前45°平移 (等比例缩放后实际为speed)
 ********************************************************************************************************************/
void Car_FrontLeft(int32 speed)
{
    Mecanum_Move(-speed, speed, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_FrontRight
 * 函数功能: 右前方 45° 斜移
 * 参数说明:
 * 轮速分析 (vx=+speed, vy=+speed, omega=0):
 *   L1 = speed - speed = 0                 R1 = speed + speed = 2·speed (正转)
 *   L2 = speed + speed = 2·speed (正转)    R2 = speed - speed = 0
 *   L1和R2停止, R1和L2正转 → 右前45°平移 (等比例缩放后实际为speed)
 ********************************************************************************************************************/
void Car_FrontRight(int32 speed)
{
    Mecanum_Move(speed, speed, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_RearLeft
 * 函数功能: 左后方 45° 斜移
 ********************************************************************************************************************/
void Car_RearLeft(int32 speed)
{
    Mecanum_Move(-speed, -speed, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_RearRight
 * 函数功能: 右后方 45° 斜移
 ********************************************************************************************************************/
void Car_RearRight(int32 speed)
{
    Mecanum_Move(speed, -speed, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_Rotate_CCW
 * 函数功能: 原地逆时针旋转 (俯视)
 * 参数说明:
 * 轮速分析 (vx=0, vy=0, omega=+speed):
 *   L1 = -speed (反转)    R1 = +speed (正转)
 *   L2 = -speed (反转)    R2 = +speed (正转)
 *   左侧轮反转, 右侧轮正转 → 原地逆时针旋转
 ********************************************************************************************************************/
void Car_Rotate_CCW(int32 speed)
{
    Mecanum_Move(0, 0, speed);
}

/*********************************************************************************************************************
 * 函数名称: Car_Rotate_CW
 * 函数功能: 原地顺时针旋转 (俯视)
 * 参数说明:
 * 轮速分析 (vx=0, vy=0, omega=-speed):
 *   L1 = +speed (正转)    R1 = -speed (反转)
 *   L2 = +speed (正转)    R2 = -speed (反转)
 *   左侧轮正转, 右侧轮反转 → 原地顺时针旋转
 ********************************************************************************************************************/
void Car_Rotate_CW(int32 speed)
{
    Mecanum_Move(0, 0, -speed);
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
