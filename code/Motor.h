#ifndef __MOTOR_H__
#define __MOTOR_H__

#include "zf_common_headfile.h"

/*********************************************************************************************************************
 *                              麦克纳姆轮电机驱动头文件
 *
 * 硬件说明:
 *   本模块驱动4个带方向控制的有刷直流电机, 安装麦克纳姆轮实现全向移动。
 *
 * 电机编号与安装位置 (俯视图):
 *
 *          车头方向 (Forward)
 *            ↑
 *     ┌──────────────┐
 *     │  L1      R1  │     L1 = 左前 (Left-Front)
 *     │              │     R1 = 右前 (Right-Front)
 *     │              │     L2 = 左后 (Left-Rear)
 *     │  L2      R2  │     R2 = 右后 (Right-Rear)
 *     └──────────────┘
 *
 * 麦克纳姆轮滚子安装方向 (俯视图, "/" 和 "\" 表示滚子轴线方向):
 *
 *     ┌──────────────┐
 *     │  \L1    R1/  │
 *     │              │
 *     │  /L2    R2\  │
 *     └──────────────┘
 *
 *   这是 "O型" 安装方式 (滚子轴线形成O形)。
 *
 * 方向控制:
 *   DIR引脚 = 1 → 电机正转 (轮子向前滚动)
 *   DIR引脚 = 0 → 电机反转 (轮子向后滚动)
 ********************************************************************************************************************/

/* ========================= 电机方向控制引脚定义 ========================= */

#define MOTOR_L1_DIR  C9      /* 左前电机方向引脚 */
#define MOTOR_L2_DIR  D2     /* 左后电机方向引脚 */
#define MOTOR_R1_DIR  C7      /* 右前电机方向引脚 */
#define MOTOR_R2_DIR  C10     /* 右后电机方向引脚 */

/* ========================= 函数声明 ========================= */

/**
 * @brief  电机GPIO方向引脚初始化
 */
void Motor_Init(void);


void Mecanum_Move(int32 vx, int32 vy, int32 omega);


void Motor_Set(gpio_pin_enum dir_pin, pwm_channel_enum pwm_pin, int32 speed);

/**
 * @brief  紧急停车, 所有电机立即停止
 */
void Motor_Stop(void);

/* ========================= 便捷运动函数 ========================= */

/**
 * @brief  前进
 * @param  speed  速度, 范围 [0, 10000]
 */
void Car_Forward(int32 speed);

/**
 * @brief  后退
 * @param  speed  速度, 范围 [0, 10000]
 */
void Car_Backward(int32 speed);

/**
 * @brief  纯左平移
 * @param  speed  速度, 范围 [0, 10000]
 */
void Car_Left(int32 speed);

/**
 * @brief  纯右平移
 * @param  speed  速度, 范围 [0, 10000]
 */
void Car_Right(int32 speed);

void Car_FrontLeft(int32 speed);


void Car_FrontRight(int32 speed);


void Car_RearLeft(int32 speed);


void Car_RearRight(int32 speed);


void Car_Rotate_CCW(int32 speed);


void Car_Rotate_CW(int32 speed);

void headingPidOmegaMove(float omega);

/* =====================================================================
 *  四方向直线定点移动接口 (并联模式，含侧偏修正)
 *
 *  这四个函数仅设置运动目标（非阻塞），调用后需在 10ms 控制任务中
 *  持续调用 Straight_Drive_Update()，并轮询 Straight_Drive_Is_Done()。
 *
 *  counts 参数: 目标位置的编码器计数（始终为正整数）
 *    1024线编码器4倍频 = 4096计数/转
 *    实际距离 = counts / 4096 × 轮周长
 *    示例: 前进约1圈 → counts = 4096
 *          前进到40960 → counts = 40960
 *
 *  典型用法:
 *    Car_Forward_To(40960);          // 设置前进目标
 *    while(!Straight_Drive_Is_Done())
 *        vTaskDelay(pdMS_TO_TICKS(10));  // 等待到达
 * ===================================================================== */

/**
 * @brief  直线前进到指定编码器计数位置
 * @param counts  目标编码器计数 (正整数), 前向位移 = +counts
 */
void Car_Forward_To(int32 counts);

/**
 * @brief  直线后退到指定编码器计数位置
 * @param counts  目标编码器计数 (正整数), 前向位移 = -counts
 */
void Car_Backward_To(int32 counts);

/**
 * @brief  直线右平移到指定编码器计数位置
 * @param counts  目标编码器计数 (正整数), 横向位移 = -counts
 *                (O型麦轮右移使横向编码器分量为负)
 */
void Car_Right_To(int32 counts);

/**
 * @brief  直线左平移到指定编码器计数位置
 * @param counts  目标编码器计数 (正整数), 横向位移 = +counts
 */
void Car_Left_To(int32 counts);

#endif // __MOTOR_H__
