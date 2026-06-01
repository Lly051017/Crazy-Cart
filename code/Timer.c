/**
 * @file    Timer.c
 * @brief   定时器初始化与中断处理
 *
 * 功能:
 *   Timer2 使用 PIT_CH0, 50ms 周期。
 *   中断中调用 Encoder_Speed_PID_Update() 更新编码器计数值,
 *   供 Motor_Task 中的 Cascade_PID_Calculate 读取。
 *
 * 关于 IMU:
 *   原有的 imu660rb_get_acc() / imu660rb_get_gyro() 已迁移至
 *   IMU660RB.c 的 IMU660RB_Update() 中, 在 Motor_Task 的 10ms
 *   周期内调用, 与控制周期保持同步。
 */

#include "Timer.h"
#include "Speed_PID.h"
#include "Encoder.h"

extern Speed_PID Speed_PID_L1;
extern Speed_PID Speed_PID_R1;

void Timer2_Init(void)
{
    pit_ms_init(PIT_CH0, 50);
    interrupt_enable(PIT_IRQn);
    interrupt_set_priority(PIT_IRQn, 2);
}

/**
 * @brief Timer2 中断服务函数 (50ms 周期)
 *
 * 仅更新编码器累计值(Ecoder_Total_Lx)和当前速度(Encoder_Current_Lx)。
 * PID 计算和 IMU 读取由 Motor_Task 在 10ms 循环中处理。
 */
void Timer2_IRQHandler(void)
{
    Encoder_Speed_PID_Update();

    IMU660RB_Update();

}
