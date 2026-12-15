#ifndef SPEED_PID_H
#define SPEED_PID_H

#include "zf_common_headfile.h"
#include "UART.h"

typedef struct
{
    float Kp;
    float Ki;
    float Kd;
    float target_speed;  // 目标速度
    float Actual_speed;  // 实际速度
    float error_prev2;   // 前前次误差 (e(k-2))
    float error_last;    // 上一次误差 (e(k-1))
    float error_current; // 当前误差 (e(k))
    float output;        // 当前输出值 (u(k))
    float Pwm_Max_Out;      // 限幅输出值
    float integral_sum;     // 积分累积值
    float integral_limit;   // 积分限幅值
    float output_dead_zone; // 输出死区阈值，|output| < 此值时强制输出为0

    /* ─── v8 新增字段 ─────────────────────────────────────────── */
    float actual_speed_filt;       // [v8] 速度反馈低通滤波状态(用于D项)
    float actual_speed_filt_last;  // [v8] 上一周期滤波后的实际速度
    float actual_speed_filt_p2;    // [v8] 上上周期滤波后的实际速度
    uint8 first_cycle;             // [v8] 首周期标志:1=尚未运行过, 跳过本周期输出

    /* ─── v9 新增字段 ─────────────────────────────────────────── */
    uint16 zero_target_count;      // [v9] 连续 target_speed≈0 的周期数,用于触发output静默泄放
    float  output_decay_rate;      // [v9] 静默时每周期 output 衰减速度(单位: PWM/周期)
    float  zero_target_threshold;  // [v9] target_speed 视为零的阈值

} Speed_PID;

void Set_Speed_PID(Speed_PID *pid, float Kp, float Ki, float Kd, float target, float PWM_MAX_OUt);
void Speed_PID_Init();
void Speed_PID_Calculate(Speed_PID *pid, float current_speed);
void Speed_Car();
void setSpeedPidTarget(Speed_PID *pid, float target);
float get_speed_pid_output(Speed_PID *pid);

#endif // SPEED_PID_H
