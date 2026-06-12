/**
 * @file    IMU660RB.h
 * @brief   IMU660RB 陀螺仪航向闭环控制器 (速度环叠加模式)
 *
 * ────────────────────────────────────────────────────────────
 *  功能概述:
 *
 *   本模块利用 IMU660RB 六轴陀螺仪(通过逐飞底层驱动 zf_device_imu660rb
 *   读取原始数据)，实现麦克纳姆轮小车的航向角(偏航角)积分计算，
 *   并在此基础上构建航向 PID 闭环控制器。
 *
 *  控制架构 (速度环叠加模式):
 *
 *    Heading_Lock()
 *          │  ① 记录参考航向
 *          │  ② 复位航向 PID
 *          │  ③ 设置锁定标志
 *          ▼
 *    [Motor_Task 每 10ms 循环:]
 *          │
 *    Heading_Update()
 *          │  ① IMU660RB_Update() → 陀螺 Z 积分 → 航向角
 *          │  ② 航向误差 → 航向 PID → g_omega_pwm
 *          │
 *    Cascade_PID_Calculate()    ← 串级PID, 内部调用 cascade_step():
 *          │  外环位置PID → base_target_speed
 *          │  叠加 IMU660RB_Get_Yaw_Offset() 到速度目标:
 *          │    左轮 target_speed -= yaw_offset
 *          │    右轮 target_speed += yaw_offset
 *          │  内环速度PID → PWM
 *          │
 *    IMU660RB_Apply_Yaw_Correction()
 *          │  读取内环PWM输出 + 限幅 → Motor_Set() 驱动电机
 *          │  (不再叠加PWM层面修正, 修正已在速度层完成)
 *
 *  设计要点:
 *    ① 航向修正与位置环解耦: 位置环控制平移, 航向环控制旋转,
 *       两者在麦轮运动学中正交, 叠加不冲突。
 *    ② 到位自动停止: 外环位置锁定时 cascade_step 提前 return,
 *       航向修正也随之中止, 不干扰定位精度。
 *    ③ 速度PID自然跟踪: 修正量作为速度目标叠加, 速度PID闭环
 *       自动补偿负载变化, 比PWM层盲加更精确。
 *
 *  注意:
 *    ① 必须在 main.c 中先调用 Init_IMU660RB() 完成初始化和零偏校准
 *    ② Timer2_IRQHandler 中原有的 imu660rb_get_gyro() 已移除，
 *       改为由 IMU660RB_Update() 在 Motor_Task 的 10ms 周期中统一读取
 *    ③ Motor_Task 中:
 *          Heading_Lock() 只调用一次 (循环外)
 *          必须调用 Cascade_PID_Calculate(0xFF) 激活位置串级PID
 * ────────────────────────────────────────────────────────────
 */

#ifndef IMU660RB_H
#define IMU660RB_H

#include "zf_common_headfile.h"

/* =====================================================================
 *  数据结构定义
 * ===================================================================== */

/**
 * @struct Heading_PID
 * @brief  航向 PID 控制器实例结构体
 *
 * 用于计算 omega 修正量，使小车在直线运动中保持参考航向。
 * PID 输出限幅由 output_max 控制，防止修正过猛导致蛇形振荡。
 *
 * omega 修正量通过 IMU660RB_Apply_Yaw_Correction() 在PWM层面叠加，
 * 修正左右轮PWM差，使小车转向以补偿航向偏差。
 */
typedef struct {
    float Kp;                  /**< 比例增益: 航向误差(°) → omega(PWM)的映射系数       */
    float Ki;                  /**< 积分增益: 消除稳态航向静差                         */
    float Kd;                  /**< 微分增益: 抑制修正过冲                             */
    float integral;            /**< 积分累加器(带反算抗饱和), 每个控制周期累加航向误差   */
    float error_last;          /**< 上一周期航向误差(°)                                */
    float measurement_last;    /**< 上一周期测量值(航向角°), 用于微分对测量值抑制kick   */
    float d_filtered;          /**< 微分一阶低通滤波输出                               */
    float d_filtered2;         /**< 微分二阶低通滤波输出, 两级串联更强高频抑制         */
    float output_last;         /**< 上一周期输出, 用于输出变化率限制与抗饱和计算        */
    float output_max;          /**< omega 最大输出限幅(PWM)                            */
    float integral_limit;      /**< 积分项累积上限(°·s)                                */
} Heading_PID;

/* =====================================================================
 *  函数接口
 *
 *  标准使用流程:
 *    ① main.c 中: Init_IMU660RB();                       // 初始化一次
 *    ② 用户设置 target_position (串级PID位置目标)
 *    ③ 锁定航向: Heading_Lock();                         // 使能PWM修正
 *    ④ Motor_Task 每 10ms: Heading_Update();             // 航向更新
 *    ⑤ ... Cascade_PID_Calculate(0xFF); ...              // 串级PID
 *    ⑥ ... IMU660RB_Apply_Yaw_Correction();              // PWM修正
 *    ⑦ 解除锁定: Heading_Unlock();                       // 停止修正
 *
 *  调用示例:
 * @code
 *     #include "IMU660RB.h"
 *
 *     void my_task(void *param)
 *     {
 *         // 锁定当前航向，小车行驶过程中自动保持直线
 *         Heading_Lock();
 *
 *         pd_L1.target_position = xxx;  // 用户自行设置目标
 *         pd_L2.target_position = xxx;
 *         pd_R1.target_position = xxx;
 *         pd_R2.target_position = xxx;
 *
 *         vTaskDelay(pdMS_TO_TICKS(3000));
 *
 *         Heading_Unlock();  // 解除航向锁定
 *     }
 * @endcode
 * ===================================================================== */

/**
 * @brief  初始化 IMU660RB 模块
 *
 * 本函数执行完整的 IMU 初始化和零偏校准流程，
 * 必须在使用任何其他 IMU 函数之前调用一次。
 *
 * 执行流程:
 *   ① 调用逐飞底层 imu660rb_init() 完成 SPI/IIC 通信初始化和传感器寄存器配置
 *   ② 延时 200ms 让陀螺仪上电稳定
 *   ③ 采集 CALIB_SAMPLES(100) 次陀螺 Z 轴原始数据, 取平均作为零偏
 *   ④ 航向角 g_heading 初始化为 0°
 *   ⑤ 航向 PID 参数写入默认值 (HEADING_KP/KI/KD 等宏)
 *   ⑥ 航向锁定状态初始化为未锁定
 *
 * 调用要求:
 *   必须在 clock_init(), debug_init() 之后调用。
 *   建议在 main.c 的硬件初始化末尾、Cascade_PID_Init() 之前调用一次。
 *   整个程序生命周期只需调用一次。
 *
 * 调试输出:
 *   成功: "[IMU] Init OK" + "[IMU] Gyro Z offset: x.xxx dps"
 *   失败: "[IMU] Init FAILED" (检查 SPI 接线和模块供电)
 *
 * @note 零偏值应在 ±5 °/s 以内, 若异常大(>±20), 检查底盘是否在静止状态。
 *
 * @code
 *     int main(void)
 *     {
 *         clock_init(SYSTEM_CLOCK_600M);
 *         // ... GPIO, PWM, Encoder, Motor 初始化 ...
 *         debug_init();
 *         Init_IMU660RB();      // ← IMU 初始化
 *         Cascade_PID_Init();
 *         APP_FreeRTOS_Start();
 *         while(1);
 *     }
 * @endcode
 */
void Init_IMU660RB(void);

/**
 * @brief  更新 IMU 航向角
 *
 * 读取逐飞底层全局变量 imu660rb_gyro_z (原始ADC值)，
 * 经过 imu660rb_gyro_transition() 转换为 °/s，
 * 减去零偏后乘以 GYRO_DT(0.01s) 得到角度增量，
 * 累加到 g_heading 并归入 [0°, 360°) 范围。
 *
 * 本函数由 Heading_Update() 内部自动调用(每10ms一次)，
 * 一般情况下不需要用户手动调用。
 * 仅在需要独立读取航向角时才需手动调用。
 *
 * @note 调用频率必须与控制周期(10ms)一致,
 *       否则 GYRO_DT 与实际时间步长不匹配导致积分误差。
 *
 * @code
 *     // 手动更新并打印航向
 *     IMU660RB_Update();
 *     printf("Heading: %.1f\n", IMU660RB_Get_Heading());
 * @endcode
 */
void IMU660RB_Update(void);

/**
 * @brief  获取当前航向角
 *
 * 返回由陀螺 Z 轴积分得到的航向角。
 * 角度基准由 Init_IMU660RB() 或 IMU660RB_Reset_Heading() 设定。
 *
 * @return float 当前航向角
 *         - 范围: [0°, 360°)
 *         - 0° = 车头初始方向
 *         - 顺时针增加(从俯视看)
 *         - 例如: 车头右转 90° 后返回 90.0
 *
 * @code
 *     float h = IMU660RB_Get_Heading();
 *     if (h > 5.0f && h < 355.0f) {
 *         printf("Car has turned from initial heading\n");
 *     }
 * @endcode
 */
float IMU660RB_Get_Heading(void);

/**
 * @brief  将航向角重置为 0°
 *
 * 将内部 g_heading 强制归零。
 * 不影响陀螺零偏 g_gyro_z_offset 和 PID 参数。
 *
 * 常用于在已知方向上建立新参考系,
 * 或测试陀螺漂移量。
 *
 * @code
 *     IMU660RB_Reset_Heading();
 *     Car_Forward(10000);                       // 前进不使用航向闭锁
 *     system_delay_ms(1000);
 *     printf("Yaw drift after 1s: %.1f°\n",
 *            IMU660RB_Get_Heading());           // 观察开环偏航量
 * @endcode
 */
void IMU660RB_Reset_Heading(void);

/**
 * @brief  锁定当前航向为参考方向, 使能 PWM 航向修正
 *
 * 记录当前 g_heading 作为参考航向,
 * 复位航向 PID, 设置锁定标志。
 *
 * 调用后, Heading_Update() 每周期计算航向误差并输出 omega,
 * IMU660RB_Apply_Yaw_Correction() 在 PWM 层面叠加修正。
 *
 * 小车将自动保持当前航向行驶, 直到 Heading_Unlock() 被调用。
 *
 * @code
 *     // 锁定航向, 小车行驶过程中自动保持直线
 *     Heading_Lock();
 *     // ... 设置 target_position, 小车自行 ...
 *     Heading_Unlock();
 * @endcode
 */
void Heading_Lock(void);

/**
 * @brief  解除航向锁定, 停止 PWM 航向修正
 *
 * 清除锁定标志, g_omega_pwm 归零。
 * 调用后 IMU660RB_Apply_Yaw_Correction() 退化为
 * 直接输出串级PID计算的PWM, 无航向修正叠加。
 */
void Heading_Unlock(void);

/**
 * @brief  查询当前航向是否处于锁定状态
 *
 * @return uint8  1 = 已锁定 (Heading_Lock 已调用, 航向修正使能);
 *                0 = 未锁定 (Heading_Unlock 已调用或从未锁定)
 *
 * 供运动控制底层 (Motor.c) 判断是否需要触发自动锁定/解锁,
 * 直接读取真实锁定标志, 避免维护独立状态导致与 SBF 等上层调用失步。
 */
uint8 Heading_Is_Locked(void);

/**
 * @brief  设置/解除航向修正抑制 (到位停稳专用)
 *
 * 小车四轮都贴近段目标时调用 Heading_Suppress(1) 冻结航向修正:
 * Heading_Update() 输出 omega=0 并复位航向PID历史, 让位置环安静
 * 收敛进停稳容差(否则 omega 持续微调四轮, 到位判据反复被打断)。
 * 误差变大/新段开始时调用 Heading_Suppress(0) 恢复, omega 由 0 渐增。
 *
 * @param on  1 = 冻结航向修正; 0 = 恢复正常修正
 *
 * @note 仅普通锁定模式生效; 原地旋转(g_rotating)期间自动失效。
 * @note 不影响陀螺积分(Timer2 中断), 抑制期间的航向偏差解除后仍会被修正。
 * @note Heading_Unlock() 会自动清除本标志。
 *
 * 调用方: SBF_GridMove_Update (Motor_Task 10ms)。
 */
void Heading_Suppress(uint8 on);

/**
 * @brief  航向更新与 PID 计算 (每 10ms 控制周期调用)
 *
 * 必须在 Motor_Task 的 10ms 循环中、
 * 在 Cascade_PID_Calculate() 之前调用。
 *
 * 执行流程:
 *   @li IMU660RB_Update() — 读陀螺 Z 轴, 积分更新航向角
 *   @li 若已锁定: 航向误差 = ref_heading - current_heading
 *   @li heading_pid + offset → g_omega_pwm
 *   @li 若未锁定: g_omega_pwm = 0
 *
 * @note g_omega_pwm 后续由 IMU660RB_Apply_Yaw_Correction()
 *       在 PWM 层面叠加到串级PID内环输出上。
 *
 * @code
 *     // Motor_Task 标准框架
 *     void Motor_Task(void *param)
 *     {
 *         while (1) {
 *             Heading_Update();                       // ① 航向更新 + PID
 *             Cascade_PID_Calculate(0xFF);            // ② 串级PID
 *             IMU660RB_Apply_Yaw_Correction();        // ③ PWM航向修正+驱动
 *             vTaskDelay(pdMS_TO_TICKS(10));
 *         }
 *     }
 * @endcode
 */
void Heading_Update(void);

/**
 * @brief  获取航向修正的角速度偏移量 (速度环叠加用)
 *
 * 返回值可直接叠加到内环速度PID的 target_speed 上。
 * 正值为左转修正 (左轮减速、右轮加速), 负值为右转修正。
 * 调用方 (PID.c 的 cascade_step) 负责按通道施加正确的符号:
 *   左轮(L1/L2): target_speed -= yaw_offset
 *   右轮(R1/R2): target_speed += yaw_offset
 *
 * @note 航向PID在 Heading_Update 中每周期计算一次,
 *       本函数仅返回缓存值, 不触发重新计算。
 * @note 未锁定时返回 0.0f, 等效于无航向修正。
 *
 * @return float 速度偏移量 (脉冲/控制周期)
 *
 * @code
 *     float yaw = IMU660RB_Get_Yaw_Offset();
 *     if (is_left_wheel) inner->target_speed -= yaw;
 *     else               inner->target_speed += yaw;
 * @endcode
 */
float IMU660RB_Get_Yaw_Offset(void);

/**
 * @brief  启动原地旋转, 旋转指定角度后停止 (非阻塞)
 *
 * 以当前航向为基准设定旋转目标航向 = 当前航向 + angle_deg, 进入旋转模式。
 * 旋转期间复用航向PID驱动左右轮差速, 并旁路位置环(见 PID.c cascade_step),
 * 消除旋转引起的编码器变化对位置环的干扰。旋转到位后自动:
 *   ① 退出旋转模式, 以新朝向继续保持航向
 *   ② 重新基准化位置环(清编码器累计与目标), 防止位置环回退角度
 *
 * @param angle_deg 旋转角度(°), 符号与航向角 g_heading 增长方向一致:
 *                  正值 → 俯视顺时针 / 右转; 负值 → 俯视逆时针 / 左转
 *
 * @note 非阻塞: 仅设置旋转目标后返回, 实际旋转由 Motor_Task 周期完成。
 *       用 IMU660RB_Is_Rotating() 查询是否仍在旋转。
 *
 * @code
 *     // 前进到位后原地右转 90°
 *     Car_Forward(40960);
 *     Heading_Lock();
 *     // ... 等待到位 ...
 *     Heading_Rotate(90.0f);
 * @endcode
 */
void Heading_Rotate(float angle_deg);

/**
 * @brief  查询原地旋转是否正在进行
 *
 * @return uint8  1 = 正在旋转 (位置环被旁路); 0 = 未旋转 (正常控制)
 *
 * @note 供 PID.c 的 cascade_step 判断是否旁路位置环, 应用层也可用于
 *       等待旋转完成。
 */
uint8 IMU660RB_Is_Rotating(void);

/**
 * @brief  驱动电机 (航向修正在 Cascade_PID_Calculate 内部速度层完成)
 *
 * 本函数必须在 Cascade_PID_Calculate() 之后、vTaskDelay() 之前调用。
 * 它读取内环速度PID的输出PWM值并直接写入各电机驱动,
 * 不再叠加PWM层面的航向修正 (修正已移至速度环目标层)。
 *
 * 控制流 (速度环叠加模式):
 *   Heading_Update();                // ① 航向更新 + 航向PID → 缓存 yaw offset
 *   Cascade_PID_Calculate(0xFF);     // ② 串级PID (内部叠加航向偏移到速度目标)
 *   IMU660RB_Apply_Yaw_Correction(); // ③ 仅驱动电机 (无额外PWM修正)
 *
 * 当 Heading_Lock() 未调用时, IMU660RB_Get_Yaw_Offset() 返回 0,
 * 退化为纯位置串级PID控制。
 *
 * @code
 *     void Motor_Task(void *param)
 *     {
 *         Heading_Lock();  // 调用一次
 *         while (1) {
 *             Heading_Update();
 *             Cascade_PID_Calculate(0xFF);
 *             IMU660RB_Apply_Yaw_Correction();  // 驱动电机
 *             vTaskDelay(pdMS_TO_TICKS(10));
 *         }
 *     }
 * @endcode
 */
void IMU660RB_Apply_Yaw_Correction(void);

#endif /* IMU660RB_H */
