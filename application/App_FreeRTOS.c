/**
 * @file    App_FreeRTOS.c
 * @brief   FreeRTOS 应用任务 — 电机控制 + 传感器打印 + WiFi
 *
 * 任务说明:
 *   Start_Task    — 启动后创建其他任务, 自行删除
 *   Motor_Task    — 10ms 周期: 航向修正 → PID 计算 → 驱动电机
 *   Speed_Task    — 100ms 周期: 打印 IMU 加速度数据(调试用)
 *   Wifi_Task     — 100ms 周期: WiFi 通信(预留)
 *
 * 直线行走控制:
 *   航向锁定模式:

 *   Heading_Lock() 锁定当前航向为参考,
 *   Motor_Task 中的 Heading_Update() 自动完成航向修正。

 * 使用示例:
 * @code
 *     void Car_Task(void *param)
 *     {
 *         Heading_Lock();                     // 锁定航向
 *         pd_L1.target_position = 40960;     // 前进约 10 圈
 *         ...

 *         Heading_Unlock();                   // 解除锁定
 *     }
 * @endcode
 */

#include "App_FreeRTOS.h"
#include "zf_common_headfile.h"
#include "PID.h"
#include "IMU660RB.h"
#include "Motor.h"
#include "SBF_Car_Interface.h"
#include "wifi.h"

#define START_TASK_PRIORITY 1
#define START_TASK_STACK_SIZE 128
TaskHandle_t Start_Task_Handle;
void Start_Task(void *param);

#define Motor_Task_PRIORITY 2
#define Motor_Task_STACK_SIZE 256
TaskHandle_t Motor_Task_Handle;
void Motor_Task(void *param);

#define Speed_Task_PRIORITY 3
#define Speed_Task_STACK_SIZE 256
TaskHandle_t Speed_Task_Handle;
void Speed_Task(void *param);

/* WiFi 任务优先级设为最低(1, 仅高于空闲任务):
 * wifi_module_init 内部用 system_delay_ms 忙等且阻塞重试,
 * 放最低优先级可被电机/传感器/推箱子任务(2/3)随时抢占, 不拖慢控制循环。 */
#define Wifi_Task_PRIORITY 1
#define Wifi_Task_STACK_SIZE 256
TaskHandle_t Wifi_Task_Handle;
void Wifi_Task(void *param);

#define Sokoban_Task_PRIORITY 3
#define Sokoban_Task_STACK_SIZE 4096
TaskHandle_t Sokoban_Task_Handle;
void Sokoban_Task(void *param);

/* WiFi 连接就绪信号量 (二值信号量, 作为"放行闸门"):
 *   - 创建时为空 → 需要等待 WiFi 的任务在此阻塞
 *   - Wifi_Task 连接成功后 xSemaphoreGive() 放行
 * 用途: 让执行程序(Sokoban_Task)在 WiFi+TCP 连接建立后再开始,
 *       确保整个过程的调试日志都能通过 WiFi 发往上位机。 */
SemaphoreHandle_t Wifi_Ready_Sem;

extern Fuzzy_PD_Controller pd_L1, pd_L2, pd_R1, pd_R2;
extern Speed_PID Speed_PID_L1, Speed_PID_L2, Speed_PID_R1, Speed_PID_R2; // 用于调式航向环使用

extern int16 Encoder_Current_L1;
extern int16 Encoder_Current_R1;
extern int16 Encoder_Current_L2;
extern int16 Encoder_Current_R2;

extern float uart4_parameter[64];

/**
 * @brief  启动 FreeRTOS 调度器
 *
 * 创建 Start_Task 后启动调度器, Start_Task 内部创建其余任务。
 */
void APP_FreeRTOS_Start(void)
{
    /* 先创建 WiFi 就绪信号量(空), 必须早于任何任务运行, 避免 give/take 时句柄为空 */
    Wifi_Ready_Sem = xSemaphoreCreateBinary();

    xTaskCreate(Start_Task, "Start_Task", START_TASK_STACK_SIZE, NULL, START_TASK_PRIORITY, &Start_Task_Handle);
    vTaskStartScheduler();
}

void Start_Task(void *param)
{
    taskENTER_CRITICAL();

    xTaskCreate(Motor_Task, "Motor_Task", Motor_Task_STACK_SIZE, NULL, Motor_Task_PRIORITY, &Motor_Task_Handle);
    xTaskCreate(Speed_Task, "Speed_Task", Speed_Task_STACK_SIZE, NULL, Speed_Task_PRIORITY, &Speed_Task_Handle);
    xTaskCreate(Wifi_Task, "Wifi_Task", Wifi_Task_STACK_SIZE, NULL, Wifi_Task_PRIORITY, &Wifi_Task_Handle);
    xTaskCreate(Sokoban_Task, "Sokoban", Sokoban_Task_STACK_SIZE, NULL, Sokoban_Task_PRIORITY, &Sokoban_Task_Handle);

    taskEXIT_CRITICAL();
    vTaskDelete(NULL);
}

/**
 * @brief  电机控制任务 (10ms 周期)
 *
 * 每个控制周期:
 *   ① Heading_Update()                  — 航向更新 + 航向PID计算 omega
 *   ② Cascade_PID_Calculate()           — 位置外环 + 速度内环计算
 *   ③ IMU660RB_Apply_Yaw_Correction()   — PWM层面航向修正 + 驱动电机

 * 注意:
 *   请勿在此任务中调用 vTaskDelay 以外的阻塞函数。
 *   IMU660RB_Update 在 Heading_Update 内部自动调用,
 *   无需单独读取。
 */
void Motor_Task(void *param)
{
    Clear_Motor_Position(0xFF);
    vTaskDelay(pdMS_TO_TICKS(2000));

    uint32_t flag = 1;
    uint32_t Choose_direction = 0; // 1=前进 2=后退 3=左平移 4=右平移
    float target_position = 0.0f;
    
    // Car_Forward(40960);

    /* 航向锁定改由运动控制底层自动管理:
     *   Mecanum_Move 收到运动指令 → Heading_Lock()
     *   小车停稳进死区          → Motor_Heading_AutoUpdate() → Heading_Unlock()
     * 故此处不再手动 Heading_Lock()。 */
    // Heading_Lock();
    // Heading_Rotate(-90.0f);
    while (1)
    {
        gpio_toggle_level(B9);

        // uart4_parameter_analysis(3);
        // flag = (uint32_t)uart4_parameter[0];             // 从解析结果中获取控制标志
        // Choose_direction = (uint32_t)uart4_parameter[1]; // 从解析结果中获取方向选择参数
        // target_position = (float)uart4_parameter[2];     // 从解析结果中获取目标位置
        // uart4_printf("flag: %d, Choose_direction: %d, target_position: %.2f\n", flag, Choose_direction, target_position);
        // Heading_Lock();
        // while(flag)
        // {
        //     Cascade_PID_Clear_Position(0xFF);
        //     switch (Choose_direction)
        //     {
        //     case 1:
        //         Car_Forward((int32)target_position); // 前进
        //         // printf("Car_Forward: target_position=%.2f\n", target_position);
        //         break;
        //     case 2:
        //         Car_Backward((int32)target_position); // 后退
        //         // printf("Car_Backward: target_position=%.2f\n", target_position);
        //         break;
        //     case 3:
        //         Car_Left((int32)target_position); // 左平移
        //         break;
        //     case 4:
        //         Car_Right((int32)target_position); // 右平移
        //         break;
        //     default:
        //         break;
        //     }
        //     flag = 0;
        //     memset(uart4_parameter, 0, sizeof(uart4_parameter));
        // }
        /* ── 双模式: SBF 控制 / 正常级联 PID ── */
        if (SBF_GridMove_Get_State() == SBF_MOVE_RUNNING)
        {
            SBF_GridMove_Update();              /* SBF 网格移动控制 */
        }
        else
        {
            Heading_Update();                   /* 航向更新 + PID */
            Cascade_PID_Calculate(0xFF);        /* 串级 PID 计算 */
            Cascade_PID_Drive_All_Motor();      /* 驱动全部电机 */
            Motor_Heading_AutoUpdate();         /* 底层航向自动解锁(停稳进死区) */
        }

#if 0
        headingPidOmegaMove(IMU660RB_Get_Yaw_Offset());

        Speed_PID_Calculate(&Speed_PID_L1, (float)Encoder_Current_L1);
        Speed_PID_Calculate(&Speed_PID_L2, (float)Encoder_Current_L2);
        Speed_PID_Calculate(&Speed_PID_R1, (float)Encoder_Current_R1);
        Speed_PID_Calculate(&Speed_PID_R2, (float)Encoder_Current_R2);

        Motor_Set(MOTOR_L1_DIR, PWM_CH1_L1, (int32)Speed_PID_L1.output);
        Motor_Set(MOTOR_L2_DIR, PWM_CH3_L2, (int32)Speed_PID_L2.output);
        Motor_Set(MOTOR_R1_DIR, PWM_CH2_R1, (int32)Speed_PID_R1.output);
        Motor_Set(MOTOR_R2_DIR, PWM_CH4_R2, (int32)Speed_PID_R2.output);

        // printf("%5d\r\n",imu660rb_gyro_z);
        // Cascade_PID_Drive_All_Motor();
#endif

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/**
 * @brief  传感器打印任务 (100ms 周期)
 *
 * 打印 IMU660RB 加速度计原始数据, 用于调试车体姿态。
 * 可通过 printf 切换需要打印的传感器字段。
 */
void Speed_Task(void *param)
{
    while (1)
    {
        /* 调试打印改走 WiFi: 放开下行即可在上位机 TCP 终端看到数据 (替代串口 printf) */
        // wifi_printf("%5d,%5d,%5d\r\n", imu660rb_acc_x, imu660rb_acc_y, imu660rb_acc_z);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/**
 * @brief  WiFi 通信测试任务 (100ms 周期)
 *
 * 流程 (对应参考工程 E6_04_wifi_uart_tcp_client_demo 的 main 测试逻辑):
 *   ① wifi_module_init()      — 连接热点 + 建立 TCP Client 连接 (阻塞直到成功)
 *   ② 发送一帧测试数据         — 对应参考工程的 wifi_uart_test_buffer
 *   ③ 轮询接收并原样回显       — 收到上位机数据后解析并回传, 验证收发链路
 *
 * 注意:
 *   - WiFi 名称/密码在 code/wifi.h 的 WIFI_SSID / WIFI_PASSWORD 中修改
 *   - 上位机 IP/端口在 libraries/zf_device/zf_device_wifi_uart.h 的
 *     WIFI_UART_TARGET_IP / WIFI_UART_TARGET_PORT 中修改 (当前 192.168.2.16:8086)
 *   - 上位机必须先以 TCP Server 模式监听, 再给模块上电/复位
 */
void Wifi_Task(void *param)
{
    /* ① WiFi 初始化: 连接热点 + 建立 TCP 连接 (内部阻塞重试直到成功)
     *    注意: wifi_module_init 内部的进度打印仍走串口 printf,
     *          因为此时 WiFi 还没连上, 无法走 WiFi。 */
    wifi_module_init();

    /* ② 连接建立后, 把 SBF 日志系统重定向到 WiFi:
     *    之后 SBF_Car_Interface 里所有 Log() 都通过 WiFi 发出, 不再走串口。 */
    SBF_SetLogCallback(wifi_log_callback);

    /* ④ 连接成功后先发送一帧测试数据 */
    wifi_printf("this is wifi uart test buffer\r\n");

    /* ③ WiFi+TCP 连接已就绪, 放行等待中的执行程序 (Sokoban_Task) */
    xSemaphoreGive(Wifi_Ready_Sem);

    while (1)
    {
        /* ⑤ 轮询接收上位机下发的数据, 收到后自动解析为浮点数帧 */
        if (wifi_receive() > 0 && wifi_rx_frame.valid)
        {
            /* 调试信息改用 wifi_printf 走 WiFi 输出 (替代串口 printf) */
            wifi_printf("\r\n[WiFi] 收到 %d 个浮点数:", wifi_rx_frame.count);
            for (uint8 i = 0; i < wifi_rx_frame.count; i++)
            {
                wifi_printf(" %.2f", wifi_rx_frame.data[i]);
            }

            /* 原样回显给上位机, 验证收发链路是否畅通 */
            wifi_send_floats(wifi_rx_frame.data, wifi_rx_frame.count);
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/**
 * @brief  推箱子任务 (优先级 3, 一次性)
 *
 * 等待系统稳定后执行推箱子演示。
 * 切换关卡: 修改内部调用的 Demo 函数即可。
 */
void Sokoban_Task(void *param)
{
    /* 阻塞等待 WiFi+TCP 连接就绪: Wifi_Task 连接成功后才会 give 此信号量。
     * 在连接建立前, 本任务不执行任何推箱子动作, 保证全过程日志可经 WiFi 上报。 */
    xSemaphoreTake(Wifi_Ready_Sem, portMAX_DELAY);

    /* 等待系统稳定 (3s) */
    // vTaskDelay(pdMS_TO_TICKS(3000));

    /* ── 选择 Demo（四选一）── */
    SBF_Demo_SimplePush();    /* 简易推箱子: 1箱→1目的地（推荐首选测试） */
    // SBF_Demo_Test();       /* 运动控制测试: 正方形路径 + 掉头往返 */
    // SBF_Demo_Run_Level1(); /* 关卡一: 3箱→3目的地 直接配对 */
    // SBF_Demo_Run_Level2(); /* 关卡二: 标志配对推箱子 */

    /* 任务完成，自行删除 */
    vTaskDelete(NULL);
}
