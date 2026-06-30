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
#include "Vision_Map.h"
#include "UART.h"
#include "wifi.h"

/* ─────────────────────────────────────────────────────────────────────────
 *  推箱子输入源开关 (方案 A: 视觉开环联动)
 *    USE_VISION_INPUT  1 = 等 OpenART 发来视觉地图帧, 转 SBF 后执行 (实战)
 *                      0 = 跑硬编码 SBF_Demo_* (台架自测)
 *    SOKOBAN_WAIT_WIFI 1 = 执行前阻塞等 WiFi+TCP 就绪(日志走 WiFi)
 *                      0 = 不连 WiFi 直接执行(日志走默认 printf 调试串口), 比赛现场用
 * ───────────────────────────────────────────────────────────────────────── */
#define USE_VISION_INPUT   1
#define SOKOBAN_WAIT_WIFI  0   /* 0=不连 WiFi 直接执行, 诊断日志走 printf → UART1(B12,115200) */

#define START_TASK_PRIORITY 1
#define START_TASK_STACK_SIZE 128
TaskHandle_t Start_Task_Handle;
void Start_Task(void *param);

#define Motor_Task_PRIORITY 2
#define Motor_Task_STACK_SIZE 512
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

/* Sokoban_Task 栈 4096 字 (16KB):
 * 物理运动控制(PID 计算/电机驱动)运行在 Motor_Task 的 SBF_GridMove_Update,
 * 本任务只做规划与等待。SBF_Car_Interface.c 的大缓冲(SokobanPlan ≈4.5KB、
 * 多张 16×12 网格)已转为静态存储, 实际栈高水位 2KB 以内;
 * 保留 4096 字是刻意留大裕量(堆 64KB 充足), 杜绝栈溢出风险。 */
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

    /* 创建日志消息队列, 必须早于任何任务运行:
     * 各任务的日志(SBF Log / wifi_printf)投递到此队列, 由 Wifi_Task 统一发送,
     * 把耗时的 UART 透传发送从控制逻辑任务转移到最低优先级的 Wifi_Task。 */
    wifi_log_queue_init();

    xTaskCreate(Start_Task, "Start_Task", START_TASK_STACK_SIZE, NULL, START_TASK_PRIORITY, &Start_Task_Handle);
    vTaskStartScheduler();
}

void Start_Task(void *param)
{
    taskENTER_CRITICAL();

    xTaskCreate(Motor_Task, "Motor_Task", Motor_Task_STACK_SIZE, NULL, Motor_Task_PRIORITY, &Motor_Task_Handle);
    xTaskCreate(Speed_Task, "Speed_Task", Speed_Task_STACK_SIZE, NULL, Speed_Task_PRIORITY, &Speed_Task_Handle);
    /* 已放弃 WiFi 调试, 日志改走 UART1 printf: 不创建 Wifi_Task,
     * 避免它在 UART1 上刷 WiFi 重试日志, 也不再 SBF_SetLogCallback(wifi)。
     * 如需恢复 WiFi 上报, 取消下行注释并把 SOKOBAN_WAIT_WIFI 改回 1。 */
    // xTaskCreate(Wifi_Task, "Wifi_Task", Wifi_Task_STACK_SIZE, NULL, Wifi_Task_PRIORITY, &Wifi_Task_Handle);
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
 *   ③ 轮询接收并原样回显       — 已暂时关闭 (循环内 #if 0); 当前只做单向日志上报
 *
 * 日志集中发送:
 *   本任务还作为日志队列的唯一消费者, 每个周期调用 wifi_log_flush() 把
 *   其他任务(经 wifi_printf / SBF Log 回调)投递的日志统一经 WiFi 发出。
 *   耗时的 UART 透传发送集中在本任务(最低优先级), 不再阻塞电机/推箱子等任务。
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
        /* ⑤ 统一发送其他任务投递到日志队列的日志 (SBF Log / wifi_printf)。
         *    阻塞式的 UART 透传发送集中在本任务(最低优先级)完成,
         *    其他任务只负责投递, 不再被发送耗时拖慢。 */
        wifi_log_flush();

        /* ⑥ 接收上位机下发数据的功能暂时关闭 (置 0 即可重新启用):
         *    当前 Wifi_Task 只负责把各任务的日志统一发往上位机。 */
#if 0
        /* 轮询接收上位机下发的数据, 收到后自动解析为浮点数帧 */
        if (wifi_receive() > 0 && wifi_rx_frame.valid)
        {
            /* 调试信息改用 wifi_printf 投递到日志队列 (替代串口 printf) */
            wifi_printf("\r\n[WiFi] 收到 %d 个浮点数:", wifi_rx_frame.count);
            for (uint8 i = 0; i < wifi_rx_frame.count; i++)
            {
                wifi_printf(" %.2f", wifi_rx_frame.data[i]);
            }

            /* 先把上面的回显文本发出, 再发浮点回显, 保证输出顺序正确 */
            wifi_log_flush();

            /* 原样回显给上位机, 验证收发链路是否畅通 */
            wifi_send_floats(wifi_rx_frame.data, wifi_rx_frame.count);
        }
#endif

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
#if SOKOBAN_WAIT_WIFI
    /* 阻塞等待 WiFi+TCP 连接就绪: Wifi_Task 连接成功后才会 give 此信号量。
     * 在连接建立前, 本任务不执行任何推箱子动作, 保证全过程日志可经 WiFi 上报。 */
    xSemaphoreTake(Wifi_Ready_Sem, portMAX_DELAY);
#endif

    /* 等待系统稳定 (3s) */
    // vTaskDelay(pdMS_TO_TICKS(3000));

#if USE_VISION_INPUT
    /* ── 方案 A: 视觉开环联动 ──
     *   ① 等 OpenART 经 UART4 发来一帧合法地图 (Vision_Map 解析 + 回 ACK)
     *   ② 转成 SBF 网格 + carStart, 调 SBF_ExecutePushSequence 开环执行
     *   返回发车区 launchZone 暂取 carStart (推完原路返回起点)。 */
    Vision_Map_Init();

    /* 诊断: 每 ~500ms 经调试串口(UART1 printf)打印 UART4 已收字节数, 用于判断
     * "车端到底有没有收到 OpenART 的数据"。收不到字节 → 查接线/共地/波特率;
     * 收到字节但 frame_count 一直 0 → 帧格式/校验问题。联调通过后可删。 */
    {
        uint32_t tick = 0;
        while (!Vision_Map_Ready())
        {
            Vision_Map_Poll();
            if (++tick % 50 == 0)
            {
                printf("[Vision] waiting... uart4_rx=%lu bytes, frames=%lu\r\n",
                            (unsigned long)uart4_get_rx_count(),
                            (unsigned long)Vision_Map_Get()->frame_count);
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    {
        Vision_Map_t *vm = Vision_Map_Get();
        GridPos launchZone = vm->carStart;

        printf("[Vision] MAP OK: %dx%d, carStart=(%d,%d), heading=%d\r\n",
                    (int)vm->cols, (int)vm->rows,
                    (int)vm->carStart.x, (int)vm->carStart.y, (int)vm->heading);

        SBF_SetBombEnabled(1);   /* 地图若含炸弹则启用炸墙规划; 无炸弹不受影响 */

        SBF_Error_t err = SBF_ExecutePushSequence(vm->grid, vm->cols, vm->rows,
                                                  vm->carStart, launchZone);
        printf("[Vision] SBF_ExecutePushSequence -> err=%d (0=OK)\r\n", (int)err);
    }
#else
    /* ── 台架自测: 硬编码 Demo (五选一) ── */
    SBF_Demo_SimplePush();    /* 简易推箱子: 1箱→1目的地（推荐首选测试） */
    // SBF_Demo_Test();       /* 运动控制测试: 正方形路径 + 掉头往返 */
    // SBF_Demo_Run_Level1(); /* 关卡一: 3箱→3目的地 直接配对 */
    // SBF_Demo_Run_Level2(); /* 关卡二: 标志配对推箱子 */
    // SBF_Demo_Bomb();       /* 炸弹炸墙: 推炸弹清墙打通死局再推箱子 */
#endif

    /* 任务完成，自行删除 */
    vTaskDelete(NULL);
}
