/*********************************************************************************************************************
 *  @file           wifi.h
 *  @brief          逐飞科技 WIFI-UART (WF6B21-UART) 模块驱动封装 头文件
 *
 *  @description    本模块基于逐飞科技 zf_device_wifi_uart 底层驱动进行二次封装，
 *                  提供 WiFi 连接、TCP 数据收发、浮点数帧解析等功能。
 *                  适用于智能车上位机通信场景，支持接收如 "2.89,23.23,43.23,5756" 的逗号分隔浮点数据帧，
 *                  也支持向上位机发送同格式的数据帧。
 *
 *  @protocol       TCP (传输控制协议, 透传模式)
 *                  - 模块作为 TCP Client, 上位机作为 TCP Server
 *                  - 采用透传模式 (WIFI_UART_SERIANET): 建立连接后数据直接通过 UART 透传, 无需 AT 封装
 *                  - 上位机必须先启动 TCP Server 监听, 模块才能连接成功
 *
 *  @module         逐飞科技 WIFI模块 WF6B21-UART
 *  @interface      UART 接口 (通过 AT 指令配置)
 *
 *  @hardware       硬件连接说明 (引脚定义在 zf_device_wifi_uart.h 中配置):
 *                  -------------------------------------------------------
 *                  | 模块引脚    | 芯片引脚              | 说明           |
 *                  |------------|----------------------|----------------|
 *                  | RX         | WIFI_UART_TX_PIN (D17) | 模块接收       |
 *                  | TX         | WIFI_UART_RX_PIN (D16) | 模块发送       |
 *                  | RTS        | WIFI_UART_RTS_PIN (D26)| 流控 (只读)    |
 *                  | RST        | WIFI_UART_RST_PIN (D27)| 硬件复位       |
 *                  | 5V         | 5V                   | 电源正极        |
 *                  | GND        | GND                  | 电源地          |
 *                  -------------------------------------------------------
 *
 *  @attention      1. 必须使用 5V 电源供电 (不要仅用调试器供电, 会导致模块欠压)
 *                  2. WiFi 名称/密码在本文件的 WIFI_SSID / WIFI_PASSWORD 宏定义中修改
 *                  3. 目标 IP 地址和端口在 zf_device_wifi_uart.h 中的
 *                     WIFI_UART_TARGET_IP / WIFI_UART_TARGET_PORT 宏中修改
 *                  4. isr.c 中 LPUART8_IRQHandler 必须调用 wireless_module_uart_handler():
 *                     void LPUART8_IRQHandler(void)
 *                     {
 *                         if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART8))
 *                         {
 *                             if(NULL != wireless_module_uart_handler)
 *                                 wireless_module_uart_handler();
 *                         }
 *                         LPUART_ClearStatusFlags(LPUART8, kLPUART_RxOverrunFlag);
 *                     }
 *                  5. 上位机必须先启动 TCP Server 监听端口, 然后再给模块上电/复位
 *
 *  @date           2026-05-24
 ********************************************************************************************************************/

#ifndef __WIFI_H__
#define __WIFI_H__

#include "zf_common_typedef.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "debug_config.h"

/*------------------------------------------------------------------------------------------------------------------
 *  用户配置宏定义
 *------------------------------------------------------------------------------------------------------------------*/

/**
 * @def     WIFI_SSID
 * @brief   要连接的 WiFi 热点名称 (SSID)
 * @note    修改为你实际使用的路由器或手机热点名称
 *          长度不超过 32 个字符
 */
/* 常用网络配置（当前启用 435）。以后切换时只需改 WIFI_SSID/WIFI_PASSWORD
 * 指向的配置宏，不必重新查找密码。 */
#define WIFI_PROFILE_435_SSID       "435"
#define WIFI_PROFILE_435_PASSWORD   "435435435"
#define WIFI_PROFILE_LLY_SSID       "lly"
#define WIFI_PROFILE_LLY_PASSWORD   "p7krsest"

#define WIFI_SSID                   WIFI_PROFILE_LLY_SSID

/**
 * @def     WIFI_PASSWORD
 * @brief   WiFi 热点密码
 * @note    如果 WiFi 没有密码, 请将密码替换为 NULL
 *          长度不超过 64 个字符
 */
#define WIFI_PASSWORD               WIFI_PROFILE_LLY_PASSWORD

/**
 * @def     WIFI_RX_BUF_SIZE
 * @brief   WiFi 接收缓冲区大小 (单位: 字节)
 * @note    取值范围: 64 ~ 4096, 需要能容纳一帧完整数据
 *          默认 256 字节, 足够容纳常规浮点数据帧
 */
#define WIFI_RX_BUF_SIZE        256

/**
 * @def     WIFI_FLOAT_MAX_COUNT
 * @brief   单帧中最多可解析的浮点数个数
 * @note    取值范围: 1 ~ 255
 *          例如上位机发送 "2.89,23.23,43.23,5756" 包含4个浮点数
 */
#define WIFI_FLOAT_MAX_COUNT    10

/**
 * @def     WIFI_LOG_MSG_SIZE
 * @brief   日志队列单条消息的最大字节数 (含结尾 '\0')
 * @note    各任务的日志先格式化成字符串再投递到队列, 超出部分会被截断。
 *          与 SBF Log() 内部缓冲区大小 (128) 保持一致, 常规日志足够。
 */
#define WIFI_LOG_MSG_SIZE       128

/**
 * @def     WIFI_LOG_QUEUE_LEN
 * @brief   日志队列可缓存的消息条数
 * @note    队列占用 RAM ≈ WIFI_LOG_MSG_SIZE * WIFI_LOG_QUEUE_LEN 字节,
 *          从 FreeRTOS 堆 (configTOTAL_HEAP_SIZE) 中分配。
 *          深度越大越能吸收突发日志, 队列满时新日志被丢弃 (不阻塞生产者任务)。
 */
#define WIFI_LOG_QUEUE_LEN      16


/*------------------------------------------------------------------------------------------------------------------
 *  数据结构定义
 *------------------------------------------------------------------------------------------------------------------*/

/**
 * @struct  wifi_frame_t
 * @brief   WiFi 接收数据帧解析结果结构体
 *
 * @details 用于存储从上位机接收到的逗号分隔浮点数据帧解析后的结果
 *          上位机发送的数据格式示例: "2.89,23.23,43.23,5756\n"
 *
 * @member  data    解析到的浮点数数组
 * @member  count   本帧中实际解析到的浮点数个数 (0 ~ WIFI_FLOAT_MAX_COUNT)
 * @member  valid   帧数据是否有效 (0: 无效, 1: 有效)
 */
typedef struct
{
    float   data[WIFI_FLOAT_MAX_COUNT];
    uint8   count;
    uint8   valid;
} wifi_frame_t;

/**
 * @var     wifi_rx_frame
 * @brief   全局接收帧结构体实例
 * @details 调用 wifi_receive() 后, 解析结果自动存入此变量
 *          可在任意位置通过 wifi_rx_frame.data[i] 读取解析后的浮点数
 */
extern wifi_frame_t wifi_rx_frame;

/**
 * @var     wifi_log_queue
 * @brief   日志消息队列句柄
 * @details 各任务(生产者)调用 wifi_printf 或 DEBUG_PRINTF 时, 把已格式化的
 *          日志字符串投递到本队列; Wifi_Task(消费者)统一取出并经 WiFi 发送。
 *          这样耗时的 UART 透传发送只发生在最低优先级的 Wifi_Task 中,
 *          不再阻塞电机/推箱子等控制逻辑任务。
 *          创建前为 NULL, 须先调用 wifi_log_queue_init()。
 */
extern QueueHandle_t wifi_log_queue;

/*------------------------------------------------------------------------------------------------------------------
 *  函数声明
 *------------------------------------------------------------------------------------------------------------------*/

/**
 * @brief   创建日志消息队列 (调度器启动前调用一次)
 *
 * @details 在 APP_FreeRTOS_Start() 中、vTaskStartScheduler() 之前调用,
 *          确保任何任务运行(投递日志)时队列句柄已就绪。
 *
 * @note    队列容量为 WIFI_LOG_QUEUE_LEN 条, 每条 WIFI_LOG_MSG_SIZE 字节。
 */
void wifi_log_queue_init(void);

/**
 * @brief   把一条日志投递到日志队列 (生产者 API, 非阻塞)
 *
 * @param   msg     [in] 已格式化好的日志字符串 (以 '\0' 结尾)
 *
 * @details 立即返回, 不进行任何 UART 发送, 因此可在控制循环等时间敏感任务中安全调用。
 *          - 超过 WIFI_LOG_MSG_SIZE-1 的部分会被截断;
 *          - 队列已满时直接丢弃本条日志(不等待), 保证生产者不被阻塞;
 *          - 队列尚未创建(NULL)时同样直接返回。
 *
 * @note    真正的发送由 Wifi_Task 调用 wifi_log_flush() 完成。
 */
void wifi_log_enqueue(const char *msg);

/**
 * @brief   取出队列中全部待发日志并经 WiFi 发送 (消费者 API)
 *
 * @details 由 Wifi_Task 周期性调用, 循环 xQueueReceive 直到队列清空,
 *          逐条调用 wifi_send_string 经 TCP 透传发出。
 *          阻塞式的 UART 发送集中在此处(最低优先级任务), 不影响其他任务。
 */
void wifi_log_flush(void);

/**
 * @brief   WiFi 模块初始化 (连接WiFi + 建立TCP连接)
 *
 * @param   void    无参数 (WiFi名称和密码通过 WIFI_SSID / WIFI_PASSWORD 宏配置)
 *
 * @return  uint8   初始化结果
 *                  - 0: 初始化成功
 *                  - 该函数内部会一直重试直到成功, 正常情况下总是返回 0
 *
 * @note    调用前提:
 *          1. 必须先调用 clock_init() 和 debug_init()
 *          2. isr.c 中 LPUART8_IRQHandler 需调用 wireless_module_uart_handler()
 *          3. 确保 zf_device_wifi_uart.h 中 WIFI_UART_TARGET_IP 设置为上位机的 IP 地址
 *          4. 确保 zf_device_wifi_uart.h 中 WIFI_UART_TARGET_PORT 设置为上位机监听的端口号
 *          5. 上位机必须先启动 TCP Server 监听, 否则模块会一直重试连接
 *
 * @warning 初始化过程会阻塞数秒 (WiFi 连接 + TCP 握手)
 */
uint8 wifi_module_init(void);

/**
 * @brief   解析逗号分隔的浮点数字符串帧
 *
 * @param   str     [in]  待解析的字符串指针 (不可为 NULL, 格式如 "2.89,23.23,43.23")
 * @param   frame   [out] 解析结果输出结构体指针 (不可为 NULL)
 *
 * @return  uint8   0: 解析成功 (至少解析到1个浮点数), 1: 解析失败
 *
 * @note    该函数通常由 wifi_receive() 内部自动调用, 一般不需要用户手动调用
 */
uint8 wifi_parse_frame(const char *str, wifi_frame_t *frame);

/**
 * @brief   从 WiFi 模块接收数据并自动解析为浮点数帧
 *
 * @param   void    无参数
 *
 * @return  uint32  本次接收到的原始字节数 (0: 未收到; >0: 已收到并解析到 wifi_rx_frame)
 *
 * @note    非阻塞调用, 建议在 FreeRTOS 任务中周期性调用 (推荐间隔: 10~100ms)
 *          需要 isr.c 中的 UART 中断正确配置 (调用 wireless_module_uart_handler)
 *
 * @code
 *          uint32 rx_len = wifi_receive();
 *          if(rx_len > 0 && wifi_rx_frame.valid)
 *          {
 *              float kp = wifi_rx_frame.data[0];
 *          }
 * @endcode
 */
uint32 wifi_receive(void);

/**
 * @brief   通过 WiFi (TCP 透传) 发送字符串到上位机
 *
 * @param   str     [in] 要发送的字符串指针 (以 '\0' 结尾, 不可为 NULL)
 *
 * @return  uint8   0: 发送成功, 1: 发送失败
 *
 * @code
 *          wifi_send_string("Hello from RT1064!\n");
 * @endcode
 */
uint8 wifi_send_string(const char *str);

/**
 * @brief   将浮点数数组格式化为逗号分隔字符串并通过 WiFi (TCP) 发送
 *
 * @param   data    [in] 浮点数数组指针 (不可为 NULL)
 * @param   count   [in] 要发送的浮点数个数 (1 ~ WIFI_FLOAT_MAX_COUNT)
 *
 * @return  uint8   0: 发送成功, 1: 发送失败
 *
 * @note    发送格式: "浮点数1,浮点数2,...,浮点数N\n", 每个浮点数保留2位小数
 *
 * @code
 *          float pid_data[4] = {target, actual, output, error};
 *          wifi_send_floats(pid_data, 4);
 *          // 上位机收到: "100.00,98.50,15.30,1.50\n"
 * @endcode
 */
uint8 wifi_send_floats(const float *data, uint8 count);

/**
 * @brief   WiFi 版格式化调试打印 (printf 的无线替代品)
 *
 * @param   fmt     [in] 格式化字符串 (用法同 printf)
 * @param   ...          可变参数
 *
 * @return  uint8   0: 已投递到日志队列(或队列满被丢弃); 1: 失败 (参数无效 / 格式化出错)
 *
 * @note    本函数始终编译有效。如需全局控制输出通道, 请使用 DEBUG_PRINTF 宏
 *          (定义于 debug_config.h), 它根据 DEBUG_MODE 自动路由到 printf(串口) /
 *          wifi_printf(WiFi) / 空操作(关闭)。
 *
 * @note    本函数不直接发送, 而是把格式化后的字符串投递到日志队列(非阻塞),
 *          由 Wifi_Task 统一取出经 WiFi 发送。因此可在任意任务中安全调用,
 *          不会因 UART 发送耗时拖慢调用任务。
 *
 * @warning 仅在 WiFi+TCP 连接建立后, 实际数据才会被 Wifi_Task 发出;
 *          连接前的调试请用 printf 走串口。
 *
 * @code
 *          // 直接调用 (不受 DEBUG_MODE 影响)
 *          wifi_printf("enc=%d speed=%.2f\r\n", enc_val, speed);
 *
 *          // 推荐: 使用 DEBUG_PRINTF 宏 (由 DEBUG_MODE 控制输出通道)
 *          DEBUG_PRINTF("enc=%d speed=%.2f\r\n", enc_val, speed);
 * @endcode
 */
uint8 wifi_printf(const char *fmt, ...);

#endif /* __WIFI_H__ */

/*********************************************************************************************************************
 *
 *  ============================== 完整使用案例 ==============================
 *
 *  ------------------------------ 前提条件 ----------------------------------
 *
 *  1. 硬件连接:
 *     将 WF6B21-UART 模块按照上方引脚表连接到 RT1064 核心板
 *     务必使用 5V 电源供电
 *
 *  2. WiFi 配置:
 *     - 修改本文件中 WIFI_SSID 为你的路由器/手机热点名称
 *     - 修改本文件中 WIFI_PASSWORD 为你的 WiFi 密码
 *
 *  3. 上位机 IP 配置:
 *     - 打开 zf_device_wifi_uart.h
 *     - 将 WIFI_UART_TARGET_IP 修改为你电脑的 IP 地址 (如 "192.168.1.100")
 *     - 将 WIFI_UART_TARGET_PORT 修改为上位机 TCP Server 监听端口 (如 "8086")
 *
 *  4. 中断配置 (isr.c) ---- 关键!:
 *     UART 版本需要配置 LPUART8 中断 (而非 SPI 版本的 GPIO 中断):
 *
 *     void LPUART8_IRQHandler(void)
 *     {
 *         if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART8))
 *         {
 *             if(NULL != wireless_module_uart_handler)
 *             {
 *                 wireless_module_uart_handler();  // WiFi UART 中断处理 (必须保留)
 *             }
 *         }
 *         LPUART_ClearStatusFlags(LPUART8, kLPUART_RxOverrunFlag);
 *     }
 *
 *  ------------------------------ 上位机启动顺序 (重要!) ----------------------
 *
 *      [第1步] 电脑连接 WiFi
 *      [第2步] 打开网络调试助手, 选择 TCP Server 模式, 点击"监听"
 *      [第3步] 给模块上电 / 复位下载程序
 *      [第4步] 等待模块连接成功 (串口会打印 "初始化完成")
 *      [第5步] 网络调试助手会显示有客户端连入, 即可开始收发数据
 *
 *  ------------------------------ 案例: FreeRTOS 任务中使用 ------------------
 *
 *  // 在 WiFi 任务中收发数据
 *  void WiFi_Task(void *param)
 *  {
 *      wifi_module_init();   // WiFi 初始化 (阻塞直到成功)
 *
 *      float pid_send[4];
 *      while(1)
 *      {
 *          // 接收上位机下发的 PID 参数: "Kp,Ki,Kd"
 *          if(wifi_receive() > 0 && wifi_rx_frame.valid)
 *          {
 *              if(wifi_rx_frame.count >= 3)
 *              {
 *                  float new_kp = wifi_rx_frame.data[0];
 *                  float new_ki = wifi_rx_frame.data[1];
 *                  float new_kd = wifi_rx_frame.data[2];
 *              }
 *          }
 *
 *          // 上报当前状态给上位机
 *          pid_send[0] = target_speed;
 *          pid_send[1] = actual_speed;
 *          pid_send[2] = pid_output;
 *          pid_send[3] = error;
 *          wifi_send_floats(pid_send, 4);
 *
 *          vTaskDelay(pdMS_TO_TICKS(50));
 *      }
 *  }
 *
 ********************************************************************************************************************/
