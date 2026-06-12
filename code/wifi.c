/*********************************************************************************************************************
 *  @file           wifi.c
 *  @brief          逐飞科技 WIFI-UART (WF6B21-UART) 模块驱动封装 源文件
 *
 *  @description    基于逐飞 zf_device_wifi_uart 底层驱动的二次封装，提供:
 *                  - WiFi 连接和 TCP 通道建立 (模块作为 TCP Client)
 *                  - 从上位机接收逗号分隔浮点数据帧 (如 "2.89,23.23,43.23,5756")
 *                  - 向上位机发送浮点数组或任意字符串
 *
 *  @protocol       TCP (传输控制协议)
 *                  与 UDP 的主要区别:
 *                  - TCP 是面向连接的, 发送前必须先建立连接 (三次握手)
 *                  - TCP 保证数据可靠按序到达, 丢包会自动重传
 *                  - 上位机必须先启动 TCP Server, 模块作为 Client 去连接
 *
 *  @note           与 SPI 版本的主要差异:
 *                  - 通信接口: SPI → UART (使用 AT 指令集配置模块)
 *                  - 底层驱动: zf_device_wifi_spi → zf_device_wifi_uart
 *                  - 中断处理: GPIO 中断 → LPUART8 中断 (调用 wireless_module_uart_handler)
 *                  - IP/端口配置: 改在 zf_device_wifi_uart.h 的 WIFI_UART_TARGET_IP/PORT 宏中修改
 *
 *  @date           2026-05-24
 ********************************************************************************************************************/

#include "wifi.h"
#include "zf_common_headfile.h"
#include "zf_device_wifi_uart.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include "App_FreeRTOS.h"
#include "task.h"

/**
 * @def     WIFI_DEBUG_ENABLE
 * @brief   调试打印总开关 (控制 wifi_printf)
 * @note    1: 开启调试打印, wifi_printf 正常通过 WiFi (TCP) 输出
 *          0: 关闭调试打印, wifi_printf 编译为空操作 (不发送数据, 不占用运行时间)
 *          仅影响 wifi_printf 调试输出; wifi_send_string / wifi_send_floats
 *          等数据发送函数不受此开关控制。
 */
#define WIFI_DEBUG_ENABLE       1

// 须在 libraries\zf_device\zf_device_wifi_uart.h 修改 IP 地址和端口号为上位机的 IP 地址和监听端口号
/*------------------------------------------------------------------------------------------------------------------
 *  全局变量
 *------------------------------------------------------------------------------------------------------------------*/

/** @brief 全局接收帧结构体, 调用 wifi_receive() 后结果自动存入此变量 */
wifi_frame_t wifi_rx_frame;

/** @brief 日志消息队列句柄, 由 wifi_log_queue_init() 创建; 未创建前为 NULL */
QueueHandle_t wifi_log_queue = NULL;

/*------------------------------------------------------------------------------------------------------------------
 *  私有变量
 *------------------------------------------------------------------------------------------------------------------*/

/** @brief WiFi UART 原始接收缓冲区 (模块内部使用, 外部不可直接访问) */
static uint8 wifi_rx_buffer[WIFI_RX_BUF_SIZE];

/*------------------------------------------------------------------------------------------------------------------
 *  函数实现
 *------------------------------------------------------------------------------------------------------------------*/

/**
 * @brief   WiFi 模块初始化 (连接 WiFi + 建立 TCP Client 连接)
 *
 * @details 执行流程:
 *          1. 等待 300ms 确保模块上电稳定
 *          2. 调用 wifi_uart_init() 通过 AT 指令连接到指定 WiFi 热点 (失败则循环重试)
 *          3. 通过 Debug 串口打印模块固件版本、MAC地址、IP地址
 *          4. 如果 WIFI_UART_AUTO_CONNECT == 0 (手动连接模式):
 *             调用 wifi_uart_connect_tcp_servers() 建立到上位机的 TCP 连接 (失败则循环重试)
 *          5. 清空接收帧结构体
 *
 * @param   void    无参数
 *
 * @return  uint8
 *          - 0: 初始化成功 (WiFi 连接 + TCP 连接均已建立)
 *          - 函数内部会阻塞重试, 正常情况下总是返回 0
 *
 * @note    调用前必须先执行:
 *          - clock_init(SYSTEM_CLOCK_600M);  // 系统时钟初始化
 *          - debug_init();                   // 调试串口初始化
 *
 * @note    TCP 连接顺序 (重要!):
 *          因为模块作为 TCP Client, 上位机作为 TCP Server, 所以:
 *          1. 先在电脑上打开网络调试助手, 选择 "TCP Server" 模式, 点击"监听"
 *          2. 然后再给模块上电 / 复位
 *          如果顺序反了, 模块会一直打印 "TCP 连接 Server 失败", 直到上位机启动 Server 为止
 *
 * @warning 此函数是阻塞式的, 连接 WiFi 和建立 TCP 可能耗时数秒
 *          如果一直卡在此函数, 请检查:
 *          - WiFi 名称和密码是否正确
 *          - 模块硬件连接是否正确 (RX/TX/RTS/RST 引脚)
 *          - 是否使用了 5V 电源供电
 *          - 上位机 TCP Server 是否已经启动并监听
 *          - WIFI_UART_TARGET_IP 是否为上位机的实际 IP 地址
 */
uint8 wifi_module_init(void)
{
    /* 第1步: 等待模块上电稳定 */
    vTaskDelay(pdMS_TO_TICKS(300));

    /* 第2步: 通过 AT 指令初始化模块并连接 WiFi 热点 (失败则循环重试) */
    /*
     * wifi_uart_init() 内部会执行:
     *   - 硬件复位模块 (RST 引脚或软件 AT+RST)
     *   - 发送 AT 指令配置 UART 波特率、关闭回显
     *   - 设置 Station 模式并连接指定 WiFi
     *   - 获取模块版本、IP、MAC 信息
     *   - 如果 WIFI_UART_AUTO_CONNECT 非 0, 还会自动建立 TCP/UDP 连接
     */
    while(wifi_uart_init(WIFI_SSID, WIFI_PASSWORD, WIFI_UART_STATION))
    {
        printf("\r\n[WiFi] 初始化失败, 正在重试...");
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    /* 第3步: 打印模块信息 (通过 Debug 串口输出) */
    printf("\r\n[WiFi] ==================== 模块信息 ====================");
    printf("\r\n[WiFi] 固件版本 : %s", wifi_uart_information.wifi_uart_version);   // 例如 "2.2.0.0"
    printf("\r\n[WiFi] MAC 地址 : %s", wifi_uart_information.wifi_uart_mac);       // 例如 "AA:BB:CC:DD:EE:FF"
    printf("\r\n[WiFi] IP  地址 : %s", wifi_uart_information.wifi_uart_local_ip);  // 例如 "192.168.43.50"
    printf("\r\n[WiFi] ====================================================");

    /* 第4步: 如果未开启自动连接 (WIFI_UART_AUTO_CONNECT == 0), 则手动建立 TCP Client 连接 */
    /*
     * TCP 连接说明:
     * - wifi_uart_connect_tcp_servers() 会向模块发送 AT+CIPSTARTEX 指令
     * - 模块执行三次握手连接上位机 TCP Server
     * - 连接成功后进入透传模式 (WIFI_UART_SERIANET), 后续收发数据直接通过 UART 透传
     */
    if(0 == WIFI_UART_AUTO_CONNECT)
    {
        while(wifi_uart_connect_tcp_servers(
            WIFI_UART_TARGET_IP,                // 上位机(TCP Server)的 IP 地址 (在 zf_device_wifi_uart.h 中配置)
            WIFI_UART_TARGET_PORT,              // 上位机(TCP Server)的监听端口  (在 zf_device_wifi_uart.h 中配置)
            WIFI_UART_SERIANET))                // 使用透传模式, 数据直接通过 UART 收发, 无需 AT 封装
        {
            printf("\r\n[WiFi] TCP 连接 Server 失败, 正在重试...");
            printf("\r\n[WiFi]   Server IP   = %s", WIFI_UART_TARGET_IP);
            printf("\r\n[WiFi]   Server 端口 = %s", WIFI_UART_TARGET_PORT);
            printf("\r\n[WiFi]   请确认上位机 TCP Server 已启动并监听!");
            vTaskDelay(pdMS_TO_TICKS(500));
        }
    }

    printf("\r\n[WiFi] 初始化完成, WiFi 和 TCP 连接均已建立!\r\n");

    /* 第5步: 清空接收帧结构体 */
    memset(&wifi_rx_frame, 0, sizeof(wifi_rx_frame));

    return 0;
}

/**
 * @brief   解析逗号分隔的浮点数字符串帧
 *
 * @details 将 "2.89,23.23,43.23,5756" 格式的字符串解析为浮点数数组
 *          处理流程:
 *          1. 参数有效性检查
 *          2. 拷贝到临时缓冲区 (避免修改原始字符串)
 *          3. 去除尾部的 '\r', '\n', 空格
 *          4. 以逗号 ',' 为分隔符, 逐个解析浮点数
 *          5. 将结果填入 frame 结构体
 *
 * @param   str     [in]  待解析的原始字符串
 *                  - 不可为 NULL
 *                  - 格式: 逗号分隔的数值, 如 "2.89,23.23,43.23,5756"
 *                  - 支持: 正数、负数、整数、小数 (如 "-1.5,0,100,3.14")
 *                  - 允许尾部有 '\r', '\n', 空格 (会自动去除)
 *                  - 最大长度: WIFI_RX_BUF_SIZE - 1 (默认 255 字节)
 *
 * @param   frame   [out] 解析结果输出到的结构体
 *                  - 不可为 NULL
 *                  - 成功: frame->data[] 按顺序存储浮点数,
 *                          frame->count = 解析到的个数,
 *                          frame->valid = 1
 *                  - 失败: frame->valid = 0, 其他字段不保证有效
 *
 * @return  uint8   解析结果
 *                  - 0: 成功 (解析到 >= 1 个浮点数)
 *                  - 1: 失败 (参数无效 / 输入为空 / 无法解析)
 *
 * @note    浮点数精度: 使用 atof() 转换, 精度约 6~7 位有效数字 (float)
 *          如果超过 WIFI_FLOAT_MAX_COUNT 个数值, 多余部分会被忽略
 *
 * @code
 *          // 示例: 手动解析一个字符串
 *          wifi_frame_t result;
 *          wifi_parse_frame("10.5,-3.14,0,255", &result);
 *          // result.data[0] = 10.5f
 *          // result.data[1] = -3.14f
 *          // result.data[2] = 0.0f
 *          // result.data[3] = 255.0f
 *          // result.count   = 4
 *          // result.valid   = 1
 * @endcode
 */
uint8 wifi_parse_frame(const char *str, wifi_frame_t *frame)
{
    char    buf[WIFI_RX_BUF_SIZE];  // 临时缓冲区, 避免修改原始字符串
    char   *token;                  // 当前分割出的子串指针
    char   *saveptr;                // strtok_r 内部状态指针
    uint8   idx = 0;                // 当前已解析的浮点数计数

    /* 参数有效性检查 */
    if(str == NULL || frame == NULL || strlen(str) == 0)
    {
        if(frame != NULL)
        {
            frame->valid = 0;
        }
        return 1;
    }

    /* 拷贝到临时缓冲区 */
    strncpy(buf, str, WIFI_RX_BUF_SIZE - 1);
    buf[WIFI_RX_BUF_SIZE - 1] = '\0';

    /* 去除尾部的回车、换行、空格 */
    uint16 len = strlen(buf);
    while(len > 0 && (buf[len - 1] == '\r' || buf[len - 1] == '\n' || buf[len - 1] == ' '))
    {
        buf[--len] = '\0';
    }

    if(len == 0)
    {
        frame->valid = 0;
        return 1;
    }

    /* 以逗号为分隔符逐个解析浮点数 */
    token = strtok_r(buf, ",", &saveptr);
    while(token != NULL && idx < WIFI_FLOAT_MAX_COUNT)
    {
        frame->data[idx] = (float)atof(token);     // 将字符串转换为 float
        idx++;
        token = strtok_r(NULL, ",", &saveptr);      // 继续解析下一个
    }

    /* 填写解析结果 */
    frame->count = idx;
    frame->valid = (idx > 0) ? 1 : 0;

    return (idx > 0) ? 0 : 1;
}

/**
 * @brief   从 WiFi 模块接收数据并自动解析
 *
 * @details 执行流程:
 *          1. 清空接收缓冲区
 *          2. 调用 wifi_uart_read_buffer() 通过 UART 读取模块透传的数据
 *          3. 如果收到数据, 自动调用 wifi_parse_frame() 解析
 *          4. 解析结果存入全局变量 wifi_rx_frame
 *
 * @param   void    无参数
 *
 * @return  uint32  本次接收到的原始字节数
 *                  - 0:  没有新数据
 *                  - >0: 收到的字节数, wifi_rx_frame 已更新
 *                  - 最大值: WIFI_RX_BUF_SIZE - 1 (默认 255)
 *
 * @note    非阻塞函数, 无数据时立即返回 0
 *          建议调用间隔: 10ms ~ 100ms
 *
 * @note    数据来源:
 *          UART 中断 → wifi_uart_callback() → FIFO → wifi_uart_read_buffer()
 *          需要确保 isr.c 的 LPUART8_IRQHandler 中已调用 wireless_module_uart_handler()
 *
 * @code
 *          // 典型用法: 在循环中轮询接收
 *          while(1)
 *          {
 *              if(wifi_receive() > 0 && wifi_rx_frame.valid)
 *              {
 *                  float kp = wifi_rx_frame.data[0];
 *                  float ki = wifi_rx_frame.data[1];
 *                  float kd = wifi_rx_frame.data[2];
 *              }
 *              vTaskDelay(pdMS_TO_TICKS(50));
 *          }
 * @endcode
 */
uint32 wifi_receive(void)
{
    uint32 len;

    /* 清空接收缓冲区 */
    memset(wifi_rx_buffer, 0, WIFI_RX_BUF_SIZE);

    /* 通过 UART FIFO 从 WiFi 模块读取数据 */
    len = wifi_uart_read_buffer(wifi_rx_buffer, WIFI_RX_BUF_SIZE - 1);

    if(len > 0)
    {
        /* 确保字符串以 '\0' 结尾 */
        wifi_rx_buffer[len] = '\0';

        /* 自动解析为浮点数帧, 结果存入 wifi_rx_frame */
        wifi_parse_frame((const char *)wifi_rx_buffer, &wifi_rx_frame);
    }

    return len;
}

/**
 * @brief   通过 WiFi (TCP 透传) 发送字符串到上位机
 *
 * @details 执行流程:
 *          1. 参数有效性检查
 *          2. 调用 wifi_uart_send_buffer() 将数据通过 UART 发送
 *          3. 在透传模式下, 数据直接通过 TCP 连接转发到上位机
 *
 * @param   str     [in] 要发送的 C 字符串 (以 '\0' 结尾)
 *                  - 不可为 NULL
 *                  - 可以包含任意可打印字符和控制字符 (\r, \n 等)
 *
 * @return  uint8   发送结果
 *                  - 0: 发送成功
 *                  - 1: 发送失败 (str 为 NULL, 或未建立 TCP 连接)
 *
 * @note    透传模式下 (WIFI_UART_SERIANET), 写入 UART 的数据会直接通过 TCP 流发出
 *          不需要像指令模式那样发送 AT+CIPSEND 封装
 *
 * @code
 *          // 发送简单消息
 *          wifi_send_string("Hello!\n");
 *
 *          // 发送带格式的调试信息
 *          char msg[128];
 *          snprintf(msg, sizeof(msg), "encoder=%d,speed=%.2f\n", enc_val, speed);
 *          wifi_send_string(msg);
 * @endcode
 */
uint8 wifi_send_string(const char *str)
{
    uint32 remain;

    /* 参数检查 */
    if(str == NULL)
    {
        return 1;
    }

    /* 通过 UART 透传模式发送数据, TCP 协议栈会自动将数据通过 TCP 连接发出 */
    remain = wifi_uart_send_buffer((const uint8 *)str, strlen(str));

    /* remain == 0 表示全部发送成功, >0 表示有 remain 字节未能发送 */
    return (remain == 0) ? 0 : 1;
}

/**
 * @brief   将浮点数数组格式化为逗号分隔字符串并通过 TCP 发送
 *
 * @details 执行流程:
 *          1. 参数有效性检查
 *          2. 将 data[0] ~ data[count-1] 格式化为 "%.2f,%.2f,...,%.2f\n"
 *          3. 调用 wifi_send_string() 通过 TCP 透传发送格式化后的字符串
 *
 *          格式化示例:
 *          - 输入: data = {2.89, 23.23, 43.23, 5756.0}, count = 4
 *          - 输出: "2.89,23.23,43.23,5756.00\n"
 *
 * @param   data    [in] float 数组指针
 *                  - 不可为 NULL
 *
 * @param   count   [in] 要发送的浮点数个数
 *                  - 取值范围: 1 ~ WIFI_FLOAT_MAX_COUNT (默认 1~10)
 *                  - 不可为 0
 *
 * @return  uint8   发送结果
 *                  - 0: 格式化并发送成功
 *                  - 1: 失败 (参数无效 / 发送出错)
 *
 * @note    每个浮点数保留 2 位小数 (%.2f 格式)
 *          数据之间用英文逗号 ',' 分隔, 末尾附加换行符 '\n'
 *
 * @code
 *          // 示例: 发送 PID 调试数据
 *          float pid[4] = {100.0f, 98.5f, 15.3f, 1.5f};
 *          wifi_send_floats(pid, 4);
 *          // 上位机收到: "100.00,98.50,15.30,1.50\n"
 * @endcode
 */
uint8 wifi_send_floats(const float *data, uint8 count)
{
    char    buf[WIFI_RX_BUF_SIZE];  // 格式化输出缓冲区
    uint16  offset = 0;             // 当前写入位置偏移量
    uint8   i;                      // 循环计数

    /* 参数检查 */
    if(data == NULL || count == 0)
    {
        return 1;
    }

    /* 逐个格式化浮点数, 用逗号分隔 */
    for(i = 0; i < count; i++)
    {
        /* 从第2个数开始, 在前面加逗号分隔符 */
        if(i > 0)
        {
            buf[offset++] = ',';
        }

        /* 将浮点数格式化为字符串, 保留2位小数 */
        offset += snprintf(buf + offset,                    // 写入位置
                           WIFI_RX_BUF_SIZE - offset,       // 剩余缓冲区大小
                           "%.2f",                          // 格式: 2位小数
                           data[i]);                        // 当前浮点数

        /* 防止缓冲区溢出 */
        if(offset >= WIFI_RX_BUF_SIZE - 2)
        {
            break;
        }
    }

    /* 末尾添加换行符, 方便上位机按行解析 */
    buf[offset++] = '\n';
    buf[offset]   = '\0';

    /* 调用字符串发送函数 (内部通过 TCP 透传发出) */
    return wifi_send_string(buf);
}

/**
 * @brief   WiFi 版格式化调试打印 (printf 的无线替代品)
 *
 * @details 用法和标准 printf 完全一致, 只是输出目标从 Debug 串口改为 WiFi (TCP 透传)。
 *          内部用 vsnprintf 格式化后调用 wifi_send_string 经 TCP 发到上位机。
 *
 * @param   fmt     [in] 格式化字符串 (同 printf), 不可为 NULL
 * @param   ...          可变参数
 *
 * @return  uint8   0: 发送成功; 1: 失败 (参数无效 / 未建立 TCP 连接)
 *
 * @warning 只有在 WiFi+TCP 连接建立之后调用才有效。
 *          连接建立之前的调试信息请仍用 printf 走串口 (例如 wifi_module_init 内部的进度打印)。
 *
 * @note    单次输出最长 WIFI_RX_BUF_SIZE-1 (默认 255) 字节, 超出会被截断。
 *
 * @code
 *          wifi_printf("enc=%d speed=%.2f\r\n", enc_val, speed);
 *          wifi_printf("%5d,%5d,%5d\r\n", acc_x, acc_y, acc_z);
 * @endcode
 */
uint8 wifi_printf(const char *fmt, ...)
{
#if WIFI_DEBUG_ENABLE
    char    buf[WIFI_RX_BUF_SIZE];
    va_list args;
    int     len;

    if(fmt == NULL)
    {
        return 1;
    }

    va_start(args, fmt);
    len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if(len <= 0)
    {
        return 1;
    }

    /* 不直接发送, 而是投递到日志队列, 由 Wifi_Task 统一发出,
     * 避免 UART 透传发送的耗时阻塞调用任务。 */
    wifi_log_enqueue(buf);
    return 0;
#else
    /* WIFI_DEBUG_ENABLE == 0: 调试打印关闭, 直接返回, 不产生任何输出 */
    (void)fmt;
    return 0;
#endif
}

/**
 * @brief   WiFi 日志回调 (适配 SBF_SetLogCallback 的 void(*)(const char*) 签名)
 *
 * @details 注册到 SBF 日志系统后, SBF_Car_Interface 里所有 Log() 输出
 *          会自动通过 WiFi 发出, 而不再走串口 printf。
 *
 * @param   msg     [in] 已格式化好的日志字符串
 *
 * @code
 *          // 在 WiFi 连接建立后注册:
 *          SBF_SetLogCallback(wifi_log_callback);
 * @endcode
 */
void wifi_log_callback(const char *msg)
{
    /* 只投递到日志队列(非阻塞), 真正的 WiFi 发送由 Wifi_Task 完成,
     * 这样 SBF Log() 即便在推箱子/电机任务中触发也不会阻塞它们。 */
    wifi_log_enqueue(msg);
}

/*------------------------------------------------------------------------------------------------------------------
 *  日志消息队列 (生产者: 各任务  消费者: Wifi_Task)
 *------------------------------------------------------------------------------------------------------------------*/

/**
 * @brief   创建日志消息队列 (调度器启动前调用一次)
 */
void wifi_log_queue_init(void)
{
    if(wifi_log_queue == NULL)
    {
        wifi_log_queue = xQueueCreate(WIFI_LOG_QUEUE_LEN, WIFI_LOG_MSG_SIZE);
    }
}

/**
 * @brief   把一条日志投递到日志队列 (生产者 API, 非阻塞)
 *
 * @details 将 msg 安全拷贝(截断并补 '\0')到固定大小的队列项后入队。
 *          - 队列未创建或 msg 为 NULL: 直接返回;
 *          - 队列已满: 立即丢弃本条日志(超时 0, 不阻塞生产者任务)。
 */
void wifi_log_enqueue(const char *msg)
{
    char item[WIFI_LOG_MSG_SIZE];

    if(wifi_log_queue == NULL || msg == NULL)
    {
        return;
    }

    /* 拷贝到定长队列项并保证 '\0' 结尾, 避免发送端 strlen 越界 */
    strncpy(item, msg, WIFI_LOG_MSG_SIZE - 1);
    item[WIFI_LOG_MSG_SIZE - 1] = '\0';

    /* 超时 0: 队列满时直接丢弃, 绝不阻塞调用任务 */
    (void)xQueueSend(wifi_log_queue, item, 0);
}

/**
 * @brief   取出队列中全部待发日志并经 WiFi 发送 (消费者 API, 供 Wifi_Task 调用)
 */
void wifi_log_flush(void)
{
    char item[WIFI_LOG_MSG_SIZE];

    if(wifi_log_queue == NULL)
    {
        return;
    }

    /* 循环取空队列: 阻塞式 UART 发送集中在此处(最低优先级任务) */
    while(xQueueReceive(wifi_log_queue, item, 0) == pdPASS)
    {
        wifi_send_string(item);
    }
}
