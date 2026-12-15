/*********************************************************************************************************************
 *  @file           debug_config.h
 *  @brief          统一调试打印开关 — 编译期选择输出通道
 *
 *  @description    本文件提供一份集中式的调试打印开关，修改一个宏即可切换:
 *                  - 串口打印 (DEBUG_MODE_SERIAL): 所有调试信息通过 Debug UART1 (printf) 输出
 *                  - WIFI 打印 (DEBUG_MODE_WIFI):   所有调试信息通过 WiFi TCP 日志队列输出
 *                  - 关闭打印 (DEBUG_MODE_OFF):     所有调试打印编译为空操作
 *
 *  @usage          在需要调试打印的 .c 文件中:
 *                  #include "debug_config.h"
 *                  DEBUG_PRINTF("enc=%d speed=%.2f\r\n", enc_val, speed);
 *
 *                  用法与 printf 完全一致，模式切换无需修改业务代码。
 *
 *  @attention      当 DEBUG_MODE == DEBUG_MODE_WIFI 时，使用 DEBUG_PRINTF 的文件
 *                  必须在此头文件之前 #include "wifi.h"，否则 wifi_printf 未声明。
 *                  推荐 include 顺序: wifi.h → debug_config.h → 其他
 *
 *  @date           2026-07-05
 ********************************************************************************************************************/

#ifndef __DEBUG_CONFIG_H__
#define __DEBUG_CONFIG_H__

#include <stdio.h>

/* ================================================================
 *  调试打印模式定义
 *
 *  修改 DEBUG_MODE 的值即可全局切换输出通道。
 *
 *  各模式说明:
 *    DEBUG_MODE_SERIAL  串口打印 — printf 直接输出到 Debug UART1 (LPUART1)
 *    DEBUG_MODE_WIFI    WIFI 打印 — 通过 wifi_printf 投递到日志队列，由
 *                        Wifi_Task 统一经 TCP 发送至上位机
 *    DEBUG_MODE_OFF     关闭打印 — 所有 DEBUG_PRINTF 编译为空操作
 * ================================================================ */

#define DEBUG_MODE_SERIAL   1
#define DEBUG_MODE_WIFI     2
#define DEBUG_MODE_OFF      0

/* ═══════════════════════════════════════════════════════════════
 *  <<< 在此修改当前调试模式 >>>
 * ═══════════════════════════════════════════════════════════════ */
#define DEBUG_MODE          DEBUG_MODE_SERIAL
/* ═══════════════════════════════════════════════════════════════ */

/* ================================================================
 *  统一调试打印宏 DEBUG_PRINTF
 *
 *  用法: DEBUG_PRINTF("格式化字符串", arg1, arg2, ...);
 *
 *  行为（按 DEBUG_MODE）:
 *    SERIAL → printf(fmt, ...)          — 串口直达
 *    WIFI   → wifi_printf(fmt, ...)     — 日志队列 → TCP 发出
 *    OFF    → ((void)0)                 — 编译优化掉
 * ================================================================ */

#if DEBUG_MODE == DEBUG_MODE_SERIAL
    /* --- 串口模式: 直接走 Debug UART1 --- */
    #define DEBUG_PRINTF(fmt, ...)   printf(fmt, ##__VA_ARGS__)

#elif DEBUG_MODE == DEBUG_MODE_WIFI
    /* --- WIFI 模式: 投递到日志队列 ---
     * 注意: 使用此模式前必须已 #include "wifi.h"，否则 wifi_printf 未声明。
     * 此处不自动 include wifi.h 是为了避免循环依赖
     * (wifi.h → debug_config.h → wifi.h)。 */
    #define DEBUG_PRINTF(fmt, ...)   wifi_printf(fmt, ##__VA_ARGS__)

#elif DEBUG_MODE == DEBUG_MODE_OFF
    /* --- 关闭模式: 编译为空操作 --- */
    #define DEBUG_PRINTF(fmt, ...)   ((void)0)

#else
    #error "DEBUG_MODE 无效! 请设置为 DEBUG_MODE_SERIAL / DEBUG_MODE_WIFI / DEBUG_MODE_OFF"
#endif

#endif /* __DEBUG_CONFIG_H__ */
