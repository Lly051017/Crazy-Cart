#ifndef __UART_H__
#define __UART_H__

#include "zf_common_typedef.h"
#include "stdio.h"
#include "string.h"

/*============================================================================
 * UART4 参数通信接口 (独立于 UART1 Debug printf 接口)
 *
 * 用途区分:
 *   UART1 (LPUART1) - Debug调试串口, 由 debug_init() 初始化, printf 输出
 *   UART4 (LPUART4) - 参数通信串口, 由 uart4_init()  初始化, 上位机参数交互
 *
 * 硬件引脚: TX = C16, RX = C17, 波特率 = 9600
 *============================================================================*/

#define UART4_RX_BUF_SIZE 256   /* 视觉地图帧最长 ~200B, FIFO 由 128 增到 256 防溢出 */

/*-------------------- UART4 初始化 --------------------*/

/**
 * @brief  初始化UART4参数通信串口
 * @note   配置TX=C16, RX=C17, 9600bps, 开启接收中断
 *         与 debug_init() 互不影响, 可任意顺序调用
 */
void uart4_init(void);

/*-------------------- UART4 接收 --------------------*/

/**
 * @brief  UART4接收中断处理函数 (供isr.c中LPUART4_IRQHandler调用)
 */
void uart4_rx_interrupt_handler(void);

/**
 * @brief  从UART4接收FIFO中获取数据
 * @param  buffer  存放接收数据的缓冲区
 * @param  len     需要读取的数据长度
 * @return 实际读取到的数据长度
 */
uint16 uart4_get_rx_data(uint8 *buffer, uint16 len);

/**
 * @brief  获取UART4接收FIFO中当前可用的数据长度
 * @return FIFO中未读数据的字节数
 */
uint32 uart4_get_rx_count(void);

/**
 * @brief  从UART4接收FIFO中取出 1 字节 (供视觉帧逐字节状态机使用)
 * @param  out  存放取出字节的指针
 * @return 1=取到一个字节 / 0=FIFO 为空
 */
uint8 uart4_read_byte(uint8 *out);

/*-------------------- UART4 发送 --------------------*/

/**
 * @brief  通过UART4发送数据
 * @param  data  待发送数据缓冲区
 * @param  len   数据长度
 */
void uart4_send_data(const uint8 *data, uint16 len);

/**
 * @brief  通过UART4发送字符串
 * @param  str   以'\0'结尾的字符串
 */
void uart4_send_string(const char *str);

/**
 * @brief  通过UART4格式化输出 (独立于printf, 不经过Debug串口)
 * @note   内部使用snprintf格式化后通过UART4发送, 与debug_printf互不干扰
 *         示例: uart4_printf("speed=%.2f,angle=%.1f\n", speed, angle);
 */
void uart4_printf(const char *fmt, ...);

/*-------------------- UART4 数据处理 --------------------*/

/**
 * @brief  将UART4接收到的数据原样回传 (用于通信测试/调试)
 */
void uart4_echo_data(void);

/**
 * @brief  解析UART4接收到的逗号分隔浮点参数
 * @param  max_count  最大解析参数个数
 * @note   解析结果存入 uart4_parameter[] 数组
 *         支持格式: "12.5,-3.7,0.0\n"
 */
void uart4_parameter_analysis(uint16 max_count);

/**
 * @brief  清空UART4接收FIFO缓冲区
 */
void uart4_clear_rx_buffer(void);

/*-------------------- UART4 参数存储 (外部访问) --------------------*/

extern float uart4_parameter[64];       // 解析后的参数值数组

/*-------------------- UART4 接收缓冲区 (供Speed_PID等模块兼容访问) --------------------*/

extern uint8  fifo4_rx_buffer[UART4_RX_BUF_SIZE]; // FIFO读出缓冲区 (原始接收数据)
extern uint32 fifo4_rx_index;                     // 缓冲区中有效数据长度

#endif // __UART_H__
