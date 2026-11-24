/*====================================================================================================================
 * 文件名称    vofa.h
 * 文件作用    VOFA+ 上位机通信：JustFloat 波形上传 + 文本命令调参 + 手动发车/停车按钮
 *
 * 为什么不用接收中断：
 *   本工程的 isr.c 不允许改动，且 DEBUG_UART_USE_INTERRUPT = 0，
 *   所以这里用主循环里 uart_query_byte() 轮询，不占用任何中断。
 *===================================================================================================================*/

#ifndef __VOFA_H
#define __VOFA_H

#include "zf_common_headfile.h"

#define VOFA_CH_NUM         (11)         /* 通道数：state / island / err / adc0..adc3 */

extern uint8 vofa_scope_on;             /* 1 = 正在上传波形 */

void vofa_uart_hook(void);              /* 必须在 debug_init() 之前调用 */
void vofa_uart_init(void);             /* 显式初始化无线串口并打开接收中断 */
void vofa_init(void);
void vofa_rx_poll(void);                /* 主循环里调用：解析上位机命令 */
void vofa_tx_poll(void);                /* 10ms 调用：按 TUNE_VOFA_DIV 上传一帧波形 */
void vofa_param_list(void);             /* 打印可调参数名 */

#endif
