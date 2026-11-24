/*====================================================================================================================
 * 文件名称    justfloat.h
 * 文件作用    VOFA+ 的 JustFloat 协议发送（波形专用）
 *
 * 协议：把每个 float 按"小端 4 字节"依次发出，最后发固定帧尾 00 00 80 7F。
 *       VOFA+ 里选 JustFloat，通道数填这里发送的通道数，即可画出对应条数的曲线。
 *===================================================================================================================*/

#ifndef __JUSTFLOAT_H
#define __JUSTFLOAT_H

#include "zf_common_headfile.h"

/* 通用 N 通道发送（本项目 VOFA 走的就是它） */
void justfloat_send(const float *data, uint8 ch_num);

/* 参考文件里的 1/2/3 通道测试函数，保留方便单独验证串口 */
void JustFloat_Test_one(float a);
void JustFloat_Test_two(float a, float b);
void JustFloat_Test_three(float a, float b, float c);

#endif
