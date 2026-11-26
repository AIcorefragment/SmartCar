/*====================================================================================================================
 * 文件名称    get_data.h
 * 文件作用    状态读取模块的对外接口（编码器 / 四路电感 / 差比和 / 分级 / 陀螺仪）
 *===================================================================================================================*/

#ifndef __GET_DATA_H
#define __GET_DATA_H

#include "zf_common_headfile.h"

/* 四路电感（归一化 1~100），顺序：L1 最左、L2 左二、R1 右一、R2 最右 */
extern uint16_t adc_0;
extern uint16_t adc_1;
extern uint16_t adc_2;
extern uint16_t adc_3;

extern float    adc_error;          /* 差比和误差，>0 表示线在车的左侧（车偏右） */
extern float    adc_error_cross;    /* 十字权重差比和误差（十字循迹专用，权重 tune.cross_err_k） */
extern uint8    straight_stage;     /* 直道电感分级 0~5（从 0 级开始） */
extern uint8    curve_stage;        /* 弯道电感分级 0~5（从 0 级开始，边界独立） */
extern uint8    lost_line;          /* 1 = 四路全丢线（四路和 < SUMMIN） */

extern int16    encoder_data_3;     /* 左轮本周期增量 */
extern int16    encoder_data_4;     /* 右轮本周期增量（已统一符号） */
extern float    speed_fb_L;         /* 滤波后的左轮速度（脉冲/10ms） */
extern float    speed_fb_R;         /* 滤波后的右轮速度 */
extern float    total_distance;     /* 左右平均累计里程（脉冲） */
extern float    dist_mm;            /* 单向累计里程（反转取绝对值，原始脉冲，TODO 换算 mm） */
extern uint8    slip_flag;          /* 1 = 本拍判定打滑（打滑段不计入判据） */

/* 由 tune 表派生的安全降级量（main.c tune_derive 计算） */
extern uint8    judge_use_dist;     /* 1 = 里程窗已标定可用；0 = 固定时间窗 */
extern uint8    slip_enable;        /* 1 = 打滑钳位已标定可用；0 = 关闭 */
extern uint16   v_mode_cnt;         /* 有效切换阈值（脉冲/控制周期）；0xFFFF = 永远时间窗 */

void get_data_init(void);           /* 上电/重新发车前清里程与滤波状态 */
void fast_sample(void);             /* 1ms 调一次：电感连采去极值 + 编码器读清累加 */
void judge_data(void);              /* 5ms 调一次：差比和 + 分级 + 陀螺，产出判据 */

#endif
