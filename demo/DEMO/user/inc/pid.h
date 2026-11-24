/*====================================================================================================================
 * 文件名称    pid.h
 * 文件作用    PID 结构体与两种算法（位置式 / 增量式）的声明
 *
 * 为什么用结构体：同一套算法要同时服务方向环和左右两个速度环，用结构体 + 指针后
 * 算法只写一份，谁调用就操作谁的数据。
 *===================================================================================================================*/

#ifndef __PID_H
#define __PID_H

#include "zf_common_headfile.h"

typedef struct
{
    float kp;               /* 比例 */
    float ki;               /* 积分 */
    float kd;               /* 微分 */

    float error;            /* 本次误差（调用算法前由使用者填好） */
    float error_last;       /* 上次误差（算法内部维护） */
    float error_last_last;  /* 上上次误差（增量式用） */
    float integral;         /* 积分累计 */

    float out_max;          /* 输出上限 */
    float out_min;          /* 输出下限 */
    float i_max;            /* 积分限幅（防止积分饱和） */

    float output;           /* 本次输出（算法算完后使用者读走） */
} PID;

/* 方向环：位置式 PD（只用 kp / kd），输出是"相对舵机中值的角度偏移" */
extern PID pid_turn;

/* 左右轮速度环：增量式 PI(D)，输出是"占空比 %" */
extern PID pid_speed_L;
extern PID pid_speed_R;

void  PID_Init(void);                                   /* 上电装载初值 */
void  PID_Reset(PID *p);                                /* 清空历史与积分 */
void  PID_SetGains(PID *p, float kp, float ki, float kd);
float PID_CalcPos(PID *p);                              /* 位置式 PID（带抗积分饱和） */
float PID_CalcInc(PID *p);                              /* 增量式 PID */

#endif
