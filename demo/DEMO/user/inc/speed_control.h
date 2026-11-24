/*====================================================================================================================
 * 文件名称    speed_control.h
 * 文件作用    执行层对外接口：位置环 + 速度环 + 差速 + 停车反转制动
 *===================================================================================================================*/

#ifndef __SPEED_CONTROL_H
#define __SPEED_CONTROL_H

#include "zf_common_headfile.h"

extern float speed_base;        /* 斜坡后的基础速度（脉冲/10ms） */
extern float target_L;          /* 左轮最终目标速度 */
extern float target_R;          /* 右轮最终目标速度 */
extern int16 duty_L;            /* 左轮实际占空比 %（负=反转） */
extern int16 duty_R;            /* 右轮实际占空比 % */

void  speed_control_init(void);
void  set_speed_pwm(void);              /* 10ms 调用一次 */

/* motor_set_lock_diff 的 elem：选择固定差速幅值 */
#define DIFF_LOCK_ISLAND        (1)     /* 环岛 FWD/IN */
#define DIFF_LOCK_CROSS         (2)     /* 十字 */
#define DIFF_LOCK_ISLAND_ENTER  (3)     /* 环岛入环 ENTER */
#define DIFF_LOCK_ISLAND_EXIT   (4)     /* 环岛出环 EXIT */

void  motor_set_base_speed(float speed);
void  motor_set_diff_enable(uint8 en);
void  motor_set_diff_state(uint8 elem);        /* 循迹差速增益：0 普通 / 1 环岛 / 2 十字 */
void  motor_set_lock_diff(int8 dir, uint8 elem); /* 打死固定差速：dir +1左/-1右/0关，elem 见 DIFF_LOCK_* */

/* 位置环：走够 pulses 个脉冲后 motor_distance_done() 返回 1 */
void  motor_set_distance(int32 pulses);
void  motor_position_off(void);
uint8 motor_distance_done(void);

uint8 motor_stop_turn_active(void);   /* 1 = stop-turn phase still running */
void  motor_stop(void);                 /* 立即停输出（不清状态） */
float motor_distance_left(void);        /* 剩余脉冲（调试用） */

#endif
