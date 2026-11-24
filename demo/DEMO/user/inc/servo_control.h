/*====================================================================================================================
 * 文件名称    servo_control.h
 * 文件作用    方向环对外接口（adc_error / 直弯道分级 -> 舵机打角）
 *===================================================================================================================*/

#ifndef __SERVO_CONTROL_H
#define __SERVO_CONTROL_H

#include "zf_common_headfile.h"

/* 舵机工作模式：正常循迹 / 回正直行（十字入/出段）/ 强制打死（环岛入环出环） */
typedef enum
{
    SERVO_MODE_TRACK = 0,       /* 按直道/弯道分级选 PD 循迹 */
    SERVO_MODE_LOCK_LEFT=1,       /* 强制打到左极限 */
    SERVO_MODE_LOCK_RIGHT=2,       /* 强制打到右极限 */
    SERVO_MODE_CENTER=3,       /* 回正中直行（十字入/出段） */
    SERVO_MODE_LOCK_LEFT_EXIT=4,  /* 出环：左极限 + 出环增量 */
    SERVO_MODE_LOCK_RIGHT_EXIT=5  /* 出环：右极限 + 出环增量 */
} servo_mode_t;

extern servo_mode_t servo_mode;     /* 由状态机每周期设置 */
extern float        servo_angle;    /* 最终舵机角度（调试/波形用） */

void servo_control_init(void);
void set_servo_pwm(void);           /* 10ms 调用一次 */
void servo_set_angle(float angle);/* 直接给一个角度（上电自检/调试用） */

#endif
