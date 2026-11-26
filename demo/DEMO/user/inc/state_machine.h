/*====================================================================================================================
 * 文件名称    state_machine.h
 * 文件作用    状态机的对外接口：状态号、状态标志、入口函数、手动发车/停车
 *===================================================================================================================*/

#ifndef __STATE_MACHINE_H__
#define __STATE_MACHINE_H__

#include "zf_common_headfile.h"
#include "my_common.h"

/* 整车状态号（state_flag 只能取这几个值） */
#define START_RUN           (0)     /* 发车：走够发车里程后交给直道 */
#define STRAIGHT_RUN        (1)     /* 直道：元素识别的主战场 */
#define CURVE_RUN           (2)     /* 弯道 */
#define ISLAND              (3)     /* 环岛（island_state 一个变量承载方向与内部阶段） */
#define GOSTOP              (4)     /* 停车：终点状态 */
#define CROSS               (5)     /* 十字 */
#define STRAIGHT_PROTECT    (6)     /* 出环后直道保护：走够里程才回直道，期间不识别元素（防再次判环） */

/* 全车状态号：只能取上面 7 个值之一，由 enter_state() 统一改写 */
extern uint8 state_flag;
/* 发车标志：0 = 还没发车（目标速度为 0），1 = 已发车 */
extern uint8 start_flag;
/* 停车标志：1 = 已进入停车态（GOSTOP） */
extern uint8 stop_flag;
/* Ω 弯降速标志：只降速不占状态 */
extern uint8 omega_flag;
/* 环岛区间标志：1 = 进环候选~出环，主循环据此读 IMU（步骤 5 用） */
extern uint8 gyro_active;
/* 主循环每读一帧新 IMU 就 +1，ISR 据此判断是否积分（避免重复积分） */
extern volatile uint32 imu_seq;

/* 环岛：方向 + 内部阶段都由这一个变量承载（枚举定义见 my_common.h），调试时直接看它 */
extern island_state_t island_state;
/* 十字：内部阶段（入十字直行 / 十字循迹 / 出十字直行），枚举定义见 my_common.h */
extern cross_state_t cross_state;

void  state_machine_main(void);     /* 10ms 调用一次 */

/* 无线按钮用：手动发车 / 停车 / 复位到等待发车 */
void  state_machine_manual_start(void);
void  state_machine_manual_stop(void);
void  state_machine_reset(void);

#endif
