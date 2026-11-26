/*====================================================================================================================
 * 文件名称    snapshot.h
 * 文件作用    控制量快照：seqlock 保护，ISR 写、主循环读（VOFA 调试用）
 *
 * 为什么用 seqlock：主循环要读一组 ISR 更新的控制量（状态/误差/速度/占空比），
 *   直接裸读可能读到"半更新"的一组值；seqlock 用版本号让读者重试，保证读到一致快照。
 *===================================================================================================================*/

#ifndef __SNAPSHOT_H
#define __SNAPSHOT_H

#include "zf_common_headfile.h"

typedef struct
{
    float    adc_error;
    float    adc_0, adc_1, adc_2, adc_3;
    uint8    straight_stage;
    uint8    curve_stage;
    uint8    lost_line;
    uint8    state_flag;
    uint8    island_state;
    uint8    cross_state;
    uint8    slip_flag;
    float    speed_fb_L;
    float    speed_fb_R;
    float    total_distance;
    float    servo_angle;
    int16    duty_L;
    int16    duty_R;
} ctrl_snap_t;

extern volatile uint32 ctrl_seq;        /* seqlock 版本号：奇数 = 写入中 */
extern ctrl_snap_t ctrl_snap;           /* 控制量快照 */

void ctrl_snap_write(void);             /* ISR 在 tick 边界写一次 */

/*-------------------------------------------------------------------------------------------------------------------
 * 读者：读到一致快照（写入中 / 读期间被写都重试）
 *-----------------------------------------------------------------------------------------------------------------*/
static inline void ctrl_snap_read(ctrl_snap_t *out)
{
    uint32 s0, s1;

    do
    {
        s0 = ctrl_seq;
        if (s0 & 1) continue;           /* 写入中，重试 */
        *out = ctrl_snap;               /* 读快照 */
        s1 = ctrl_seq;
    } while (s0 != s1);                 /* 读期间被写，重试 */
}

#endif
