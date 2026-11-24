/*====================================================================================================================
 * 文件名称    pid.c
 * 文件作用    PID 算法实现：位置式（舵机用） + 增量式（速度环用）
 *
 * 说明
 *   位置式：output = kp*e + ki*Σe + kd*(e-e_last)，舵机环用它。
 *   增量式：Δout   = kp*(e-e_last) + ki*e + kd*(e-2*e_last+e_last_last)，速度环用它，
 *           因为它天然只关心"这一次要多加多少占空比"，切换目标速度时不会像位置式那样突跳。
 *   两者都做了输出限幅；位置式额外做了条件积分抗饱和。
 *===================================================================================================================*/
/*====================================================================================================================
 * 【快速阅读】pid.c —— 只有两个算法，别被名字绕晕
 *
 * 位置式 PID_CalcPos()：输出 = Kp·e + Ki·Σe + Kd·Δe
 *     给舵机（方向环）用。舵机要的是「绝对角度偏移」，所以用位置式。
 *     带条件积分抗饱和：输出顶到限幅就回退本次积分，避免退饱和时慢慢拉不回来。
 *
 * 增量式 PID_CalcInc()：Δout = Kp·Δe + Ki·e + Kd·(e-2e1+e2)，内部累加到 output
 *     给电机（速度环）用。它天然只关心「这次要多加多少占空比」，
 *     切换目标速度时不会像位置式那样突跳。
 *
 * 三个实例：
 *     pid_turn     舵机方向环（Kp/Kd/Ki 每拍由 servo_control.c 按 S_stage 下发）
 *     pid_speed_L  左轮速度环
 *     pid_speed_R  右轮速度环
 *
 * 常用接口：PID_Reset()（状态切换/停车/重新发车时清历史）、PID_SetGains()。
 * 限幅：out_max/out_min 是输出限幅，i_max 是积分限幅（防止起步积分饱和）。
 *===================================================================================================================*/

#include "zf_common_headfile.h"
#include "my_common.h"
#include "pid.h"
#include "tune_param.h"

PID pid_turn;
PID pid_speed_L;
PID pid_speed_R;

/*-------------------------------------------------------------------------------------------------------------------
 * 清空一个 PID 的历史与积分（状态切换、停车、重新发车时调用）
 *-----------------------------------------------------------------------------------------------------------------*/
void PID_Reset(PID *p)
{
    p->error = 0.0f;
    p->error_last = 0.0f;
    p->error_last_last = 0.0f;
    p->integral = 0.0f;	/* 清积分，防止切换状态后带着旧积分 */
    p->output = 0.0f;
}

void PID_SetGains(PID *p, float kp, float ki, float kd)
{
    p->kp = kp;	/* 一次性改三个增益，在线调参用 */
    p->ki = ki;
    p->kd = kd;
}

/*-------------------------------------------------------------------------------------------------------------------
 * 上电装载初值：方向环的 Kp/Kd 由状态机按 S_stage 实时下发，这里只给个安全初值
 *-----------------------------------------------------------------------------------------------------------------*/
void PID_Init(void)
{
    /* 方向环：输出是"相对中值的角度偏移"，机械行程只有 -13~+13 度 */
    pid_turn.kp = TUNE_STAGE_KP0;	/* 方向环默认用 S0 档，之后每拍由 servo_control 覆盖 */
    pid_turn.kd = TUNE_STAGE_KD0;	/* 同上：默认档位 Kd */
    pid_turn.ki = 0.0f;
    pid_turn.out_max = (float)(SERVO_MOTOR_L_MAX - SERVO_MOTOR_M);   /* +13 度 */
    pid_turn.out_min = (float)(SERVO_MOTOR_R_MAX - SERVO_MOTOR_M);   /* -13 度 */
    pid_turn.i_max = tune.servo_i_limit;	/* 运行期可调 */
    PID_Reset(&pid_turn);

    /* 左右速度环：输出直接是占空比 % */
    pid_speed_L.kp = TUNE_SPD_KP;	/* 左轮速度环增益 */
    pid_speed_L.ki = TUNE_SPD_KI;	/* 左轮速度环积分 */
    pid_speed_L.kd = TUNE_SPD_KD;
    pid_speed_L.out_max = (float)MAX_PWM_DUTY;
    pid_speed_L.out_min = 0.0f;                                      /* 不允许负占空比：超速时只降到 0（与 u08 一致） */
    pid_speed_L.i_max = TUNE_SPD_I_LIMIT;
    PID_Reset(&pid_speed_L);

    pid_speed_R.kp = TUNE_SPD_KP;	/* 右轮速度环增益 */
    pid_speed_R.ki = TUNE_SPD_KI;	/* 右轮速度环积分 */
    pid_speed_R.kd = TUNE_SPD_KD;
    pid_speed_R.out_max = (float)MAX_PWM_DUTY;
    pid_speed_R.out_min = 0.0f;                                      /* 同上 */
    pid_speed_R.i_max = TUNE_SPD_I_LIMIT;
    PID_Reset(&pid_speed_R);
}

/*-------------------------------------------------------------------------------------------------------------------
 * 位置式 PID
 *   抗饱和思路：只有输出没有饱和时才累加积分，一旦顶到限幅就不再继续积，
 *   避免"退饱和时积分已经涨到很大、要很久才能拉回来"。
 *-----------------------------------------------------------------------------------------------------------------*/
float PID_CalcPos(PID *p)
{
    float out;

    p->integral += p->error;	/* 积分项累加 */
    if (p->integral >  p->i_max) p->integral =  p->i_max;	/* 积分限幅：防止起步积分饱和 */
    if (p->integral < -p->i_max) p->integral = -p->i_max;	/* 积分下限 */

    out = p->kp * p->error
        + p->ki * p->integral
        + p->kd * (p->error - p->error_last);

    if (out > p->out_max)
    {
        out = p->out_max;
        p->integral -= p->error;                 /* 回退本次积分，抑制饱和 */
    }
    else if (out < p->out_min)
    {
        out = p->out_min;
        p->integral -= p->error;
    }

    p->error_last = p->error;
    p->output = out;
    return out;
}

/*-------------------------------------------------------------------------------------------------------------------
 * 增量式 PID
 *   返回的是"本次输出的增量"，调用者自己累加到占空比上。
 *   为了让调用者少踩坑，这里直接把累加也做了：内部维护 output，返回累加后的结果。
 *-----------------------------------------------------------------------------------------------------------------*/
float PID_CalcInc(PID *p)
{
    float delta;

    delta = p->kp * (p->error - p->error_last)
          + p->ki *  p->error
          + p->kd * (p->error - 2.0f * p->error_last + p->error_last_last);

    p->output += delta;

    if (p->output > p->out_max) p->output = p->out_max;
    if (p->output < p->out_min) p->output = p->out_min;

    p->error_last_last = p->error_last;
    p->error_last = p->error;

    return p->output;
}
