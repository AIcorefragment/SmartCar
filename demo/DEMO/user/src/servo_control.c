/*====================================================================================================================
 * 文件名称    servo_control.c
 * 文件作用    方向环：把偏差 err 变成舵机打角
 *
 * 四种工况
 *   1. 正常循迹：按当前状态取一套 Kp/Kd/Ki，位置式 PD
 *        angle = 中值 + Kp*err + Kd*(err - err_last)
 *       CURVE 状态用弯道分级 curve_stage + 弯道增益表；
 *       CROSS 循迹段用十字专用增益（XKP/XKD/XKI）+ 十字权重误差 adc_error_cross；
 *       ISLAND 循迹段（FWD/IN）用环岛专用增益（IKP/IKD/IKI）；
 *       其余状态用直道分级 straight_stage + 直道增益表
 *   2. 边界保护（lost_line，四路全丢线）：没有信号可循，舵机回正，不乱打
 *   3. 回正直行（十字入/出段、十字方向不明）：servo_mode = CENTER，直接给机械中值
 *   4. 状态机强制打死（十字/环岛新策略）：servo_mode = LOCK_LEFT / LOCK_RIGHT，
 *       打到对应极限再加各自 lock_extra（环岛/十字打死增幅，见 tune_param.h 8.5 节）
 *
 * 注意：舵机机械行程只有 中值±13 度（72~98），|Kp*err| 超过 13 就饱和，Kp 再大也没有额外效果。
 *===================================================================================================================*/
/*====================================================================================================================
 * 【快速阅读】servo_control.c —— 方向环：一个误差变成一个角度
 *
 * 一、每拍只做「四选一」
 *     ① 状态机强制打死（十字/环岛新策略）  servo_mode = LOCK_LEFT / LOCK_RIGHT → 极限 + 各自 lock_extra
 *     ② 回正直行（十字入/出段、方向不明）  servo_mode = CENTER → 直接给机械中值
 *     ③ 边界保护（lost_line 四路全丢线）  舵机回正，不听当下噪声
 *     ④ 正常循迹                          直道/弯道按分级取 Kp/Kd/Ki，十字循迹段用十字专用增益 → 位置式 PID → 叠加中值
 *     分支顺序就是这样，先判特殊情况，最后才走常规 PD。
 *
 * 二、增益来源
 *     不是写死的：CURVE 状态每拍从 tune.stage_kp_c[stage] 等弯道表取，
 *     其余状态从 tune.stage_kp_s[stage] 等直道表取；
 *     十字循迹段（CROSS + CROSS_TRACK）用十字专用 XKP/XKD/XKI + adc_error_cross；
 *     环岛循迹段（ISLAND 的 FWD/IN 阶段）用环岛专用 IKP/IKD/IKI。
 *     VOFA 拖滑块能立刻改到正在跑的那一档。
 *
 * 三、输出限幅
 *     角度最终钳在 [SERVO_MOTOR_R_MAX, SERVO_MOTOR_L_MAX]（默认 72~98 度），
 *     机械行程只有中值 ±13 度，|Kp×err| 超过 13 就饱和，Kp 再大也没用。
 *
 * 四、想改什么去哪
 *     直道每级增益   → tune_param.h 第 3 节（或 VOFA 的 KP0..KP5 / KD0..KD5 / KI0..KI5）
 *     弯道每级增益   → 同上（或 VOFA 的 CKP0..CKP5 / CKD0..CKD5 / CKI0..CKI5）
 *     环岛循迹增益   → tune_param.h 第 7 节（或 VOFA 的 IKP / IKD / IKI）
 *     中值/极限     → my_common.h 的 SERVO_MOTOR_M / L_MAX / R_MAX（需标定）
 *===================================================================================================================*/

#include "zf_common_headfile.h"
#include "my_common.h"
#include "tune_param.h"
#include "pid.h"
#include "get_data.h"
#include "state_machine.h"      /* 用 state_flag 区分直道/弯道，选对应的分级与增益表 */
#include "servo_control.h"

servo_mode_t servo_mode = SERVO_MODE_TRACK;	/* 舵机当前工况，由状态机每拍设置 */
float        servo_angle = (float)SERVO_MOTOR_M;

/*-------------------------------------------------------------------------------------------------------------------
 * 初始化：舵机 PWM 已在 Init_All 里初始化，这里只把舵机摆到中值
 *-----------------------------------------------------------------------------------------------------------------*/
void servo_control_init(void)
{
    servo_mode = SERVO_MODE_TRACK;	/* 上电回循迹模式 */
    servo_angle = (float)SERVO_MOTOR_M;
    PID_Reset(&pid_turn);	/* 清方向环历史，避免上电残留 */

    pwm_set_duty(SERVO_MOTOR1_PWM, (uint32)SERVO_MOTOR_DUTY(SERVO_MOTOR_M));
    pwm_set_duty(SERVO_MOTOR2_PWM, (uint32)SERVO_MOTOR_DUTY(SERVO_MOTOR_M));
    pwm_set_duty(SERVO_MOTOR3_PWM, (uint32)SERVO_MOTOR_DUTY(SERVO_MOTOR_M));
}

/* 舵机斜坡限幅：每拍最大打角变化量（度），防止误差突变导致舵机打角跳变（TODO 按舵机速度标定） */
#define SERVO_RAMP                  (5.0f)

/*-------------------------------------------------------------------------------------------------------------------
 * 把一个角度写进三路舵机（主板三条口并联，输出同一个角度），先钳到 [lo, hi]，再做斜坡限幅
 *-----------------------------------------------------------------------------------------------------------------*/
static void servo_write(float angle, float lo, float hi)
{
    uint32 duty;

    if (angle < lo) angle = lo;
    if (angle > hi) angle = hi;

    /* 斜坡限幅：相对上一拍最多变 SERVO_RAMP 度 */
    if (angle > servo_angle + SERVO_RAMP)      angle = servo_angle + SERVO_RAMP;
    else if (angle < servo_angle - SERVO_RAMP) angle = servo_angle - SERVO_RAMP;

    servo_angle = angle;
    duty = (uint32)SERVO_MOTOR_DUTY(angle);

    pwm_set_duty(SERVO_MOTOR1_PWM, duty);
    pwm_set_duty(SERVO_MOTOR2_PWM, duty);
    pwm_set_duty(SERVO_MOTOR3_PWM, duty);
}

/* 正常输出：钳在机械行程 [R_MAX, L_MAX] */
static void servo_output(float angle)
{
    servo_write(angle, (float)SERVO_MOTOR_R_MAX, (float)SERVO_MOTOR_L_MAX);
}

/* 打死输出：在左右极限基础上再加各自 lock_extra + extra（度），钳在加宽后的行程内 */
static void servo_lock_output(int8 dir, float extra)   /* +1 左打死 / -1 右打死 */
{
    float base = (ISLAND == state_flag) ? tune.isl_lock_extra : tune.cross_lock_extra;
    float e  = base + extra;
    float lo = (float)SERVO_MOTOR_R_MAX - e;
    float hi = (float)SERVO_MOTOR_L_MAX + e;

    servo_write((dir > 0) ? hi : lo, lo, hi);
}

/*-------------------------------------------------------------------------------------------------------------------
 * 10ms 调用一次
 *-----------------------------------------------------------------------------------------------------------------*/
/* 直接设置舵机角度：给上电自检、台架调试用，不经过 PID */
void servo_set_angle(float angle)
{
    servo_output(angle);
}

void set_servo_pwm(void)
{
    float kp, kd, out;
    float err_in = adc_error;	/* 默认用正常差比和误差 */
    uint8 stage;

    /* ---- 1. 状态机强制打死（环岛入环/出环） ---- */
    if (servo_mode == SERVO_MODE_LOCK_LEFT || servo_mode == SERVO_MODE_LOCK_LEFT_EXIT)
    {
        /* 出环段额外加 isl_exit_extra，其余打死只有各自 lock_extra */
        servo_lock_output(1, (servo_mode == SERVO_MODE_LOCK_LEFT_EXIT) ? tune.isl_exit_extra : 0.0f);
        return;
    }
    if (servo_mode == SERVO_MODE_LOCK_RIGHT || servo_mode == SERVO_MODE_LOCK_RIGHT_EXIT)
    {
        servo_lock_output(-1, (servo_mode == SERVO_MODE_LOCK_RIGHT_EXIT) ? tune.isl_exit_extra : 0.0f);
        return;
    }
    if (servo_mode == SERVO_MODE_CENTER)	/* 工况三：回正中直行（十字入/出段） */
    {
        servo_output((float)SERVO_MOTOR_M);	/* 直接给机械中值，不经过 PID */
        return;
    }

    /* ---- 2. 边界保护：四路全丢线（四路和 < SUMMIN）---- */
    if (lost_line)
    {
        /* 没有信号可循（放在桌上、完全冲出赛道）：舵机回正，不要乱打 */
        servo_output((float)SERVO_MOTOR_M);
        return;
    }

    /* ---- 3. 正常循迹：十字循迹用十字专用增益 + 十字权重误差；
     *      弯道用弯道分级+弯道增益，直道用直道分级+直道增益（两套分级各自从 0 级开始） ---- */
    if ((CROSS == state_flag) && (CROSS_TRACK == cross_state))
    {
        kp = tune.cross_kp;	/* 十字循迹专用增益 */
        kd = tune.cross_kd;
        pid_turn.ki = tune.cross_ki;
        err_in = adc_error_cross;	/* 十字下用内层电感比重更高的误差（XK 控制口） */
    }
    else if (ISLAND == state_flag)
    {
        /* 环岛循迹段（FWD 判向后直行 / IN 环中）：环岛专用增益。
         * ENTER/EXIT 在函数开头已按打死分支返回，不会走到这里。 */
        kp = tune.isl_kp;
        kd = tune.isl_kd;
        pid_turn.ki = tune.isl_ki;
    }
    else if (CURVE_RUN == state_flag)
    {
        stage = curve_stage;
        kp = tune.stage_kp_c[stage];
        kd = tune.stage_kd_c[stage];
        pid_turn.ki = tune.stage_ki_c[stage];	/* 每级 Ki（默认 0） */
    }
    else
    {
        stage = straight_stage;
        kp = tune.stage_kp_s[stage];
        kd = tune.stage_kd_s[stage];
        pid_turn.ki = tune.stage_ki_s[stage];
    }

    pid_turn.kp = kp;	/* 每拍从 tune 取当前档的 Kp */
    pid_turn.kd = kd;	/* 以及同一档的 Kd */

    pid_turn.error = err_in;	/* 误差送进方向环 */

    out = PID_CalcPos(&pid_turn);	/* 位置式 PID：输出就是角度偏移量 */

    /* 机械中值 + 偏移 = 最终角度 */
    servo_output((float)SERVO_MOTOR_M + out);
}
