/*====================================================================================================================
 * 文件名称    speed_control.c
 * 文件作用    驱动执行层：位置环（定距） -> 差速 -> 速度环 -> 电机 PWM
 *
 * 四个环节
 *   ① 基础速度斜坡：状态机给的是"目标"，这里按 TUNE_SPEED_RAMP 慢慢逼近，防止阶跃冲击驱动板
 *   ② 位置环：只有 motor_set_distance() 打开时才生效，用剩余脉冲限制目标速度（不做末端减速，走够就交棒）
 *   ③ 差速辅助：err -> 左右轮速度差，帮舵机一起转向
 *   ④ 速度环：增量式 PI，误差 = 目标速度 - 实测速度，输出就是占空比
 *
 * 停车（state_flag == GOSTOP）
 *   舵机左打死，按 TUNE_STOP_TURN_SPEED 继续前进来一段左转；走够 TUNE_STOP_TURN_TICKS 后，
 *   两轮按 TUNE_STOP_BRAKE_DUTY 反向通电 TUNE_STOP_BRAKE_TICKS 拍刹停，最后电机断电。
 *===================================================================================================================*/
/*====================================================================================================================
 * 【快速阅读】speed_control.c —— 执行层：一个目标速度变成两路 PWM
 *
 * 一、一次调用（当前控制周期 5ms）按顺序做五件事
 *     1) 基础速度斜坡   目标速度每拍最多变 SRAMP，防止阶跃冲击驱动板/打滑
 *     2) 位置环限速     只有 motor_set_distance() 打开时生效：剩余脉冲 x PKP 作为速度上限
 *     3) 差速辅助       循迹段：Kp x adc_error（环岛/十字各一套增益）；
 *                       打死段：固定差速（方向随舵机打死方向）；左减右加帮舵机转向
 *     4) 速度环         增量式 PI：误差 = 目标 - 实测，输出直接是占空比
 *     5) 堵转保护       占空比不小但两轮都不动，持续 STALLT 拍 -> 断电并置 stall_flag
 *
 * 二、停车时走另一条路（state_flag == GOSTOP）
 *     舵机左打死（servo_mode = LOCK_LEFT），电机按 STOP_TURN_SPEED 前进，
 *     走够 STOP_TURN_TICKS 拍后两轮反向按 STOP_BRAKE_DUTY 通电 STOP_BRAKE_TICKS 拍，
 *     把车刹停后再彻底断电。停车转向期间不走位置环。
 *
 * 三、两个容易踩的点
 *     1. duty 允许为负：motor_output() 里负值表示反转（换 DIR 电平、PWM 取绝对值）。
 *     2. 位置环「走够」那一拍不把速度清零，直接交棒给下一个状态；
 *        清零会让车顿一下，低速时还可能卡住不起步。
 *
 * 四、想改什么去哪
 *     速度环 SKP/SKI/SILIM/SLPF、差速 DKP/DLIM、位置环 PKP/PTOL、停车转向 STSPD/STT、
 *     反转制动 STBRK/STBRT 都在 tune_param.h 第 5、6、11 节，全部可用 VOFA 在线调。
 *===================================================================================================================*/

#include "zf_common_headfile.h"
#include "my_common.h"
#include "tune_param.h"
#include "pid.h"
#include "get_data.h"
#include "state_machine.h"      /* 停车态判断用 GOSTOP，不再本地重复定义状态号 */
#include "speed_control.h"
#include <math.h>

/* 方向电平：若整车跑反，只交换下面两个宏，不要改电池线序 */
#define MOTOR_FWD_LEVEL             (GPIO_LOW)
#define MOTOR_REV_LEVEL             (GPIO_HIGH)

/*------------------------------ 对外数据 ------------------------------*/
float speed_base = 0.0f;	/* 斜坡后的基础速度（真正下发给速度环的目标） */
float target_L = 0.0f;
float target_R = 0.0f;
int16 duty_L = 0;	/* 左轮最终占空比，负数表示反转 */
int16 duty_R = 0;

/*------------------------------ 内部状态 ------------------------------*/
uint8 stall_flag = 0;                   /* 1 = 判定堵转（状态机会据此停车） */
static uint16 stall_cnt = 0;
static uint8  stall_locked = 0;
static float speed_cmd = 0.0f;          /* 状态机下发的目标（未斜坡） */
static float pos_target = 0.0f;         /* 位置环目标里程 */
static uint8 pos_mode = 0;
static uint8 pos_done = 0;
static uint8 diff_enable = 1;
static uint8 diff_state  = 0;           /* 循迹差速增益：0 普通 / 1 环岛 / 2 十字 */
static int8  lock_diff_dir  = 0;        /* 打死固定差速方向：+1 左 / -1 右 / 0 关 */
static uint8 lock_diff_elem = 0;        /* 固定差速所属元素：1 环岛 / 2 十字 */
static float err_last = 0.0f;

#define STOP_TURN_NONE      (0xFFFFu)   /* 停车转向还没开始 */
static uint16 stop_turn_left  = STOP_TURN_NONE; /* 停车转向剩余拍数，0 = 转向段走完 */
static uint16 stop_brake_left = STOP_TURN_NONE; /* 反转制动剩余拍数，0 = 制动走完断电 */

/*-------------------------------------------------------------------------------------------------------------------
 * 初始化
 *-----------------------------------------------------------------------------------------------------------------*/
/* 初始化：速度/位置/堵转状态清零，PID 清历史，电机先给 0 占空比 */
void speed_control_init(void)
{
    /* 速度与占空比 */
    speed_base = 0.0f;
    speed_cmd = 0.0f;
    target_L = 0.0f;
    target_R = 0.0f;
    duty_L = 0;
    duty_R = 0;
    pos_mode = 0;
    pos_done = 0;
    diff_enable = 1;
    diff_state = 0;
    lock_diff_dir = 0;
    lock_diff_elem = 0;
    err_last = 0.0f;
    stop_turn_left = STOP_TURN_NONE;
    stop_brake_left = STOP_TURN_NONE;
    stall_cnt = 0;
    stall_locked = 0;
    stall_flag = 0;

    PID_Reset(&pid_speed_L);
    PID_Reset(&pid_speed_R);

    gpio_set_level(MOTOR1_DIR, MOTOR_FWD_LEVEL);
    gpio_set_level(MOTOR2_DIR, MOTOR_FWD_LEVEL);
    pwm_set_duty(MOTOR1_PWM, 0);
    pwm_set_duty(MOTOR2_PWM, 0);
}

/*-------------------------------------------------------------------------------------------------------------------
 * 状态机接口
 *-----------------------------------------------------------------------------------------------------------------*/
/* 状态机下发"目标速度"（未斜坡），写入 speed_cmd 等斜坡环节慢慢逼近 */
void motor_set_base_speed(float speed)
{
    speed_cmd = speed;
}

/* 差速辅助开关：0 = 本周期不出差速（十字回正段、方向不明的打死段等），
 * 1 = 按 adc_error 出差速辅助舵机转向。用哪套 Kp 由 motor_set_diff_state 决定。 */
void motor_set_diff_enable(uint8 en)
{
    diff_enable = en ? 1 : 0;
}

/* 循迹差速增益：只切换用哪套 Kp/限幅，算法仍是 kp * adc_error，辅助舵机转向。
 *   0 = 普通（DIFF_KP/DLIM），1 = 环岛循迹段，2 = 十字循迹段 */
void motor_set_diff_state(uint8 elem)
{
    diff_state = (elem > 2) ? 0 : elem;
}

/* 打死段固定差速：左右轮直接差开固定值，方向 = 舵机打死方向。
 *   dir：+1 左打死 / -1 右打死 / 0 关闭
 *   elem：DIFF_LOCK_*（环岛 FWD/IN、十字、环岛入环、环岛出环） */
void motor_set_lock_diff(int8 dir, uint8 elem)
{
    lock_diff_dir  = (dir > 0) ? 1 : ((dir < 0) ? -1 : 0);
    lock_diff_elem = (0 == lock_diff_dir) ? 0 : elem;
}

void motor_set_distance(int32 pulses)
{
    pos_target = total_distance + (float)pulses;	/* 位置环目标 = 当前里程 + 指定脉冲 */
    pos_mode = 1;
    pos_done = 0;
}

void motor_position_off(void)
{
    pos_mode = 0;
    pos_done = 0;
    PID_Reset(&pid_speed_L);            /* 交棒时清积分，避免带着旧积分冲出去 */
    PID_Reset(&pid_speed_R);
}

uint8 motor_distance_done(void)
{
    return pos_done;
}

float motor_distance_left(void)
{
    return pos_target - total_distance;	/* 位置环剩余脉冲，用来限速 */
}

void motor_stop(void)
{
    duty_L = 0;
    duty_R = 0;
    pwm_set_duty(MOTOR1_PWM, 0);
    pwm_set_duty(MOTOR2_PWM, 0);
}

/*-------------------------------------------------------------------------------------------------------------------
 * 单轮输出：duty 可正可负，负值代表反转（DIR 换向、PWM 取绝对值）
 *-----------------------------------------------------------------------------------------------------------------*/
static void motor_output(uint8 idx, float duty)	/* 单电机输出：占空比符号决定方向 */
{
    float d = duty;
    uint8 level;

    if (d >  (float)MAX_PWM_DUTY) d =  (float)MAX_PWM_DUTY;
    if (d < -(float)MAX_PWM_DUTY) d = -(float)MAX_PWM_DUTY;

    /* 符号决定方向：正 -> 正转电平，负 -> 反转电平；PWM 只给绝对值 */
    level = (d >= 0.0f) ? MOTOR_FWD_LEVEL : MOTOR_REV_LEVEL;
    if (d < 0.0f) d = -d;

    if (0 == idx)
    {
        gpio_set_level(MOTOR1_DIR, level);
        pwm_set_duty(MOTOR1_PWM, (uint32)(d * (PWM_DUTY_MAX / 100.0f)));
        duty_L = (int16)((level == MOTOR_FWD_LEVEL) ? d : -d);	/* 记录带符号占空比，调试与限幅用 */
    }
    else
    {
        gpio_set_level(MOTOR2_DIR, level);
        pwm_set_duty(MOTOR2_PWM, (uint32)(d * (PWM_DUTY_MAX / 100.0f)));
        duty_R = (int16)((level == MOTOR_FWD_LEVEL) ? d : -d);
    }
}

/*-------------------------------------------------------------------------------------------------------------------
 * 车辆是否还在停车转向段（状态机据此决定舵机左打死还是回中）
 *-----------------------------------------------------------------------------------------------------------------*/
uint8 motor_stop_turn_active(void)
{
    return (0 != stop_turn_left) ? 1 : 0;
}

/*-------------------------------------------------------------------------------------------------------------------
 * 循迹差速计算：diff = Kp * adc_error，按上限钳住。
 *   普通 / 环岛循迹 / 十字循迹 各用一套 Kp/限幅（diff_state 区分）。
 *   符号约定：正 = 右轮快 = 左转（与 set_speed_pwm 里 cmd_L=limit-diff, cmd_R=limit+diff 一致）。
 *-----------------------------------------------------------------------------------------------------------------*/
static float diff_compute(void)
{
    float kp  = tune.diff_kp;
    float lim = tune.diff_limit;
    float d;

    switch (diff_state)
    {
        case 1: kp = tune.isl_diff_kp;   lim = tune.isl_diff_limit;   break;
        case 2: kp = tune.cross_diff_kp; lim = tune.cross_diff_limit; break;
        default: break;
    }

    d = kp * adc_error;
    if (d >  lim) d =  lim;
    if (d < -lim) d = -lim;
    return d;
}

/* 打死段固定差速幅值：按阶段选（环岛入环/出环单独配） */
static float lock_diff_mag(void)
{
    switch (lock_diff_elem)
    {
        case DIFF_LOCK_ISLAND:       return tune.isl_lock_diff;
        case DIFF_LOCK_ISLAND_ENTER: return tune.isl_enter_diff;
        case DIFF_LOCK_ISLAND_EXIT:  return tune.isl_exit_diff;
        default:                     return tune.cross_lock_diff;
    }
}

/*-------------------------------------------------------------------------------------------------------------------
 * 当前控制周期（5ms）调用一次
 *-----------------------------------------------------------------------------------------------------------------*/
void set_speed_pwm(void)
{
    float limit;
    uint8 stopping = (GOSTOP == state_flag);

    float steer_diff = 0.0f;	/* 差速辅助量：按误差给左右轮一点差速帮转向 */
    float cmd_L, cmd_R;

    if (!stopping)	/* 不在停车态：复位停车序列，方便 CLR!/GO! 后再次停车 */
    {
        stop_turn_left  = STOP_TURN_NONE;
        stop_brake_left = STOP_TURN_NONE;
    }

    /* ---- 停车：左打死转向一段 -> 反转制动一段 -> 断电 ---- */
    if (stopping)
    {
        if (STOP_TURN_NONE == stop_turn_left)	/* 刚进停车段的这一拍武装转向拍数 */
        {
            stop_turn_left = (tune.stop_turn_ticks > 0.0f) ? (uint16)tune.stop_turn_ticks : 0;
        }

        if (stop_turn_left > 0)
        {
            stop_turn_left--;
            speed_cmd = tune.stop_turn_speed;	/* 转向段保持前进，速度可在线调 */
        }
        else
        {
            /* 转向段走完：两轮反向通电刹停（负占空比 = 反转） */
            if (STOP_TURN_NONE == stop_brake_left)
            {
                stop_brake_left = (tune.stop_brake_ticks > 0.0f) ? (uint16)tune.stop_brake_ticks : 0;
            }

            if (stop_brake_left > 0)
            {
                stop_brake_left--;
                motor_output(0, -tune.stop_brake_duty);
                motor_output(1, -tune.stop_brake_duty);
                return;
            }

            motor_stop();
            PID_Reset(&pid_speed_L);
            PID_Reset(&pid_speed_R);
            return;
        }
    }

    /* ---- ① 基础速度斜坡 ---- */
    if (speed_base < speed_cmd)	/* 加速斜坡：目标变大时才逐步跟上 */
    {
        speed_base += (float)TUNE_SPEED_RAMP;	/* 每个控制周期最多加 SRAMP */
        if (speed_base > speed_cmd) speed_base = speed_cmd;	/* 不允许超过目标速度 */
    }
    else if (speed_base > speed_cmd)
    {
        speed_base -= (float)TUNE_SPEED_RAMP;
        if (speed_base < speed_cmd) speed_base = speed_cmd;
    }

    if (speed_base > (float)TUNE_SPEED_MAX) speed_base = (float)TUNE_SPEED_MAX;
    if (speed_base < 0.0f) speed_base = 0.0f;

    /* ---- ② 位置环：定距时限制目标速度（停车转向段不走位置环） ---- */
    limit = speed_base;
    if (!stopping && pos_mode)
    {
        /* 位置环：剩余脉冲越少，允许的速度上限越低（走够就交棒，不做末端减速） */
        float remain = pos_target - total_distance;

        if (remain <= (float)tune.pos_done_tol)
        {
            pos_done = 1;                       /* 走够了，交棒给状态机 */
        }
        else
        {
            float v = tune.pos_kp * remain;
            if (v < limit) limit = v;           /* 剩余多时可以全速，快到了才收 */
            if (limit < 0.0f) limit = 0.0f;
        }
    }

    /* ---- ③ 差速辅助：停车 > 打死固定差速 > 循迹 Kp*err ---- */
    if (stopping)
    {
        steer_diff = tune.stop_diff;   /* 停车转向段：固定差速（正 = 右轮快，向左转） */
    }
    else if (0 != lock_diff_dir)
    {
        steer_diff = (float)lock_diff_dir * lock_diff_mag();	/* 打死段：固定差速，方向随舵机 */
    }
    else if (diff_enable)
    {
        steer_diff = diff_compute();   /* 循迹段：Kp * err（环岛/十字各一套增益） */
    }

    cmd_L = limit - steer_diff;
    cmd_R = limit + steer_diff;
    if (cmd_L < 0.0f) cmd_L = 0.0f;
    if (cmd_R < 0.0f) cmd_R = 0.0f;
    if (cmd_L > (float)TUNE_SPEED_MAX) cmd_L = (float)TUNE_SPEED_MAX;
    if (cmd_R > (float)TUNE_SPEED_MAX) cmd_R = (float)TUNE_SPEED_MAX;

    target_L = cmd_L;
    target_R = cmd_R;

    /* ---- ④ 速度环：增量式 PI；低速反馈不可靠，开环直给 ---- */
    {
        float v = 0.5f * (fabsf(speed_fb_L) + fabsf(speed_fb_R));

        if (v < tune.spd_loop_min)
        {
            /* 低速速度环不使能：目标 × Kp 作开环占空比，并把速度环输出同步过去，切闭环不跳变 */
            pid_speed_L.output = cmd_L * tune.spd_kp;
            pid_speed_R.output = cmd_R * tune.spd_kp;
            pid_speed_L.error = cmd_L - speed_fb_L;
            pid_speed_R.error = cmd_R - speed_fb_R;
            motor_output(0, pid_speed_L.output);
            motor_output(1, pid_speed_R.output);
        }
        else
        {
            pid_speed_L.error = cmd_L - speed_fb_L;
            pid_speed_R.error = cmd_R - speed_fb_R;
            motor_output(0, PID_CalcInc(&pid_speed_L));
            motor_output(1, PID_CalcInc(&pid_speed_R));
        }
    }

    /* ---- (5) 堵转保护：占空比不小但两轮都不动，持续 N 拍就断电 ---- */
    if (tune.stall_en > 0.5f)
    {
        float v = 0.5f * (fabsf(speed_fb_L) + fabsf(speed_fb_R));
        float d = 0.5f * (fabsf((float)duty_L) + fabsf((float)duty_R));

        if ((d > tune.stall_duty_th) && (v < tune.stall_speed_th))
        {
            if (stall_cnt < 60000u) stall_cnt++;
            if (stall_cnt > (uint16)tune.stall_ticks)
            {
                stall_locked = 1;
                stall_flag = 1;
            }
        }
        else
        {
            stall_cnt = 0;
            if (0 == stall_locked) stall_flag = 0;
        }

        if (stall_locked)
        {
            motor_output(0, tune.stall_cut_duty);
            motor_output(1, tune.stall_cut_duty);
        }
    }
    else
    {
        stall_cnt = 0; stall_locked = 0; stall_flag = 0;
    }
}
