/*====================================================================================================================
 * 文件名称    state_machine.c
 * 文件作用    决策层：识别赛道元素、决定速度档与舵机工况
 *
 * 状态流转
 *   START -> STRAIGHT（走够发车里程）
 *   STRAIGHT <-> CURVE（直道用 straight_stage 判进弯，弯道用 curve_stage 判出弯）
 *   STRAIGHT -> CROSS（入十字直行 / 十字循迹 / 出十字直行）-> STRAIGHT
 *   STRAIGHT -> ISLAND -> STRAIGHT_PROTECT -> STRAIGHT（出环打死后再走一段直道保护，防再次判环）
 *   任意状态 -> GOSTOP（霍尔 / 丢线 / 总里程到点 / 超时 / 无线 STOP）
 *
 * 元素识别优先级：十字 > 环岛 > 弯道
 *   十字四路全强、四路和最大；环岛一侧内外电感都强、另一侧都比较弱；
 *   弯道只看误差分级。顺序反了会把十字/环岛判成弯道。
 *
 * 电感分级（get_data.c 产出，直道/弯道各自独立、都从 0 级开始）：
 *   straight_stage 直道分级：STRAIGHT 里判进弯、舵机选直道增益用
 *   curve_stage    弯道分级：CURVE 里判出弯、舵机选弯道增益用
 *   lost_line      四路全丢线单独成标志，不再混进 stage
 *
 * Ω 弯（连续小弯）不单独占一个状态，只置 omega_flag 降速：
 *   一段短里程内 err 从大正翻到大负（或相反），说明车在来回摆，需要提前减速。
 *
 * 无霍尔也能停：TUNE_FINISH_MODE 用"总里程到点 + 超时"兜底，见文件末尾 check_finish()。
 *===================================================================================================================*/
/*====================================================================================================================
 * 【快速阅读】state_machine.c —— 决策层：现在在跑什么，该用什么参数
 *
 * 一、状态表（state_flag）
 *     0 START_RUN    发车：走够 DIST_START 就交给直道
 *     1 STRAIGHT_RUN 直道：元素识别的主战场，也是「集散中心」
 *     2 CURVE_RUN    弯道（只做一件事：判断是否切回直道）
 *     3 ISLAND       环岛
 *     4 GOSTOP       停车（终点态，只进不出）
 *     5 CROSS        十字（cross_state 承载内部阶段：0 入直行 / 1 循迹 / 2 出直行）
 *     6 STRAIGHT_PROTECT 出环后直道保护：走够里程才回直道，期间不识别元素（防再次判环）
 *
 * 二、识别优先级：十字 > 环岛 > 弯道
 *     识别入口 straight_detect_element()，只在 STRAIGHT 状态里被调用；
 *     弯道不允许识别十字/环岛，只能判断是否切回直道。
 *     Ω 弯不占状态，只置 omega_flag 降速。
 *
 * 三、每个元素的判据（一句话）
 *     弯道：straight_stage ≥ 3 持续 DBCUR 拍进入；curve_stage ≤ 1 持续 DBS 拍退出（各自分级，回差防抖）
 *     十字：四路和 > CTH 且四路各自 > CCH，持续 DBX 拍进入；
 *           入十字直行 CDE -> 循迹（和值先回落 CEX 武装、再超 CEXR 判即将出十字，CDT 定距兜底）
 *           -> 出十字直行 CDX 回直道；直道/弯道速度按电感分级配速（偏差越大越慢）
 *           XLLOCK=1（十字新策略）：入段走完时判一次方向，循迹段/出段固定打到该方向极限
 *     环岛：四路和 > ISUM 且一侧两路和 > ISIDE_STRONG、另一侧 < ISIDE_WEAK，持续 DBI 拍进入；
 *           island_state 一个变量承载「方向 + 内部阶段」：
 *             0 = 判向中；1~4 = 岛在左（FWD/ENTER/IN/EXIT）；5~8 = 岛在右（同序）
 *           判向 |L2-R1| > IREV 持续确认，方向确认后保持到出环；内部按里程推进。
 *           ISLOCK=1（环岛新策略）：判向完成后 FWD/ENTER/IN/EXIT 全程按岛的方向打死。
 *
 * 四、停车判定在这里（state_machine_main 顶部 check_finish）
 *     霍尔 / 丢线 / 堵转 / 总里程到点 / 超时，任一成立 → GOSTOP。
 *     每个来源都有独立开关（TUNE_HALL_ENABLE、TUNE_LOST_LINE_STOP、TUNE_STALL_ENABLE、TUNE_FINISH_MODE），
 *     其中总里程是「霍尔失灵」的兜底方案。
 *
 * 五、想改什么去哪
 *     阈值/里程/去抖   → tune_param.h 第 3、7、8、9、12 节
 *     入环方向反了     → 本文件 TUNE_ISL_DIR_SWAP 改成 1
 *     打死时长         → ISL_DIST_ENTER / ISL_DIST_EXIT
 *     出环后直道保护里程 → ISL_DIST_PROTECT（防止出环后又马上被重新判环）
 *===================================================================================================================*/

#include "zf_common_headfile.h"
#include "my_common.h"
#include "tune_param.h"
#include "pid.h"
#include "get_data.h"
#include "servo_control.h"
#include "speed_control.h"
#include "state_machine.h"
#include <math.h>

/*------------------------------ 对外数据 ------------------------------*/
uint8 state_flag = START_RUN;	/* 上电默认停在发车段 */
uint8 start_flag = 0;
uint8 stop_flag  = 0;
uint8 omega_flag = 0;	/* Ω 弯减速标志，只降速不占状态 */
uint8 gyro_active = 0;	/* 1 = 进环候选~出环，主循环据此读 IMU（步骤 5 用） */

island_state_t island_state = ISLAND_APPROACH;	/* 环岛：方向 + 内部阶段都在这一个变量里 */
cross_state_t cross_state = CROSS_ENTER;	/* 十字：内部阶段（入十字直行 / 十字循迹 / 出十字直行） */

/*------------------------------ 内部状态 ------------------------------*/
static uint16 tick_cnt = 0;             /* 运行拍数（超时兜底） */
static uint16 start_wait = 0;           /* 发车：0 = 还没武装定距，之后每拍 +1 兼作超时计数 */

static uint16 last_switch_tick = 0;     /* 上次切状态的拍号（状态最小保持用） */

/*-------------------------------------------------------------------------------------------------------------------
 * 状态最小保持是否已过：切状态后至少保持 state_hold_ms（10ms）才允许再切
 *-----------------------------------------------------------------------------------------------------------------*/
static uint8 state_hold_ok(void)
{
    uint16 hold = (uint16)(tune.state_hold_ms / (float)CTRL_MS);   /* ms -> 拍（CTRL_MS ms/拍） */
    return ((tick_cnt - last_switch_tick) >= hold);
}

/* 去抖计数：各状态只操作自己的计数器，互不借用 */
static uint16 db_curve = 0;      /* 直道：判弯道进入 */
static uint16 db_cross = 0;      /* 直道：判十字进入 */
static uint16 db_island = 0;     /* 直道：判环岛进入 */
static uint16 db_curve_exit = 0; /* 弯道：判切回直道 */
static uint16 db_cross_exit = 0; /* 十字：判切回直道 */
static uint16 db_cross_low = 0;  /* 十字：和值低点持续拍数（武装出十字判据） */
static uint16 db_isl_dir = 0;    /* 环岛：判入环方向 */

static uint8  isl_armed = 0;            /* 环岛：当前内部阶段是否已武装定距 */
static float  angle_integral = 0.0f;    /* 环岛角度积分（可选） */
static uint32 imu_seq_seen = 0;         /* 已积分过的 IMU 序号（避免重复积分） */

static uint8  crs_armed = 0;            /* 十字：当前内部阶段是否已武装定距 */
static uint8  crs_exit_armed = 0;       /* 十字：出十字判据是否已武装（和值先回落到过 CEX 以下） */
static int8   cross_lock_dir = 0;       /* 十字：入段结束时判定的打死方向，+1 左 / -1 右 / 0 方向不明 */

static uint8  protect_armed = 0;        /* 出环后直道保护：是否已武装定距 */

/* Ω 弯 */
static float  omega_last_dist = 0.0f;
static int8   omega_last_sign = 0;
static float  omega_hold_until = 0.0f;

extern uint8 stall_flag;    /* 由 speed_control.c 维护 */

/* 入环方向映射：实车发现入环方向相反时把这里改成 1 */
#define TUNE_ISL_DIR_SWAP           (0)

/* island_state 布局：0 = 判向中；1~4 = 岛在左的 FWD/ENTER/IN/EXIT；5~8 = 岛在右同序。
 * 阶段号 = (state - ISLAND_LEFT_FWD) & 0x03，左右两侧共用同一套推进逻辑。 */
#define ISLAND_IS_RIGHT(s)          ((uint8)(s) >= ISLAND_RIGHT_FWD)
#define ISLAND_PHASE(s)             (((uint8)(s) - ISLAND_LEFT_FWD) & 0x03)

/*===================================================================================================================
 * 小工具
 *=================================================================================================================*/
/* 外侧两路之和（L1 + R2）：十字/环岛的整体磁场强度判据 */
static float outer_sum(void) { return (float)adc_0 + (float)adc_3; }
/* 内侧两路之和（L2 + R1）：环岛口判据、中电感和都基于它 */
static float inner_sum(void) { return (float)adc_1 + (float)adc_2; }
/* 四路总和：十字时四路同时变强，和值最大 */
static float all_sum(void)   { return outer_sum() + inner_sum(); }

/*-------------------------------------------------------------------------------------------------------------------
 * 十字入段结束判方向（只判一次，之后固定）
 *   优先用十字权重误差（十字中心横线对外侧电感干扰大，内层更可靠）；
 *   它不过死区再退回普通误差；两套都不过死区 -> 0，方向不明，保持回正。
 *-----------------------------------------------------------------------------------------------------------------*/
static int8 cross_lock_pick(void)
{
    float e = adc_error_cross;

    if (fabsf(e) < tune.cross_lock_th)
    {
        e = adc_error;
    }

    if (e >  tune.cross_lock_th) return 1;
    if (e < -tune.cross_lock_th) return -1;
    return 0;
}

/* 十字打死段：方向固定，差速用固定值、方向跟随舵机（见 tune_param.h 8.5） */
static void cross_lock_apply(void)
{
    if (cross_lock_dir > 0)       servo_mode = SERVO_MODE_LOCK_LEFT;
    else if (cross_lock_dir < 0)  servo_mode = SERVO_MODE_LOCK_RIGHT;
    else                          servo_mode = SERVO_MODE_CENTER;	/* 方向不明：不赌方向，回正 */

    motor_set_lock_diff(cross_lock_dir, DIFF_LOCK_CROSS);	/* dir=0 时自动关闭固定差速 */
    if (0 == cross_lock_dir) motor_set_diff_enable(0);	/* 方向不明回正：关差速 */
}

/* 清空所有元素的去抖计数：切状态、重新发车时调用，避免旧计数带进新状态 */
static void reset_debounce(void)
{
    db_curve = db_cross = db_island = 0;
    db_curve_exit = db_cross_exit = db_isl_dir = 0;
    db_cross_low = 0;
}

static void enter_state(uint8 next)
{
    state_flag = next;	/* 全车唯一改 state_flag 的地方 */
    last_switch_tick = tick_cnt;                /* 记录切状态拍号（最小保持） */
    gyro_active = (ISLAND == next) ? 1 : 0;     /* 进环~出环区间读 IMU 的门控 */
    reset_debounce();

    /* 进入新状态时把方向环、速度环的历史清掉，避免带着上一个元素的积分冲出去 */
    PID_Reset(&pid_turn);
    PID_Reset(&pid_speed_L);
    PID_Reset(&pid_speed_R);

    servo_mode = SERVO_MODE_TRACK;	/* 切状态后先回循迹，特殊段再单独置打死 */
    motor_set_diff_enable(1);
    motor_set_diff_state(0);	/* 清掉上一个元素的循迹差速增益，回退普通差速 */
    motor_set_lock_diff(0, 0);	/* 清掉打死固定差速 */

    switch (next)
    {
        case START_RUN:
            /* 发车段：等 GO / 霍尔，按 DIST_START 定距，超时直接停车 */
            start_wait = 0;             /* 重进发车段：重新武装定距、重计超时 */
            motor_position_off();
            break;

        case STRAIGHT_RUN:
            /* 直道是"集散中心"：清掉位置环，速度由直道档决定 */
            motor_position_off();
            break;

        case CURVE_RUN:
            /* 弯道只换速度档，位置环同样清掉 */
            motor_position_off();
            break;

        case CROSS:
            /* 十字：从入十字直行开始，内部阶段与每段定距都由 cross_handle 管理 */
            cross_state = CROSS_ENTER;
            crs_armed = 0;
            crs_exit_armed = 0;
            cross_lock_dir = 0;             /* 方向等入段走完再判 */
            motor_position_off();
            break;

        case ISLAND:
            /* 环岛：一律从"接近/判向"开始，方向与内部流程全部复位 */
            island_state = ISLAND_APPROACH;
            isl_armed = 0;
            angle_integral = 0.0f;
            imu_seq_seen = imu_seq;         /* 进环重置：等下一帧新 IMU 才积分 */
            motor_position_off();
            break;

        case STRAIGHT_PROTECT:
            /* 出环打死后的直道保护：清掉出环残留的位置环，等 straight_protect_handle 重新武装定距 */
            protect_armed = 0;
            motor_position_off();
            break;

        default:
            /* 状态号异常（不应出现）：兜底回直道，先保证车还能跑 */
            motor_position_off();
            break;
    }
}

/*===================================================================================================================
 * 元素判定
 *=================================================================================================================*/
static uint8 cross_candidate(void)
{
    /* 十字：四路全强。四路和最大且每一路都过单路门槛，缺一不可（防单侧强场误判） */
    return (all_sum() > tune.cross_th) &&
           (adc_0 > tune.cross_ch_min) && (adc_1 > tune.cross_ch_min) &&
           (adc_2 > tune.cross_ch_min) && (adc_3 > tune.cross_ch_min);
}

static uint8 island_candidate(void)
{
    float left  = (float)adc_0 + (float)adc_1;	/* 左侧两路和 = L1 + L2 */
    float right = (float)adc_2 + (float)adc_3;	/* 右侧两路和 = R1 + R2 */

    /* 环岛口判据：岛只在一侧，接近时该侧内外电感同时变强、另一侧都比较弱：
     *   ① 四路和过门槛，排除整体强度不足的普通弯道；
     *   ② 一侧两路和 > ISIDE_STRONG 且另一侧 < ISIDE_WEAK，左右互换都算；
     *   ③ 十字四路全强不满足②，且十字优先级更高，在 straight_detect_element() 里先判。 */
    return (all_sum() > tune.isl_sum_enter) &&
           (((left+adc_3 > tune.isl_side_strong) && (adc_2 < tune.isl_side_weak)) ||
            ((right+adc_1 > tune.isl_side_strong) && (adc_1 < tune.isl_side_weak)));
}

/*-------------------------------------------------------------------------------------------------------------------
 * 直道状态的元素识别（十字 > 环岛）
 *   返回 1 表示本拍已经识别到元素并切走了，调用者不必再做弯道判断
 *   只在 STRAIGHT 状态调用：弯道里不允许切换十字/环岛（见 curve_run_handle）
 *-----------------------------------------------------------------------------------------------------------------*/
static uint8 straight_detect_element(void)
{
    /* 只在"车还在线附近"时判元素：偏离到 S4 以上基本是急弯，
     * 这时线可能斜着扫过整排电感，四路一起变强，很容易被当成十字/环岛。
     * 真正的十字/环岛都是车基本对准时才遇到的（四路对称、误差小）。
     * 丢线时电感读数没有意义，同样不判。 */
    if (lost_line || (straight_stage >= 4))
    {
        db_cross  = 0;
        db_island = 0;
        return 0;
    }
    /* ---- 环岛 ---- */
    if (island_candidate())
    {
        if (++db_island >= (uint16)tune.db_island)
        {
            if (state_hold_ok())
            {
                enter_state(ISLAND);
                return 1;	/* 已切到环岛，本拍不再继续判 */
            }
        }
    }
    else
    {
        db_island = 0;
    }
    /* ---- 十字优先级最高 ---- */
    if (cross_candidate())
    {
        if (++db_cross >= (uint16)tune.db_cross)
        {
            if (state_hold_ok())
            {
                enter_state(CROSS);
                return 1;	/* 已切到十字，本拍不再继续判其它元素 */
            }
        }
    }
    else
    {
        db_cross = 0;
    }



    return 0;
}

/*-------------------------------------------------------------------------------------------------------------------
 * Ω 弯检测：短里程内误差大且符号翻转 -> 降速
 *-----------------------------------------------------------------------------------------------------------------*/
static void omega_check(void)
{
    float ae = fabsf(adc_error);
    int8  sign;

    if (omega_flag && (total_distance > omega_hold_until))	/* Ω 弯保持里程用完才解除降速 */
    {
        omega_flag = 0;	/* 解除 Ω 弯减速 */
    }

    if (ae < tune.omega_err_th) return;

    sign = (adc_error > 0.0f) ? 1 : -1;

    if (0 != omega_last_sign)
    {
        if ((sign != omega_last_sign) &&
            ((total_distance - omega_last_dist) <= tune.omega_win_dist))
        {
            omega_flag = 1;	/* 误差长时间偏大 -> 判 Ω 弯，只降速不换状态 */
            omega_hold_until = total_distance + tune.omega_hold_dist;
        }
    }

    omega_last_sign = sign;
    omega_last_dist = total_distance;
}

/*===================================================================================================================
 * 各状态处理
 *=================================================================================================================*/
static void start_handle(void)
{
    if (tune.start_ignore_hall > 0.5f)              /* 1 = 无视霍尔，上电即发车（在线可调） */
    {
        start_flag = 1;
    }
    else if (GPIO_LOW == gpio_get_level(HALL_PIN))  /* 0 = 等霍尔低电平（压磁铁）才发车 */
    {
        start_flag = 1;
    }

    motor_set_base_speed(start_flag ? (float)tune.spd_start : 0.0f);	/* 未发车目标速度为 0，发车后走发车速度 */

    if (!start_flag) return;

    /* start_wait == 0 即"尚未武装定距"：武装一次；之后每拍 +1 兼作超时计数 */
    if (0 == start_wait)
    {
        motor_set_distance((int32)tune.dist_start);	/* 发车段里程，在线可调 */
    }
    start_wait++;

    if (motor_distance_done())
    {
        enter_state(STRAIGHT_RUN);
        return;
    }

    if (start_wait >= (uint16)tune.start_timeout)	/* 发车超时拍数 */
    {
        enter_state(GOSTOP);                 /* 发车段走不动：直接停，防止永远卡在发车 */
    }
}

static void straight_run_handle(void)
{
    float target;

    /* 先做十字/环岛识别；一旦识别到就本拍切走，不再判弯道 */
    if (straight_detect_element()) return;

    /* 直道按电感分级配速：偏差越大（级越高）速度越小；
     * 出弯到直道的那一下由 SRAMP 斜坡限制加速度，足够了。 */
    target = tune.spd_stage_s[straight_stage];
    if (omega_flag) target = (float)tune.spd_omega;	/* Ω 弯内强制降到低速档 */
    motor_set_base_speed(target);	/* 把直道目标速度下发给速度环 */

    /* 弯道：直道分级到 S3 以上并连续确认。
     * 注意必须排除丢线：没有磁场时误差是垃圾值，会把"没线"当成"大弯"，
     * 而且进弯后退出条件要曲线分级 <=1，丢线永远退不出来。 */
    if (!lost_line && (straight_stage >= 3))
    {
        if (++db_curve >= (uint16)tune.db_curve)
        {
            if (state_hold_ok()) enter_state(CURVE_RUN);
        }
    }
    else
    {
        db_curve = 0;
    }
}

static void curve_run_handle(void)
{
    float target;

    /* 弯道只做一件事：判断是否切回直道。
     * 不允许在弯道里识别十字/环岛，识别元素是直道状态的职责。
     * 弯道同样按分级配速：偏差越大（级越高）速度越小。 */
    target = tune.spd_stage_c[curve_stage];
    if (omega_flag) target = (float)tune.spd_omega;	/* 弯道里同样认 Ω 弯降速 */
    motor_set_base_speed(target);	/* 把弯道目标速度下发给速度环 */

    //straight_detect_element();	/* 弯道里也要判十字/环岛，但不切状态，只武装去抖计数 */

    /* 出弯：弯道分级回落到 C1 以内并持续 */
    if (curve_stage <= 3)	/* 回到 C1 以内且持续够拍数 -> 退出弯道 */
    {
        if (++db_curve_exit >= (uint16)tune.db_straight)
        {
            if (state_hold_ok()) enter_state(STRAIGHT_RUN);
        }
    }
    else
    {
        db_curve_exit = 0;
    }
}

/*-------------------------------------------------------------------------------------------------------------------
 * 十字内部流程小工具：与环岛同一套"每阶段武装一次定距"模式
 *-----------------------------------------------------------------------------------------------------------------*/
static uint8 crs_dist_run(float dist)
{
    if (!crs_armed)
    {
        crs_armed = 1;
        motor_set_distance((int32)dist);
    }
    return motor_distance_done();
}

static void cross_handle(void)
{
    motor_set_base_speed((float)tune.spd_cross);

    switch (cross_state)
    {
        case CROSS_ENTER:	/* 入十字：舵机回正直行一段，不吃这段乱掉的磁场 */
            servo_mode = SERVO_MODE_CENTER;
            motor_set_diff_enable(0);
            /* 直行期也可能越过十字中心低点：这里就武装，防止漏掉后面的"再次上升"。
             * 低点要连续确认，单拍掉下去多是噪声，会把后面的回升误判成出十字 */
            if (!crs_exit_armed && all_sum() < tune.cross_exit_th)
            {
                if (++db_cross_low >= (uint16)tune.db_cross_low)
                {
                    crs_exit_armed = 1;
                    db_cross_low = 0;
                    db_cross_exit = 0;
                }
            }
            else
            {
                db_cross_low = 0;
            }
            if (crs_dist_run(tune.cross_enter_dist))
            {
                cross_state = CROSS_TRACK;
                crs_armed = 0;
                /* 入段走完的这一刻判一次方向，之后固定打死（XLLOCK=0 时不做） */
                if (tune.cross_lock_en > 0.5f)
                {
                    cross_lock_dir = cross_lock_pick();
                }
            }
            break;

        case CROSS_TRACK:	/* 十字循迹：十字专用增益循迹，判即将出十字 */
            if (tune.cross_lock_en > 0.5f)
            {
                cross_lock_apply();	/* 新策略：固定打死，不再看误差 */
            }
            else
            {
                servo_mode = SERVO_MODE_TRACK;
                motor_set_lock_diff(0, 0);
                motor_set_diff_enable(1);
                motor_set_diff_state(2);	/* 旧策略：十字循迹段用十字循迹差速增益 */
            }

            /* 距离兜底：和值波形没走出"落-升"也能按定距退出
             * （先武装定距，清掉上一段残留的 pos_done 再判走完） */
            if (crs_dist_run(tune.cross_track_dist))
            {
                cross_state = CROSS_EXIT;
                crs_armed = 0;
                db_cross_exit = 0;
                db_cross_low = 0;
                break;
            }

            if (!crs_exit_armed)
            {
                /* 先等和值回落到低点并持续确认：证明已过十字中心，
                 * 武装"即将出十字"判据（单拍掉下去不算，避免噪声一闪就武装） */
                if (all_sum() < tune.cross_exit_th)
                {
                    if (++db_cross_low >= (uint16)tune.db_cross_low)
                    {
                        crs_exit_armed = 1;
                        db_cross_low = 0;
                        db_cross_exit = 0;
                    }
                }
                else
                {
                    db_cross_low = 0;
                }
            }
            else if (all_sum() > tune.cross_exit_rise)
            {
                /* 和值再次升起来：接近出十字口，持续确认后进入出十字直行 */
                if (++db_cross_exit >= (uint16)tune.db_cross)
                {
                    cross_state = CROSS_EXIT;
                    crs_armed = 0;
                    db_cross_exit = 0;
                    db_cross_low = 0;
                }
            }
            else
            {
                db_cross_exit = 0;
            }

            break;

        default:	/* CROSS_EXIT：出十字，舵机回正直行一段后交回直道 */
            if (tune.cross_lock_en > 0.5f)
            {
                cross_lock_apply();	/* 新策略：出段保持同一方向打死，直到离开十字 */
            }
            else
            {
                servo_mode = SERVO_MODE_CENTER;
                motor_set_lock_diff(0, 0);
                motor_set_diff_enable(0);
                motor_set_diff_state(0);	/* 旧策略：出十字关差速 */
            }
            if (crs_dist_run(tune.cross_exit_dist) && state_hold_ok())
            {
                enter_state(STRAIGHT_RUN);
            }
            break;
    }
}

/*-------------------------------------------------------------------------------------------------------------------
 * 环岛内部流程小工具：
 *   每个内部阶段进入时武装一次定距，走完返回 1，由 island_handle 推进 island_state
 *-----------------------------------------------------------------------------------------------------------------*/
static uint8 isl_dist_run(float dist)
{
    if (!isl_armed)
    {
        isl_armed = 1;
        motor_set_distance((int32)dist);
    }
    return motor_distance_done();
}

static void island_handle(void)
{
    float diff;
    int8  lock_dir = ISLAND_IS_RIGHT(island_state) ? -1 : 1;   /* 打死方向：+1 左 / -1 右 */

    motor_set_base_speed((float)tune.spd_island);

    /* ---- 判向：方向只由 island_state 的切换来标志（APPROACH -> LEFT_FWD/RIGHT_FWD），
     *      确认后 island_state 保持到出环，全程没有第二个方向变量 ---- */
    if (ISLAND_APPROACH == island_state)
    {
        diff = (float)adc_1 - (float)adc_2;	/* L2 - R1：>0 左侧电感强，岛在左边 */

        if (fabsf(diff) > tune.isl_rev_th)
        {
            if (++db_isl_dir >= (uint16)tune.db_island)
            {
                if (TUNE_ISL_DIR_SWAP) diff = -diff;	/* 实车方向相反时置 1 */
                island_state = (diff > 0.0f) ? ISLAND_LEFT_FWD+1 : ISLAND_RIGHT_FWD+1;
                isl_armed = 0;              /* 进入内部流程：重新武装定距 */
                angle_integral = 0.0f;
            }
        }
        else
        {
            db_isl_dir = 0;
        }
        motor_set_diff_state(1);	/* 判向/接近段属于环岛循迹：用环岛循迹差速增益 */
        motor_set_lock_diff(0, 0);	/* 未判向前不做固定差速 */
        return;
    }

    /* FWD/ENTER 两段用可配的入环速度，其余（判向/环中/出环）保持上面的环岛常规速度 */
    if (ISLAND_PHASE(island_state) <= 1)
    {
        motor_set_base_speed((float)tune.isl_spd_enter);
    }

    /* ---- 内部流程：按 island_state 的阶段号推进（左右两侧共用同一套逻辑），
     *      打死方向一律从 island_state 的左右位取 ---- */
    switch (ISLAND_PHASE(island_state))
    {
        case 0:	/* FWD：判完方向先直行一段再入环，避免太早切内圈 */
            if (tune.isl_lock_en > 0.5f)
            {
                /* 新策略：方向已定，FWD 也直接打死（ISLOCK=0 时保持 enter_state 给的 TRACK） */
                servo_mode = ISLAND_IS_RIGHT(island_state) ? SERVO_MODE_LOCK_RIGHT : SERVO_MODE_LOCK_LEFT;
                motor_set_lock_diff(lock_dir, DIFF_LOCK_ISLAND);	/* 环岛 FWD：固定差速，方向随舵机 */
            }
            else
            {
                motor_set_lock_diff(0, 0);
                motor_set_diff_enable(1);	/* 旧策略：循迹 + 环岛循迹差速增益 */
                motor_set_diff_state(1);
            }
            if (isl_dist_run(tune.isl_dist_fwd))
            {
                island_state = (island_state_t)((uint8)island_state + 1);
                isl_armed = 0;	/* 换阶段必须重新武装定距：pos_done 会残留为 1，不重新武装下一段会一拍跳过 */
            }
            break;

        case 1:	/* ENTER：按方向打死 + 差速辅助 + 定距入环 */
            servo_mode = ISLAND_IS_RIGHT(island_state) ? SERVO_MODE_LOCK_RIGHT : SERVO_MODE_LOCK_LEFT;
            if (tune.isl_lock_en > 0.5f)
            {
                motor_set_lock_diff(lock_dir, DIFF_LOCK_ISLAND_ENTER);	/* 入环：固定差速把车头拽进岛口 */
            }
            else
            {
                motor_set_lock_diff(0, 0);
                motor_set_diff_enable(1);	/* 旧策略：环岛循迹差速增益帮舵机一起转 */
                motor_set_diff_state(1);
            }
            if (isl_dist_run(tune.isl_dist_enter))
            {
                island_state = (island_state_t)((uint8)island_state + 1);
                isl_armed = 0;	/* 换阶段重新武装定距 */
                angle_integral = 0.0f;
            }
            break;

        case 2:	/* IN：环中正常循迹，走够里程或角度积分够了就出环 */
            if (tune.isl_lock_en > 0.5f)
            {
                /* 新策略：环中不再循迹，保持同方向打死走完环 */
                servo_mode = ISLAND_IS_RIGHT(island_state) ? SERVO_MODE_LOCK_RIGHT : SERVO_MODE_LOCK_LEFT;
                motor_set_lock_diff(lock_dir, DIFF_LOCK_ISLAND);	/* 环中：固定差速 */
            }
            else
            {
                servo_mode = SERVO_MODE_TRACK;
                motor_set_lock_diff(0, 0);
                motor_set_diff_enable(1);	/* 环中保持差速辅助，否则循迹发飘 */
                motor_set_diff_state(1);
            }
            if (isl_dist_run(tune.isl_dist_in))
            {
                island_state = (island_state_t)((uint8)island_state + 1);
                isl_armed = 0;	/* 换阶段重新武装定距 */
            }
            else if (tune.isl_angle_en > 0.5f)
            {
                if (imu_seq != imu_seq_seen)            /* 主循环读到新一帧 IMU 才积分，避免重复 */
                {
                    imu_seq_seen = imu_seq;
                    angle_integral += fabsf((float)imu660rb_gyro_z);
                }
                if (angle_integral > tune.isl_angle_th)
                {
                    island_state = (island_state_t)((uint8)island_state + 1);
                    isl_armed = 0;	/* 换阶段重新武装定距 */
                }
            }
            break;

        default:	/* EXIT：按方向打死出环（可额外加出环增量），走够里程进直道保护 */
            servo_mode = ISLAND_IS_RIGHT(island_state) ? SERVO_MODE_LOCK_RIGHT_EXIT : SERVO_MODE_LOCK_LEFT_EXIT;
            if (tune.isl_lock_en > 0.5f)
            {
                motor_set_lock_diff(lock_dir, DIFF_LOCK_ISLAND_EXIT);	/* 出环：固定差速辅助转向 */
            }
            else
            {
                motor_set_lock_diff(0, 0);
                motor_set_diff_enable(0);	/* 旧策略：出环关差速 */
                motor_set_diff_state(1);
            }
            if (isl_dist_run(tune.isl_dist_exit) && state_hold_ok())
            {
                enter_state(STRAIGHT_PROTECT);
            }
            break;
    }
}

/*-------------------------------------------------------------------------------------------------------------------
 * 出环后直道保护：出环打死完成后再走一小段直道，期间不识别任何元素，
 * 防止刚从岛口出来、磁场还残留"岛口"特征时被再次判环。走够里程才交回直道。
 * 舵机/差速已由 enter_state 复位为 TRACK + 差速开，这里只配速 + 定距。
 *-----------------------------------------------------------------------------------------------------------------*/
static void straight_protect_handle(void)
{
    motor_set_base_speed(tune.spd_stage_s[straight_stage]);

    if (!protect_armed)
    {
        protect_armed = 1;
        motor_set_distance((int32)tune.isl_dist_protect);
    }

    if (motor_distance_done() && state_hold_ok())
    {
        enter_state(STRAIGHT_RUN);
    }
}

/*===================================================================================================================
 * 终点停车判定（无霍尔也能停的关键）
 *   TUNE_FINISH_MODE = 0：只靠霍尔 + 丢线
 *   TUNE_FINISH_MODE = 1：霍尔 + 总里程到点（推荐，比赛最保险）
 *   TUNE_FINISH_MODE = 2：只靠总里程（完全不依赖霍尔）
 *   另外始终有"最长运行时间"兜底，防止程序跑飞后永远不停。
 *=================================================================================================================*/
static uint8 check_finish(void)
{
    if (0 == start_flag) return 0;                          /* 还没发车，不判停车 */

    /* 霍尔磁铁（低电平触发；若模块极性相反，把下面的 GPIO_LOW 改成 GPIO_HIGH） */
    if ((tune.hall_en > 0.5f) && (GPIO_LOW == gpio_get_level(HALL_PIN)))
    {
        return 1;	/* 霍尔停车（开关可在线关掉） */
    }

    /* 堵转保护（电机卡住不动） */
    if ((tune.stall_en > 0.5f) && stall_flag) return 1;	/* 堵转停车 */

    /* 丢线保护 */
    if ((tune.lost_line_stop > 0.5f) && (all_sum() < tune.lost_line_sum)) return 1;	/* 丢线停车 */

    /* 总里程到点 */
    if (tune.finish_mode >= 1.0f)	/* 1/2 = 启用编码器里程停车 */
    {
        if (total_distance >= tune.finish_dist) return 1;
    }

    /* 超时兜底 */
    if (tick_cnt > (uint16)tune.max_run_ticks) return 1;

    return 0;
}

/*===================================================================================================================
 * 对外入口：10ms 调用一次
 *=================================================================================================================*/
void state_machine_main(void)
{
    tick_cnt++;

    /* 停车态是终点态，不再往外切；转向段左打死，走完反转制动并断电后回中 */
    if (GOSTOP == state_flag)
    {
        stop_flag = 1;
        servo_mode = motor_stop_turn_active() ? SERVO_MODE_LOCK_LEFT : SERVO_MODE_CENTER;
        return;
    }

    /* 终点/异常停车统一在此拦截 */
    if ((START_RUN != state_flag) && check_finish())
    {
        enter_state(GOSTOP);
        stop_flag = 1;
        return;
    }

    /* 元素识别以外的公共检测 */
    if ((STRAIGHT_RUN == state_flag) || (CURVE_RUN == state_flag))
    {
        omega_check();
    }

    switch (state_flag)
    {
        case START_RUN:    start_handle();        break;   /* 发车：等 GO/霍尔 + 定距 */
        case STRAIGHT_RUN: straight_run_handle(); break;   /* 直道：识别元素 + 直道速度 */
        case CURVE_RUN:    curve_run_handle();    break;   /* 弯道：弯道速度 + 出弯判定 */
        case CROSS:        cross_handle();        break;   /* 十字：定距通过 */
        case ISLAND:       island_handle();       break;   /* 环岛：判向 + 内部流程 */
        case STRAIGHT_PROTECT: straight_protect_handle(); break; /* 出环后直道保护：定距直行，防再次判环 */
        default:           enter_state(START_RUN); break;  /* 异常状态兜底 */
    }
}

/*===================================================================================================================
 * 无线按钮接口（VOFA 的 GO! / STOP! / CLR! 调用）
 *=================================================================================================================*/
/* 无线 GO!/START!：清里程和 PID 历史，重新从发车段开始 */
void state_machine_manual_start(void)
{
    get_data_init();                /* 清里程与速度历史，从头算一圈 */
    PID_Init();
    tick_cnt = 0;
    stop_flag = 0;
    start_flag = 0;
    omega_flag = 0;
    omega_last_sign = 0;
    omega_hold_until = 0.0f;

    enter_state(START_RUN);
}

/* 无线 STOP!：立即进停车态，电机走反向制动 */
void state_machine_manual_stop(void)
{
    enter_state(GOSTOP);
    stop_flag = 1;
    servo_mode = SERVO_MODE_TRACK;
    motor_stop();
}

/* 无线 CLR!/RESET!：只复位到等待发车，不清里程 */
void state_machine_reset(void)
{
    tick_cnt = 0;
    stop_flag = 0;
    start_flag = 0;
    enter_state(START_RUN);
}
