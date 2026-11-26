/*====================================================================================================================
 * 文件名称    get_data.c
 * 文件作用    状态读取：编码器测速/里程、四路电感滤波归一化、差比和误差、直/弯道分级、陀螺仪
 *
 * 处理链（每个 10ms 周期执行一次）：
 *   编码器  -> 读一次清一次，得到本周增量 -> 低通 -> 速度；增量累加 -> 里程
 *   电感    -> 每路连采 N 次 -> 冒泡排序 -> 去掉最大最小 -> 平均 -> 按标定归一化到 1~100
 *   差比和  -> 用外侧两路 + 内侧两路加权，得到 err
 *   分级    -> 直道/弯道各自独立分级（0~5 级，各自从 0 开始，互不共用）
 *   丢线    -> 四路和低于 SUMMIN 单独置 lost_line（不再混进 stage）
 *   陀螺仪  -> 读 Z 轴，供环岛角度积分使用
 *===================================================================================================================*/
/*====================================================================================================================
 * 【快速阅读】get_data.c —— 一个周期把「车看到的世界」变成数字
 *
 * 一、采样（1ms）与判据（5ms）分开，顺序不能乱
 *     fast_sample（1ms）：get_adc 连采去极值 -> get_encoder_sample 读清累加 -> push_hist 写环形历史
 *     judge_data （5ms）：slip_check 打滑钳位 -> settle_motion 结算速度 -> calc_error_and_stage 差比和分级 -> judge_gate 判据门
 *
 * 二、本文件对外产出的变量（其它文件全部读这些）
 *     adc_0~adc_3     四路电感（1~100）
 *     adc_error       差比和误差（>0 表示线在车左侧）
 *     adc_error_cross 十字权重差比和误差（十字循迹专用，权重 tune.cross_err_k）
 *     straight_stage  直道分级 0~5：STRAIGHT/CROSS/ISLAND 循迹、判进弯用
 *     curve_stage     弯道分级 0~5：CURVE 循迹、判出弯用（边界独立，可单独调）
 *     lost_line       1 = 四路全丢线（四路和 < SUMMIN），舵机回正、状态机排除误判用
 *     speed_fb_L/R    滤波后速度（脉冲/5ms）
 *     total_distance  左右平均累计里程（定距与终点停车用）
 *     dist_mm         单向累计里程（反转取绝对值，打滑段不计入）
 *     slip_flag       1 = 本拍判定打滑
 *
 * 三、三个设计取舍（为什么这么写）
 *     1. 编码器"读一次清一次"，读到的天然就是本周增量，不用自己存上一次的值。
 *     2. 电感连采去极值平均：既挡偶发大噪声（尖峰），也挡小噪声，比单纯平均稳。
 *     3. 差比和的分母是各自的和，所以整体磁场强弱不影响误差 → 换场地不用重调增益。
 *
 * 四、想调灵敏度改这里
 *     TUNE_ADC_MAX_*   某一路偏弱就把它的 MAX 改小（等于软件放大），但注意别削顶
 *     TUNE_ERR_K       越大越依赖最外侧两路（前瞻远、对小偏差钝）
 *     TUNE_ERR_GAIN    误差整体放大倍数
 *===================================================================================================================*/

#include "zf_common_headfile.h"
#include "my_common.h"
#include "tune_param.h"
#include "get_data.h"
#include <math.h>

/*------------------------------ 对外数据 ------------------------------*/
uint16_t adc_0 = 0;
uint16_t adc_1 = 0;
uint16_t adc_2 = 0;
uint16_t adc_3 = 0;

float adc_error  = 0.0f;	/* 差比和误差：>0 线在车左，<0 线在车右 */
float adc_error_cross = 0.0f;	/* 十字权重差比和误差：十字循迹专用（权重 tune.cross_err_k） */
uint8 straight_stage = 0;	/* 直道电感分级 0~5 */
uint8 curve_stage    = 0;	/* 弯道电感分级 0~5 */
uint8 lost_line      = 0;	/* 1 = 四路全丢线 */

int16 encoder_data_3 = 0;
int16 encoder_data_4 = 0;
float speed_fb_L = 0.0f;
float speed_fb_R = 0.0f;
float total_distance = 0.0f;
float dist_mm = 0.0f;	/* 单向累计里程（反转取绝对值，原始脉冲） */
uint8 slip_flag = 0;	/* 1 = 本拍判定打滑（打滑段不计入判据） */

/*------------------------------ 内部数据 ------------------------------*/
static uint16 adc_raw[ADC_CHANNEL_NUMBER][TUNE_ADC_FILTER_N];   /* 连采缓存 */
static int32  enc_sum_L = 0;                                    /* 左轮累计 */
static int32  enc_sum_R = 0;                                    /* 右轮累计 */

#define ADC_HIST_LEN    (24)            /* 电感历史深度：24 拍 = 24ms，覆盖 20ms 时间窗 */

static uint16 adc_hist[ADC_CHANNEL_NUMBER][ADC_HIST_LEN];       /* 4 路电感环形历史，1ms 一格 */
static uint8  bad_hist[ADC_HIST_LEN];                           /* 每拍不合格标志（丢线） */
static int16  dist_tick[ADC_HIST_LEN];                          /* 每拍编码器脉冲（带符号），里程窗回溯用 */
static uint8  adc_hist_w = 0;                                   /* 环形写指针：满深度回绕 */

static int32  enc_acc_L = 0;            /* 左轮 5ms 内累加（结算速度用） */
static int32  enc_acc_R = 0;            /* 右轮 5ms 内累加 */
static int32  dist_acc  = 0;            /* 5ms 内里程增量（脉冲，左右平均） */

#define JUDGE_FREEZE_MAX_TICKS  (10)            /* 连续冻结 10 拍（50ms）后强制解除；安全门限 */
static uint8 freeze_cnt = 0;                    /* 连续冻结计数 */

static float  good_adc_error       = 0.0f;   /* 判据门：最近一次合格值（冻结基准） */
static float  good_adc_error_cross = 0.0f;
static uint8  good_straight_stage  = 0;
static uint8  good_curve_stage     = 0;

/*-------------------------------------------------------------------------------------------------------------------
 * 冒泡排序（小数组，N<=16，够用且不占空间）
 *-----------------------------------------------------------------------------------------------------------------*/
static void sort_u16(uint16 *a, uint8 n)
{
    uint8 i, j;
    uint16 t;

    for (j = 0; j + 1 < n; j++)
    {
        for (i = 0; i + 1 < n - j; i++)
        {
            if (a[i] > a[i + 1])
            {
                t = a[i];
                a[i] = a[i + 1];
                a[i + 1] = t;
            }
        }
    }
}

/*-------------------------------------------------------------------------------------------------------------------
 * 归一化：把原始 ADC 映射到 1~100，四路各自用自己的 MIN/MAX 标定
 *-----------------------------------------------------------------------------------------------------------------*/
static uint16 normalize(uint16 raw, uint16 min, uint16 max)
{
    float v;

    if (max <= min) return 1;                       /* 标定写错时保护，避免除零 */

    v = 99.0f * ((float)raw - (float)min) / ((float)max - (float)min) + 1.0f;	/* 归一化：raw -> 1~100，四路各自标定 */

    if (v < 1.0f)   v = 1.0f;
    if (v > 100.0f) v = 100.0f;

    return (uint16)v;
}

/*-------------------------------------------------------------------------------------------------------------------
 * 清状态：上电、重新发车前调用
 *-----------------------------------------------------------------------------------------------------------------*/
void get_data_init(void)
{
    encoder_data_3 = 0;
    encoder_data_4 = 0;
    speed_fb_L = 0.0f;
    speed_fb_R = 0.0f;
    enc_sum_L = 0;
    enc_sum_R = 0;
    total_distance = 0.0f;
    dist_mm = 0.0f;
    slip_flag = 0;
    enc_acc_L = 0;
    enc_acc_R = 0;
    dist_acc = 0;
    adc_error = 0.0f;	/* 上电把误差清零 */
    adc_error_cross = 0.0f;
    straight_stage = 0;	/* 上电从 0 级开始 */
    curve_stage = 0;
    lost_line = 0;
    freeze_cnt = 0;

    encoder_clear_count(ENCODER_3);
    encoder_clear_count(ENCODER_4);
}

/*-------------------------------------------------------------------------------------------------------------------
 * 读编码器：读一次清一次，读到的天然就是本周增量（1ms 只累加不结算，5ms 才结算速度）
 *   模块固定：ENCODER_3 = 左轮，ENCODER_4 = 右轮（安装方向相反，取负号统一）
 *-----------------------------------------------------------------------------------------------------------------*/
static void get_encoder_sample(void)
{
    encoder_data_3 = encoder_get_count(ENCODER_3);
    encoder_data_4 = -encoder_get_count(ENCODER_4);
    encoder_clear_count(ENCODER_3);
    encoder_clear_count(ENCODER_4);

    /* 累计里程（用于定距、终点停车） */
    enc_sum_L += encoder_data_3;
    enc_sum_R += encoder_data_4;
    total_distance = 0.5f * ((float)enc_sum_L + (float)enc_sum_R);

    enc_acc_L += encoder_data_3;                        /* 5ms 结算速度用 */
    enc_acc_R += encoder_data_4;
    dist_acc  += (encoder_data_3 + encoder_data_4) / 2; /* 里程增量（左右平均） */
    dist_tick[adc_hist_w] = (int16)(encoder_data_3 + encoder_data_4);   /* 本拍脉冲（带符号），里程窗回溯用 */
}

/*-------------------------------------------------------------------------------------------------------------------
 * 读四路电感：连采 -> 去极值平均 -> 归一化
 *-----------------------------------------------------------------------------------------------------------------*/
static void get_adc(void)
{
    uint16 sum;
    uint8  i, ch;

    /* 四路依次处理：每路连采 N 次，避免单次 ADC 噪声直接进控制 */
    for (ch = 0; ch < ADC_CHANNEL_NUMBER; ch++)
    {
        for (i = 0; i < TUNE_ADC_FILTER_N; i++)
        {
            switch (ch)
            {
                case 0:  adc_raw[ch][i] = adc_convert(ADC_CHANNEL1); break;
                case 1:  adc_raw[ch][i] = adc_convert(ADC_CHANNEL2); break;
                case 2:  adc_raw[ch][i] = adc_convert(ADC_CHANNEL3); break;
                default: adc_raw[ch][i] = adc_convert(ADC_CHANNEL4); break;
            }
        }

        sort_u16(adc_raw[ch], TUNE_ADC_FILTER_N);

        /* 去掉一个最大、一个最小再平均 */
        sum = 0;
        for (i = 1; i + 1 < TUNE_ADC_FILTER_N; i++)
        {
            sum += adc_raw[ch][i];	/* 连采累加，后面去极值再平均 */
        }
        sum /= (TUNE_ADC_FILTER_N - 2);

        switch (ch)
        {
            /* 四路各自的 MIN/MAX 用运行期参数：标定时可以在线改，不用重烧 */
            case 0:  adc_0 = normalize(sum, (uint16)tune.adc_min[0], (uint16)tune.adc_max[0]); break;
            case 1:  adc_1 = normalize(sum, (uint16)tune.adc_min[1], (uint16)tune.adc_max[1]); break;
            case 2:  adc_2 = normalize(sum, (uint16)tune.adc_min[2], (uint16)tune.adc_max[2]); break;
            default: adc_3 = normalize(sum, (uint16)tune.adc_min[3], (uint16)tune.adc_max[3]); break;
        }
    }
}

/*-------------------------------------------------------------------------------------------------------------------
 * 按 |err| 对一套边界做分级：0~5 六级（各自从 0 级开始）
 *-----------------------------------------------------------------------------------------------------------------*/
static uint8 grade_by_err(float ae, const float *edge)
{
    if (ae < edge[0]) return 0;
    if (ae < edge[1]) return 1;
    if (ae < edge[2]) return 2;
    if (ae < edge[3]) return 3;
    if (ae < edge[4]) return 4;
    return 5;
}

/*-------------------------------------------------------------------------------------------------------------------
 * 差比和：外侧两路 (L1,R2) 权重 k，内侧两路 (L2,R1) 权重 (1-k)
 *   分母是各自的和，所以整体磁场强弱不影响误差（这点比直接做差稳得多）
 *   同一套公式两种权重各算一遍：
 *     adc_error        权重 err_k        —— 正常循迹 + 直/弯道分级
 *     adc_error_cross  权重 cross_err_k  —— 十字循迹专用（十字中心横线干扰大，内层电感更可靠）
 *-----------------------------------------------------------------------------------------------------------------*/
static float calc_err_weight(float l1, float l2, float r1, float r2, float k)
{
    float outer_sum = l1 + r2;
    float inner_sum = l2 + r1;
    float e = 0.0f;

    /* 外侧两路权重 k：k 越大越依赖 L1/R2，前瞻更远、对小偏差更钝 */
    if (outer_sum > 1.0f)
    {
        e += k * (l1 - r2) / outer_sum;
    }
    /* 内侧两路权重 (1-k)：负责近处精度 */
    if (inner_sum > 1.0f)
    {
        e += (1.0f - k) * (l2 - r1) / inner_sum;
    }

    e = e * tune.err_gain - tune.err_offset;

    if (e >  tune.err_limit) e =  tune.err_limit;
    if (e < -tune.err_limit) e = -tune.err_limit;

    return e;
}

/*-------------------------------------------------------------------------------------------------------------------
 * 差比和 + 直道/弯道各自分级 + 丢线标志
 *-----------------------------------------------------------------------------------------------------------------*/
static void calc_error_and_stage(void)
{
    float l1 = (float)adc_0;
    float l2 = (float)adc_1;
    float r1 = (float)adc_2;
    float r2 = (float)adc_3;
    float sum = l1 + l2 + r1 + r2;
    float ae;

    adc_error       = calc_err_weight(l1, l2, r1, r2, tune.err_k);        /* 正常误差：驱动分级与常规循迹 */
    adc_error_cross = calc_err_weight(l1, l2, r1, r2, tune.cross_err_k);  /* 十字误差：仅十字循迹用 */

    ae = fabsf(adc_error);

    /* 直道/弯道各自独立分级（都从 0 级开始，互不共用）：
     *   直道分级供 STRAIGHT/CROSS/ISLAND 循迹与判进弯用；
     *   弯道分级供 CURVE 循迹与判出弯用，边界独立可单独调。 */
    straight_stage = grade_by_err(ae, tune.edge_s);
    curve_stage    = grade_by_err(ae, tune.edge_c);

    /* 四路全丢线单独成标志（不再混进 stage）：舵机据此回正，状态机据此排除误判 */
    lost_line = (sum < tune.sum_min) ? 1 : 0;
}

/*-------------------------------------------------------------------------------------------------------------------
 * 写电感历史：1ms 一格，顺带判本拍是否"不合格"（四路和过低 = 丢线）
 *-----------------------------------------------------------------------------------------------------------------*/
static void push_hist(void)
{
    uint16 s = adc_0 + adc_1 + adc_2 + adc_3;

    adc_hist[0][adc_hist_w] = adc_0;
    adc_hist[1][adc_hist_w] = adc_1;
    adc_hist[2][adc_hist_w] = adc_2;
    adc_hist[3][adc_hist_w] = adc_3;
    bad_hist[adc_hist_w] = (s < (uint16)tune.sum_min) ? 1 : 0;  /* 四路和过低 = 不合格样本 */

    if (++adc_hist_w >= ADC_HIST_LEN) adc_hist_w = 0;           /* 满深度回绕，不取模 */
}

/*-------------------------------------------------------------------------------------------------------------------
 * 打滑钳位：本拍里程增量超阈值 -> 钳位到阈值 + 置 slip_flag，多余里程不计入判据
 *-----------------------------------------------------------------------------------------------------------------*/
static void slip_check(void)
{
    if (slip_enable && ((float)dist_acc > tune.slip_cnt))   /* slip_enable=0 → 未标定，关闭打滑钳位 */
    {
        slip_flag = 1;
        dist_acc = (int32)tune.slip_cnt;                    /* 钳位：打滑段里程丢弃 */
    }
    else
    {
        slip_flag = 0;
    }
}

/*-------------------------------------------------------------------------------------------------------------------
 * 5ms 结算：速度一阶低通（用 5ms 累加的 enc_acc）+ 单向里程，并清零累加器
 *-----------------------------------------------------------------------------------------------------------------*/
static void settle_motion(void)
{
    speed_fb_L = tune.spd_lpf_alpha * speed_fb_L + (1.0f - tune.spd_lpf_alpha) * (float)enc_acc_L;
    speed_fb_R = tune.spd_lpf_alpha * speed_fb_R + (1.0f - tune.spd_lpf_alpha) * (float)enc_acc_R;

    dist_mm += (dist_acc >= 0) ? (float)dist_acc : -(float)dist_acc;   /* 单向累加：反转取绝对值 */

    enc_acc_L = 0;
    enc_acc_R = 0;
    dist_acc = 0;
}

/*-------------------------------------------------------------------------------------------------------------------
 * 低速/高速判断：当前速度 < V_MODE 走时间窗，否则走里程窗
 *-----------------------------------------------------------------------------------------------------------------*/
static uint8 v_below_mode(void)
{
    float v = 0.5f * (fabsf(speed_fb_L) + fabsf(speed_fb_R));
    return (v < (float)v_mode_cnt);     /* v_mode_cnt：脉冲/控制周期；0xFFFF = 永远时间窗 */
}

/*-------------------------------------------------------------------------------------------------------------------
 * 判据门：窗口内不合格样本（丢线 + 本拍打滑）≤ BAD_MAX 才放行，否则冻结最近一次合格值
 *-----------------------------------------------------------------------------------------------------------------*/
static void judge_gate(void)
{
    uint8  i, bad, win;
    uint8  idx;
    uint16 acc;

    if (judge_use_dist && !v_below_mode())
    {
        /* 里程窗：从最新样本往回累加本拍脉冲，累到阈值即停，期间统计不合格样本 */
        acc = 0;
        i = 0;
        bad = slip_flag;
        idx = adc_hist_w;
        while (i < ADC_HIST_LEN && acc < (uint16)tune.judge_win_cnt)
        {
            idx = (idx == 0) ? (ADC_HIST_LEN - 1) : (idx - 1);
            acc += (dist_tick[idx] >= 0) ? (uint16)dist_tick[idx] : (uint16)(-dist_tick[idx]);
            if (bad_hist[idx]) bad++;
            i++;
        }
    }
    else
    {
        /* 时间窗：固定拍数 */
        win = (uint8)tune.judge_win_ms;
        if (win > ADC_HIST_LEN) win = ADC_HIST_LEN;     /* 窗口不能超过环形历史深度 */

        bad = slip_flag;                                /* 本拍打滑先记一个不合格 */
        idx = adc_hist_w;
        for (i = 0; i < win; i++)
        {
            if (idx == 0) idx = ADC_HIST_LEN;           /* 回绕 */
            idx--;                                      /* 指向上一拍 */
            if (bad_hist[idx]) bad++;
        }
    }

    if (bad <= (uint8)tune.judge_bad_max)
    {
        freeze_cnt = 0;                             /* 窗口合格：清零冻结计数 */
        good_adc_error       = adc_error;           /* 更新冻结基准 */
        good_adc_error_cross = adc_error_cross;
        good_straight_stage  = straight_stage;
        good_curve_stage     = curve_stage;
    }
    else
    {
        if (freeze_cnt < JUDGE_FREEZE_MAX_TICKS)
        {
            freeze_cnt++;                           /* 连续冻结计数 */
            adc_error       = good_adc_error;       /* 冻结到最近合格值 */
            adc_error_cross = good_adc_error_cross;
            straight_stage  = good_straight_stage;
            curve_stage     = good_curve_stage;
        }
        else
        {
            freeze_cnt = 0;                         /* 连续冻结超时：强制解除，重新锁定当前值 */
            good_adc_error       = adc_error;
            good_adc_error_cross = adc_error_cross;
            good_straight_stage  = straight_stage;
            good_curve_stage     = curve_stage;
        }
        /* lost_line 不参与冻结：丢线必须实时 */
    }
}

/*-------------------------------------------------------------------------------------------------------------------
 * 1ms 采样：把车看到的原始量采进来（电感连采去极值 + 编码器读清累加 + 写历史）
 *-----------------------------------------------------------------------------------------------------------------*/
void fast_sample(void)
{
    get_adc();
    get_encoder_sample();
    push_hist();
}

/*-------------------------------------------------------------------------------------------------------------------
 * 5ms 判据：打滑钳位 -> 结算速度 -> 差比和/分级 -> 判据门 -> 陀螺
 *-----------------------------------------------------------------------------------------------------------------*/
void judge_data(void)
{
    slip_check();
    settle_motion();
    calc_error_and_stage();
    judge_gate();
}
