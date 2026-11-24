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
 * 一、一次调用（10ms）做四件事，顺序不能乱
 *     ① get_encoder()           读一次清一次 → 本周脉冲 → 低通成速度 → 累加成里程
 *     ② get_adc()               每路连采 N 次 → 冒泡排序 → 去掉最大最小 → 平均 → 按标定归一化到 1~100
 *     ③ calc_error_and_stage()  差比和算 err → 直道/弯道各自分级 → 丢线标志
 *     ④ get_gyro()              读 IMU660RB 的 Z 轴角速度（环岛积分可选使用）
 *
 * 二、本文件对外产出的变量（其它文件全部读这些）
 *     adc_0~adc_3     四路电感（1~100）
 *     adc_error       差比和误差（>0 表示线在车左侧）
 *     adc_error_cross 十字权重差比和误差（十字循迹专用，权重 tune.cross_err_k）
 *     straight_stage  直道分级 0~5：STRAIGHT/CROSS/ISLAND 循迹、判进弯用
 *     curve_stage     弯道分级 0~5：CURVE 循迹、判出弯用（边界独立，可单独调）
 *     lost_line       1 = 四路全丢线（四路和 < SUMMIN），舵机回正、状态机排除误判用
 *     speed_fb_L/R    滤波后速度（脉冲/10ms）
 *     total_distance  左右平均累计里程（定距与终点停车用）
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

/*------------------------------ 内部数据 ------------------------------*/
static uint16 adc_raw[ADC_CHANNEL_NUMBER][TUNE_ADC_FILTER_N];   /* 连采缓存 */
static int32  enc_sum_L = 0;                                    /* 左轮累计 */
static int32  enc_sum_R = 0;                                    /* 右轮累计 */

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
    adc_error = 0.0f;	/* 上电把误差清零 */
    adc_error_cross = 0.0f;
    straight_stage = 0;	/* 上电从 0 级开始 */
    curve_stage = 0;
    lost_line = 0;

    encoder_clear_count(ENCODER_3);
    encoder_clear_count(ENCODER_4);
}

/*-------------------------------------------------------------------------------------------------------------------
 * 读编码器：读一次清一次，读到的天然就是本周增量
 *   模块固定：ENCODER_3 = 左轮，ENCODER_4 = 右轮（安装方向相反，取负号统一）
 *-----------------------------------------------------------------------------------------------------------------*/
static void get_encoder(void)
{
    encoder_data_3 = encoder_get_count(ENCODER_3);
    encoder_data_4 = -encoder_get_count(ENCODER_4);
    encoder_clear_count(ENCODER_3);
    encoder_clear_count(ENCODER_4);


    /* 累计里程（用于定距、终点停车） */
    enc_sum_L += encoder_data_3;
    enc_sum_R += encoder_data_4;
    total_distance = 0.5f * ((float)enc_sum_L + (float)enc_sum_R);

    /* 速度一阶低通：alpha 越大越平滑、越迟钝 */
    speed_fb_L = tune.spd_lpf_alpha * speed_fb_L + (1.0f - tune.spd_lpf_alpha) * (float)encoder_data_3;
    speed_fb_R = tune.spd_lpf_alpha * speed_fb_R + (1.0f - tune.spd_lpf_alpha) * (float)encoder_data_4;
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
 * 陀螺仪：只在需要角度积分的场合用到（环岛可选）
 *-----------------------------------------------------------------------------------------------------------------*/
static void get_gyro(void)
{
    imu660rb_get_gyro();
}

/*-------------------------------------------------------------------------------------------------------------------
 * 对外唯一入口：10ms 固定顺序采一遍，后面的状态机/控制都读这里产出的全局量
 *-----------------------------------------------------------------------------------------------------------------*/
void get_data(void)
{
    get_encoder();
    get_adc();
    calc_error_and_stage();
    get_gyro();
}
