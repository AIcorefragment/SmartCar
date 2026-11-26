/*====================================================================================================================
 * 文件名称    tune_param.h
 * 文件作用    整车唯一调参总表：出厂初值（宏） + 运行期参数表（tune）
 * 增益按 CTRL_DIV=5（5ms）整定；改回 10ms 需人工重新整定
 *
 * 分两层，务必理解：
 *   第一层  TUNE_xxx 宏   —— 出厂初值。VOFA 调参调到满意值后，把这里改成对应数值再烧录。
 *   第二层  tune_param_t  —— 运行期参数。所有模块实际读的是它，VOFA 改的也是它，断电即恢复出厂初值。
 *
 * 单位约定（不要混）：
 *   速度    编码器脉冲 / 10ms
 *   占空比  %
 *   里程    编码器脉冲累计（左右轮平均）
 *   电感    归一化 1~100
 *   误差    差比和，约 -100~+100
 *===================================================================================================================*/
/*====================================================================================================================
 * 【快速阅读】tune_param.h —— 全车唯一调参总表
 *
 * 一、两层结构（最关键）
 *     第一层  TUNE_xxx 宏   = 出厂初值，掉电不丢，改完要重新编译烧录
 *     第二层  tune_param_t  = 运行期参数，所有模块实际读它；VOFA 改的就是它，掉电恢复出厂值
 *     上电时 tune_param_init()（在 main.c）把宏拷进结构体，只拷一次。
 *     调参流程：VOFA 调满意 → 把数值抄回对应宏 → Clean/Rebuild → 烧录，才算固化。
 *
 * 二、章节地图（按这个顺序找参数）
 *     0   系统与调试      DEBUG_PRINT / VOFA_ENABLE / VOFA_DIV
 *     1   电感标定        ADC_MIN/MAX_L1~R2、FILTER_N      ← 贴中线第一步
 *     2   差比和          ERR_K / ERR_GAIN / ERR_OFFSET
 *     3   电感分级        直道 EDGE0~4 + KP/KD/KI0~5；弯道 CEDGE0~4 + CKP/CKD/CKI0~5（各自独立，都从 0 级开始）
 *     3.5 发车段          START_IGNORE_HALL、DIST_START、START_TIMEOUT
 *     4   速度档          SPEED_START、直道每级 SS0~SS5、弯道每级 SC0~SC5、ISLAND/CROSS/OMEGA/MAX/RAMP
 *     5   速度环与差速    SPD_KP/KI/KD/I_LIMIT/LPF_ALPHA、DIFF_KP/LIMIT
 *     6   位置环          POS_KP、POS_DONE_TOL
 *     7   环岛            ISL_*（阈值、五段里程、入环速度、出环打死增量、角度积分、循迹 IKP/IKD/IKI）
 *     8   十字            CROSS_*（含判方向死区 CROSS_LOCK_TH）
 *     8.5 元素打死        环岛/十字各自一套：LOCK_ENABLE、LOCK_EXTRA，打死段固定差速（环岛入环/出环单独）与循迹段差速增益
 *     9   Ω 弯            OMEGA_*
 *     11  停车            FINISH_MODE/DIST、HALL/LOST_LINE 开关、STOP_TURN_SPEED/TICKS/DIFF（左打死转向一段再断电）
 *     11.5 堵转           STALL_*
 *     12  去抖拍数        DB_CURVE/CROSS/ISLAND/STRAIGHT
 *     13  运行期结构体    tune_param_t（字段顺序 = vofa.c 里 vofa_items[] 的映射）
 *     14  编译期检查      #if 里能查的写死在这里（浮点比较不能写进 #if）
 *
 * 三、注意
 *     宏与结构体字段要一一对应：新增参数时，宏、结构体字段、main.c 的 tune_param_init()、
 *     vofa.c 的 vofa_items[] 四处都要加，否则 VOFA 调不到或上电没装载。
 *===================================================================================================================*/

#ifndef __TUNE_PARAM_H
#define __TUNE_PARAM_H

#include "zf_common_headfile.h"
#include "my_common.h"

/*===================================================================================================================
 * 0. 系统与调试
 *=================================================================================================================*/
#define TUNE_DEBUG_PRINT            (0)         // 1 = 主循环打印文本；用 VOFA 调参时必须为 0
#define TUNE_VOFA_ENABLE            (0)         // 1 = 开启 VOFA 波形输出
#define TUNE_VOFA_DIV               (4)         // 每 N 个控制周期发一帧（4 = 20ms/50Hz；11 通道 48B≈4.2ms/帧@115200，建议调试≤6 通道、比赛≤4 通道）
/* 无线串口接收方式（指导书要求：用中断 + 逐飞库 fifo）
 *
 *   TUNE_VOFA_USE_IRQ = 1（默认）：走逐飞库自带的 debug 串口中断
 *       zf_common_debug.h 里 DEBUG_UART_USE_INTERRUPT = 1
 *       isr.c 的 LPUART8 中断 -> wireless_module_uart_handler -> debug_interrupr_handler()
 *       -> 数据进 debug_uart_fifo，vofa.c 用 debug_read_ring_buffer() 取
 *   TUNE_VOFA_USE_IRQ = 0：主循环轮询 uart_query_byte()，中断不打开（备用）
 *   注意：这两条路都不再自己调用 uart_init()，串口由 debug_init() 初始化，
 *         重复 init 会把 LPUART8 复位，是之前"开中断就卡死"的可疑原因。
 */
#define TUNE_VOFA_USE_IRQ           (1)         /* 1 = 接收中断；0 = 轮询 */
#define TUNE_VOFA_IRQ_PRIO          (5)         /* LPUART8 中断优先级（PIT 默认 0 = 最高） */

/*===================================================================================================================
 * 1. 电感标定（贴中线的第一步）
 *    归一化公式： n = 99 * (raw - MIN) / (MAX - MIN) + 1   ->  1 ~ 100
 *    标定方法：把车正放在电磁线上，读四路原始 ADC，MAX 取"单路正对线圈时的读数"，
 *              MIN 取"完全没信号时的读数"。四路可以分别标定，不要求相同。
 *    某一路偏弱时，把它的 MAX 改小就是在放大它（例如 L2 弱 30%，就把 L2 的 MAX 改小 30%）。
 *=================================================================================================================*/
#define TUNE_ADC_MIN_L1             (10)
#define TUNE_ADC_MIN_L2             (10)
#define TUNE_ADC_MIN_R1             (10)
#define TUNE_ADC_MIN_R2             (10)

#define TUNE_ADC_MAX_L1             (3800)
#define TUNE_ADC_MAX_L2             (3800)
#define TUNE_ADC_MAX_R1             (3800)
#define TUNE_ADC_MAX_R2             (3800)

#define TUNE_ADC_FILTER_N           (4)         // 每路连采次数（冒泡后去掉最大最小再平均；1ms 采样后改小）

/*===================================================================================================================
 * 2. 差比和（决定"车偏离中线多少"）
 *    err = [ k*(L1-R2)/(L1+R2) + (1-k)*(L2-R1)/(L2+R1) ] * GAIN - OFFSET
 *    符号约定：err > 0 表示线在车的左边（车偏右），此时车应该向左打。
 *    OFFSET 用来修正"车明明摆正、err 却不是 0"的机械/电气偏置。
 *    十字循迹另用 CROSS_ERR_K 作权重单独算一份 adc_error_cross：
 *      十字中心外侧电感受横线干扰大，把 CROSS_ERR_K 调小 = 内层电感比重变大。
 *=================================================================================================================*/
#define TUNE_ERR_K                  (0.90f)     // 外侧两路权重（研学报告取 0.9）
#define TUNE_ERR_GAIN               (150.0f)    // 误差放大系数
#define TUNE_ERR_OFFSET             (0.0f)      // 中线偏置
#define TUNE_ERR_LIMIT              (100.0f)    // 误差限幅
#define TUNE_CROSS_ERR_K            (0.50f)     // 十字循迹差比和外层权重（内层 = 1-k，内层电感比重控制口）

/*===================================================================================================================
 * 3. 电感分级（直道 / 弯道各自独立，都从 0 级开始）
 *    get_data.c 每拍对 |err| 分两次分级：
 *      直道 straight_stage：按 EDGE0~4 判 0~5 级（STRAIGHT/CROSS/ISLAND 循迹、判进弯用）
 *      弯道 curve_stage   ：按 CEDGE0~4 判 0~5 级（CURVE 循迹、判出弯用）
 *    两套增益表各自独立：直道 KP/KD/KI0~5，弯道 CKP/CKD/CKI0~5（默认同值，可分开调）
 *=================================================================================================================*/
#define TUNE_STAGE_EDGE0            (25.0f)      // 直道 S0 上界
#define TUNE_STAGE_EDGE1            (45.0f)     // 直道 S1 上界
#define TUNE_STAGE_EDGE2            (60.0f)     // 直道 S2 上界（>= 此值连续确认 = 进弯道）
#define TUNE_STAGE_EDGE3            (75.0f)     // 直道 S3 上界
#define TUNE_STAGE_EDGE4            (80.0f)     // 直道 S4 上界（超过为 S5）
#define TUNE_STAGE_SUM_MIN          (30.0f)     // 四路和低于此值 -> lost_line（边界保护，单独成标志）

#define TUNE_STAGE_CEDGE0           (25.0f)      // 弯道 C0 上界
#define TUNE_STAGE_CEDGE1           (45.0f)     // 弯道 C1 上界（C0/C1 连续确认 = 出弯）
#define TUNE_STAGE_CEDGE2           (60.0f)     // 弯道 C2 上界
#define TUNE_STAGE_CEDGE3           (75.0f)     // 弯道 C3 上界
#define TUNE_STAGE_CEDGE4           (80.0f)     // 弯道 C4 上界（超过为 C5）

/* 直道每级舵机 PD：偏得越多打得越狠（10ms→5ms 后 Kd 已 ×2、Kp 不变） */
#define TUNE_STAGE_KP0              (0.03f)
#define TUNE_STAGE_KD0              (0.90f)

#define TUNE_STAGE_KP1              (0.07f)
#define TUNE_STAGE_KD1              (1.10f)

#define TUNE_STAGE_KP2              (0.08f)
#define TUNE_STAGE_KD2              (1.30f)

#define TUNE_STAGE_KP3              (0.13f)
#define TUNE_STAGE_KD3              (1.50f)

#define TUNE_STAGE_KP4              (0.18f)
#define TUNE_STAGE_KD4              (1.70f)

#define TUNE_STAGE_KP5              (0.19f)
#define TUNE_STAGE_KD5              (1.70f)
/* 每级积分增益 Ki：电磁车方向环一般不用积分（默认 0），
   只有需要消除稳态偏置时才给一点点。 */
#define TUNE_STAGE_KI0              (0.00f)
#define TUNE_STAGE_KI1              (0.00f)
#define TUNE_STAGE_KI2              (0.00f)
#define TUNE_STAGE_KI3              (0.00f)
#define TUNE_STAGE_KI4              (0.00f)
#define TUNE_STAGE_KI5              (0.00f)

/* 弯道每级舵机 PD（默认与直道同值，入弯/出弯手感可单独调；Kd 已 ×2） */
#define TUNE_STAGE_CKP0             (0.1f)
#define TUNE_STAGE_CKD0             (1.10f)

#define TUNE_STAGE_CKP1             (0.15f)
#define TUNE_STAGE_CKD1             (1.10f)

#define TUNE_STAGE_CKP2             (0.15f)
#define TUNE_STAGE_CKD2             (0.90f)

#define TUNE_STAGE_CKP3             (0.15f)
#define TUNE_STAGE_CKD3             (0.70f)

#define TUNE_STAGE_CKP4             (0.2f)
#define TUNE_STAGE_CKD4             (0.80f)

#define TUNE_STAGE_CKP5             (0.25f)
#define TUNE_STAGE_CKD5             (0.70f)

#define TUNE_STAGE_CKI0             (0.00f)
#define TUNE_STAGE_CKI1             (0.00f)
#define TUNE_STAGE_CKI2             (0.00f)
#define TUNE_STAGE_CKI3             (0.00f)
#define TUNE_STAGE_CKI4             (0.00f)
#define TUNE_STAGE_CKI5             (0.00f)

#define TUNE_SERVO_I_LIMIT          (30.0f)     /* 方向环积分限幅（给 Ki 才有意义） */

/*===================================================================================================================
 * 3.5 发车段
 *=================================================================================================================*/
#define TUNE_START_IGNORE_HALL      (1)         /* 1 = 无视霍尔，上电即发车（调试/比赛常用） */
#define TUNE_DIST_START             (8000)      /* 发车要冲的里程（脉冲），走够交给直道 */
#define TUNE_START_TIMEOUT          (300)       /* 发车超时：300 拍 = 3s，走不动就停车 */

/*===================================================================================================================
 * 4. 速度档（编码器脉冲 / 10ms）
 *    直道/弯道按电感分级（|err| 越大级越高）各配一张速度表：偏差越大速度越小
 *=================================================================================================================*/
#define TUNE_SPEED_START            (340)
/* 直道每级速度 S0~S5（S0 偏差最小 -> 最快，S5 偏差最大 -> 最慢） */
#define TUNE_SPD_S0                 (290)
#define TUNE_SPD_S1                 (280)
#define TUNE_SPD_S2                 (240)
#define TUNE_SPD_S3                 (210)
#define TUNE_SPD_S4                 (180)
#define TUNE_SPD_S5                 (160)
/* 弯道每级速度 C0~C5（同上，偏差越大越慢） */
#define TUNE_SPD_C0                 (250)
#define TUNE_SPD_C1                 (220)
#define TUNE_SPD_C2                 (200)
#define TUNE_SPD_C3                 (190)
#define TUNE_SPD_C4                 (180)
#define TUNE_SPD_C5                 (150)
/* 其余路段速度 */
#define TUNE_SPEED_ISLAND           (260)
#define TUNE_SPEED_CROSS            (260)
#define TUNE_SPEED_OMEGA            (200)        // Ω 弯降速档
#define TUNE_SPEED_MAX              (500)       // 硬上限
#define TUNE_SPEED_RAMP             (20)         // 每周期允许的目标变化量（防突变）

/*===================================================================================================================
 * 5. 速度环（增量式 PID）与差速
 *=================================================================================================================*/
#define TUNE_SPD_KP                 (0.40f)     // Kp 不随 dt 变
#define TUNE_SPD_KI                 (0.03f)     // 10ms→5ms：Ki ×0.5
#define TUNE_SPD_KD                 (0.00f)     // Kd ×2（原 0 仍 0）
#define TUNE_SPD_I_LIMIT            (300.0f)
#define TUNE_SPD_LPF_ALPHA          (0.632f)    // 10ms→5ms：0.40 -> 0.632（保持同一时间常数）
#define TUNE_SPD_LOOP_MIN           (0.5f)      // 速度环使能门槛（原始速度，TODO 换算 m/s）

#define TUNE_DIFF_KP                (0.2f)     // 差速辅助：err -> 左右轮速度差
#define TUNE_DIFF_LIMIT             (70.0f)     // 差速幅值上限（脉冲/10ms）

/*===================================================================================================================
 * 6. 位置环（定距）
 *    只用于"发车走够多少脉冲""环岛入环/出环按里程判断"，不做末端减速。
 *=================================================================================================================*/
#define TUNE_POS_KP                 (1.00f)     // 剩余脉冲 -> 目标速度（1.0 表示 1:1）
#define TUNE_POS_DONE_TOL           (20)        // 剩余脉冲小于它算到位

/*===================================================================================================================
 * 7. 环岛
 *    入口判据（两个条件同时成立）：
 *       ① 四路和 > ISUM          接近环岛时整体强度上升，排除普通弯道（需场地标定）
 *       ② 一侧两路和 > ISIDE_STRONG 且另一侧 < ISIDE_WEAK：
 *          岛只在一侧 -> 该侧内外电感同时变强、另一侧都比较弱，左右互换都算；
 *          十字四路全强不满足②，且十字优先级更高（straight_detect_element() 先判）
 *    判左右：|L2 - R1| > IREV 持续 DBI 拍 -> island_state 切到 LEFT_FWD / RIGHT_FWD
 *=================================================================================================================*/
#define TUNE_ISL_SUM_ENTER          (250.0f)    // 四路和门槛：接近环岛时整体强度上升（需场地标定）
#define TUNE_ISL_SIDE_STRONG        (230.0f)    // 一侧两路和（L1+L2 或 R1+R2）超过它算"强侧"（需场地标定）
#define TUNE_ISL_SIDE_WEAK          (40.0f)     // 另一侧两路和低于它算"弱侧"（需场地标定）
#define TUNE_ISL_REV_TH             (20.0f)     // 判左右：L2 与 R1 差大于它定方向

#define TUNE_ISL_DIST_FWD           (0)       // 判完方向后先直行多少再入环（脉冲）
#define TUNE_ISL_DIST_ENTER         (7500)       // 入环打死要走的里程
#define TUNE_ISL_DIST_IN            (700000)      // 环内正常循迹的里程
#define TUNE_ISL_DIST_EXIT          (4500)       // 出环打死要走的里程
#define TUNE_ISL_DIST_PROTECT       (4000)       // 出环打死后的直道保护里程（脉冲），走够才回直道，防再次判环

#define TUNE_ISL_SPD_ENTER          (240)       // 入环速度（FWD 判向后直行 + ENTER 入环两段），脉冲/10ms

#define TUNE_ISL_ANGLE_ENABLE       (1)         // 1 = 附加陀螺仪角度积分出环条件
#define TUNE_ISL_ANGLE_TH           (330000.0f) // 角度积分阈值（原始读数累加，须实测）

/* 环岛循迹专用方向增益（FWD 判向后直行 + IN 环中循迹两段用）
 *   ENTER/EXIT 是打死段，直接给机械极限，不走 PID，所以不在这里调。
 *   默认值参照弯道 2 级（CKP2/CKD2），调环时不牵动直道/弯道整表。 */
#define TUNE_ISL_KP                 (2.0f)
#define TUNE_ISL_KD                 (1.30f)     // 10ms→5ms：Kd ×2
#define TUNE_ISL_KI                 (0.00f)

#define TUNE_ISL_EXIT_EXTRA         (0.0f)      // 出环打死增量（度）：在 isl_lock_extra 基础上，只作用出环 EXIT 段

/*===================================================================================================================
 * 8. 十字（三段流程：入十字直行 -> 十字循迹 -> 出十字直行）
 *    入口判据（与环岛同优先级前置，四路全强）：
 *       ① 四路和 > CTH  ② 四路各自 > CCH  ③ 持续 DBX 拍
 *    出十字判据（循迹段内）：
 *       四路和先回落到 CEX 以下并持续 DBXL 拍（武装）-> 再次超过 CEXR 持续 DBX 拍 -> 即将出十字；
 *       若和值波形没有"落-升"，用 CDT 定距兜底。
 *=================================================================================================================*/
#define TUNE_CROSS_TH               (320.0f)    // 判十字：四路和大于它
#define TUNE_CROSS_CH_MIN           (70.0f)     // 且四路各自都大于它（防止单边强误判）
#define TUNE_CROSS_EXIT_TH          (0.0f)    // 和值回落到它以下 -> 武装"即将出十字"判据
#define TUNE_CROSS_EXIT_RISE        (240.0f)    // 武装后和值再次超过它 -> 即将出十字

#define TUNE_CROSS_ENTER_DIST       (4000)       // 入十字：舵机回正直行的里程（脉冲）
#define TUNE_CROSS_TRACK_DIST       (23000)      // 十字循迹最长里程（距离兜底，脉冲）
#define TUNE_CROSS_EXIT_DIST        (3000)       // 出十字：舵机回正直行的里程（脉冲）

#define TUNE_CROSS_KP               (1.0f)     // 十字循迹专用方向增益
#define TUNE_CROSS_KD               (0.90f)     // 10ms→5ms：Kd ×2
#define TUNE_CROSS_KI               (0.00f)
#define TUNE_CROSS_LOCK_TH          (10.0f)     // 十字入段结束后判方向的死区（|err| 小于它 -> 方向不明，回正）

/*===================================================================================================================
 * 8.5 元素直接打死（环岛 / 十字各自独立一套开关与增益）
 *     *_LOCK_ENABLE = 0：保留旧功能
 *         十字：入段回正 -> 循迹段 XKP/XKD -> 出段回正
 *         环岛：ENTER/EXIT 打死，IN 段循迹
 *     *_LOCK_ENABLE = 1：新策略
 *         十字：入段照旧回正直行，入段走完瞬间判一次方向（adc_error_cross 符号，
] *               两套误差都不过 CROSS_LOCK_TH 就认为方向不明、保持回正），
 *               之后循迹段和出段都固定打到该方向极限，直到离开十字。
 *         环岛：判完方向后 FWD/ENTER/IN/EXIT 全程按岛的方向打死。
 *     注意：打死方向一旦判定就固定，不再看误差。
 *     打死角度 = 对应极限 + 各自 *_LOCK_EXTRA（度），默认 0 即正好打到极限。
 *
 *     差速：
 *       普通循迹段    DIFF_KP * adc_error（限幅 DIFF_LIMIT）
 *       环岛循迹段    ISL_DIFF_KP * adc_error（限幅 ISL_DIFF_LIMIT，不打死时的 FWD/ENTER/IN）
 *       十字循迹段    CROSS_DIFF_KP * adc_error（限幅 CROSS_DIFF_LIMIT，不打死时的循迹段）
 *       环岛打死段    固定差速，方向 = 舵机打死方向（与停车差速同性质）：
 *                     FWD/IN 用 ISL_LOCK_DIFF，入环 ENTER 用 ISL_ENTER_DIFF，出环 EXIT 用 ISL_EXIT_DIFF
 *       十字打死段    固定 CROSS_LOCK_DIFF（同上）
 *     注意：打死段差速不看误差、不用陀螺仪，左右轮直接按固定值差开；
 *           方向直接取状态机已有的打死方向（环岛左右位 / 十字 cross_lock_dir）。
 *=================================================================================================================*/
#define TUNE_ISL_LOCK_ENABLE        (0)         // 环岛打死开关：1 = 判向后 FWD/ENTER/IN/EXIT 全程按岛方向打死
#define TUNE_CROSS_LOCK_ENABLE      (1)         // 十字打死开关：1 = 入段判向后循迹段/出段固定打死
#define TUNE_ISL_LOCK_EXTRA         (0.0f)      // 环岛打死角度增幅（度），极限基础上再加
#define TUNE_CROSS_LOCK_EXTRA       (0.0f)      // 十字打死角度增幅（度）

/* 打死段固定差速：左右轮直接差开，方向由舵机打死方向决定（与 TUNE_STOP_DIFF 同性质）
 * 符号：正 = 右轮快 = 左转 */
#define TUNE_ISL_LOCK_DIFF          (40.0f)     // 环岛打死段固定差速（FWD/IN，脉冲/10ms）
#define TUNE_ISL_ENTER_DIFF         (30.0f)     // 环岛入环 ENTER 固定差速（脉冲/10ms）
#define TUNE_ISL_EXIT_DIFF          (30.0f)     // 环岛出环 EXIT 固定差速（脉冲/10ms）
#define TUNE_CROSS_LOCK_DIFF        (50.0f)     // 十字打死段固定差速（脉冲/10ms）

/* 循迹段差速增益（不打死、正常循迹时用，diff = Kp * adc_error） */
#define TUNE_ISL_DIFF_KP            (0.50f)     // 环岛循迹段差速 Kp（FWD/ENTER/IN）
#define TUNE_ISL_DIFF_LIMIT         (70.0f)     // 环岛循迹段差速限幅（脉冲/10ms）
#define TUNE_CROSS_DIFF_KP          (0.20f)     // 十字循迹段差速 Kp（CROSS_TRACK）
#define TUNE_CROSS_DIFF_LIMIT       (70.0f)     // 十字循迹段差速限幅（脉冲/10ms）

/*===================================================================================================================
 * 9. Ω 弯检测（连续小弯）
 *    原理：一段短里程内 err 从大正变到大负（或相反），说明车在来回摆 -> 降速
 *=================================================================================================================*/
#define TUNE_OMEGA_ERR_TH           (55.0f)     // 触发翻转的误差幅度
#define TUNE_OMEGA_WIN_DIST         (5000)       // 两次大误差之间的最大里程窗口
#define TUNE_OMEGA_HOLD_DIST        (8000)       // 检测到之后再保持降速的里程

/*===================================================================================================================
 * 10. 直道判定加速
 *=================================================================================================================*/

/*===================================================================================================================
 * 11. 停车（霍尔 / 无霍尔终点 / 电机反转制动）
 *     TUNE_FINISH_MODE：
 *       0 = 只靠霍尔 + 丢线（原版行为）
 *       1 = 霍尔 + 总里程到点（无霍尔也能停）
 *       2 = 只用总里程（完全不依赖霍尔，比赛最保险）
 *=================================================================================================================*/
#define TUNE_FINISH_MODE            (2)
#define TUNE_FINISH_DIST            (345000.0f)  // 跑完一圈的总里程（脉冲），必须实测标定322000
#define TUNE_MAX_RUN_TICKS          (6000)      // 最长运行时间兜底：6000 拍 = 60s

#define TUNE_HALL_ENABLE            (1)         // 霍尔停车开关
#define TUNE_LOST_LINE_STOP         (1)         // 四路全丢线是否停车
#define TUNE_LOST_LINE_SUM          (25.0f)     // 四路和低于它算丢线

#define TUNE_STOP_TURN_SPEED        (200)       // 停车转向段速度（脉冲/10ms），舵机此时左打死
#define TUNE_STOP_TURN_TICKS        (60)       // 停车转向持续拍数（100 拍 = 1s）
#define TUNE_STOP_DIFF              (100.0f)     // 停车转向段差速（脉冲/10ms，正 = 右轮快、向左转）
#define TUNE_STOP_BRAKE_DUTY        (30.0f)     // 转向结束后反转制动占空比（%，反向施加）
#define TUNE_STOP_BRAKE_TICKS       (20)        // 反转制动持续拍数（20 拍 = 200ms），走完电机断电

/*====================================================================================================================
 * 11.5 堵转保护（电机卡住时防止烧驱动）
 *    判据：占空比给得不小，但两轮速度都接近 0，持续 N 拍 -> 判定堵转
 *==================================================================================================================*/
#define TUNE_STALL_ENABLE           (0)         /* 堵转保护总开关 */
#define TUNE_STALL_DUTY_TH          (25.0f)     /* 占空比高于它才怀疑堵转（%） */
#define TUNE_STALL_SPEED_TH         (5.0f)      /* 速度低于它才怀疑堵转 */
#define TUNE_STALL_TICKS            (50)        /* 连续 N 拍（50 拍 = 0.5s） */
#define TUNE_STALL_CUT_DUTY         (0.0f)      /* 判定后输出占空比（0 = 断电） */

/* CS 常低：有些模块要求 CS 一直拉低才认命令；正常模块用 0 */
/*===================================================================================================================
 * 12. 去抖拍数（条件连续满足 N 拍才认）
 *=================================================================================================================*/
#define TUNE_DB_CURVE               (12)
#define TUNE_DB_CROSS               (6)
#define TUNE_DB_CROSS_LOW           (10)        // 十字：和值低于 CEX 连续 N 拍才武装出十字判据
#define TUNE_DB_ISLAND              (2)
#define TUNE_DB_STRAIGHT            (15)

/*===================================================================================================================
 * 12.5 判据数据质量门 / 打滑钳位 / 状态最小保持
 *   判据门：在 1ms 采样环形历史里统计"不合格样本"（丢线/打滑），窗口内超过 BAD_MAX 就冻结最近合格值。
 *   低速（v < V_MODE_CNT）用时间窗 WIN_MS，高速用里程窗 WIN_CNT（按编码器脉冲回溯）。
 *   三个 CNT 宏为 0 = 未标定：由 tune_param_init 降级为"永远时间窗 / 关闭打滑钳位"。
 *=================================================================================================================*/
#define TUNE_JUDGE_WIN_MS           (20)        // 低速判据时间窗（ms）
#define TUNE_JUDGE_WIN_CNT          (0)         // 高速判据里程窗阈值（脉冲）；0=未标定→固定时间窗，TODO 作者填
#define TUNE_JUDGE_BAD_MAX          (1)         // 窗口内允许的不合格样本数
#define TUNE_V_MODE_CNT             (0)         // 里程/时间判据切换速度（脉冲/控制周期）；0=未标定→永远时间窗，TODO 作者填
#define TUNE_SLIP_CNT               (0)         // 打滑钳位阈值（每 5ms 允许的最大脉冲增量）；0=未标定→关闭打滑钳位，TODO 作者填
#define TUNE_STATE_HOLD_MS          (10)        // 状态最小保持（ms）：切状态后至少保持这么久

/*===================================================================================================================
 * 13. 运行期参数表
 *=================================================================================================================*/
typedef struct
{
    /* 差比和 */
    float err_k;
    float err_gain;
    float err_offset;
    float err_limit;
    float cross_err_k;              /* 十字循迹差比和外层权重（内层 = 1 - cross_err_k） */

    /* 电感分级：直道/弯道各自 5 个边界（0~5 六级）+ 各自 6 级增益 */
    float edge_s[5];                /* 直道分级边界 S0~S4 */
    float edge_c[5];                /* 弯道分级边界 C0~C4 */
    float sum_min;
    float stage_kp_s[6];            /* 直道每级 Kp */
    float stage_kd_s[6];            /* 直道每级 Kd */
    float stage_ki_s[6];            /* 直道每级 Ki */
    float stage_kp_c[6];            /* 弯道每级 Kp */
    float stage_kd_c[6];            /* 弯道每级 Kd */
    float stage_ki_c[6];            /* 弯道每级 Ki */

    /* 速度档 */
    float spd_start;
    float spd_stage_s[6];           /* 直道每级速度 S0~S5（偏差越大越慢） */
    float spd_stage_c[6];           /* 弯道每级速度 C0~C5 */
    float spd_island;
    float spd_cross;
    float spd_omega;
    float spd_max;
    float spd_ramp;
    /* 发车段（在线可调） */
    float start_ignore_hall;        /* 1 = 无视霍尔，上电即发车 */
    float dist_start;               /* 发车段里程（脉冲） */
    float start_timeout;            /* 发车段超时（拍） */

    /* 电感标定（四路各自的原始 ADC 上下限） */
    float adc_min[4];               /* L1 / L2 / R1 / R2 的 MIN */
    float adc_max[4];               /* L1 / L2 / R1 / R2 的 MAX */

    /* 停车开关（1 开 0 关） */
    float hall_en;
    float lost_line_stop;
    float finish_mode;              /* 0 只霍尔 / 1 霍尔或里程 / 2 只看里程 */

    /* 舵机方向环积分限幅 */
    float servo_i_limit;

    /* 速度环与差速 */
    float spd_kp;
    float spd_ki;
    float spd_kd;
    float spd_i_limit;
    float spd_lpf_alpha;
    float spd_loop_min;             /* 速度环使能门槛（原始速度） */
    float diff_kp;
    float diff_limit;

    /* 位置环 */
    float pos_kp;
    float pos_done_tol;

    /* 环岛 */
    float isl_sum_enter;
    float isl_side_strong;
    float isl_side_weak;
    float isl_rev_th;
    float isl_dist_fwd;
    float isl_dist_enter;
    float isl_dist_in;
    float isl_dist_exit;
    float isl_dist_protect;
    float isl_angle_th;
    float isl_angle_en;
    float isl_kp;                   /* 环岛循迹专用 Kp（FWD/IN 段） */
    float isl_kd;
    float isl_ki;
    float isl_spd_enter;            /* 入环速度（FWD + ENTER 两段） */
    float isl_exit_extra;           /* 出环打死增量（度） */

    /* 十字 */
    float cross_th;
    float cross_ch_min;
    float cross_exit_th;
    float cross_exit_rise;
    float cross_enter_dist;
    float cross_track_dist;
    float cross_exit_dist;
    float cross_kp;
    float cross_kd;
    float cross_ki;
    float cross_lock_th;            /* 十字入段结束判方向死区 */

    /* 元素直接打死（环岛 / 十字各自独立） */
    float isl_lock_en;
    float cross_lock_en;
    float isl_lock_extra;           /* 环岛打死角度增幅（度） */
    float cross_lock_extra;         /* 十字打死角度增幅（度） */

    /* 差速（打死段固定值；循迹段 Kp * adc_error） */
    float isl_lock_diff;            /* 环岛打死段固定差速（FWD/IN） */
    float isl_enter_diff;           /* 环岛入环 ENTER 固定差速 */
    float isl_exit_diff;            /* 环岛出环 EXIT 固定差速 */
    float cross_lock_diff;          /* 十字打死段固定差速 */
    float isl_diff_kp;              /* 环岛循迹段（不打死） */
    float isl_diff_limit;
    float cross_diff_kp;            /* 十字循迹段（不打死） */
    float cross_diff_limit;

    /* Ω 弯 */
    float omega_err_th;
    float omega_win_dist;
    float omega_hold_dist;

    /* 直道加速 */

    /* 停车 */
    float lost_line_sum;
    float finish_dist;
    float max_run_ticks;
    float stop_turn_speed;
    float stop_turn_ticks;
    float stop_diff;
    float stop_brake_duty;          /* 转向结束后反转制动占空比（%） */
    float stop_brake_ticks;         /* 反转制动拍数 */

    /* 堵转 */
    float stall_en;
    float stall_duty_th;
    float stall_speed_th;
    float stall_ticks;
    float stall_cut_duty;

    /* 去抖 */
    float db_curve;
    float db_cross;
    float db_cross_low;
    float db_island;
    float db_straight;

    /* 判据门 / 打滑 / 状态保持 */
    float judge_win_ms;             /* 低速判据时间窗（ms） */
    float judge_win_cnt;            /* 高速判据里程窗阈值（脉冲） */
    float judge_bad_max;            /* 窗口内允许的不合格样本数 */
    float v_mode_cnt;               /* 里程/时间判据切换速度（脉冲/控制周期） */
    float slip_cnt;                 /* 打滑钳位阈值（脉冲/5ms） */
    float state_hold_ms;            /* 状态最小保持（ms） */
} tune_param_t;

extern tune_param_t tune;               /* ISR 读的生效副本，定义在 main.c */
extern tune_param_t tune_shadow;        /* 主循环写的影子副本，定义在 main.c */
extern volatile uint8 tune_ready;       /* 1 = 影子已改，待 tick 边界切换 */

void tune_param_init(void);             /* 宏初值 -> 运行期参数表，上电调一次 */
void tune_commit(void);                 /* tick 边界把影子整体切到生效副本 */

/*===================================================================================================================
 * 14. 编译期保护
 *=================================================================================================================*/
#if (MAX_PWM_DUTY <= 0 || MAX_PWM_DUTY > 100)
#error "MAX_PWM_DUTY 必须在 1~100"
#endif

/* 注意：预处理器不支持浮点比较，S_stage 阈值是否递增只能靠人工检查（要求 E0<E1<E2<E3<E4）。 */

#if (TUNE_FINISH_MODE < 0) || (TUNE_FINISH_MODE > 2)
#error "TUNE_FINISH_MODE 取值应为 0/1/2"
#endif

#endif