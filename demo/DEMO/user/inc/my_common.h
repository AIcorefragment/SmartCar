/*====================================================================================================================
 * 文件名称    my_common.h
 * 文件作用    硬件配置：只描述"硬件接在哪"，不描述"参数调多少"（调参统一放 tune_param.h）
 *
 * 说明
 *   1. 换主板/换引脚只改本文件；
 *   2. 带 ISLAND_* 的枚举是环岛子状态，属于状态机的词汇表，所以留在这里；
 *   3. 调参参数（速度、PID、阈值、里程、权重）一律不要写在这里，去 tune_param.h。
 *===================================================================================================================*/

#ifndef _mycommon_h
#define _mycommon_h

#include "zf_common_headfile.h"

/*-------------------------------------------------------------------------------------------------------------------
 * 一、控制节拍
 *   采样节拍 1ms（PIT_CH0 每 1ms 进一次中断）；控制链每 CTRL_DIV 个采样节拍执行一次（1ms*5=5ms）。
 *   isr.c 里按 PIT_CH0 + tick_cnt 做相位分派；改节拍只改下面两个宏，main.c 与 isr.c 同步生效。
 *-----------------------------------------------------------------------------------------------------------------*/
#define PIT_CH                      (PIT_CH0)
#define PIT_PERIOD_MS               (1)                 // 采样周期 ms（1ms），main.c 用它设置 PIT
#define CTRL_DIV                    (5)                 // 控制分频：每 CTRL_DIV 拍执行一次控制（1ms*5=5ms）
#define CTRL_MS                     (PIT_PERIOD_MS * CTRL_DIV)   // 控制周期 ms（=5），这是定义不是换算

#define LED1                        (B9)

/*-------------------------------------------------------------------------------------------------------------------
 * 二、电机（每个电机一个 DIR 方向脚 + 一个 PWM 调速脚）
 *   通道L（MOTOR1）= 主板 M3 = 物理左轮  DIR = D2   PWM = D3  (PWM2_MODULE3_CHB)
 *   通道R（MOTOR2）= 主板 M4 = 物理右轮  DIR = C10  PWM = C11 (PWM2_MODULE2_CHB)
 *-----------------------------------------------------------------------------------------------------------------*/
#define MOTOR1_DIR                  (C7)
#define MOTOR1_PWM                  (PWM2_MODULE0_CHA_C6)        // 通道L 调速：主板 M3 = 左轮，配 ENCODER_3

#define MOTOR2_DIR                  (C9)
#define MOTOR2_PWM                  (PWM2_MODULE1_CHA_C8)       // 通道R 调速：主板 M4 = 右轮，配 ENCODER_4

// #define MOTOR1_DIR                  (D2)
// #define MOTOR1_PWM                  (PWM2_MODULE3_CHB_D3)        // 通道L 调速：主板 M3 = 左轮，配 ENCODER_3

// #define MOTOR2_DIR                  (C10)
// #define MOTOR2_PWM                  (PWM2_MODULE2_CHB_C11)       // 通道R 调速：主板 M4 = 右轮，配 ENCODER_4

#define MOTOR_PWM_FREQ              (17000)                     // 电机 PWM 频率 17kHz（高过人耳，避免啸叫）

// DIR 电平极性：前进电平。实测"给正速度反而倒退"时，只把下面两个宏改成 GPIO_HIGH，不要改接线
#define MOTOR1_FORWARD_LEVEL        (GPIO_LOW)
#define MOTOR1_REVERSE_LEVEL        (GPIO_HIGH)
#define MOTOR2_FORWARD_LEVEL        (GPIO_LOW)
#define MOTOR2_REVERSE_LEVEL        (GPIO_HIGH)

// 电机占空比硬限幅（百分比）。3S 电池建议不超过 60，防止驱动板过热或掉压复位
#define MAX_PWM_DUTY                (50)

/*-------------------------------------------------------------------------------------------------------------------
 * 三、编码器（正交解码，硬件 4 倍频，读一次清一次得到"本周期增量"）
 *   ENCODER_3：左编码器  A=C3  B=C4
 *   ENCODER_4：右编码器  A=C5  B=C25（安装方向与左轮相反，get_data.c 里取负号统一方向）
 *-----------------------------------------------------------------------------------------------------------------*/
#define ENCODER_1                   (QTIMER1_ENCODER1)
#define ENCODER_1_A                 (QTIMER1_ENCODER1_CH1_C0)
#define ENCODER_1_B                 (QTIMER1_ENCODER1_CH2_C1)

#define ENCODER_2                   (QTIMER1_ENCODER2)
#define ENCODER_2_A                 (QTIMER1_ENCODER2_CH1_C2)
#define ENCODER_2_B                 (QTIMER1_ENCODER2_CH2_C24)

#define ENCODER_3                   (QTIMER2_ENCODER1)          // 左轮
#define ENCODER_3_A                 (QTIMER2_ENCODER1_CH1_C3)
#define ENCODER_3_B                 (QTIMER2_ENCODER1_CH2_C4)

#define ENCODER_4                   (QTIMER2_ENCODER2)          // 右轮（读数取负）
#define ENCODER_4_A                 (QTIMER2_ENCODER2_CH1_C5)
#define ENCODER_4_B                 (QTIMER2_ENCODER2_CH2_C25)

/*-------------------------------------------------------------------------------------------------------------------
 * 四、电感（电磁信号）ADC 通道
 *   车头朝前看，从左到右：adc_0 = 最左 L1、adc_1 = 左二 L2、adc_2 = 右一 R1、adc_3 = 最右 R2
 *   接线顺序若不同，误差符号会整体反过来，先改这里或改接线，不要靠调 Kp 硬掰。
 *-----------------------------------------------------------------------------------------------------------------*/
#define ADC_CHANNEL_NUMBER          (4)                         // 使用电感个数（改它会改数组长度）

#define ADC_CHANNEL1                (ADC1_CH3_B14)              // L1 最左
#define ADC_CHANNEL2                (ADC1_CH4_B15)              // L2 左二
#define ADC_CHANNEL3                (ADC1_CH10_B21)             // R1 右一
#define ADC_CHANNEL4                (ADC1_CH12_B23)             // R2 最右

#define ADC_RESOLUTION              (ADC_12BIT)                 // 12bit 精度 0~4095

/*-------------------------------------------------------------------------------------------------------------------
 * 五、舵机
 *   主舵机只用 SERVO1(C30)；SERVO2/SERVO3 是主板上的并列备用口，默认不输出（见 servo_control.c）
 *-----------------------------------------------------------------------------------------------------------------*/
#define SERVO_MOTOR1_PWM            (PWM4_MODULE2_CHA_C30)      // 主舵机
#define SERVO_MOTOR2_PWM            (PWM1_MODULE3_CHA_D0)       // 备用
#define SERVO_MOTOR3_PWM            (PWM1_MODULE3_CHB_D1)       // 备用

#define SERVO_MOTOR_FREQ            (50)                        // 舵机频率，必须 50~300Hz

// 机械行程标定值：装好舵盘后分别测"打到最左""打到最右""对正前方"三个角度
#define SERVO_MOTOR_L_MAX           (98)                        // 左极限角度
#define SERVO_MOTOR_R_MAX           (72)                        // 右极限角度
#define SERVO_MOTOR_M               (85)                        // 机械中值角度（车直行）

// 角度 -> PWM 占空比：50Hz 时 PWM_DUTY_MAX/(1000/50)=500，再乘 (0.5 + 角度/90)
#define SERVO_MOTOR_DUTY(x)         ((float)PWM_DUTY_MAX/(1000.0/(float)SERVO_MOTOR_FREQ)*(0.5+(float)(x)/90.0))

/*-------------------------------------------------------------------------------------------------------------------
 * 六、霍尔开关（赛道上放磁铁触发）：下拉输入，低电平 = 检测到磁铁
 *-----------------------------------------------------------------------------------------------------------------*/
#define HALL_PIN                    (B9 )

/*-------------------------------------------------------------------------------------------------------------------
 * 七、环岛状态（state_machine.c 的岛内状态机使用）：
 *   island_state 一个变量同时承载「入环方向 + 内部阶段」，不设第二个方向/阶段变量：
 *     0            = ISLAND_APPROACH   判向中
 *     1~4          = 岛在左：FWD(判向后直行) -> ENTER(打死入环) -> IN(环中循迹) -> EXIT(打死出环)
 *     5~8          = 岛在右：同样的 4 个阶段
 *   布局保证：阶段号 = (state - ISLAND_LEFT_FWD) & 0x03，左右两侧共用同一套推进逻辑。
 *-----------------------------------------------------------------------------------------------------------------*/
typedef enum
{
    ISLAND_APPROACH    = 0,        /* 判向中 */
    ISLAND_LEFT_FWD    = 1,        /* 岛在左：判向后直行 */
    ISLAND_LEFT_ENTER  = 2,        /* 岛在左：打死入环 */
    ISLAND_LEFT_IN     = 3,        /* 岛在左：环中循迹 */
    ISLAND_LEFT_EXIT   = 4,        /* 岛在左：打死出环 */
    ISLAND_RIGHT_FWD   = 5,        /* 岛在右：判向后直行 */
    ISLAND_RIGHT_ENTER = 6,        /* 岛在右：打死入环 */
    ISLAND_RIGHT_IN    = 7,        /* 岛在右：环中循迹 */
    ISLAND_RIGHT_EXIT  = 8         /* 岛在右：打死出环 */
} island_state_t;

/*-------------------------------------------------------------------------------------------------------------------
 * 八、十字子状态（state_machine.c 的十字内状态机使用）：
 *   cross_state 承载十字内部阶段，进入 CROSS 状态时从 CROSS_ENTER 重新开始：
 *     0 = CROSS_ENTER   入十字：舵机回正直行一段
 *     1 = CROSS_TRACK   十字循迹：十字专用增益循迹 + 判即将出十字
 *     2 = CROSS_EXIT    出十字：舵机回正直行一段，走完回直道
 *-----------------------------------------------------------------------------------------------------------------*/
typedef enum
{
    CROSS_ENTER = 0,        /* 入十字：舵机回正直行 */
    CROSS_TRACK = 1,        /* 十字循迹：十字专用增益 + 判即将出十字 */
    CROSS_EXIT  = 2         /* 出十字：舵机回正直行，走完回直道 */
} cross_state_t;

// 编译期保护：舵机频率超出范围直接报错，避免把舵机烧掉
#if (SERVO_MOTOR_FREQ < 50 || SERVO_MOTOR_FREQ > 300)
    #error "SERVO_MOTOR_FREQ ERROR!"
#endif

#endif
