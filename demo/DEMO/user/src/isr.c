/*********************************************************************************************************************
* RT1064DVL6A Opensourec Library 即（RT1064DVL6A 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 RT1064DVL6A 开源库的一部分
*
* RT1064DVL6A 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明
*
* 文件名称          isr
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          IAR 8.32.4 or MDK 5.33
* 适用平台          RT1064DVL6A
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2022-09-21        SeekFree            first version
********************************************************************************************************************/

/*====================================================================================================================
 * 文件名称    isr.c
 * 文件作用    中断向量函数集合（整个程序的"事件入口"）
 *
 * --------------------------------------------------------------------------------------------------------------------
 * 一、这个文件做什么
 * --------------------------------------------------------------------------------------------------------------------
 *   在 ARM 架构里，中断发生后 CPU 会自动跳到一个固定名字的函数去执行，
 *   这些函数名（如 PIT_IRQHandler、LPUART1_IRQHandler）由启动文件中的中断向量表规定，不能改名。
 *   本文件就是把这些"固定名字的空壳"填上内容：
 *     1. PIT_IRQHandler   —— 周期定时器中断，本工程唯一的控制节拍来源（最重要）；
 *     2. LPUARTx_IRQHandler —— 串口接收中断，用于摄像头、GPS、无线模块和调试串口；
 *     3. GPIOx_Combined_xx_IRQHandler —— 外部中断，用于摄像头场中断和 ToF 模块中断；
 *     4. CSI_IRQHandler   —— 摄像头接口中断。
 *
 *   本工程实际用到的只有 PIT 中断和（可选）调试串口中断，其余都是逐飞库为了兼容
 *   各种外设而预先写好的空壳，不用也不影响运行。
 *
 * --------------------------------------------------------------------------------------------------------------------
 * 二、思路（为什么中断处理写得这么"薄"）
 * --------------------------------------------------------------------------------------------------------------------
 *   中断服务函数里做的事情越少越好，原因有两个：
 *     1. 中断会打断主程序，占用时间越长，主程序越"卡"；
 *     2. 中断里通常不能做耗时操作（打印、延时、动态分配），否则容易影响其它中断的响应。
 *   所以本文件的写法是"清标志 + 调用一个处理函数"，把真正的逻辑都甩给普通函数去做：
 *       PIT_IRQHandler  ->  清标志 -> fast_sample() / judge_and_control()
 *       LPUARTx_IRQ      ->  清标志 -> 各模块的 handler（在逐飞库里）
 *   这样中断里只有几条指令，具体干什么一目了然。
 *
 *   "清标志"是必须的：中断标志不清除，退出中断后 CPU 会认为中断还在，立刻又进一次，
 *   结果程序就卡在中断里出不来了。所以每个分支都要 pit_flag_clear / LPUART_ClearStatusFlags。
 *
 * --------------------------------------------------------------------------------------------------------------------
 * 三、有什么用
 * --------------------------------------------------------------------------------------------------------------------
 *   整个控制系统由这里"点火"：main() 里调用 pit_ms_init(PIT_CH, 1) 打开 1ms 定时中断后，
 *   每 1ms CPU 就会进一次 PIT_IRQHandler 先采样（fast_sample），
 *   每 5ms（CTRL_DIV 分频）再执行 judge_and_control（判据 + 状态机 + PID + PWM 输出）。
 *   也就是说：车的所有动作，都是从这个文件里的那个 if 分支开始跑的。
 *
 * --------------------------------------------------------------------------------------------------------------------
 * 四、注意事项
 * --------------------------------------------------------------------------------------------------------------------
 *   1. 控制链只挂在 PIT_CH0 上，而 main.c 里开的也是 PIT_CH0（宏 PIT_CH），
 *      两者必须一致；若改了 my_common.h 里的 PIT_CH，一定要回来改这里的判断。
 *   2. PIT_CH1~CH3 的分支只清标志、不做事，是预留给其它周期任务的（例如 1ms 高频任务）。
 *   3. 文件末尾那一大段注释列出了所有可用的中断函数名，需要新增中断时照着名字写即可。
 *   4. 中断函数里不要加 printf：串口发送很慢，会严重拖长中断时间，导致控制周期抖动。
 *===================================================================================================================*/

#include "zf_common_headfile.h"
#include "my_common.h"
#include "perf.h"
#include "get_data.h"
#include "isr.h"




/*-------------------------------------------------------------------------------------------------------------------
 * 函数简介：摄像头接口(CSI)中断
 * 备注信息：逐飞库已经把处理逻辑写在 CSI_DriverIRQHandler 里，这里只需要调用它
 *-----------------------------------------------------------------------------------------------------------------*/
void CSI_IRQHandler(void)
{
    CSI_DriverIRQHandler();     // 调用SDK自带的中断函数 这个函数最后会调用我们设置的回调函数
    __DSB();                    // 数据同步隔离
}

extern void judge_and_control(void);/* main.c：5ms 判据 + 状态机 + PID + PWM 输出 */
extern volatile uint8 sys_ready;    /* main.c 在所有初始化完成后置 1，中断体据此开门 */

/*------------------------------ 相位分派与性能插桩 ------------------------------*/
static uint8 tick_cnt = 0;              /* 控制分频计数：满 CTRL_DIV 执行一次即清零 */

volatile uint32 isr_max_us = 0;         /* 中断最长耗时（微秒） */
volatile uint32 overrun_cnt = 0;        /* 中断超 PERF_OVERRUN_US 的次数 */
volatile uint8  degrade_flag = 0;       /* 1 = 已自适应降载（ADC 每拍 2 通道交替） */

/*-------------------------------------------------------------------------------------------------------------------
 * 统计本次中断耗时：更新最长耗时与超时计数
 *-----------------------------------------------------------------------------------------------------------------*/
static void perf_tick(uint32 t0)
{
    uint32 us = (perf_cycles() - t0) / PERF_CYCLES_PER_US;

    if (us > isr_max_us) isr_max_us = us;       /* 记录最长耗时，供主循环/VOFA 观察 */
    if (us > PERF_OVERRUN_US) overrun_cnt++;    /* 超时计数：连续超时触发自适应降载 */
}

/*-------------------------------------------------------------------------------------------------------------------
 * 函数简介：周期定时器(PIT)中断 —— 1ms 采样节拍 + 相位分派出 5ms 控制
 * 备注信息：1. fast_sample()（步骤 2 拆入）必须在分派之前调用，保证 ADC 采样时刻固定在 tick 起点
 *           2. 控制链每 CTRL_DIV 拍执行一次（1ms*5=5ms），用"满拍即清零"计数，不取模、不会溢出
 *           3. 中断体用 sys_ready 门：所有初始化完成前不执行任何控制
 *-----------------------------------------------------------------------------------------------------------------*/
void PIT_IRQHandler(void)
{
    // PIT_CH0：1ms 采样节拍（1000Hz），控制链每 CTRL_DIV 拍执行一次
    if(pit_flag_get(PIT_CH0))
    {
        pit_flag_clear(PIT_CH0);

        if (sys_ready)                          /* 初始化完成前不执行任何控制 */
        {
            uint32 t0 = perf_cycles();          /* 进中断时刻，用来统计本次耗时 */

            fast_sample();                      /* 1ms：采样固定在 tick 起点（在分派之前） */

            if (++tick_cnt >= CTRL_DIV)         /* 满 5 拍执行一次：不取模、不会溢出 */
            {
                tick_cnt = 0;
                judge_and_control();            /* 5ms：判据 + 状态机 + PID + PWM 输出 */
            }

            perf_tick(t0);                      /* 统计本次中断耗时与超时 */
        }
    }

    // 以下 3 路当前只清标志，没有业务逻辑，留给后续需要更高频/更低频任务的场合
    if(pit_flag_get(PIT_CH1))
    {
        pit_flag_clear(PIT_CH1);
    }

    if(pit_flag_get(PIT_CH2))
    {
        pit_flag_clear(PIT_CH2);
    }

    if(pit_flag_get(PIT_CH3))
    {
        pit_flag_clear(PIT_CH3);
    }

    __DSB();
}

/*-------------------------------------------------------------------------------------------------------------------
 * 函数简介：串口1(LPUART1)接收中断
 * 备注信息：本工程中 LPUART1 就是调试串口，接收到的数据交给 debug 环形缓冲区；
 *           宏 DEBUG_UART_USE_INTERRUPT 决定是否开启接收中断（默认不开启）
 *-----------------------------------------------------------------------------------------------------------------*/
void LPUART1_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART1))
    {
        // 接收中断
    #if DEBUG_UART_USE_INTERRUPT                        // 如果开启 debug 串口中断
        debug_interrupr_handler();                      // 调用 debug 串口接收处理函数 数据会被 debug 环形缓冲区读取
    #endif                                              // 如果修改了 DEBUG_UART_INDEX 那这段代码需要放到对应的串口中断去

    }

    LPUART_ClearStatusFlags(LPUART1, kLPUART_RxOverrunFlag);    // 不允许删除
}

/*-------------------------------------------------------------------------------------------------------------------
 * 函数简介：串口2(LPUART2)接收中断（空壳，未使用）
 * 备注信息：需要接蓝牙、无线转串口等模块时，在"接收中断"注释处添加处理代码
 *-----------------------------------------------------------------------------------------------------------------*/
void LPUART2_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART2))
    {
        // 接收中断

    }

    LPUART_ClearStatusFlags(LPUART2, kLPUART_RxOverrunFlag);    // 不允许删除
}

/*-------------------------------------------------------------------------------------------------------------------
 * 函数简介：串口3(LPUART3)接收中断（空壳，未使用）
 *-----------------------------------------------------------------------------------------------------------------*/
void LPUART3_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART3))
    {
        // 接收中断

    }

    LPUART_ClearStatusFlags(LPUART3, kLPUART_RxOverrunFlag);    // 不允许删除
}

/*-------------------------------------------------------------------------------------------------------------------
 * 函数简介：串口4(LPUART4)接收中断
 * 备注信息：本路用于总钻风摄像头(图传)和 GPS 模块的数据接收
 *-----------------------------------------------------------------------------------------------------------------*/
void LPUART4_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART4))
    {
        // 接收中断
        // 摄像头图传：先判空再调用，避免回调未注册时跑飞
        if(NULL != flexio_camera_uart_handler)
        {
            flexio_camera_uart_handler();
        }

        gps_uart_callback();
    }

    LPUART_ClearStatusFlags(LPUART4, kLPUART_RxOverrunFlag);    // 不允许删除
}

/*-------------------------------------------------------------------------------------------------------------------
 * 函数简介：串口5(LPUART5)接收中断
 * 备注信息：本路用于摄像头模块的数据接收
 *-----------------------------------------------------------------------------------------------------------------*/
void LPUART5_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART5))
    {
        // 接收中断
        if(NULL != camera_uart_handler)
        {
            camera_uart_handler();
        }
    }

    LPUART_ClearStatusFlags(LPUART5, kLPUART_RxOverrunFlag);    // 不允许删除
}

/*-------------------------------------------------------------------------------------------------------------------
 * 函数简介：串口6(LPUART6)接收中断（空壳，未使用）
 *-----------------------------------------------------------------------------------------------------------------*/
void LPUART6_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART6))
    {
        // 接收中断

    }

    LPUART_ClearStatusFlags(LPUART6, kLPUART_RxOverrunFlag);    // 不允许删除
}


/*-------------------------------------------------------------------------------------------------------------------
 * 函数简介：串口8(LPUART8)接收中断
 * 备注信息：本路用于无线转串口模块（上位机调参/看波形）的数据接收
 *-----------------------------------------------------------------------------------------------------------------*/
void LPUART8_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART8))
    {
        // 接收中断
        if(NULL != wireless_module_uart_handler)
        {
            wireless_module_uart_handler();
        }

    }

    LPUART_ClearStatusFlags(LPUART8, kLPUART_RxOverrunFlag);    // 不允许删除
}


/*-------------------------------------------------------------------------------------------------------------------
 * 函数简介：GPIO1 组 0~15 引脚的外部中断
 * 备注信息：当前只用到了 B0 引脚，且没有处理逻辑，仅清标志
 *-----------------------------------------------------------------------------------------------------------------*/
void GPIO1_Combined_0_15_IRQHandler(void)
{
    if(exti_flag_get(B0))
    {
        exti_flag_clear(B0);// 清除中断标志位
    }

}


/*-------------------------------------------------------------------------------------------------------------------
 * 函数简介：GPIO1 组 16~31 引脚的外部中断
 * 备注信息：当前只用到了 B16 引脚，且没有处理逻辑，仅清标志
 *-----------------------------------------------------------------------------------------------------------------*/
void GPIO1_Combined_16_31_IRQHandler(void)
{
    if(exti_flag_get(B16))
    {
        exti_flag_clear(B16); // 清除中断标志位
    }


}

/*-------------------------------------------------------------------------------------------------------------------
 * 函数简介：GPIO2 组 0~15 引脚的外部中断
 * 备注信息：本路用于摄像头场中断(vsync)以及 C0 引脚的外部中断
 *-----------------------------------------------------------------------------------------------------------------*/
void GPIO2_Combined_0_15_IRQHandler(void)
{
    // 先删除此IF语句
    // 摄像头场中断：每一帧图像开始时触发，需先判空再调用回调
    if(NULL != flexio_camera_vsync_handler)
    {
        flexio_camera_vsync_handler();
    }


    if(exti_flag_get(C0))
    {
        exti_flag_clear(C0);// 清除中断标志位
    }

}


/*-------------------------------------------------------------------------------------------------------------------
 * 函数简介：GPIO2 组 16~31 引脚的外部中断
 * 备注信息：本路用于 ToF(激光测距) 模块的中断，逐飞库已提供处理函数
 *-----------------------------------------------------------------------------------------------------------------*/
void GPIO2_Combined_16_31_IRQHandler(void)
{
    // -----------------* ToF INT 引脚中断 预留中断处理函数 *-----------------
    tof_module_exti_handler();
    // -----------------* ToF INT 引脚中断 预留中断处理函数 *-----------------

    if(exti_flag_get(C16))
    {
        exti_flag_clear(C16); // 清除中断标志位
    }


}



/*-------------------------------------------------------------------------------------------------------------------
 * 函数简介：GPIO3 组 0~15 引脚的外部中断
 * 备注信息：当前只用到了 D4 引脚，且没有处理逻辑，仅清标志
 *-----------------------------------------------------------------------------------------------------------------*/
void GPIO3_Combined_0_15_IRQHandler(void)
{

    if(exti_flag_get(D4))
    {
        exti_flag_clear(D4);// 清除中断标志位
    }
}







/*
中断函数名称，用于设置对应功能的中断函数
Sample usage:当前启用了周期定时器中断
void PIT_IRQHandler(void)
{
    //务必清除标志位
    __DSB();
}
记得进入中断后清除标志位
CTI0_ERROR_IRQHandler
CTI1_ERROR_IRQHandler
CORE_IRQHandler
FLEXRAM_IRQHandler
KPP_IRQHandler
TSC_DIG_IRQHandler
GPR_IRQ_IRQHandler
LCDIF_IRQHandler
CSI_IRQHandler
PXP_IRQHandler
WDOG2_IRQHandler
SNVS_HP_WRAPPER_IRQHandler
SNVS_HP_WRAPPER_TZ_IRQHandler
SNVS_LP_WRAPPER_IRQHandler
CSU_IRQHandler
DCP_IRQHandler
DCP_VMI_IRQHandler
Reserved68_IRQHandler
TRNG_IRQHandler
SJC_IRQHandler
BEE_IRQHandler
PMU_EVENT_IRQHandler
Reserved78_IRQHandler
TEMP_LOW_HIGH_IRQHandler
TEMP_PANIC_IRQHandler
USB_PHY1_IRQHandler
USB_PHY2_IRQHandler
ADC1_IRQHandler
ADC2_IRQHandler
DCDC_IRQHandler
Reserved86_IRQHandler
Reserved87_IRQHandler
GPIO1_INT0_IRQHandler
GPIO1_INT1_IRQHandler
GPIO1_INT2_IRQHandler
GPIO1_INT3_IRQHandler
GPIO1_INT4_IRQHandler
GPIO1_INT5_IRQHandler
GPIO1_INT6_IRQHandler
GPIO1_INT7_IRQHandler
GPIO1_Combined_0_15_IRQHandler
GPIO1_Combined_16_31_IRQHandler
GPIO2_Combined_0_15_IRQHandler
GPIO2_Combined_16_31_IRQHandler
GPIO3_Combined_0_15_IRQHandler
GPIO3_Combined_16_31_IRQHandler
GPIO4_Combined_0_15_IRQHandler
GPIO4_Combined_16_31_IRQHandler
GPIO5_Combined_0_15_IRQHandler
GPIO5_Combined_16_31_IRQHandler
WDOG1_IRQHandler
RTWDOG_IRQHandler
EWM_IRQHandler
CCM_1_IRQHandler
CCM_2_IRQHandler
GPC_IRQHandler
SRC_IRQHandler
Reserved115_IRQHandler
GPT1_IRQHandler
GPT2_IRQHandler
PWM1_0_IRQHandler
PWM1_1_IRQHandler
PWM1_2_IRQHandler
PWM1_3_IRQHandler
PWM1_FAULT_IRQHandler
SEMC_IRQHandler
USB_OTG2_IRQHandler
USB_OTG1_IRQHandler
XBAR1_IRQ_0_1_IRQHandler
XBAR1_IRQ_2_3_IRQHandler
ADC_ETC_IRQ0_IRQHandler
ADC_ETC_IRQ1_IRQHandler
ADC_ETC_IRQ2_IRQHandler
ADC_ETC_ERROR_IRQ_IRQHandler
PIT_IRQHandler
ACMP1_IRQHandler
ACMP2_IRQHandler
ACMP3_IRQHandler
ACMP4_IRQHandler
Reserved143_IRQHandler
Reserved144_IRQHandler
ENC1_IRQHandler
ENC2_IRQHandler
ENC3_IRQHandler
ENC4_IRQHandler
TMR1_IRQHandler
TMR2_IRQHandler
TMR3_IRQHandler
TMR4_IRQHandler
PWM2_0_IRQHandler
PWM2_1_IRQHandler
PWM2_2_IRQHandler
PWM2_3_IRQHandler
PWM2_FAULT_IRQHandler
PWM3_0_IRQHandler
PWM3_1_IRQHandler
PWM3_2_IRQHandler
PWM3_3_IRQHandler
PWM3_FAULT_IRQHandler
PWM4_0_IRQHandler
PWM4_1_IRQHandler
PWM4_2_IRQHandler
PWM4_3_IRQHandler
PWM4_FAULT_IRQHandler
Reserved171_IRQHandler
GPIO6_7_8_9_IRQHandler*/
