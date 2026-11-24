/*=================================================================================================================================
* file name       main.c
* function        control center: init, 10ms interrupt, operating variables, main circuit
*
* notice:         waveform upload is in the main circuit rather than in the interrupt: 32byte, 115200bps --> about 2.8ms
*================================================================================================================================== */
/*=================================================================================================================================
*                              update history
*          time                    author                  describe
*        2026.11.4                cjh,(dsh)               restructure
*================================================================================================================================== */
#include "zf_common_headfile.h"
#include "my_common.h"
#include "tune_param.h"
#include "pid.h"
#include "get_data.h"
#include "servo_control.h"
#include "speed_control.h"
#include "state_machine.h"
#include "justfloat.h"
#include "vofa.h"

void Init_All(void);
void pit_handler(void);
void tune_param_init(void);

tune_param_t tune;

// control tick counter
volatile uint32 g_ctrl_tick = 0;

int main(){
    uint32 last_tick = 0;
    
    vofa_uart_hook();  /* 必须在 debug_init() 之前调用（放在 main() 第一句） */

    clock_init(SYSTEM_CLOCK_600M);
    debug_init();

    system_delay_ms(300);

    Init_All();

    pit_ms_init(PIT_CH,10);

    while (1){
        vofa_rx_poll();  /* 处理已经收到的字节（中断版：从 fifo 批量取；轮询版：直接从串口读） */

        if (g_ctrl_tick != last_tick){
            last_tick = g_ctrl_tick;
            vofa_tx_poll();  /* 波形上传：11 通道 JustFloat（前 7 路固定，后 4 路为速度环调试量） */
        }
    }
}

void Init_All(void){
    // ---------------------- motor ----------------------
    gpio_init(MOTOR1_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(MOTOR1_PWM, MOTOR_PWM_FREQ, 0);

    gpio_init(MOTOR2_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(MOTOR2_PWM, MOTOR_PWM_FREQ, 0);
    // ---------------------- encoder ----------------------
    encoder_quad_init(ENCODER_1, ENCODER_1_A, ENCODER_1_B);
    encoder_quad_init(ENCODER_2, ENCODER_2_A, ENCODER_2_B);
    encoder_quad_init(ENCODER_3, ENCODER_3_A, ENCODER_3_B);
    encoder_quad_init(ENCODER_4, ENCODER_4_A, ENCODER_4_B); 
    // ---------------------- adc ----------------------
    adc_init(ADC_CHANNEL1, ADC_12BIT);
    adc_init(ADC_CHANNEL2, ADC_12BIT);
    adc_init(ADC_CHANNEL3, ADC_12BIT);
    adc_init(ADC_CHANNEL4, ADC_12BIT);
    // ---------------------- servo ----------------------
    pwm_init(SERVO_MOTOR1_PWM,SERVO_MOTOR_FREQ, 0);
    pwm_init(SERVO_MOTOR2_PWM,SERVO_MOTOR_FREQ, 0);
    pwm_init(SERVO_MOTOR3_PWM, SERVO_MOTOR_FREQ, 0);
    // ---------------------- hall ----------------------
    gpio_init(HALL_PIN, GPI, GPIO_HIGH, GPI_PULL_DOWN);
    // ---------------------- imu ----------------------
    imu660rb_init();
    // ---------------------- module ----------------------
    tune_param_init();
    PID_Init();
    get_data_init();
    servo_control_init();
    speed_control_init();
    // ---------------------- vofa ----------------------
    vofa_uart_init();
    vofa_init();
}

void pit_handler(void){

    g_ctrl_tick++;
    get_data();
    state_machine_main();
    set_servo_pwm();
    set_speed_pwm();
}

void tune_param_init(void){
    uint8 i;

    /* 差比和 */
    tune.err_k      = TUNE_ERR_K;
    tune.err_gain   = TUNE_ERR_GAIN;
    tune.err_offset = TUNE_ERR_OFFSET;
    tune.err_limit  = TUNE_ERR_LIMIT;
    tune.cross_err_k = TUNE_CROSS_ERR_K;

    /* 电感分级：直道/弯道各自 5 个边界（0~5 六级）+ 各自 6 级增益 */
    {
        static const float sedge[5] = { TUNE_STAGE_EDGE0, TUNE_STAGE_EDGE1, TUNE_STAGE_EDGE2, TUNE_STAGE_EDGE3, TUNE_STAGE_EDGE4 };
        static const float cedge[5] = { TUNE_STAGE_CEDGE0, TUNE_STAGE_CEDGE1, TUNE_STAGE_CEDGE2, TUNE_STAGE_CEDGE3, TUNE_STAGE_CEDGE4 };
        static const float skp[6] = { TUNE_STAGE_KP0, TUNE_STAGE_KP1, TUNE_STAGE_KP2, TUNE_STAGE_KP3, TUNE_STAGE_KP4, TUNE_STAGE_KP5 };
        static const float skd[6] = { TUNE_STAGE_KD0, TUNE_STAGE_KD1, TUNE_STAGE_KD2, TUNE_STAGE_KD3, TUNE_STAGE_KD4, TUNE_STAGE_KD5 };
        static const float ski[6] = { TUNE_STAGE_KI0, TUNE_STAGE_KI1, TUNE_STAGE_KI2, TUNE_STAGE_KI3, TUNE_STAGE_KI4, TUNE_STAGE_KI5 };
        static const float ckp[6] = { TUNE_STAGE_CKP0, TUNE_STAGE_CKP1, TUNE_STAGE_CKP2, TUNE_STAGE_CKP3, TUNE_STAGE_CKP4, TUNE_STAGE_CKP5 };
        static const float ckd[6] = { TUNE_STAGE_CKD0, TUNE_STAGE_CKD1, TUNE_STAGE_CKD2, TUNE_STAGE_CKD3, TUNE_STAGE_CKD4, TUNE_STAGE_CKD5 };
        static const float cki[6] = { TUNE_STAGE_CKI0, TUNE_STAGE_CKI1, TUNE_STAGE_CKI2, TUNE_STAGE_CKI3, TUNE_STAGE_CKI4, TUNE_STAGE_CKI5 };

        for (i = 0; i < 5; i++)
        {
            tune.edge_s[i] = sedge[i];
            tune.edge_c[i] = cedge[i];
        }
        for (i = 0; i < 6; i++)
        {
            tune.stage_kp_s[i] = skp[i];  tune.stage_kd_s[i] = skd[i];  tune.stage_ki_s[i] = ski[i];
            tune.stage_kp_c[i] = ckp[i];  tune.stage_kd_c[i] = ckd[i];  tune.stage_ki_c[i] = cki[i];
        }
        tune.sum_min = TUNE_STAGE_SUM_MIN;
    }

    /* 速度档 */
    tune.spd_start    = (float)TUNE_SPEED_START;
    {
        static const float ss[6] = { TUNE_SPD_S0, TUNE_SPD_S1, TUNE_SPD_S2, TUNE_SPD_S3, TUNE_SPD_S4, TUNE_SPD_S5 };
        static const float sc[6] = { TUNE_SPD_C0, TUNE_SPD_C1, TUNE_SPD_C2, TUNE_SPD_C3, TUNE_SPD_C4, TUNE_SPD_C5 };

        for (i = 0; i < 6; i++)
        {
            tune.spd_stage_s[i] = ss[i];	/* 直道每级速度：偏差越大越慢 */
            tune.spd_stage_c[i] = sc[i];	/* 弯道每级速度：偏差越大越慢 */
        }
    }
    tune.spd_island   = (float)TUNE_SPEED_ISLAND;
    tune.spd_cross    = (float)TUNE_SPEED_CROSS;
    tune.spd_omega    = (float)TUNE_SPEED_OMEGA;
    tune.spd_max      = (float)TUNE_SPEED_MAX;
    tune.spd_ramp     = (float)TUNE_SPEED_RAMP;
    /* 发车段 */
    tune.start_ignore_hall = (float)TUNE_START_IGNORE_HALL;
    tune.dist_start        = (float)TUNE_DIST_START;
    tune.start_timeout     = (float)TUNE_START_TIMEOUT;

    /* 电感标定（四路各自的 MIN/MAX，标定后在线也能改） */
    tune.adc_min[0] = (float)TUNE_ADC_MIN_L1;   tune.adc_max[0] = (float)TUNE_ADC_MAX_L1;
    tune.adc_min[1] = (float)TUNE_ADC_MIN_L2;   tune.adc_max[1] = (float)TUNE_ADC_MAX_L2;
    tune.adc_min[2] = (float)TUNE_ADC_MIN_R1;   tune.adc_max[2] = (float)TUNE_ADC_MAX_R1;
    tune.adc_min[3] = (float)TUNE_ADC_MIN_R2;   tune.adc_max[3] = (float)TUNE_ADC_MAX_R2;

    /* 停车开关 */
    tune.hall_en        = (float)TUNE_HALL_ENABLE;
    tune.lost_line_stop = (float)TUNE_LOST_LINE_STOP;
    tune.finish_mode    = (float)TUNE_FINISH_MODE;

    /* 舵机积分限幅 */
    tune.servo_i_limit  = (float)TUNE_SERVO_I_LIMIT;

    /* 速度环与差速 */
    tune.spd_kp        = TUNE_SPD_KP;
    tune.spd_ki        = TUNE_SPD_KI;
    tune.spd_kd        = TUNE_SPD_KD;
    tune.spd_i_limit   = TUNE_SPD_I_LIMIT;
    tune.spd_lpf_alpha = TUNE_SPD_LPF_ALPHA;
    tune.diff_kp       = TUNE_DIFF_KP;
    tune.diff_limit    = TUNE_DIFF_LIMIT;

    /* 位置环 */
    tune.pos_kp       = TUNE_POS_KP;
    tune.pos_done_tol = (float)TUNE_POS_DONE_TOL;

    /* 环岛 */
    tune.isl_sum_enter   = TUNE_ISL_SUM_ENTER;
    tune.isl_side_strong = TUNE_ISL_SIDE_STRONG;
    tune.isl_side_weak   = TUNE_ISL_SIDE_WEAK;
    tune.isl_rev_th      = TUNE_ISL_REV_TH;
    tune.isl_dist_fwd  = (float)TUNE_ISL_DIST_FWD;
    tune.isl_dist_enter= (float)TUNE_ISL_DIST_ENTER;
    tune.isl_dist_in   = (float)TUNE_ISL_DIST_IN;
    tune.isl_dist_exit = (float)TUNE_ISL_DIST_EXIT;
    tune.isl_dist_protect = (float)TUNE_ISL_DIST_PROTECT;
    tune.isl_angle_th  = TUNE_ISL_ANGLE_TH;
    tune.isl_angle_en  = (float)TUNE_ISL_ANGLE_ENABLE;
    tune.isl_kp        = TUNE_ISL_KP;
    tune.isl_kd        = TUNE_ISL_KD;
    tune.isl_ki        = TUNE_ISL_KI;
    tune.isl_spd_enter = (float)TUNE_ISL_SPD_ENTER;
    tune.isl_exit_extra = TUNE_ISL_EXIT_EXTRA;

    /* 十字 */
    tune.cross_th         = TUNE_CROSS_TH;
    tune.cross_ch_min     = TUNE_CROSS_CH_MIN;
    tune.cross_exit_th    = TUNE_CROSS_EXIT_TH;
    tune.cross_exit_rise  = TUNE_CROSS_EXIT_RISE;
    tune.cross_enter_dist = (float)TUNE_CROSS_ENTER_DIST;
    tune.cross_track_dist = (float)TUNE_CROSS_TRACK_DIST;
    tune.cross_exit_dist  = (float)TUNE_CROSS_EXIT_DIST;
    tune.cross_kp         = TUNE_CROSS_KP;
    tune.cross_kd         = TUNE_CROSS_KD;
    tune.cross_ki         = TUNE_CROSS_KI;
    tune.cross_lock_th    = TUNE_CROSS_LOCK_TH;

    /* 元素直接打死（环岛 / 十字各自独立） */
    tune.isl_lock_en      = (float)TUNE_ISL_LOCK_ENABLE;
    tune.cross_lock_en    = (float)TUNE_CROSS_LOCK_ENABLE;
    tune.isl_lock_extra   = TUNE_ISL_LOCK_EXTRA;
    tune.cross_lock_extra = TUNE_CROSS_LOCK_EXTRA;

    /* 差速（打死段固定值；循迹段 Kp * err） */
    tune.isl_lock_diff         = TUNE_ISL_LOCK_DIFF;
    tune.isl_enter_diff        = TUNE_ISL_ENTER_DIFF;
    tune.isl_exit_diff         = TUNE_ISL_EXIT_DIFF;
    tune.cross_lock_diff       = TUNE_CROSS_LOCK_DIFF;
    tune.isl_diff_kp           = TUNE_ISL_DIFF_KP;
    tune.isl_diff_limit        = TUNE_ISL_DIFF_LIMIT;
    tune.cross_diff_kp         = TUNE_CROSS_DIFF_KP;
    tune.cross_diff_limit      = TUNE_CROSS_DIFF_LIMIT;

    /* Ω 弯 */
    tune.omega_err_th   = TUNE_OMEGA_ERR_TH;
    tune.omega_win_dist = (float)TUNE_OMEGA_WIN_DIST;
    tune.omega_hold_dist= (float)TUNE_OMEGA_HOLD_DIST;

    /* 直道加速 */

    /* 停车 */
    tune.lost_line_sum = TUNE_LOST_LINE_SUM;
    tune.finish_dist   = TUNE_FINISH_DIST;
    tune.max_run_ticks = (float)TUNE_MAX_RUN_TICKS;
    tune.stop_turn_speed = (float)TUNE_STOP_TURN_SPEED;
    tune.stop_turn_ticks = (float)TUNE_STOP_TURN_TICKS;
    tune.stop_diff       = TUNE_STOP_DIFF;
    tune.stop_brake_duty = TUNE_STOP_BRAKE_DUTY;
    tune.stop_brake_ticks= (float)TUNE_STOP_BRAKE_TICKS;

    /* 堵转 */
    tune.stall_en        = (float)TUNE_STALL_ENABLE;
    tune.stall_duty_th   = TUNE_STALL_DUTY_TH;
    tune.stall_speed_th  = TUNE_STALL_SPEED_TH;
    tune.stall_ticks     = (float)TUNE_STALL_TICKS;
    tune.stall_cut_duty  = TUNE_STALL_CUT_DUTY;

    /* 去抖 */
    tune.db_curve    = (float)TUNE_DB_CURVE;
    tune.db_cross    = (float)TUNE_DB_CROSS;
    tune.db_cross_low = (float)TUNE_DB_CROSS_LOW;
    tune.db_island   = (float)TUNE_DB_ISLAND;
    tune.db_straight = (float)TUNE_DB_STRAIGHT;

    (void)i;

}