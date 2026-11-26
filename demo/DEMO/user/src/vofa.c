/*====================================================================================================================
 * 文件名称    vofa.c
 * 文件作用    VOFA+ 上位机通信：JustFloat 波形 + slider 无线调参 + 一键发车/停车按钮
 *
 * 一、波形上传（JustFloat 协议，指导书要求）
 *     把 7 个 float 按小端逐字节发出，最后发帧尾 00 00 80 7F。
 *     VOFA+ 选 JustFloat 模式，通道数填 VOFA_CH_NUM，通道顺序固定为：
 *        1  state_flag     整车状态 0~5
 *        2  island_state   环岛：0=判向中 1~4=左岛(FWD/ENTER/IN/EXIT) 5~8=右岛同序
 *        3  adc_error      差比和误差
 *        4  adc_0          最左电感
 *        5  adc_1          左二电感
 *        6  adc_2          右一电感
 *        7  adc_3          最右电感
 *        13 straight_stage 直道电感分级 0~5
 *        14 curve_stage    弯道电感分级 0~5
 *        15 cross_state    十字内部阶段 0=入十字直行 1=十字循迹 2=出十字直行
 *        16 adc_sum        四路电感和（调十字阈值直接看它）
 *
 * 二、无线调参（两种发送方式都支持）
 *     a) 命令框 / 按钮：以 '!' 结尾，例如  K=0.85!   GO!   STOP!
 *     b) slider 滑块  ：发送 "名字=数值" + 换行，例如  KP2=0.35
 *     slider 的用法：VOFA+ 里每个滑块绑定一条命令，命令里写好参数名，
 *     拖动滑块就把当前值按 "名字=数值" 发下来，本文件的 handle_cmd() 直接改运行期参数。
 *
 * 三、一键按钮
 *     GO! / START!  手动发车（清里程、复位 PID）
 *     STOP!         手动停车（电机反转制动到速度 0）
 *     CLR! / RESET! 复位到等待发车
 *
 * 四、串口接收方式（按指导书：逐飞中断 + 逐飞 fifo 库）
 *     中断使能仍由逐飞库负责：
 *         zf_common_debug.h : DEBUG_UART_USE_INTERRUPT = 1
 *         debug_init()      : uart_rx_interrupt(DEBUG_UART_INDEX, 1)
 *         isr.c             : LPUART8 中断里调用 wireless_module_uart_handler()
 *     本文件做两件事：
 *         ① vofa_uart_hook()：fifo_init() 建缓冲 + 把钩子指向 vofa_uart_isr()（在 debug_init 之前）
 *         ② vofa_uart_isr()：自己 LPUART_ReadByte() 读走字节 -> fifo_write_buffer()
 *     为什么不直接用库的 debug_interrupr_handler()：它把 uart_query_byte() 的返回值忽略，
 *     没读到数据也会往 fifo 塞一个字节；判断依据与中断标志不一致时会导致
 *     命令解析全乱或中断风暴，所以字节自己读，只借用库的中断使能和 fifo 实现。
 *
 *     已修复：以前"一开中断上电就卡死"，根因是 debug_init() 内先开中断、
 *     后置 zf_debug_init_flag，空钩子期间来的字节清不掉中断标志，形成中断风暴。
 *     现在由 vofa_uart_isr() 兜底清标志，并提前挂钩，中断可以正常使用。
 *
 *     历史教训：早期版本在 ISR 里用 uart_query_byte() 判断有没有数据，
 *     它判的是 WATER 里的 RXCOUNT，与中断标志不是同一个判据；
 *     一旦"进了中断却读不到字节"，标志清不掉，中断就会无限重复触发，
 *     表现就是整块板子"什么都不动"。所以中断版必须直接读寄存器。
 *===================================================================================================================*/
/*====================================================================================================================
 * 【快速阅读】vofa.c —— 上行波形 + 下行调参，两半互不相干
 *
 * 一、上行（车 → 电脑）：vofa_tx_poll()
 *     7 个 float 打包发给 justfloat_send()，帧尾 00 00 80 7F。
 *     通道顺序固定：state_flag / island_state / adc_error / adc_0..adc_3。
 *     发送放在主循环（不是中断），因为一帧 32 字节约 2.8ms，占中断太久。
 *
 * 二、下行（电脑 → 车）：uart 中断 → fifo → vofa_rx_poll() → handle_cmd()
 *     ① vofa_uart_init()：fifo_init + uart_init + 挂 wireless_module_uart_handler + 开接收中断
 *     （isr.c 的 LPUART8 中断会自动调用我们挂的 vofa_uart_isr，所以 isr.c 不用改）
 *     ② 中断只做 fifo_write_buffer，一个字节都不解析
 *     ③ 主循环 fifo_used + fifo_read_buffer 批量取出，按 '!' 或换行切帧
 *
 * 三、命令格式（两种都支持）
 *     按钮：GO!  /  STOP!  /  CLR!        （'!' 结尾）
 *     slider：KP2=0.35!                   （VOFA 滑块发送内容填 "KP2=%d!"）
 *
 * 四、想加一个可调参数
 *     在 vofa_items[] 里加一行 { "名字", &tune_shadow.某字段 } 就行，名字全大写。
 *     覆盖差比和/直弯道分级与增益/速度档/环岛/十字/Ω弯/停车/堵转/去抖，全部在线可调。
 *===================================================================================================================*/

#include "zf_common_headfile.h"
#include "my_common.h"
#include "tune_param.h"
#include "get_data.h"
#include "speed_control.h"
#include "state_machine.h"
#include "justfloat.h"
#include "snapshot.h"
#include "vofa.h"

#define VOFA_UART           (DEBUG_UART_INDEX)      /* 无线串口走调试口：UART8 / D16 D17 / 115200 */
#define LINE_MAX            (40)

uint8 vofa_scope_on = TUNE_VOFA_ENABLE;

static char  line_buf[LINE_MAX];
static uint8 line_len = 0;
static uint8 tx_div = 0;

/*-------------------------------------------------------------------------------------------------------------------
 * 参数表：名字 <-> 运行期变量
 *   加新可调量只需加一行；slider 里就填这个名字
 *-----------------------------------------------------------------------------------------------------------------*/
typedef struct
{
    const char *name;
    float      *addr;
} vofa_item_t;

static const vofa_item_t vofa_items[] =
{
    /* 差比和 */
    { "K",        &tune_shadow.err_k        },
    { "GAIN",     &tune_shadow.err_gain     },
    { "OFFS",     &tune_shadow.err_offset   },
    { "ELIM",     &tune_shadow.err_limit    },

    /* 电感分级边界：直道 S0~S5 / 弯道 C0~C5（各自独立） */
    { "SE0",      &tune_shadow.edge_s[0]    },
    { "SE1",      &tune_shadow.edge_s[1]    },
    { "SE2",      &tune_shadow.edge_s[2]    },
    { "SE3",      &tune_shadow.edge_s[3]    },
    { "SE4",      &tune_shadow.edge_s[4]    },
    { "SUMMIN",   &tune_shadow.sum_min      },
    { "CE0",      &tune_shadow.edge_c[0]    },
    { "CE1",      &tune_shadow.edge_c[1]    },
    { "CE2",      &tune_shadow.edge_c[2]    },
    { "CE3",      &tune_shadow.edge_c[3]    },
    { "CE4",      &tune_shadow.edge_c[4]    },

    /* 直道每级 Kp / Kd / Ki */
    { "KP0",      &tune_shadow.stage_kp_s[0] }, { "KD0", &tune_shadow.stage_kd_s[0] }, { "KI0", &tune_shadow.stage_ki_s[0] },
    { "KP1",      &tune_shadow.stage_kp_s[1] }, { "KD1", &tune_shadow.stage_kd_s[1] }, { "KI1", &tune_shadow.stage_ki_s[1] },
    { "KP2",      &tune_shadow.stage_kp_s[2] }, { "KD2", &tune_shadow.stage_kd_s[2] }, { "KI2", &tune_shadow.stage_ki_s[2] },
    { "KP3",      &tune_shadow.stage_kp_s[3] }, { "KD3", &tune_shadow.stage_kd_s[3] }, { "KI3", &tune_shadow.stage_ki_s[3] },
    { "KP4",      &tune_shadow.stage_kp_s[4] }, { "KD4", &tune_shadow.stage_kd_s[4] }, { "KI4", &tune_shadow.stage_ki_s[4] },
    { "KP5",      &tune_shadow.stage_kp_s[5] }, { "KD5", &tune_shadow.stage_kd_s[5] }, { "KI5", &tune_shadow.stage_ki_s[5] },

    /* 弯道每级 Kp / Kd / Ki */
    { "CKP0",     &tune_shadow.stage_kp_c[0] }, { "CKD0", &tune_shadow.stage_kd_c[0] }, { "CKI0", &tune_shadow.stage_ki_c[0] },
    { "CKP1",     &tune_shadow.stage_kp_c[1] }, { "CKD1", &tune_shadow.stage_kd_c[1] }, { "CKI1", &tune_shadow.stage_ki_c[1] },
    { "CKP2",     &tune_shadow.stage_kp_c[2] }, { "CKD2", &tune_shadow.stage_kd_c[2] }, { "CKI2", &tune_shadow.stage_ki_c[2] },
    { "CKP3",     &tune_shadow.stage_kp_c[3] }, { "CKD3", &tune_shadow.stage_kd_c[3] }, { "CKI3", &tune_shadow.stage_ki_c[3] },
    { "CKP4",     &tune_shadow.stage_kp_c[4] }, { "CKD4", &tune_shadow.stage_kd_c[4] }, { "CKI4", &tune_shadow.stage_ki_c[4] },
    { "CKP5",     &tune_shadow.stage_kp_c[5] }, { "CKD5", &tune_shadow.stage_kd_c[5] }, { "CKI5", &tune_shadow.stage_ki_c[5] },

    /* 速度档 */
    { "SSTART",   &tune_shadow.spd_start    },
    { "SS0", &tune_shadow.spd_stage_s[0] }, { "SS1", &tune_shadow.spd_stage_s[1] },
    { "SS2", &tune_shadow.spd_stage_s[2] }, { "SS3", &tune_shadow.spd_stage_s[3] },
    { "SS4", &tune_shadow.spd_stage_s[4] }, { "SS5", &tune_shadow.spd_stage_s[5] },
    { "SC0", &tune_shadow.spd_stage_c[0] }, { "SC1", &tune_shadow.spd_stage_c[1] },
    { "SC2", &tune_shadow.spd_stage_c[2] }, { "SC3", &tune_shadow.spd_stage_c[3] },
    { "SC4", &tune_shadow.spd_stage_c[4] }, { "SC5", &tune_shadow.spd_stage_c[5] },
    { "SISL",     &tune_shadow.spd_island   },
    { "SCROSS",   &tune_shadow.spd_cross    },
    { "SOMEGA",   &tune_shadow.spd_omega    },
    { "SMAX",     &tune_shadow.spd_max      },
    { "SRAMP",    &tune_shadow.spd_ramp     },
    /* 发车段（在线可调） */
    { "DISTSTART", &tune_shadow.dist_start        },
    { "STTIME",    &tune_shadow.start_timeout     },
    { "AUTOGO",    &tune_shadow.start_ignore_hall },

    /* 电感标定：四路各自的原始 ADC 上下限 */
    { "ADMIN0",    &tune_shadow.adc_min[0]        },
    { "ADMIN1",    &tune_shadow.adc_min[1]        },
    { "ADMIN2",    &tune_shadow.adc_min[2]        },
    { "ADMIN3",    &tune_shadow.adc_min[3]        },
    { "ADMAX0",    &tune_shadow.adc_max[0]        },
    { "ADMAX1",    &tune_shadow.adc_max[1]        },
    { "ADMAX2",    &tune_shadow.adc_max[2]        },
    { "ADMAX3",    &tune_shadow.adc_max[3]        },

    /* 停车开关与其它 */
    { "HALLEN",    &tune_shadow.hall_en           },
    { "LOSTEN",    &tune_shadow.lost_line_stop    },
    { "FINMODE",   &tune_shadow.finish_mode       },
    { "SERVOILIM", &tune_shadow.servo_i_limit     },
    { "STALLCUT",  &tune_shadow.stall_cut_duty    },

    /* 速度环与差速 */
    { "SKP",      &tune_shadow.spd_kp       },
    { "SKI",      &tune_shadow.spd_ki       },
    { "SKD",      &tune_shadow.spd_kd       },
    { "SILIM",    &tune_shadow.spd_i_limit  },
    { "SLPF",     &tune_shadow.spd_lpf_alpha},
    { "SMIN",     &tune_shadow.spd_loop_min },
    { "DKP",      &tune_shadow.diff_kp      },
    { "DLIM",     &tune_shadow.diff_limit   },

    /* 位置环 */
    { "PKP",      &tune_shadow.pos_kp       },
    { "PTOL",     &tune_shadow.pos_done_tol },

    /* 环岛 */
    { "ISUM",     &tune_shadow.isl_sum_enter  },
    { "ISSTRONG", &tune_shadow.isl_side_strong},
    { "ISWEAK",   &tune_shadow.isl_side_weak  },
    { "IREV",     &tune_shadow.isl_rev_th     },
    { "IDF",      &tune_shadow.isl_dist_fwd   },
    { "IDE",      &tune_shadow.isl_dist_enter },
    { "IDI",      &tune_shadow.isl_dist_in    },
    { "IDX",      &tune_shadow.isl_dist_exit  },
    { "IDP",      &tune_shadow.isl_dist_protect },
    { "IANG",     &tune_shadow.isl_angle_th   },
    { "IANEN",    &tune_shadow.isl_angle_en   },
    { "IKP",      &tune_shadow.isl_kp         },
    { "IKD",      &tune_shadow.isl_kd         },
    { "IKI",      &tune_shadow.isl_ki         },
    { "ISPE",     &tune_shadow.isl_spd_enter  },
    { "ILEX",     &tune_shadow.isl_exit_extra },

    /* 十字 */
    { "CTH",      &tune_shadow.cross_th         },
    { "CCH",      &tune_shadow.cross_ch_min     },
    { "CEX",      &tune_shadow.cross_exit_th    },
    { "CEXR",     &tune_shadow.cross_exit_rise  },
    { "CDE",      &tune_shadow.cross_enter_dist },
    { "CDT",      &tune_shadow.cross_track_dist },
    { "CDX",      &tune_shadow.cross_exit_dist  },
    { "XK",       &tune_shadow.cross_err_k      },
    { "XKP",      &tune_shadow.cross_kp         },
    { "XKD",      &tune_shadow.cross_kd         },
    { "XKI",      &tune_shadow.cross_ki         },
    { "XLOCKTH",  &tune_shadow.cross_lock_th    },

    /* 元素直接打死（环岛 / 十字各自独立） */
    { "ISLOCK",   &tune_shadow.isl_lock_en     },
    { "XLLOCK",   &tune_shadow.cross_lock_en   },
    { "ILOCKEX",  &tune_shadow.isl_lock_extra  },
    { "XLOCKEX",  &tune_shadow.cross_lock_extra},

    /* 差速：打死段固定值（IDIFF/XDIFF），循迹段 Kp*err（ITKP/XTKP 带 T = tracking）
     *   I/X = 环岛/十字，D = 差速 */
    { "IDIFF",    &tune_shadow.isl_lock_diff        },
    { "IEDIFF",   &tune_shadow.isl_enter_diff       },
    { "IXDIFF",   &tune_shadow.isl_exit_diff        },
    { "XDIFF",    &tune_shadow.cross_lock_diff      },
    { "ITKP",     &tune_shadow.isl_diff_kp           },
    { "ITLIM",    &tune_shadow.isl_diff_limit        },
    { "XTKP",     &tune_shadow.cross_diff_kp         },
    { "XTLIM",    &tune_shadow.cross_diff_limit      },

    /* Ω 弯 */
    { "OTH",      &tune_shadow.omega_err_th   },
    { "OWIN",     &tune_shadow.omega_win_dist },
    { "OHOLD",    &tune_shadow.omega_hold_dist},

    /* 直道加速 */

    /* 停车 */
    { "LLSUM",    &tune_shadow.lost_line_sum  },
    { "FIN",      &tune_shadow.finish_dist    },
    { "MTICKS",   &tune_shadow.max_run_ticks  },
    { "STSPD",    &tune_shadow.stop_turn_speed },
    { "STT",      &tune_shadow.stop_turn_ticks },
    { "STDIF",    &tune_shadow.stop_diff       },
    { "STBRK",    &tune_shadow.stop_brake_duty },
    { "STBRT",    &tune_shadow.stop_brake_ticks},

    /* 堵转 */
    { "STALLEN",  &tune_shadow.stall_en       },
    { "STALLD",   &tune_shadow.stall_duty_th  },
    { "STALLV",   &tune_shadow.stall_speed_th },
    { "STALLT",   &tune_shadow.stall_ticks    },

    /* 去抖 */
    { "DBCUR",    &tune_shadow.db_curve       },
    { "DBX",      &tune_shadow.db_cross       },
    { "DBXL",     &tune_shadow.db_cross_low   },
    { "DBI",      &tune_shadow.db_island      },
    { "DBS",      &tune_shadow.db_straight    },

    /* 判据门 / 打滑 / 状态保持 */
    { "JWMS",     &tune_shadow.judge_win_ms   },
    { "JWCNT",    &tune_shadow.judge_win_cnt  },
    { "JBAD",     &tune_shadow.judge_bad_max  },
    { "VCNT",     &tune_shadow.v_mode_cnt     },
    { "SLIPCNT",  &tune_shadow.slip_cnt       },
    { "HOLDMS",   &tune_shadow.state_hold_ms  },
};

#define VOFA_ITEM_COUNT     (sizeof(vofa_items) / sizeof(vofa_items[0]))

/*-------------------------------------------------------------------------------------------------------------------
 * 命令回复（只在"波形关闭"时输出）
 *   波形成帧是定长的 7 个 float + 帧尾，任何文本混进去都会让 VOFA 的帧长变化，
 *   结果就是通道数暴涨、数值全是 1e+38 这种垃圾。
 *   所以看波形时不回文本，调参（SCOPE=0）时正常回。
 *-----------------------------------------------------------------------------------------------------------------*/
#define VOFA_REPLY(...)     do { if (!vofa_scope_on) printf(__VA_ARGS__); } while (0)

/*-------------------------------------------------------------------------------------------------------------------
 * 字符串转 float（不依赖 atof，省链接开销；支持负号与小数点）
 *-----------------------------------------------------------------------------------------------------------------*/
static float str_to_float(const char *s, uint8 *ok)
{
    float v = 0.0f;
    float frac = 0.1f;
    uint8 neg = 0;
    uint8 has_dot = 0;
    uint8 any = 0;

    *ok = 0;

    if ('-' == *s) { neg = 1; s++; }
    else if ('+' == *s) { s++; }

    for (; *s; s++)
    {
        if ('.' == *s)
        {
            if (has_dot) return 0.0f;
            has_dot = 1;
            continue;
        }
        if (*s < '0' || *s > '9') return 0.0f;

        any = 1;
        if (has_dot)
        {
            v += (float)(*s - '0') * frac;
            frac *= 0.1f;
        }
        else
        {
            v = v * 10.0f + (float)(*s - '0');
        }
    }

    if (!any) return 0.0f;

    *ok = 1;
    return neg ? -v : v;
}

static void upcase(char *s)
{
    for (; *s; s++)
    {
        if (*s >= 'a' && *s <= 'z') *s = (char)(*s - 'a' + 'A');
    }
}

static uint8 str_equal(const char *a, const char *b)
{
    while (*a && *b)
    {
        if (*a != *b) return 0;
        a++;
        b++;
    }
    return (0 == *a) && (0 == *b);
}

/*-------------------------------------------------------------------------------------------------------------------
 * 处理一条命令（结尾的 '!' 或换行已经被去掉）
 *-----------------------------------------------------------------------------------------------------------------*/
static void handle_cmd(char *s)
{
    char *eq;
    char *key;
    const char *val;
    uint8 ok;
    float v;
    uint16 i;

    if (0 == s[0]) return;

    eq = s;
    while (*eq && '=' != *eq) eq++;

    /* ---------------- 裸命令（按钮） ---------------- */
    if (0 == *eq)
    {
        upcase(s);

        if (str_equal(s, "GO") || str_equal(s, "START"))
        {
            state_machine_manual_start();
            VOFA_REPLY("> GO: START_RUN, dist cleared\r\n");
        }
        else if (str_equal(s, "STOP"))
        {
            state_machine_manual_stop();
            VOFA_REPLY("> STOP: motor off\r\n");
        }
        else if (str_equal(s, "CLR") || str_equal(s, "RESET"))
        {
            state_machine_reset();
            VOFA_REPLY("> RESET: wait for start\r\n");
        }
        else if (str_equal(s, "SCOPE1") || str_equal(s, "ON"))
        {
            vofa_scope_on = 1;
            VOFA_REPLY("> SCOPE ON\r\n");
        }
        else if (str_equal(s, "SCOPE0") || str_equal(s, "OFF"))
        {
            vofa_scope_on = 0;
            VOFA_REPLY("> SCOPE OFF\r\n");
        }
        else if (str_equal(s, "DUMP") || str_equal(s, "SHOW") || str_equal(s, "ALL"))
        {
            /* 打印全部当前参数值
             *   复位后打出来的就是 tune_param.h 里的出厂宏值，
             *   可以照着这些值去设 VOFA 滑块的默认位置与量程。 */
            VOFA_REPLY("> ---- params (%d) ----\r\n", (int)VOFA_ITEM_COUNT);
            for (i = 0; i < VOFA_ITEM_COUNT; i++)
            {
                VOFA_REPLY("> %s=%.3f\r\n", vofa_items[i].name, *(vofa_items[i].addr));
            }
            VOFA_REPLY("> ---- end ----\r\n");
        }
        else
        {
            VOFA_REPLY("> unknown cmd: %s\r\n", s);
        }
        return;
    }

    /* ---------------- 名字=数值（命令框或 slider） ---------------- */
    *eq = 0;
    key = s;
    val = eq + 1;
    upcase(key);

    v = str_to_float(val, &ok);
    if (!ok)
    {
        VOFA_REPLY("> bad value: %s\r\n", val);
        return;
    }

    /* 波形开关不是普通参数，单独处理 */
    if (str_equal(key, "SCOPE"))
    {
        vofa_scope_on = (v > 0.5f) ? 1 : 0;
        VOFA_REPLY("> SCOPE=%d\r\n", vofa_scope_on);
        return;
    }

    for (i = 0; i < VOFA_ITEM_COUNT; i++)
    {
        if (str_equal(key, vofa_items[i].name))
        {
            *(vofa_items[i].addr) = v;                       /* 写影子副本，量程由 VOFA 滑块自己限制 */
            tune_ready = 1;                                  /* 置就绪，等 tick 边界整体切换 */
            VOFA_REPLY("> %s=%.3f\r\n", vofa_items[i].name, v);
            return;
        }
    }

    VOFA_REPLY("> no such param: %s\r\n", key);
}


#if TUNE_VOFA_USE_IRQ
/*------------------------------ 接收缓冲：用逐飞库的 fifo ------------------------------*/
#define RX_FIFO_SIZE        (128)                       /* fifo 深度，够放多条命令 */

static uint8        rx_fifo_buf[RX_FIFO_SIZE];
static fifo_struct  rx_fifo;                            /* 中断里写、主循环里读 */
static uint8        rx_tmp[64];                         /* 主循环一次取出的临时区 */

/*-------------------------------------------------------------------------------------------------------------------
 * 无线串口接收中断：isr.c 的 LPUART8_IRQHandler -> wireless_module_uart_handler -> 本函数
 *
 * 中断风暴的根因（"一开中断上电就卡死"的真正原因）：
 *   debug_init() 里的顺序是
 *       uart_init(...) -> fifo_init(...) -> uart_rx_interrupt(DEBUG_UART_INDEX, 1)   // 中断在这里就开了
 *       ... 一直到函数末尾才 zf_debug_init_flag = 1;                                  // 标志晚一步才置位
 *   而库的 debug_interrupr_handler() 开头就有 if (zf_debug_init_flag) 保护。
 *   于是上电瞬间只要来一个字节（模块上电噪声、开机包都算），库里就"不读数据"，
 *   RxDataRegFull 清不掉 -> 中断立刻再触发 -> 无限风暴 -> 主程序永远出不来。
 *
 * 本函数的三步处理：
 *   1) 先让库的 debug_interrupr_handler() 干活：初始化完成后字节会进库的 debug_uart_fifo；
 *   2) 兜底：库里没读（标志还是 0，或判据不一致）时，自己把数据寄存器读掉丢弃，
 *      保证中断标志一定被清 —— 宁可丢这一个字节，也绝不让程序卡死；
 *   3) 清溢出标志，避免 overrun 反复触发。
 *-----------------------------------------------------------------------------------------------------------------*/
static void vofa_uart_isr(void)
{
    uint8 d;

    /* 注意：这里不用库的 debug_interrupr_handler()。
     * 它内部是 uart_query_byte(返回值忽略) + 无条件 fifo_write_buffer，
     * 判断依据（WATER 计数）与中断标志（RxDataRegFull）不一致时，
     * 会出现"没读到也塞脏字节"或"根本读不走"两种坏情况 —— 命令全废或中断风暴。
     *
     * 这里改成本文件直接读数据寄存器：
     *   - 有数据才读，读一次就等于清了 RxDataRegFull，绝不会风暴；
     *   - 读到的字节写进逐飞库的 fifo（fifo_write_buffer），主循环再取。 */
    if (LPUART_GetStatusFlags(LPUART8) & kLPUART_RxDataRegFullFlag)
    {
        d = LPUART_ReadByte(LPUART8);
        fifo_write_buffer(&rx_fifo, &d, 1);
    }

    LPUART_ClearStatusFlags(LPUART8, kLPUART_RxOverrunFlag);   /* 清溢出，避免 overrun 反复触发 */
}

/*-------------------------------------------------------------------------------------------------------------------
 * 提前挂钩子：必须在 debug_init() 之前调用（放在 main() 第一句）
 *   debug_init() 内部就会打开接收中断，那时 zf_debug_init_flag 还是 0，
 *   钩子如果还是默认空函数，一个字节就能把程序顶死在中断里。
 *-----------------------------------------------------------------------------------------------------------------*/
void vofa_uart_hook(void)
{
    /* 先建 fifo（纯内存操作，可以在 clock_init 之前做），
     * 再挂钩子：debug_init() 内部会打开接收中断，钩子必须提前就位。 */
    fifo_init(&rx_fifo, FIFO_DATA_8BIT, rx_fifo_buf, RX_FIFO_SIZE);

    wireless_module_uart_handler = vofa_uart_isr;
}
#endif

/*-------------------------------------------------------------------------------------------------------------------
 * 无线串口初始化（必须在上电初始化阶段调用一次）
 *   1. 显式配置串口：波特率 115200、TX=D16、RX=D17（DEBUG_UART_* 宏）
 *   2. 把接收中断回调挂到 zf 的统一钩子上（isr.c 里的 LPUART8 会调用它）
 *   3. 打开接收中断
 *-----------------------------------------------------------------------------------------------------------------*/
void vofa_uart_init(void)
{
    /* 串口参数（115200 / D16 / D17）和 fifo 都由 debug_init() 配好了，这里不再重复 uart_init。
     * 中断钩子在更早的 vofa_uart_hook() 里已经挂上，这里只补三件事： */
#if TUNE_VOFA_USE_IRQ
    wireless_module_uart_handler = vofa_uart_isr;          /* 再确认一次，防止被别的模块覆盖 */
    NVIC_SetPriority(LPUART8_IRQn, TUNE_VOFA_IRQ_PRIO);    /* 优先级低于 PIT，别压住 10ms 控制节拍 */
    uart_rx_interrupt(VOFA_UART, 1);                       /* 打开接收中断（debug_init 已开过，幂等） */
#endif

    line_len = 0;                                          /* 命令组帧状态清零 */
}

/*-------------------------------------------------------------------------------------------------------------------
 * 初始化：先配置串口（含接收中断，见 TUNE_VOFA_USE_IRQ），再清解析状态
 *-----------------------------------------------------------------------------------------------------------------*/
void vofa_init(void)
{
    vofa_uart_init();                   /* 显式初始化无线串口 + 打开接收中断 */

    line_len = 0;
    tx_div = 0;
    vofa_scope_on = TUNE_VOFA_ENABLE;
    VOFA_REPLY("> VOFA ready: GO!/STOP! to control, NAME=VALUE to tune\r\n");
}

/*-------------------------------------------------------------------------------------------------------------------
 * 处理一个字节：按 '!' 或换行切帧，凑满一条就交给 handle_cmd()
 *-----------------------------------------------------------------------------------------------------------------*/
static void vofa_feed_byte(uint8 ch)
{
    if ('!' == ch)
    {
        /* 唯一的帧结束符：'!'（命令与滑块都固定这个格式） */
        if (line_len > 0)
        {
            line_buf[line_len] = 0;
            handle_cmd(line_buf);
            line_len = 0;
        }
    }
    else if (('\r' == ch) || ('\n' == ch))
    {
        /* 换行不属于命令内容，直接丢掉，避免污染下一条命令 */
    }
    else if (line_len < (LINE_MAX - 1))
    {
        line_buf[line_len++] = (char)ch;
    }
    else
    {
        line_len = 0;                       /* 超长丢弃，防止卡死 */
    }
}

/*-------------------------------------------------------------------------------------------------------------------
 * 主循环调用：把已经收到的字节全部处理掉
 *   中断版：从 fifo 批量取；轮询版：直接从串口读
 *-----------------------------------------------------------------------------------------------------------------*/
void vofa_rx_poll(void)
{
#if TUNE_VOFA_USE_IRQ
    uint32 n;
    uint32 i;

    n = fifo_used(&rx_fifo);                        /* 逐飞 fifo：当前有多少字节 */
    if (0 == n) return;
    if (n > sizeof(rx_tmp)) n = sizeof(rx_tmp);

    fifo_read_buffer(&rx_fifo, rx_tmp, &n, FIFO_READ_AND_CLEAN);   /* n 会被更新为实际读出数 */

    for (i = 0; i < n; i++)
    {
        vofa_feed_byte(rx_tmp[i]);                  /* 逐字节切帧 */
    }
#else
    uint8 ch;
    while (uart_query_byte(VOFA_UART, &ch))
    {
        vofa_feed_byte(ch);
    }
#endif
}

/*-------------------------------------------------------------------------------------------------------------------
 * 波形上传：11 通道 JustFloat（前 7 路固定，后 4 路为速度环调试量）
 *-----------------------------------------------------------------------------------------------------------------*/
void vofa_tx_poll(void)
{
    float f[VOFA_CH_NUM];
    ctrl_snap_t s;

    if (!vofa_scope_on) return;
    if (++tx_div < TUNE_VOFA_DIV) return;
    tx_div = 0;

    ctrl_snap_read(&s);                     /* 读一致快照，避免读到半更新的一组值 */

    f[0]=(float)s.state_flag;
    f[1]=(float)s.island_state;
    f[2]=(float)s.cross_state;
    f[3]=(float)s.straight_stage;
    f[4]=(float)s.curve_stage;
    f[5]=s.adc_0;
    f[6]=s.adc_1;
    f[7]=s.adc_2;
    f[8]=s.adc_3;
    f[9]=(float)gpio_get_level(HALL_PIN);
    f[10]=s.total_distance;

    justfloat_send(f, VOFA_CH_NUM);         /* N 个 float + 帧尾 00 00 80 7F */
}
