/*====================================================================================================================
 * 文件名称    justfloat.c
 * 文件作用    JustFloat 帧发送实现
 *
 * 说明：参考文件里直接写死 uart_write_buffer(UART_0, ...)，本工程实际调试串口是
 *       DEBUG_UART_INDEX（UART_8 / D16 D17），所以这里统一改成走 DEBUG_UART_INDEX。
 *===================================================================================================================*/
/*====================================================================================================================
 * 【快速阅读】justfloat.c —— 只管协议打包，不含任何业务逻辑
 *
 * 协议：每个 float 按小端 4 字节依次发出，最后发固定帧尾 00 00 80 7F。
 *       VOFA+ 选 JustFloat 模式，通道数必须和发送的个数一致。
 *
 * 对外的两个层次：
 *     justfloat_send(const float *data, uint8 n)  ← 通用，vofa.c 用的就是它
 *     JustFloat_Test_one/two/three()              ← 参考工程里的测试函数，保留备用
 *
 * 注意：本工程调试串口是 DEBUG_UART_INDEX（UART8 / D16 D17），
 *       参考文件里写死的 UART_0 已经换掉了。
 *===================================================================================================================*/

#include "zf_common_headfile.h"
#include "justfloat.h"

#define JUSTFLOAT_UART      (DEBUG_UART_INDEX)

static const uint8 justfloat_tail[4] = { 0x00, 0x00, 0x80, 0x7F };

/*-------------------------------------------------------------------------------------------------------------------
 * 单个 float -> 4 字节（小端）
 *-----------------------------------------------------------------------------------------------------------------*/
static void float_to_bytes(float f, uint8 *b)
{
    union
    {
        float  fv;
        uint32 uv;
    } u;

    u.fv = f;
    b[0] = (uint8)(u.uv);
    b[1] = (uint8)(u.uv >> 8);
    b[2] = (uint8)(u.uv >> 16);
    b[3] = (uint8)(u.uv >> 24);
}

/*-------------------------------------------------------------------------------------------------------------------
 * 通用发送：ch_num 个 float + 帧尾
 *-----------------------------------------------------------------------------------------------------------------*/
/* TODO: 上板验证后可改 DMA 发送 */
void justfloat_send(const float *data, uint8 ch_num)	/* N 个 float + 帧尾 00 00 80 7F */
{
    uint8 byte[4];
    uint8 i;

    for (i = 0; i < ch_num; i++)
    {
        float_to_bytes(data[i], byte);
        uart_write_buffer(JUSTFLOAT_UART, byte, 4);
    }

    uart_write_buffer(JUSTFLOAT_UART, (uint8 *)justfloat_tail, 4);
}

void JustFloat_Test_one(float a)
{
    justfloat_send(&a, 1);	/* N 个 float + 帧尾 00 00 80 7F */
}

void JustFloat_Test_two(float a, float b)
{
    float d[2];
    d[0] = a; d[1] = b;
    justfloat_send(d, 2);	/* N 个 float + 帧尾 00 00 80 7F */
}

void JustFloat_Test_three(float a, float b, float c)
{
    float d[3];
    d[0] = a; d[1] = b; d[2] = c;
    justfloat_send(d, 3);	/* N 个 float + 帧尾 00 00 80 7F */
}
