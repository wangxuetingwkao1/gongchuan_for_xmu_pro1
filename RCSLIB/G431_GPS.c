#include "G431_GPS.h"
#include <stdio.h>
#include <string.h>

/* 0=旧EF+12字节大端float+和校验，yaw弧度。
 * 1=新EF+seq+3个小端float+status+XOR+FF，yaw度。切源前选择。 */
volatile uint8_t g431_rx_format, g431_status, g431_seq;
volatile uint32_t g431_rx_count, g431_rx_us, g431_bad_frames;
static RCS_PIN_USART port;
static uint8_t frame[17], index_rx;
static float x, y, z;
static float FloatRead(const uint8_t *p, uint8_t big)
{
    union
    {
        uint32_t u;
        float f;
    } v;
    v.u = big ? ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3]
              : (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
                    ((uint32_t)p[3] << 24);
    return v.f;
}
static void Byte(uint8_t b)
{
    if (!index_rx)
    {
        if (b == 0xEF)
            frame[index_rx++] = b;
        return;
    }
    frame[index_rx++] = b;
    uint8_t size = g431_rx_format == 1 ? 17 : 14;
    if (index_rx < size)
        return;
    index_rx = 0;
    uint8_t check = g431_rx_format == 1 ? 0 : 0xEF;
    uint8_t end = g431_rx_format == 1 ? 15 : 13;
    for (uint8_t i = 1; i < end; i++)
    {
        if (g431_rx_format == 1)
            check ^= frame[i];
        else
            check = (uint8_t)(check + frame[i]);
    }
    if (check != frame[end] || (g431_rx_format == 1 && frame[16] != 0xFF))
    {
        g431_bad_frames++;
        if (b == 0xEF)
            frame[index_rx++] = b;
        return;
    }
    uint8_t start = g431_rx_format == 1 ? 2 : 1;
    float nx = FloatRead(frame + start, g431_rx_format == 0);
    float ny = FloatRead(frame + start + 4, g431_rx_format == 0);
    float nz = FloatRead(frame + start + 8, g431_rx_format == 0);
    if (g431_rx_format == 0)
        nz *= RAD2DEG;
    if (!isfinite(nx) || !isfinite(ny) || !isfinite(nz))
    {
        g431_bad_frames++;
        return;
    }
    uint32_t now = RTOS_Get_RealTime_Us();
    if (g431_rx_format == 1 && g431_rx_count && ((uint8_t)(frame[1]-g431_seq)==0 || (uint8_t)(frame[1]-g431_seq)>=128) &&
        (uint32_t)(now - g431_rx_us) < 500000U)
        return;
    x = nx;
    y = ny;
    z = nz;
    g431_seq = frame[1];
    g431_status = g431_rx_format == 1 ? frame[14] : 8;
    g431_rx_us = now;
    g431_rx_count++;
}
static void Interrupt(void)
{
    uint32_t sr = port.USARTx->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))
    {
        uint8_t b = (uint8_t)port.USARTx->DR;
        if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))
        {
            index_rx = 0;
            g431_bad_frames++;
        }
        else
            Byte(b);
    }
}
void G431GPS_Init(RCS_PIN_USART map, uint8_t priority)
{
    port = map;
    index_rx = 0;
    g431_rx_count = g431_rx_us = 0;
    g431_status = 0;
    RCS_USART_Config(map.USARTx, map.GPIOx, map.GPIO_Pin_Tx, map.GPIO_Pin_Rx, Interrupt,
                     G431_GPS_BAUD, priority);
}
float G431GPS_Get_X(void)
{
    return x;
}
float G431GPS_Get_Y(void)
{
    return y;
}
float G431GPS_Get_Z(void)
{
    return z;
}
void G431GPS_Set_Parameter(Uart_Cmd cmd, float param)
{
    uint8_t buf[32];
    if (!isfinite(param) || !port.USARTx)
        return;
    int length = snprintf((char *)buf + 1, sizeof(buf) - 1, "%.6f\n\r", (double)param);
    if (length < 0 || length >= (int)sizeof(buf) - 1)
        return;
    buf[0] = (uint8_t)cmd;
    for (uint8_t i = 0; i < (uint8_t)(length + 1); i++)
        RCS_USART_Send_Char(port.USARTx, buf[i]);
}
