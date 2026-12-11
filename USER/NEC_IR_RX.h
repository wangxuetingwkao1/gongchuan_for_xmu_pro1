#ifndef __NEC_RX_H
#define __NEC_RX_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx.h"
#include <stdint.h>

/* ==========================================================
   硬件定义：VS1838B 接收端
   引脚：PB6 (TIM4_CH1)
   外设：TIM4
   ========================================================== */
#define IR_RX_PORT            GPIOB
#define IR_RX_PIN             GPIO_Pin_6
#define IR_RCC_RX             RCC_AHB1Periph_GPIOB
#define IR_RX_SOURCE          GPIO_PinSource6
#define IR_RX_AF              GPIO_AF_TIM4      // PB6 复用为 TIM4

#define IR_RX_TIM             TIM4
#define IR_RCC_TIM            RCC_APB1Periph_TIM4
#define IR_RX_IRQn            TIM4_IRQn         // TIM4 中断号
#define IR_RX_IRQHandler      TIM4_IRQHandler   // 中断服务函数名

/* ==========================================================
   解码结果结构体
   ========================================================== */
typedef struct {
    uint8_t  valid;      // 1: 解码成功；0: 无效/超时/错误
    uint8_t  addr;       // 地址码 (8位)
    uint8_t  addr_inv;   // 地址反码
    uint8_t  cmd;        // 命令码
    uint8_t  cmd_inv;    // 命令反码
    uint8_t  repeat;     // 1: 为重复码；0: 为普通码
} IR_RX_Data_t;

extern IR_RX_Data_t ir_rx_result;

/* ==========================================================
   公有接口声明
   ========================================================== */

/**
 * @brief 初始化红外接收模块（GPIO + TIM2 输入捕获 + NVIC）
 */
void IR_RX_Init(void);



/**
 * @brief TIM 中断服务函数（在 stm32f4xx_it.c 中调用）
 */
void    IR_RX_TIM_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif 