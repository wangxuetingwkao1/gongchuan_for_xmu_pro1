#ifndef __RCS_INFRARED_H
#define __RCS_INFRARED_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx.h"
#include <stdint.h>

/* ==========================================================
   硬件引脚与外设宏定义 
   ========================================================== */



/* ==========================================================
   公有接口声明
   ========================================================== */

/**
 * @brief  初始化红外发送模块
 */
void IR_TX_Init(void);

/**
 * @brief  非阻塞发送 NEC 数据包
 * @param  addr: 地址码 (8位)
 * @param  cmd:  命令码 (8位)
 * @retval 0: 成功启动; 1: 发送器忙
 * @note   RTOS环境下调用前建议加临界区保护
 */
uint8_t IR_Send_Packet(uint8_t addr, uint8_t cmd);

/**
 * @brief  查询发送是否完成
 * @retval 0: 空闲; 1: 忙碌
 */
uint8_t IR_Is_TxBusy(void);



#ifdef __cplusplus
}
#endif

#endif 