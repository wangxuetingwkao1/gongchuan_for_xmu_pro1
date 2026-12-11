#ifndef __ZDT_X57_V2_H
#define __ZDT_X57_V2_H

#include "stm32f4xx.h"

// 电机参数定义
#define PPR         3200    // 16细分 × 200步/圈 = 3200脉冲/圈
#define MAX_FREQ    160000  // 最大脉冲频率160kHz

// 引脚定义 - 按照您的要求重新分配
#define EN_PIN      GPIO_Pin_5    // PA5 -> EN（使能）
#define STP_PIN     GPIO_Pin_6    // PA6 -> Stp（脉冲）
#define DIR_PIN     GPIO_Pin_7    // PA7 -> Dir（方向）
#define GPIO_PORT   GPIOA

// 函数声明
void ZDT_Init(void);
void ZDT_Move(int32_t angle, uint32_t speed_rpm);
void ZDT_Stop(void);
uint8_t ZDT_IsMoving(void);
void Delay_ms(uint32_t ms);
uint8_t ZDT_test(int32_t angle, uint32_t speed_rpm);

#endif 