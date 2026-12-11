#ifndef __42MOTOR_H
#define __42MOTOR_H

#include "stm32f4xx.h"        //STM32寄存器定义
#include "delay.h"

// 引脚定义
#define MOTOR_ENA_PORT      GPIOA
#define MOTOR_ENA_PIN       GPIO_Pin_5

#define MOTOR_DIR_PORT      GPIOA
#define MOTOR_DIR_PIN       GPIO_Pin_7

#define MOTOR_PUL_PORT      GPIOA
#define MOTOR_PUL_PIN       GPIO_Pin_6
#define MOTOR_PUL_PINSOURCE	GPIO_PinSource6
#define MOTOR_PUL_AF_TIM		GPIO_AF_TIM3


//每转脉冲数
#define SPR 3200  

// 宏定义
#define MOTOR_ENA_HIGH      GPIO_SetBits(MOTOR_ENA_PORT, MOTOR_ENA_PIN)
#define MOTOR_ENA_LOW       GPIO_ResetBits(MOTOR_ENA_PORT, MOTOR_ENA_PIN)
#define MOTOR_DIR_HIGH      GPIO_SetBits(MOTOR_DIR_PORT, MOTOR_DIR_PIN)
#define MOTOR_DIR_LOW       GPIO_ResetBits(MOTOR_DIR_PORT, MOTOR_DIR_PIN)
#define MOTOR_PUL_HIGH      GPIO_SetBits(MOTOR_PUL_PORT, MOTOR_PUL_PIN)
#define MOTOR_PUL_LOW       GPIO_ResetBits(MOTOR_PUL_PORT, MOTOR_PUL_PIN)

// ================= 核心功能函数 =================

// 1. 初始化
void Stepper_Init(void);

// 2. 使能控制
void Stepper_Enable(void);
void Stepper_Disable(void);

// 3. 方向控制
void Stepper_SetDirection(uint8_t dir);  // 0=顺时针, 1=逆时针

//控制函数
void Stepper_Stop();
void Stepper_Move_Start(int32_t angle);
uint8_t Stepper_Move(int32_t angle);
	





#endif