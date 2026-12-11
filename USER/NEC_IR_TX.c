/*********************************************************************
 @filename: NEC_IR_TX.c
 @brief: 红外通信模块驱动
 @hardware:
    PB14(TIM12_CH1) -> 最终红外输出（38kHz调制波形）
    TIM12  -> 输出 38kHz 载波
    TIM2   -> NEC 时序控制（计时）
 *********************************************************************/

#include "NEC_IR_TX.h"
#include "stm32f4xx_tim.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "misc.h"

/* --- NEC 时序常量 (us) --- */
#define NEC_LEADER_PULSE    9000
#define NEC_LEADER_SPACE    4500
#define NEC_BIT_PULSE       560
#define NEC_SPACE_0         560
#define NEC_SPACE_1         1680
#define NEC_STOP_PULSE      560

#define NEC_HIGH	TIM_CCx_Enable
#define NEC_LOW	TIM_CCx_Disable

/* --- 状态机 --- */
typedef enum {
    IR_TX_IDLE = 0,
    IR_TX_LEADER_PULSE,
    IR_TX_LEADER_SPACE,
    IR_TX_DATA_PULSE,
    IR_TX_DATA_SPACE,
    IR_TX_STOP_PULSE
} IR_TxState_t;

/* --- 私有变量 --- */
 IR_TxState_t ir_tx_state = IR_TX_IDLE;
 uint32_t ir_tx_buffer = 0;
 uint8_t  ir_tx_bit_idx = 0;
static volatile uint8_t  ir_tx_busy = 0;

/* --- 私有函数 --- */
static void IR_GPIO_Init(void);
static void IR_TIM12_Carrier_Init(void);
static void IR_TIM2_Timer_Init(void);
static void IR_NVIC_Init(void);
static void IR_Set_Next_Phase(void);

/* ==========================================================
   底层初始化
   ========================================================== */

static void IR_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);

    // PB14(TIM12_CH1)  38kHz输出
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_14;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOB, &GPIO_InitStruct);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource14, GPIO_AF_TIM12);
}

// TIM12：输出 38kHz 载波
static void IR_TIM12_Carrier_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_Base;
    TIM_OCInitTypeDef TIM_OC;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM12, ENABLE);

    TIM_Base.TIM_Period = 26 - 1;
    TIM_Base.TIM_Prescaler = 84 - 1;
    TIM_Base.TIM_ClockDivision = 0;
    TIM_Base.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM12, &TIM_Base);

    TIM_OC.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OC.TIM_OutputState = TIM_OutputState_Disable;
    TIM_OC.TIM_Pulse = 13;
    TIM_OC.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OC1Init(TIM12, &TIM_OC);

    TIM_Cmd(TIM12, ENABLE);//启动定时器
}

// TIM2：1us 计时，控制时序
static void IR_TIM2_Timer_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_Base;
    TIM_OCInitTypeDef TIM_OC;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_Base.TIM_Period = 0xFFFF;
    TIM_Base.TIM_Prescaler = 84 - 1;
    TIM_Base.TIM_ClockDivision = 0;
    TIM_Base.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &TIM_Base);

    TIM_OC.TIM_OCMode = TIM_OCMode_Toggle;
    TIM_OC.TIM_OutputState = TIM_OutputState_Disable;
    TIM_OC.TIM_Pulse = 560;
    TIM_OC3Init(TIM2, &TIM_OC);

    TIM_ITConfig(TIM2, TIM_IT_CC3, ENABLE);
		TIM_Cmd(TIM2, DISABLE);
}

static void IR_NVIC_Init(void)
{
    NVIC_InitTypeDef NVIC_InitStruct;
    NVIC_InitStruct.NVIC_IRQChannel = TIM2_IRQn;
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStruct.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStruct);
}

/* ==========================================================
   公有接口
   ========================================================== */

void IR_TX_Init(void)
{
    IR_GPIO_Init();
    IR_TIM12_Carrier_Init();
    IR_TIM2_Timer_Init();
    IR_NVIC_Init();
}

uint8_t IR_Send_Packet(uint8_t addr, uint8_t cmd)//发送内容以传入参数为准
{
    if (ir_tx_busy) return 1;

    ir_tx_buffer = ((uint32_t)addr)  |
               ((uint32_t)(uint8_t)(~addr) << 8) |
               ((uint32_t)cmd << 16)    |
               ((uint32_t)(uint8_t)(~cmd)<< 24);

    ir_tx_bit_idx = 0;
    ir_tx_busy = 1;
    ir_tx_state = IR_TX_LEADER_PULSE;
		
    TIM_Cmd(TIM2, ENABLE);
	
    return 0;
}

uint8_t IR_Is_TxBusy(void)
{
    return ir_tx_busy;
}

/* ==========================================================
   状态机：控制 TIM12 输出开关
   ========================================================== */
uint32_t read_us;
uint8_t	read_bit_val;
static void IR_Set_Next_Phase(void)
{
    uint32_t cnt = TIM_GetCounter(TIM2);
    uint32_t next_us = 0;

    switch (ir_tx_state)
    {
        case IR_TX_LEADER_PULSE:
            TIM_CCxCmd(TIM12, TIM_Channel_1, NEC_HIGH);//使能比较输出
            next_us = NEC_LEADER_PULSE;
            ir_tx_state = IR_TX_LEADER_SPACE;
            break;

        case IR_TX_LEADER_SPACE:
            TIM_CCxCmd(TIM12, TIM_Channel_1, NEC_LOW);
            next_us = NEC_LEADER_SPACE;
            ir_tx_state = IR_TX_DATA_PULSE;
            break;

        case IR_TX_DATA_PULSE:
            TIM_CCxCmd(TIM12, TIM_Channel_1, NEC_HIGH);
            next_us = NEC_BIT_PULSE;
            ir_tx_state = IR_TX_DATA_SPACE;
            break;

        case IR_TX_DATA_SPACE:
            TIM_CCxCmd(TIM12, TIM_Channel_1, NEC_LOW);
            {
                uint8_t bit_val = (ir_tx_buffer >> ir_tx_bit_idx) & 1;
								read_bit_val=bit_val;
                next_us = bit_val ? NEC_SPACE_1 : NEC_SPACE_0;
                ir_tx_bit_idx++;
                ir_tx_state = (ir_tx_bit_idx >=32) ? IR_TX_STOP_PULSE : IR_TX_DATA_PULSE;
                break;
            }

        case IR_TX_STOP_PULSE:
            TIM_CCxCmd(TIM12, TIM_Channel_1, NEC_HIGH);
            next_us = NEC_STOP_PULSE;
            ir_tx_state = IR_TX_IDLE;
            break;

        case IR_TX_IDLE:
						TIM_CCxCmd(TIM12, TIM_Channel_1, NEC_LOW);
						next_us=560;
						TIM_Cmd(TIM2, DISABLE);
						ir_tx_busy=0;
						break;
//        default:
//            TIM_CCxCmd(TIM12, TIM_Channel_1, TIM_CCx_Disable);
//            TIM_Cmd(TIM2, DISABLE);
//            ir_tx_busy = 0;
//            return;
    }
		read_us=next_us;
		TIM_SetCounter(TIM2, 0);
    TIM_SetCompare3(TIM2,next_us);
}

/* ==========================================================
   中断
   ========================================================== */

void TIM2_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM2, TIM_IT_CC3) != RESET)
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_CC3);
        IR_Set_Next_Phase();
    }
}