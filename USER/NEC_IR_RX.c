/*********************************************************************
 @filename:   NEC_IR_RX.c
 @brief:     红外接收模块驱动 (NEC协议 - TIM2输入捕获)
 @hardware:     VS1838B -> PB6, 输入捕获双边沿
 *********************************************************************/

#include "NEC_IR_RX.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_tim.h"
#include "misc.h"

/* --- NEC 时序容差 (单位: us) --- */
#define NEC_LEADER_PULSE_MIN    8000
#define NEC_LEADER_PULSE_MAX    10000
#define NEC_LEADER_SPACE_MIN    3500
#define NEC_LEADER_SPACE_MAX    5500
#define NEC_BIT_PULSE_MIN       330
#define NEC_BIT_PULSE_MAX       800
#define NEC_SPACE_0_MIN         330
#define NEC_SPACE_0_MAX         800
#define NEC_SPACE_1_MIN         1400
#define NEC_SPACE_1_MAX         1900
#define NEC_STOP_PULSE_MIN      330
#define NEC_STOP_PULSE_MAX      800
#define NEC_REPEAT_MIN          8000
#define NEC_REPEAT_MAX          10000

/* --- 接收状态机 --- */
typedef enum {
    IR_RX_IDLE,
    IR_RX_WAIT_LEADER_PULSE,
    IR_RX_WAIT_LEADER_SPACE,
    IR_RX_WAIT_DATA_PULSE,
    IR_RX_WAIT_DATA_SPACE,
    IR_RX_WAIT_STOP_PULSE,
    IR_RX_WAIT_REPEAT
} IR_RX_State_t;

/* --- 私有变量 --- */
IR_RX_State_t ir_rx_state = 0;
static volatile uint32_t ir_rx_last_capture = 0;
static volatile uint32_t ir_rx_current_capture = 0;
static volatile uint32_t ir_rx_pulse_width = 0;
static volatile uint32_t ir_rx_space_width = 0;
static volatile uint32_t ir_rx_data = 0;
static volatile uint8_t  ir_rx_bit_idx = 0;
static volatile uint8_t  ir_rx_repeat_flag = 0;
static volatile uint8_t  ir_rx_new_data = 0;

// 全局解码结果缓存
IR_RX_Data_t ir_rx_result = {0};
IR_RX_Data_t read_result;

/* --- 私有函数声明 --- */
static void IR_RX_GPIO_Init(void);
static void IR_RX_TIM_Init(void);
static void IR_RX_NVIC_Init(void);
static void IR_RX_Reset(void);

/* ==========================================================
   公有接口实现
   ========================================================== */

void IR_RX_Init(void)
{
    IR_RX_GPIO_Init();
    IR_RX_TIM_Init();
    IR_RX_NVIC_Init();
    IR_RX_Reset();
}



/* ==========================================================
   底层初始化
   ========================================================== */

static void IR_RX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;

    RCC_AHB1PeriphClockCmd(IR_RCC_RX, ENABLE);

    GPIO_InitStruct.GPIO_Pin = IR_RX_PIN;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_UP; // 上拉，空闲高电平（VS1838B空闲输出高）
    GPIO_Init(IR_RX_PORT, &GPIO_InitStruct);

    GPIO_PinAFConfig(IR_RX_PORT, IR_RX_SOURCE, IR_RX_AF);
}

/**
 * @brief TIM4 初始化：输入捕获模式，双边沿触发
 * @note 时基：1us 分辨率 (APB1=42MHz, PSC=41 → 1MHz)
 */
static void IR_RX_TIM_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_Base;
    TIM_ICInitTypeDef TIM_IC;

    RCC_APB1PeriphClockCmd(IR_RCC_TIM, ENABLE);

    // 时基：1us 分辨率
    TIM_Base.TIM_Period        = 0xFFFF;
    TIM_Base.TIM_Prescaler     = 84 - 1; 
    TIM_Base.TIM_ClockDivision = 0;
    TIM_Base.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(IR_RX_TIM, &TIM_Base);

    // CH1: 输入捕获，双边沿触发
    TIM_IC.TIM_Channel     = TIM_Channel_1;
    TIM_IC.TIM_ICPolarity  = TIM_ICPolarity_BothEdge;
    TIM_IC.TIM_ICSelection = TIM_ICSelection_DirectTI;
    TIM_IC.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    TIM_IC.TIM_ICFilter    = 0; // VS1838B 内部已滤波，无需额外数字滤波
    TIM_ICInit(IR_RX_TIM, &TIM_IC);

    TIM_ITConfig(IR_RX_TIM, TIM_IT_CC1, ENABLE);
    TIM_ClearITPendingBit(IR_RX_TIM, TIM_IT_CC1);
    TIM_Cmd(IR_RX_TIM, ENABLE);
}

static void IR_RX_NVIC_Init(void)
{
    NVIC_InitTypeDef NVIC_InitStruct;
    NVIC_InitStruct.NVIC_IRQChannel = IR_RX_IRQn;
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStruct.NVIC_IRQChannelSubPriority = 3;
    NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStruct);
}

static void IR_RX_Reset(void)
{
    ir_rx_state = IR_RX_IDLE;
    ir_rx_bit_idx = 0;
    ir_rx_data = 0;
    ir_rx_repeat_flag = 0;
    ir_rx_new_data = 0;
    ir_rx_result.valid = 0;
}

/* ==========================================================
   核心：输入捕获中断处理
   ========================================================== */
uint32_t red_delta;
uint8_t rx_num;
/**
 * @brief TIM4 CC1 中断服务函数
 * @note 该中断会在 PB6 发生上升沿或下降沿时触发
 */
void IR_RX_TIM_IRQHandler(void)
{
    if (TIM_GetITStatus(IR_RX_TIM, TIM_IT_CC1) != RESET)
    {
        TIM_ClearITPendingBit(IR_RX_TIM, TIM_IT_CC1);

        // 1. 读取当前捕获值
        uint32_t now = TIM_GetCapture1(IR_RX_TIM);

        // 2. 计算本次跳变与上次跳变之间的时间差（即上一个电平的持续时间）
        uint32_t delta = (now >= ir_rx_last_capture) ? 
                         (now - ir_rx_last_capture) : 
                         (0x10000 - ir_rx_last_capture + now); // 溢出处理
				
				red_delta=delta;
						
				ir_rx_last_capture = now;

        // 3. 根据当前状态和 delta 值进行状态转移
        switch (ir_rx_state)
        {
            case IR_RX_IDLE:
                //首次检测到下降沿（从高→低），认为是引导码脉冲开始
                if (delta > NEC_LEADER_PULSE_MIN && delta < NEC_LEADER_PULSE_MAX)
                {
                    ir_rx_pulse_width = delta;
                    ir_rx_state = IR_RX_WAIT_LEADER_SPACE;
                }
                break;

            case IR_RX_WAIT_LEADER_SPACE:
                // 检测到上升沿（低→高），应为引导码间隔
                if (delta > NEC_LEADER_SPACE_MIN && delta < NEC_LEADER_SPACE_MAX)
                {
                    ir_rx_space_width = delta;
                    ir_rx_state = IR_RX_WAIT_DATA_PULSE;
                    ir_rx_bit_idx = 0;
                    ir_rx_data = 0;
                }
                else
                {
                    // 不符合预期，重置
                    IR_RX_Reset();
                }
                break;

            case IR_RX_WAIT_DATA_PULSE:
                // 下降沿：数据位脉冲
                if (delta > NEC_BIT_PULSE_MIN && delta < NEC_BIT_PULSE_MAX)
                {
                    ir_rx_pulse_width = delta;
                    ir_rx_state = IR_RX_WAIT_DATA_SPACE;
                }
                else
                {
                    IR_RX_Reset();
                }
                break;

            case IR_RX_WAIT_DATA_SPACE:
                // 上升沿：数据位间隔
                if (delta > NEC_SPACE_0_MIN && delta < NEC_SPACE_0_MAX)
                {
                    // Space 0: 560us → 数据位为 0
                    ir_rx_data &= ~(1 << ir_rx_bit_idx);  
                }
                else if (delta > NEC_SPACE_1_MIN && delta < NEC_SPACE_1_MAX)
                {
                    // Space 1: 1680us → 数据位为 1
                    ir_rx_data |= (1 << ir_rx_bit_idx);
                }
                else
                {
                    IR_RX_Reset();
                    return;
                }

                ir_rx_bit_idx++;
                if (ir_rx_bit_idx == 32)
                {
                    // 32位数据接收完成
                    ir_rx_state = IR_RX_WAIT_STOP_PULSE;
                }
                else
                {
                    ir_rx_state = IR_RX_WAIT_DATA_PULSE;
                }
                break;

            case IR_RX_WAIT_STOP_PULSE:
                // 下降沿：停止位脉冲（560us）
                if (delta > NEC_STOP_PULSE_MIN && delta < NEC_STOP_PULSE_MAX)
                {
                    // 解码成功以后校验反码
                    uint8_t addr = (uint8_t)(ir_rx_data );
                    uint8_t addr_inv = (uint8_t)(ir_rx_data >> 8);
                    uint8_t cmd = (uint8_t)(ir_rx_data >> 16);
                    uint8_t cmd_inv = (uint8_t)(ir_rx_data >> 24);

                    if ((addr ^ addr_inv) == 0xFF && (cmd ^ cmd_inv) == 0xFF)
                    {
                        ir_rx_result.addr = addr;
                        ir_rx_result.addr_inv = addr_inv;
                        ir_rx_result.cmd = cmd;
                        ir_rx_result.cmd_inv = cmd_inv;
                        ir_rx_result.repeat = ir_rx_repeat_flag;
                        ir_rx_result.valid = 1;
                        ir_rx_new_data = 1;
                    }
                    else
                    {
                        ir_rx_result.valid = 0;
                    }

                    // 进入等待重复码状态
                    //ir_rx_state = IR_RX_WAIT_REPEAT;
										IR_RX_Reset();
                }
                else
                {
                    IR_RX_Reset();
                }
                break;

            case IR_RX_WAIT_REPEAT:
                // 检测到长低电平（>9ms），判定为重复码
                if (delta > NEC_REPEAT_MIN && delta < NEC_REPEAT_MAX)
                {
                    ir_rx_repeat_flag = 1;
                    ir_rx_result.repeat = 1;
                    ir_rx_result.valid = 1;
                    ir_rx_new_data = 1;
                    // 保持状态，继续等待下一个重复码或超时
                }
                else
                {
                    // 超时或无效信号，复位
                    IR_RX_Reset();
                }
                break;

            default:
                IR_RX_Reset();
                break;
        }
				read_result=ir_rx_result;
				rx_num++;
    }
}
void TIM4_IRQHandler(void) 
{ 
	IR_RX_TIM_IRQHandler(); 
}