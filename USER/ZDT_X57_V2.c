#include "ZDT_X57_V2.h"

// 全局变量定义
static volatile uint32_t pulse_count = 0;
static volatile uint32_t target_pulses = 0;
static volatile uint8_t moving_flag = 0;

/**
  * @brief  简单延时函数
  */
void Delay_ms(uint32_t ms)
{
    for(volatile uint32_t i = 0; i < ms * 4000; i++) {
        __NOP();
    }
}

/**
  * @brief  步进电机运动并返回状态
  * @param  angle: 旋转角度（度），正数为正转，负数为反转
  * @param  speed_rpm: 旋转速度（转/分钟）
  * @retval 1: 完成, 0: 未完成
  */
uint8_t ZDT_test(int32_t angle, uint32_t speed_rpm)
{
        ZDT_Move(angle,speed_rpm);
        if(ZDT_IsMoving==0)
        {
            return 1;
        }
}


/**
  * @brief  步进电机初始化
  * @note   引脚分配：PA5->EN, PA6->Stp, PA7->Dir
  */
void ZDT_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    
    // 使能时钟
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE); // 使用TIM3，因为PA6是TIM3_CH1
    
    // 配置GPIO引脚
    GPIO_InitStructure.GPIO_Pin = EN_PIN | STP_PIN | DIR_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    
    // 配置PA6为TIM3_CH1的复用功能（脉冲输出）
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource6, GPIO_AF_TIM3);
    
    // 重新配置PA6为复用功能输出
    GPIO_InitStructure.GPIO_Pin = STP_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    
    // 初始化状态
    GPIO_SetBits(GPIOA, EN_PIN);     // 使能电机
    GPIO_ResetBits(GPIOA, DIR_PIN);  // 默认方向
    
    // 配置定时器TIM3用于脉冲生成（PA6 = TIM3_CH1）
    TIM_TimeBaseStructure.TIM_Prescaler = 83;        // 84MHz/84 = 1MHz
    TIM_TimeBaseStructure.TIM_Period = 999;          // 自动重载值
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;//向上计数
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);
    
    // 配置PWM输出（50%占空比）
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;//cnt<CCR时为有效电平
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 500;            // 50%占空比
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;//有效电平为高电平
    TIM_OC1Init(TIM3, &TIM_OCInitStructure);
    
    // 使能定时器中断
    TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);
    
    // 配置NVIC
    NVIC_InitStructure.NVIC_IRQChannel = TIM3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/**
  * @brief  控制步进电机运动
  * @param  angle: 旋转角度（度），正数为正转，负数为反转
  * @param  speed_rpm: 旋转速度（转/分钟）
  */
void ZDT_Move(int32_t angle, uint32_t speed_rpm)
{
    if(moving_flag) return;  // 如果正在运动，则忽略新命令
    
    if(angle >= 0) {
    GPIO_ResetBits(GPIOA, DIR_PIN);   // 正转：DIR低电平
} else {
    GPIO_SetBits(GPIOA, DIR_PIN);     // 反转：DIR高电平
    angle = -angle;  // 取绝对值计算脉冲数
}
    
    // 计算脉冲数和频率
    target_pulses = (uint32_t)((float)angle / 360.0f * PPR);
    if(target_pulses == 0) return;  // 角度为0则不运动
    
    uint32_t pulse_freq = (speed_rpm * PPR) / 60;
    
    // 限制频率范围（1Hz - 160kHz）
    if(pulse_freq > MAX_FREQ) pulse_freq = MAX_FREQ;
    if(pulse_freq < 1) pulse_freq = 1;
    
    // 设置定时器频率（1MHz定时器时钟）
    uint32_t arr_value = (1000000 / pulse_freq) - 1;
    TIM_SetAutoreload(TIM3, arr_value);
    TIM_SetCompare1(TIM3, arr_value / 2);
    
    // 启动运动
    TIM_SetCounter(TIM3, 0);
    pulse_count = 0;
    moving_flag = 1;
    TIM_Cmd(TIM3, ENABLE);
}

/**
  * @brief  立即停止步进电机
  */
void ZDT_Stop(void)
{
    TIM_Cmd(TIM3, DISABLE);
    moving_flag = 0;
}

/**
  * @brief  查询电机运动状态
  * @retval 1: 正在运动, 0: 停止状态
  */
uint8_t ZDT_IsMoving(void)
{
    return moving_flag;
}

/**
  * @brief  TIM3中断服务函数（脉冲计数）
  * @note   此处采用TIM3计时器，中断函数为自行编写，bsp_int表中已经注释原始版本
  */
/*
void TIM3_IRQHandler(void)
{
    if(TIM_GetITStatus(TIM3, TIM_IT_Update) != RESET) {
        TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
        
        pulse_count++;
        if(pulse_count >= target_pulses) {
            ZDT_Stop();  // 达到目标脉冲数，停止运动
        }
    }
}
*/