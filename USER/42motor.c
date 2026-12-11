#include "42motor.h"
/**
* @brief:     42步进电机驱动
**/

// ================= 电机结构体 =================
// 电机状态变量
typedef struct {
    int32_t position;       // 当前位置(步)
    uint32_t speed;         // 当前速度(us/步)
    uint8_t direction;      // 方向：0=顺时针，1=逆时针
    uint8_t is_moving;      // 是否在运动
    uint8_t enabled;        // 是否使能
		uint8_t started;        //是否已经输出控制指令
} StepMotor_t;

StepMotor_t step_motor = {
    .position = 0,
    .speed = 360,   //每分钟转的圈数
    .direction = 0,
    .is_moving = 0,
    .enabled = 0
};

// ================= 初始化函数 =================
void Stepper_Pin_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    
    // 使能GPIO时钟
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
		RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE); // 使用TIM3，因为PA6是TIM3_CH1
    
    //一次性配置引脚
		GPIO_InitStructure.GPIO_Pin = MOTOR_ENA_PIN | MOTOR_DIR_PIN | MOTOR_PUL_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
		GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(MOTOR_ENA_PORT, &GPIO_InitStructure);    
	
		GPIO_PinAFConfig(MOTOR_PUL_PORT, MOTOR_PUL_PINSOURCE, MOTOR_PUL_AF_TIM);
	
		GPIO_InitStructure.GPIO_Pin = MOTOR_PUL_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_Init(GPIOA, &GPIO_InitStructure);	
}

void Stepper_TIM_Init(void)
{
		TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
	
	// 配置定时器TIM3用于脉冲生成（PA6 = TIM3_CH1）
    TIM_TimeBaseStructure.TIM_Prescaler = 83;        // 84MHz/84 = 1MHz
    TIM_TimeBaseStructure.TIM_Period = 999;          // 自动重载值（ARR）
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;//采样时钟 = 计数器时钟÷1(此参数对pwm无影响)
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;//向上计数
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);
    
    // 配置PWM输出（50%占空比）
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;//cnt<CCR时为有效电平（输出比较）
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 500;            // 50%占空比（CCR）
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;//有效电平为高电平
    TIM_OC1Init(TIM3, &TIM_OCInitStructure);
    
    // 使能定时器中断
    TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);
    
    // 配置NVIC
    NVIC_InitStructure.NVIC_IRQChannel = TIM3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;//抢占优先级
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;//子优先级
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
	
}

void Stepper_Init(void)
{
	Stepper_Pin_Init();
	Stepper_Enable();
	Stepper_SetDirection(0);
	Stepper_TIM_Init();
}

// ================= 使能设置 =================
void Stepper_Enable(void)
{
    MOTOR_ENA_LOW;      // 使能电机
    step_motor.enabled = 1;
    delay_ms(10);       // 等待驱动器稳定
}

void Stepper_Disable(void)
{
    MOTOR_ENA_HIGH;     // 禁用电机
    step_motor.enabled = 0;
}

// ================= 方向设置=================
void Stepper_SetDirection(uint8_t dir)
{
    step_motor.direction = dir;
    if (dir == 0) {
        MOTOR_DIR_LOW;  // 顺时针
				step_motor.direction=0;
    } else {
        MOTOR_DIR_HIGH; // 逆时针
				step_motor.direction=1;
    }
		delay_ms(10); 
}

// ================= 控制函数=================
 uint32_t target_pulses = 0;//转到目标角度需要的脉冲数
 uint32_t pulse_count = 0;//已经输出的脉冲数

//停止电机
void Stepper_Stop()
{
	  TIM_Cmd(TIM3, DISABLE);
    step_motor.is_moving = 0;
}

/**
 * @name:Stepper_Move_Start
 * @brief:步进电机转动相对角度
 * @param:angle 相对角度
 * @tips:不能放循环里重复调用
*/
void Stepper_Move_Start(int32_t angle)
{
	if(step_motor.is_moving)	
		return;
	
	if(angle>=0)
		Stepper_SetDirection(0);
	else
	{
		Stepper_SetDirection(1);
		angle=-angle;
	}
	
	//角度转脉冲数
	target_pulses = (uint32_t)((float)angle / 360.0f * SPR);
  if(target_pulses == 0) return;  // 角度为0则不运动
	
	uint32_t pulse_freq = (step_motor.speed * SPR) / 60;//每秒的脉冲数
	
	 uint32_t arr_value = (1000000 / pulse_freq) - 1;
   TIM_SetAutoreload(TIM3, arr_value);
   TIM_SetCompare1(TIM3, arr_value / 2);//50%占空比
	
	// 启动运动
    TIM_SetCounter(TIM3, 0);//计数器清零
		pulse_count = 0;
    step_motor.is_moving = 1;
    TIM_Cmd(TIM3, ENABLE);//使能定时器
}


/**
 * @name:Stepper_Move
 * @brief:步进电机转动绝对角度
 * @param:angle 绝对角度
 * @tips:一般情况使用这个
*/
int32_t opt_angle;
int32_t cur_angle;
uint8_t Stepper_Move(int32_t tar_angle)
{
	cur_angle=(int32_t)((float)step_motor.position*360.0f/SPR);
	opt_angle=tar_angle-cur_angle;

	Stepper_Move_Start(opt_angle);
	
	if(opt_angle==0)
		return 1;
}


// ================= 中断服务=================

void Stepper_IRQHandler(void)
{
    if(TIM_GetITStatus(TIM3, TIM_IT_Update) != RESET) {
        TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
        
        pulse_count++;
			
				if(step_motor.direction==0)
					step_motor.position++;
				else if(step_motor.direction==1)
					step_motor.position--;
				
        if(pulse_count >= target_pulses) {
            Stepper_Stop();  // 达到目标脉冲数，停止运动
        }
    }
}

void TIM3_IRQHandler(void)
{
	Stepper_IRQHandler();
}
