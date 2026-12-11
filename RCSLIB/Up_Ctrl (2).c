


/* ====================头文件=====================================*/
#include "Up_Ctrl.h"


/* ==================全局变量======================================*/
//命名自下而上
PWM_Device_t	servo_pos_z;  //云台转向    
PWM_Device_t 	servo_pos_y;    //底座舵机     
PWM_Device_t 	servo_pos_x;  //前后移动舵机  
PWM_Device_t 	servo_pos_m;  //微调舵机
PWM_Device_t 	servo_spd_claw;   //夹爪舵机       

PID_Struct vision_x_pid=
{
.P = 0.4f,                // X 方向比例系数
.I = 0.0f,                // X 方向积分系数
.D = 0.0f,                // X 方向微分系数
.Last_Error = 0.0f,       // 初始误差
.Limit_Output = 500.0f,   // X 方向输出上限
.Limit_Integral = LIMIT_ERR, // X 方向积分上限
.Integral = 0          // 初始积分值
};


PID_Struct vision_z_pid=
{
.P = -0.3f,                // X 方向比例系数
.I = 0.0f,                // X 方向积分系数
.D = 0.0f,                // X 方向微分系数
.Last_Error = 0.0f,       // 初始误差
.Limit_Output = 500.0f,   // X 方向输出上限
.Limit_Integral = LIMIT_ERR, // X 方向积分上限
.Integral = 0          // 初始积分值
};





/* ================静态函数声明====================================*/
int Upctrl_ServoBasic(float angle_z,float pos_x,float pos_y,float pos_m,float force_claw);


/* ================导出函数定义====================================*/

/***********
*@name: Upctrl_Init
*@brief:上层机构初始化
************/
void Upctrl_Init(void)
{
	
	//硬件初始化
	Vision_Init(USART1_MAP);
	STP23_Init(USART2_MAP,USART4_MAP);
	
	Servo_Init_MG996r(&servo_spd_claw,TIMER2_MAP,0,180.0f,90);//PB 10 夹爪（0号口）（90完全夹紧）
	Servo_Init_MG996r(&servo_pos_y,TIMER2_MAP,1,180.0f,90);//PB11 （1号口）
	Servo_Init_MG996r(&servo_pos_x,TIMER2_MAP,3,180.0f,90);//云台（3号口）
	Servo_Init_MG996r(&servo_pos_z,TIMER2_MAP,2,360.0f,180);//2号口
//	//软件初始化
	
}

//pwm版舵机初始化
void myServo_Init()
{
	PWMInit(TIM2,3,GPIOB,GPIO_Pin_10,84000,50);
	PWMInit(TIM2,4,GPIOB,GPIO_Pin_11,84000,50);
	//PWMInit(TIM10,1,GPIOB,GPIO_Pin_8,84000,50);
	PWMInit(TIM12,1,GPIOB,GPIO_Pin_15,84000,50);
	PWMInit(TIM12,2,GPIOB,GPIO_Pin_14,84000,50);
	
}
//pwm直接控制舵机(用于测试)
void Servo_position(uint8_t num)
{
	float percent=0.02300;
	if (num == 0) percent=0.075000;//中位
	if (num == 1) percent=0.028000;//接近最小
	if (num == 2) percent=0.066000;//
	if (num == 3) percent=0.123000;//接近最大
	PWMOutput(TIM2,3,percent);
	PWMOutput(TIM2,4,percent);
	PWMOutput(TIM12,1,percent);
	PWMOutput(TIM12,2,percent);
}

void Eva_Test(float force_claw,float pos_y,float pos_x,float angle_z,float pos_m)
{
	eva_angle(&servo_spd_claw,force_claw);//0
	eva_angle(&servo_pos_y,pos_y);//1	
	eva_angle(&servo_pos_x,pos_x);//2
	eva_angle(&servo_pos_z,angle_z);//3
	eva_angle(&servo_pos_m,pos_m);//4
}
void UpCtrl_Servo_Ctrl(float force_claw)
{
	Servo_Ctrl(&servo_spd_claw,force_claw);
}
//高内聚：某个模块的所有功能都能通过调用函数实现，无需依赖任何全局变量
//高内聚有助于降低代码复杂度，只要函数架构设计得好，任何逻辑bug都能一眼看出来
/**
*@name: Upctrl_ServoBasic
*@brief:控制舵机将爪子伸出
*@param:angle_z   |INPUT |云台旋转角
*@param:pos_x     |INPUT |爪子前后移动,前往哪个坐标
*@param:pos_y     |INPUT |爪子上下移动,前往哪个坐标
*@param:force_claw|INPUT |夹爪施加的力
*@reval:int       |OUTPUT|开环估计机械臂末端是否抵达位置（不包含夹爪开合）
*@tips: 当加减速抵达目标输出时，视为抵达位置
**/
int Upctrl_ServoBasic(float angle_z,float pos_x,float pos_y,float pos_m,float force_claw)
{
	static uint8_t arrival_state = 0;
	uint8_t reval_flag[4];
	
	switch(arrival_state)
	{
		//CASE0:正在舵机加减速
		case 0:
			//状态函数：舵机加减速前往目标位置
			reval_flag[0]=eva_angle(&servo_pos_z,angle_z);
			reval_flag[1]=eva_angle(&servo_pos_y,pos_y);
			reval_flag[2]=eva_angle(&servo_pos_x,pos_x);
		  reval_flag[3]=eva_angle(&servo_pos_m,pos_m);
			eva_angle(&servo_spd_claw,force_claw);

		 
			//转移条件：抵达位置
			if (reval_flag[0] && reval_flag[1] && reval_flag[2]&&reval_flag[3])
			{
				arrival_state=1;
			}
			return 0;
		break;
		
		//CASE1:等待舵机减速
		case 1:
			//状态函数：舵机加减速前往目标位置
			reval_flag[0]=eva_angle(&servo_pos_z,angle_z);
			reval_flag[1]=eva_angle(&servo_pos_y,pos_y);
			reval_flag[2]=eva_angle(&servo_pos_x,pos_x);
		  reval_flag[3]=eva_angle(&servo_pos_m,pos_m);
			eva_angle(&servo_spd_claw,force_claw);
		
			//转移条件：未抵达位置
			if (!((reval_flag[0] && reval_flag[1] && reval_flag[2]&&reval_flag[3])))
			{
				arrival_state=0;
			}
			else
			{
				return 1;
			}
		break;
	}
}

/***********
*@name: Upctrl_VisionPick
*@brief:视觉闭环捡球
*@param: target_x|INPUT |
*@param: target_y|INPUT |
*@reval: int     |OUTPUT|
*@tips: 
*@usage:
************/
 uint8_t state_vision_pick;
int Upctrl_VisionPick(float target_x,float target_y)
{
	#define ARRIVE_ZERO 3.0f
	
	switch(state_vision_pick)
	{
		//视野中有目标物
		case 0:
			//状态函数：闭环PID
			float x_diff = PID_Normal_Ctrl(target_x,Vision_Get_X(),&vision_x_pid);//x是前后伸缩
			float z_diff = PID_Normal_Ctrl(target_y,Vision_Get_Y(),&vision_z_pid);//z是云台旋转
		  if(servo_pos_x.Servo_angle+x_diff>160.0f)
				Upctrl_ServoBasic(servo_pos_z.Servo_angle+z_diff,150.0f,servo_pos_y.Servo_angle,servo_pos_m.Servo_angle,90.0f);
			else
				Upctrl_ServoBasic(servo_pos_z.Servo_angle+z_diff,servo_pos_x.Servo_angle+x_diff,servo_pos_y.Servo_angle,servo_pos_m.Servo_angle,90.0f);
			//转移条件：视野中没有目标物块
			if (Vision_Is_Available() == 0)
			{
				state_vision_pick = 1;
			}
				
		
		break;
		
		//视野中没有目标物
		case 1:
			//状态函数：机械臂不动
			Upctrl_ServoBasic(servo_pos_z.Servo_angle,100.f,90.f,90.0f,90.0f);
		
			//转移条件：视野中有目标物块
			if (Vision_Is_Available() == 1)
			{
				state_vision_pick = 0;
			}
		break;
	}
	
	if ((fabsf(target_x - Vision_Get_X()) <= ARRIVE_ZERO) && (fabsf(target_y - Vision_Get_Y()) <= ARRIVE_ZERO))
	{
		return 1;
	}
	return 0;
}
//控制机械臂抬起和放下
void UpCtrl_Servo_UpCtrl(float _angleup1,float _angleup2,float _angleup3,float _angleup4,float _angleget,int vision_test)
{
	if(vision_test==1)	eva_angle(&servo_pos_y,_angleup1);
	else if(vision_test==2)	eva_angle(&servo_pos_y,_angleup2);
	else if(vision_test==3)	eva_angle(&servo_pos_y,_angleup3);
	else if(vision_test==4)	eva_angle(&servo_pos_y,_angleup4);
	eva_angle(&servo_spd_claw,_angleget);
}


/* ================静态函数定义====================================*/


