


/* ====================头文件=====================================*/
#include "Up_Ctrl.h"
#include "Tester.h"

/* ==================全局变量======================================*/  
//舵机夹爪
PWM_Device_t servo_claw_l , servo_claw_r;

#define GRIP_CAN_GROUP CAN_GROUP_1
//水平RM电机
#define RM_H_ID 5
#define RM_H_Type 1 
Motor_Ctrl_Node RMmotor_H;
PID_Struct RM_H_Spd_Pid;
PID_Struct RM_H_angle_Pid;
//竖直RM电机
#define RM_V_ID 6
#define RM_V_Type 0 
Motor_Ctrl_Node RMmotor_V;
PID_Struct RM_V_Spd_Pid;
PID_Struct RM_V_angle_Pid;
//水平RM电机
#define RM_H2_ID 7
Motor_Ctrl_Node RMmotor_H2;
PID_Struct RM_H2_Spd_Pid;
PID_Struct RM_H2_angle_Pid;
//竖直RM电机
#define RM_V2_ID 8
Motor_Ctrl_Node RMmotor_V2;
PID_Struct RM_V2_Spd_Pid;
PID_Struct RM_V2_angle_Pid;

#define SPD_H	1000	//水平电机速度
#define TOR_AG_H 720	//水平电机容差角度

#define JDQ_PORT GPIOC
#define JDQ_PIN GPIO_Pin_4
#define JDQ_PORT2 GPIOC
#define JDQ_PIN2 GPIO_Pin_0



/* ================静态函数声明====================================*/
PID_Struct PID_Get_RM_H_Angle_Pid(void);


/* ================导出函数定义====================================*/

void JDQ_IO_Init()
{
	RCS_GPIO_Output_Init(JDQ_PORT,JDQ_PIN);
	RCS_GPIO_Output_Init(JDQ_PORT2,JDQ_PIN2);
	//JDQ_Disable(1);
	//JDQ_Disable(2);
}
void JDQ_Enable(uint8_t num)
{
	if(num==1)
		RCS_GPIO_Set(JDQ_PORT,JDQ_PIN);
	else
		RCS_GPIO_Set(JDQ_PORT2,JDQ_PIN2);
}
void JDQ_Disable(uint8_t num)
{
	if(num==1)
		RCS_GPIO_Reset(JDQ_PORT,JDQ_PIN);
	else
		RCS_GPIO_Reset(JDQ_PORT2,JDQ_PIN2);
}

void Suck_Init()
{
	Cylinder_Init(CY1_MAP);
}

void Suck_enable(uint8_t channel)
{
	Cylinder_SetBits(CY1_MAP,channel);
}

void Suck_disable(uint8_t channel)
{
	Cylinder_ResetBits(CY1_MAP,channel);
}

void Servo_Claw_Init()
{
	Servo_Init_MG996r(&servo_claw_l,TIMER1_MAP,2,180,28);
	Servo_Init_MG996r(&servo_claw_r,TIMER1_MAP,3,180,169);
}

void Servo_Claw_Ctrl(float angle_l,float angle_r)
{
	eva_angle(&servo_claw_l,angle_l);
	eva_angle(&servo_claw_r,angle_r);
}


void Grip_Pawl_Init()
{
	RMmotor_node_init(&RMmotor_H, RM_H_Type, GRIP_CAN_GROUP, RM_H_ID, &RM_H_Spd_Pid, &RM_H_angle_Pid);
	RMmotor_node_init(&RMmotor_V, RM_V_Type, GRIP_CAN_GROUP, RM_V_ID, &RM_V_Spd_Pid, &RM_V_angle_Pid);
	RMmotor_node_init(&RMmotor_H2, RM_H_Type, GRIP_CAN_GROUP, RM_H2_ID, &RM_H2_Spd_Pid, &RM_H2_angle_Pid);
	RMmotor_node_init(&RMmotor_V2, RM_V_Type, GRIP_CAN_GROUP, RM_V2_ID, &RM_V2_Spd_Pid, &RM_V2_angle_Pid);
	RM_H_angle_Pid=PID_Get_RM_H_Angle_Pid();//单独赋值PID
	//RM_H2_angle_Pid=PID_Get_RM_H_Angle_Pid();
	Motor_Init();		
	Motor_Init2();
}

//夹爪函数
void Grip_Pawl_Ctrl(float v_spd,float h_spd,float v_spd2,float h_spd2)
{
	MotorNode_Update_Spd(v_spd,&RMmotor_V);
	MotorNode_Update_Spd(h_spd,&RMmotor_H);
	MotorNode_Update_Spd(v_spd2,&RMmotor_V2);
	MotorNode_Update_Spd(h_spd2,&RMmotor_H2);
	//MotorNode_Update_AngleEasy(tar_angle,SPD_H,TOR_AG_H,&RMmotor_H);
	MotorList_Excute(GRIP_CAN_GROUP);
}

/* ================静态函数定义====================================*/
//水平电机的PID
PID_Struct PID_Get_RM_H_Angle_Pid(void)
{
	PID_Struct angle_pid;
	angle_pid.P = 40;
	angle_pid.I = 0;
	angle_pid.D = 40;
	angle_pid.Last_Error = 0;			
	angle_pid.Limit_Output = 1500;  	
	angle_pid.Limit_Integral = LIMIT_ERR; 
	angle_pid.Integral = 0; 			
	return angle_pid;
}

