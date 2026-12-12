#include "motor_bus.h"
#include "Tester.h"
//distance3代表y方向激光测距机构
//distance4代表x方向激光测距机构，特别的注意99及100状态中返回原状态的条件限幅要大于进入限幅
#define MAX_ANGLE_DM2 90 //角度范围
//#define MAX_ANGLE_DM1 1800
#define MAX_ANGLE_42 9000 //正负角度范围
#define MAX_ANGLE_RM 75000.0f //夹爪水平角度范围

#define MAX_ANGLE_SERVO 270.0f //初始化最大角度
#define ORIGIN_ANGLE_SERVO 0.0f //初始角度

#define DM_SPD1 2.0f
#define DM_SPD2 2.0f

#define GRAB_SPD 8000.0f


//float RM_H_Angle = 0.0f;
float RM_V_Spd = 0;
float RM_V_Spd2 = 0;
float RM_H_Spd = 0.0f;
float RM_H_Spd2 = 0.0f;

float servo_angle_l=28,servo_angle_r=169;
float dm_angle[2];
int32_t step42_angle=0.0f;
void remote_ctrl()
{
	
	float remote_speedx;
	float remote_speedy;
	float remote_speedz;
	float speedxy;
	float speedz;
	
	if(uart_sbus_data[7]==992)//底盘+红外（中间）
	{
		speedxy=400*uart_sbus_data[9]/1792;
		//speedz=200*uart_sbus_data[8]/1792;
		//底盘
		//y方向速度
		if(uart_sbus_data[1] > 1600)
		{
				remote_speedy=speedxy;
		}
		else if(uart_sbus_data[1] < 500)
		{
				remote_speedy=-speedxy;
		}
		else 
		{
			remote_speedy=0;
		}
		//x方向速度
		if(uart_sbus_data[3] > 1600)
		{
				remote_speedx=speedxy;
		}
		else if(uart_sbus_data[3] < 500)
		{
				remote_speedx=-speedxy;
		}
		else 
		{
			remote_speedx=0;
		}
		//角速度
		if(uart_sbus_data[0] > 1600)
		{
			remote_speedz=-150;
		}
		else if(uart_sbus_data[0] < 500)
		{
			remote_speedz=150;
		}
		else 
		{
			remote_speedz=0;
		}
	}
	else
	{
		remote_speedx=0;
		remote_speedy=0;
		remote_speedz=0;
	}
	//dm_angle[Motor1]=MAX_ANGLE*(uart_sbus_data[7]-192)/1600;
	
	
	
	if(uart_sbus_data[7]<200 && uart_sbus_data[7]>0)//对接（上拨）
	{
		dm_angle[Motor2]=MAX_ANGLE_DM2*(uart_sbus_data[8]-192)/1600;
		
		if(uart_sbus_data[2]>1600)
		{
			step42_angle=600;
		}
		else if(uart_sbus_data[2]<200)
		{
			step42_angle=-600;
		}
		else
		{
			step42_angle=0;
		}
		
		if(uart_sbus_data[5]>1700)//闭合(下拨)
		{
			servo_angle_l=73;
			servo_angle_r=120;	
		}
		else if(uart_sbus_data[5]<200)//张开（上拨）
		{
			servo_angle_l=28;
			servo_angle_r=169;
		}		
	}
	else
	{
		step42_angle=0;
	}
	
	
	
	if(uart_sbus_data[7] > 1700)//夹取（下拨）
	{
		//竖直
		//右摇杆
		if(uart_sbus_data[2]>1600)//上
		{	
			RM_V_Spd2=1000.0f;
		}
		else if(uart_sbus_data[2]<400)//下
		{
			RM_V_Spd2=-1000.0f;
		}
		else 
		{
			RM_V_Spd2=0.0f;
		}
		//左摇杆
		if(uart_sbus_data[1]>1600)//上
		{	
			RM_V_Spd=-1000.0f;
		}
		else if(uart_sbus_data[1]<400)//下
		{
			RM_V_Spd=1000.0f;
		}
		else 
		{
			RM_V_Spd=0.0f;
		}
		
		//水平
		//RM_H_Angle = -((float)(uart_sbus_data[8] - 192) * MAX_ANGLE_RM) / 1600.0f;
		//右摇杆
		if(uart_sbus_data[0]>1600)//右（前移）
		{	
			RM_H_Spd2=GRAB_SPD;
		}
		else if(uart_sbus_data[0]<200)//左（后移）
		{
			RM_H_Spd2=-GRAB_SPD;
		}
		else 
		{
			RM_H_Spd2=0.0f;
		}
		//左摇杆
		if(uart_sbus_data[3]<200)//左（前移）
		{	
			RM_H_Spd=-GRAB_SPD;
		}
		else if(uart_sbus_data[3]>1600)//右（后移）
		{
			RM_H_Spd=GRAB_SPD;
		}
		else 
		{
			RM_H_Spd=0.0f;
		}
		
		if(uart_sbus_data[5]<400)//上拨
		{
			JDQ_Disable(2);
		}
		else
		{
			JDQ_Enable(2);
		}
		
		if(uart_sbus_data[6]<400)//上拨
		{
			JDQ_Disable(1);
		}
		else
		{
			JDQ_Enable(1);
		}
		
	}
	else
	{
		RM_V_Spd=0;
		RM_V_Spd2=0;
		RM_H_Spd=0;
		RM_H_Spd2=0;
	}
	
//	if(uart_sbus_data[7]<200)
//	{
//		dm_angle[Motor1]=-1800;
//	}
//	else
//	{
//		dm_angle[Motor1]=0;
//	}
	
	
	
	//dm_mit_ctrl_angle(Motor1,-dm_angle[Motor1],DM_SPD1);
	dm_angle_ctrl(Motor2,-dm_angle[Motor2],DM_SPD2);
	Grip_Pawl_Ctrl(RM_V_Spd,RM_H_Spd,RM_V_Spd2,RM_H_Spd2);
	//Stepper_Move(step42_angle);
	Stepper_Move_Start(step42_angle);
	Servo_Claw_Ctrl(servo_angle_l,servo_angle_r);	
	BaseMove_P2P(remote_speedx,remote_speedy,remote_speedz);
}

void claw_test()
{
	servo_angle_l=uart_sbus_data[8]*180/1792;
	servo_angle_r=uart_sbus_data[9]*180/1792;
	Servo_Claw_Ctrl(servo_angle_l,servo_angle_r);	
}


static uint8_t NEC_tx_addr = 0x11;
uint8_t NEC_tx_cmd=0x00,send_enable=0;
void NEC_Remote_TX()
{
	NEC_tx_cmd=0x00;
	send_enable=0;
	if(uart_sbus_data[6] > 1700)//下拨
	{
		NEC_tx_cmd |= (0<<0);
	}
	else	
	{
		NEC_tx_cmd |= (1<<0);
	}
	
	if(uart_sbus_data[5] > 1700)//下拨
	{
		NEC_tx_cmd |= (0<<1);
	}
	else	
	{
		NEC_tx_cmd |= (1<<1);
	}
	
	if(uart_sbus_data[4] > 1700)//下拨
	{
		NEC_tx_cmd |= (0<<2);
		send_enable=1;
	}
	else	if(uart_sbus_data[4] < 200)
	{
		NEC_tx_cmd |= (1<<2);
		send_enable=1;
	}
		if(IR_Is_TxBusy()==0)
		{
			if(send_enable)
			{
				IR_Send_Packet(0x11,NEC_tx_cmd);
			}
		}
}

int read_io;
void JDQ_TEST()
{
	if(uart_sbus_data[2]>1600)//上
	{	
		JDQ_Enable(1);
	}
	else
	{
		JDQ_Disable(1);
	}
	
	if(uart_sbus_data[5] > 1700)//下拨
	{
		Suck_disable(1);
	}
	else
	{
		Suck_enable(1);
	}
	if(uart_sbus_data[6] > 1700)//下拨
	{
		Suck_disable(3);
	}
	else
	{
		Suck_enable(3);
	}
	read_io=RCS_GPIO_Read(GPIOE,GPIO_Pin_5);
}


/*===================电机测试===================================*/
//电机节点及其宏定义（若要测试多个电机请自行添加）


#define Test_CAN_GROUP MOTOR_BUS_GROUP

#define Test1_ID 1
#define Test1_Type 1 
Motor_Ctrl_Node RMmotor_Test1;
PID_Struct Test1_Spd_Pid;
PID_Struct Test1_angle_Pid;

#define Test2_ID 2
#define Test2_Type 1 
Motor_Ctrl_Node RMmotor_Test2;
PID_Struct Test2_Spd_Pid;
PID_Struct Test2_angle_Pid;

#define Test3_ID 3
#define Test3_Type 1 
Motor_Ctrl_Node RMmotor_Test3;
PID_Struct Test3_Spd_Pid;
PID_Struct Test3_angle_Pid;

#define Test4_ID 4
#define Test4_Type 1 
Motor_Ctrl_Node RMmotor_Test4;
PID_Struct Test4_Spd_Pid;
PID_Struct Test4_angle_Pid;

/**
 * @name:RMmotor_node_init
 * @brief:电机节点初始化整合
 * @param:Motor_Ctrl_Node* node  需要被配置成RM电调的电机节点
 * @param:uint8_t motor_type		 电机类型(2006为1，3508为0)
 * @param:uint8_t CAN_Group      填入CAN_GROUP_x
 * @param:uint8_t ID             电调ID,请配置成1~8
 * @param PID_Struct* Spd_Pid		 速度PID
 * @param PID_Struct* Angle_Pid	 角度PID
*/
void RMmotor_node_init(Motor_Ctrl_Node* node, uint8_t motor_type, uint8_t CAN_Group, uint8_t ID, PID_Struct* Spd_Pid, PID_Struct* Angle_Pid)
{
	node->Motor_Type=motor_type;
	//根据电机类型初始化电机节点，配置速度环角度环
	if(motor_type==1)
	{
		MotorNode_Init_C610(CAN_Group,ID,node);
		*Spd_Pid=PID_Get_RM2006_Speed_Pid();	
	}
	else
	{
		MotorNode_Init_C620(CAN_Group,ID,node);
		*Spd_Pid=PID_Get_RM3508_Speed_Pid();
	}
	*Angle_Pid=PID_Get_RM3508_Angle_Pid();
	//将速度环角度环加入节点，并将电机节点加入CAN总线
	MotorNode_Add_SpeedPid(node,Spd_Pid);
	MotorNode_Add_AnglePid(node,Angle_Pid);
	MotorNode_Add(CAN_Group,node);
}


//初始化封装
void RMmotor_node_easy_init()
{
	RMmotor_node_init(&RMmotor_Test1, Test1_Type, Test_CAN_GROUP, Test1_ID, &Test1_Spd_Pid, &Test1_angle_Pid);
	RMmotor_node_init(&RMmotor_Test2, Test2_Type, Test_CAN_GROUP, Test2_ID, &Test2_Spd_Pid, &Test2_angle_Pid);
	RMmotor_node_init(&RMmotor_Test3, Test3_Type, Test_CAN_GROUP, Test3_ID, &Test3_Spd_Pid, &Test3_angle_Pid);
	RMmotor_node_init(&RMmotor_Test4, Test4_Type, Test_CAN_GROUP, Test4_ID, &Test4_Spd_Pid, &Test4_angle_Pid);
	//初始化RM电机（留意其他地方有没有调用，避免重复调用，先初始化can1再初始化can2，can2无法单独初始化）
	MOTOR_CAN_INIT();// selected motor bus	
}

#define Test_Spd 1500.0f  //测试电机速度，自行修改
//电机控制测试函数（若要控制多个电机的速度和角度，同一个CAN只需调用一次MotorList_Excute）
void RMmotor_Test_Spd()
{
	MotorNode_Update_Spd(Test_Spd,&RMmotor_Test1);
	MotorNode_Update_Spd(Test_Spd,&RMmotor_Test2);
	MotorNode_Update_Spd(Test_Spd,&RMmotor_Test3);
	MotorNode_Update_Spd(Test_Spd,&RMmotor_Test4);
	//执行电机列表
	MotorList_Excute(Test_CAN_GROUP);
}
#define Test_Angle -1800.0f  //测试电机角度

void RMmotor_Test_Angle()
{
	MotorNode_Update_Angle(Test_Angle,&RMmotor_Test1);
	MotorNode_Update_Angle(Test_Angle,&RMmotor_Test2);
	MotorNode_Update_Angle(Test_Angle,&RMmotor_Test3);
	MotorNode_Update_Angle(Test_Angle,&RMmotor_Test4);
	//执行电机列表
	MotorList_Excute(Test_CAN_GROUP);
}



/*===================舵机测试===================================*/
PWM_Device_t Servo_Test0;
PWM_Device_t Servo_Test2;
PWM_Device_t Servo_Test3;
PWM_Device_t Servo_Test4;

void Servo_Test_Init()
{
	//自行选择对应端口
	Servo_Init_MG996r(&Servo_Test0,TIMER3_MAP,1,270,ORIGIN_ANGLE_SERVO);
	Servo_Init_MG996r(&Servo_Test2,TIMER3_MAP,0,270,ORIGIN_ANGLE_SERVO);
	Servo_Init_MG996r(&Servo_Test3,TIMER3_MAP,3,180,ORIGIN_ANGLE_SERVO);
	Servo_Init_MG996r(&Servo_Test4,TIMER3_MAP,2,270,ORIGIN_ANGLE_SERVO);
}

void Servo_Test_ctrl(float angle)
{
	eva_angle(&Servo_Test0,angle);
	eva_angle(&Servo_Test2,angle);
	eva_angle(&Servo_Test3,angle);
	eva_angle(&Servo_Test4,angle);

	
}