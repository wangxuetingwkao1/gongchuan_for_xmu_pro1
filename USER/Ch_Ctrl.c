#include "motor_bus.h"
#include "Ch_Ctrl.h"

//2006����ڵ㣨�����ڲ��ԣ�
#define RM2006_Test_CAN_GROUP       MOTOR_BUS_GROUP

#define RM2006_Test1_CAN_ID        1
#define RM2006_Test2_CAN_ID        2
#define RM2006_Test3_CAN_ID        3
#define RM2006_Test4_CAN_ID        4

Motor_Ctrl_Node RM2006_Test1;
Motor_Ctrl_Node RM2006_Test2;
Motor_Ctrl_Node RM2006_Test3;
Motor_Ctrl_Node RM2006_Test4;
//�ٶ�PID
PID_Struct RM2006_Test1_Spd_Pid;
PID_Struct RM2006_Test2_Spd_Pid;
PID_Struct RM2006_Test3_Spd_Pid;
PID_Struct RM2006_Test4_Spd_Pid;

PID_Struct RM2006_Test2_angle_Pid;
PID_Struct RM2006_Test3_angle_Pid;

// ��ʼ������PID ���ƽṹ��
	DacePID_Struct dace_pid_X = 
{
    .pid = 
	 {
        .P = 40.0f,                // X �������ϵ��
        .I = 0.0f,                // X �������ϵ��
        .D = 20.0f,                // X ����΢��ϵ��
        .Last_Error = 0.0f,       // ��ʼ���
        .Limit_Output = 3000.0f,   // X �����������
        .Limit_Integral = LIMIT_ERR, // X �����������
        .Integral = 0          // ��ʼ����ֵ
    },
    .max_acce = 5.0f,            // X ���������ٶ�
    .max_dcce = 5.0f,            // X ���������ٶ�
    .dead_zone = 0.0f,            // X ����������Χ
    .last_output = 0.0f,          // ��ʼ���ֵ
    .last_direction = 0           // ��ʼ����
};

// ���Ƶس�ʼ�� Y ���� PID ���ƽṹ��
	DacePID_Struct dace_pid_Y = 
{
    .pid = 
	 {
        .P = 40.0f,                // X �������ϵ��
        .I = 0.0f,                // X �������ϵ��
        .D = 20.0f,                // X ����΢��ϵ��
        .Last_Error = 0.0f,       // ��ʼ���
        .Limit_Output = 3000.0f,   // X �����������
        .Limit_Integral = LIMIT_ERR, // X �����������
        .Integral = 0          // ��ʼ����ֵ
    },
    .max_acce = 5.0f,            // X ���������ٶ�
    .max_dcce = 5.0f,            // X ���������ٶ�
    .dead_zone = 0.0f,            // X ����������Χ
    .last_output = 0.0f,          // ��ʼ���ֵ

};

DacePID_Struct dace_pid_Z = 
{
    .pid = 
	 {
        .P = 20.0f,                // X �������ϵ��
        .I = 0.0f,                // X �������ϵ��
        .D = 0.0f,                // X ����΢��ϵ��
        .Last_Error = 0.0f,       // ��ʼ���
        .Limit_Output = 700.0f,   // X �����������
        .Limit_Integral = LIMIT_ERR, // X �����������
        .Integral = 0          // ��ʼ����ֵ
    },
    .max_acce = 10.0f,            // X ���������ٶ�
    .max_dcce = 800.0f,            // X ���������ٶ�
    .dead_zone = 0.0f,            // X ����������Χ
    .last_output = 0.0f,          // ��ʼ���ֵ
    .last_direction = 0           // ��ʼ����
};


// ��ʼ������PID ���ƽṹ��
	DacePID_Struct dace_pid_X2 = 
{
    .pid = 
	 {
        .P = 20.0f,                // X �������ϵ��
        .I = 0.0f,                // X �������ϵ��
        .D = 20.0f,                // X ����΢��ϵ��
        .Last_Error = 0.0f,       // ��ʼ���
        .Limit_Output = 1000.0f,   // X �����������
        .Limit_Integral = LIMIT_ERR, // X �����������
        .Integral = 0          // ��ʼ����ֵ
    },
    .max_acce = 5.0f,            // X ���������ٶ�
    .max_dcce = 5.0f,            // X ���������ٶ�
    .dead_zone = 0.0f,            // X ����������Χ
    .last_output = 0.0f,          // ��ʼ���ֵ
    .last_direction = 0           // ��ʼ����
};

// ���Ƶس�ʼ�� Y ���� PID ���ƽṹ��
	DacePID_Struct dace_pid_Y2 = 
{
    .pid = 
	 {
        .P = 20.0f,                // X �������ϵ��
        .I = 0.0f,                // X �������ϵ��
        .D = 20.0f,                // X ����΢��ϵ��
        .Last_Error = 0.0f,       // ��ʼ���
        .Limit_Output = 1000.0f,   // X �����������
        .Limit_Integral = LIMIT_ERR, // X �����������
        .Integral = 0          // ��ʼ����ֵ
    },
    .max_acce = 5.0f,            // X ���������ٶ�
    .max_dcce = 5.0f,            // X ���������ٶ�
    .dead_zone = 0.0f,            // X ����������Χ
    .last_output = 0.0f,          // ��ʼ���ֵ

};

DacePID_Struct dace_pid_Z2 = 
{
    .pid = 
	 {
        .P = 20.0f,                // X �������ϵ��
        .I = 0.0f,                // X �������ϵ��
        .D = 0.0f,                // X ����΢��ϵ��
        .Last_Error = 0.0f,       // ��ʼ���
        .Limit_Output = 700.0f,   // X �����������
        .Limit_Integral = LIMIT_ERR, // X �����������
        .Integral = 0          // ��ʼ����ֵ
    },
    .max_acce = 10.0f,            // X ���������ٶ�
    .max_dcce = 800.0f,            // X ���������ٶ�
    .dead_zone = 0.0f,            // X ����������Χ
    .last_output = 0.0f,          // ��ʼ���ֵ
    .last_direction = 0           // ��ʼ����
};


//������Բ���
void RM2006_test_init()
{
	//���õ������
	RM2006_Test1.Motor_Type = 1;
	RM2006_Test2.Motor_Type = 1;
	RM2006_Test3.Motor_Type = 1;
	RM2006_Test4.Motor_Type = 1;
	//��ʼ������ڵ�
	MotorNode_Init_C610(RM2006_Test_CAN_GROUP, RM2006_Test1_CAN_ID, &RM2006_Test1);
	MotorNode_Init_C610(RM2006_Test_CAN_GROUP, RM2006_Test2_CAN_ID, &RM2006_Test2);
	MotorNode_Init_C610(RM2006_Test_CAN_GROUP, RM2006_Test3_CAN_ID, &RM2006_Test3);
	MotorNode_Init_C610(RM2006_Test_CAN_GROUP, RM2006_Test4_CAN_ID, &RM2006_Test4);
	//��ȡ�����ٶȻ�
	RM2006_Test1_Spd_Pid = PID_Get_RM2006_Speed_Pid();	
  MotorNode_Add_SpeedPid(&RM2006_Test1, &RM2006_Test1_Spd_Pid);
	RM2006_Test2_Spd_Pid = PID_Get_RM2006_Speed_Pid();	
  MotorNode_Add_SpeedPid(&RM2006_Test2, &RM2006_Test2_Spd_Pid);
	RM2006_Test3_Spd_Pid = PID_Get_RM2006_Speed_Pid();	
  MotorNode_Add_SpeedPid(&RM2006_Test3, &RM2006_Test3_Spd_Pid);
	RM2006_Test4_Spd_Pid = PID_Get_RM2006_Speed_Pid();	
  MotorNode_Add_SpeedPid(&RM2006_Test4, &RM2006_Test4_Spd_Pid);
	
	//���ӽǶȻ�
	RM2006_Test2_angle_Pid=PID_Get_RM3508_Angle_Pid();
	RM2006_Test3_angle_Pid=PID_Get_RM3508_Angle_Pid();
	
	MotorNode_Add_AnglePid(&RM2006_Test2,&RM2006_Test2_angle_Pid);
	MotorNode_Add_AnglePid(&RM2006_Test3,&RM2006_Test3_angle_Pid);
	
	//������ڵ����can����
	MotorNode_Add(RM2006_Test_CAN_GROUP, &RM2006_Test1);
	MotorNode_Add(RM2006_Test_CAN_GROUP, &RM2006_Test2);
	MotorNode_Add(RM2006_Test_CAN_GROUP, &RM2006_Test3);
	MotorNode_Add(RM2006_Test_CAN_GROUP, &RM2006_Test4);
	
}

//�����������
void Motor_test_control(float sp1,float sp2,float sp3,float sp4)
{
	//���õ��Ŀ���ٶ�
	MotorNode_Update_Spd(sp1, &RM2006_Test1);
	MotorNode_Update_Spd(sp2, &RM2006_Test2);
	MotorNode_Update_Spd(sp3, &RM2006_Test3);
	MotorNode_Update_Spd(sp4, &RM2006_Test4);
	//ִ�е���б�
	MotorList_Excute(RM2006_Test_CAN_GROUP);
}

void Motor_angle_ctrl(float ag1,float ag2)
{
	MotorNode_Update_Angle(ag1,&RM2006_Test2);
	MotorNode_Update_Angle(ag2,&RM2006_Test3);	
	
	MotorList_Excute(RM2006_Test_CAN_GROUP);
}

//�ϲ����
void up_motor_ctrl(float sp2,float ag3)
{
	MotorNode_Update_Spd(sp2, &RM2006_Test2);
	MotorNode_Update_Angle(ag3,&RM2006_Test3);
//	MotorNode_Update_AngleEasy(ag3,300,180,&RM2006_Test3);
	MotorList_Excute(RM2006_Test_CAN_GROUP);
}


//���̿��Ʋ���

float xdistance;
float ydistance;
float zdistance;
float distance;
float r_speed=300;
float dis_err;
int count=0;
uint16_t r_distance;
uint16_t x_distance;
float printfxingxi[6];
int Point2Point_Dace(float target_x,float target_y,float target_z,DacePID_Struct* dace_pid_x,DacePID_Struct* dace_pid_y,DacePID_Struct* dace_pid_z)
{ 

	float output_spd_x=DacePID_Normal_Ctrl(target_x,Get_GPS_X(),dace_pid_x);
	float output_spd_y=DacePID_Normal_Ctrl(target_y,Get_GPS_Y(),dace_pid_y);
	float output_spd_z=DacePID_Normal_Ctrl(target_z,Get_GPS_Z(),dace_pid_z);
	
	xdistance=Get_GPS_X();
	ydistance=Get_GPS_Y();
	zdistance=Get_GPS_Z();
	distance=Get_Laser_Data();
	
	float x_speed,y_speed;
	float theta=Get_GPS_Z();
  x_speed=output_spd_x*cosf(theta*DEG2RAD)+output_spd_y*sinf(theta*DEG2RAD);   //������㲿��
  y_speed=output_spd_y*cosf(theta*DEG2RAD)-output_spd_x*sinf(theta*DEG2RAD);
	BaseMove_P2P( x_speed, y_speed,output_spd_z);
	printfxingxi[3]=xdistance;
	printfxingxi[4]=ydistance;
	printfxingxi[5]=zdistance;
	
	if ((fabsf(xdistance-target_x) <3.0f)&&(fabsf(ydistance-target_y) <3.0f)&&(fabsf(zdistance-target_z) <3.0f))   //״̬��ת���޷�
	return 1;
	else
	return 99;//ע�ⷵ��ֵ����ʹ��99
}

int point2point_last(float target_x1,float target_y1,float target_z)
{ 
	float target_x;
	float target_y;
	target_y=-target_x1*1.04; //ʵ�ʵ�λ�������λ��ת��ϵ��
	target_x=-target_y1*1.022;
	printfxingxi[0]=target_x;
	printfxingxi[1]=target_y;
	printfxingxi[2]=- target_z;
	return Point2Point_Dace(target_x,target_y,- target_z,&dace_pid_X,&dace_pid_Y,&dace_pid_Z);
	
}

/*
int Point2Point_Dace2(float target_x,float target_y,float target_z,DacePID_Struct* dace_pid_x,DacePID_Struct* dace_pid_y,DacePID_Struct* dace_pid_z)
{ 

	float output_spd_x=DacePID_Normal_Ctrl(target_x,Get_GPS_X(),dace_pid_x);
	float output_spd_y=DacePID_Normal_Ctrl(target_y,Get_GPS_Y(),dace_pid_y);
	float output_spd_z=DacePID_Normal_Ctrl(target_z,Get_GPS_Z(),dace_pid_z);
	
	xdistance=Get_GPS_X();
	ydistance=Get_GPS_Y();
	zdistance=Get_GPS_Z();
	distance=Get_Laser_Data();
	
	float x_speed,y_speed;
	float theta=Get_GPS_Z();
  x_speed=output_spd_x*cosf(theta*DEG2RAD)+output_spd_y*sinf(theta*DEG2RAD);   //������㲿��
  y_speed=output_spd_y*cosf(theta*DEG2RAD)-output_spd_x*sinf(theta*DEG2RAD);
	BaseMove_P2P( x_speed, y_speed,output_spd_z);
	printfxingxi[3]=xdistance;
	printfxingxi[4]=ydistance;
	printfxingxi[5]=zdistance;
	
	if ((fabsf(xdistance-target_x) <3.0f)&&(fabsf(ydistance-target_y) <3.0f)&&(fabsf(zdistance-target_z) <3.0f))   //״̬��ת���޷�
	return 1;
	else
	return 99;//ע�ⷵ��ֵ����ʹ��99
}
*/
int point2point_last2(float target_x1,float target_y1,float target_z)
{ 
	float target_x;
	float target_y;
	target_y=-target_x1*1.04; //ʵ�ʵ�λ�������λ��ת��ϵ��
	target_x=-target_y1*1.022;
	printfxingxi[0]=target_x;
	printfxingxi[1]=target_y;
	printfxingxi[2]=- target_z;
	return Point2Point_Dace(target_x,target_y,- target_z,&dace_pid_X2,&dace_pid_Y2,&dace_pid_Z2);
	
}
















int Stp_P2P(int num)
{
	
	r_distance=get_distance4();
	if(num==0)
	{
		dis_err=r_distance-697;
		return point2point_last(0,0,0);
	}
}


int stp_move(int num)
{
	 r_distance=get_distance4();
	if(num==0)
	{
		if(r_distance>694)
		{
			BaseMove_P2P( -r_speed,0,0);
			count=0;
			return 0;
		}
		else if(r_distance<690)
		{
			BaseMove_P2P( r_speed,0,0);
			count=0;
			return 0;
		}
		else if(r_distance > 690&& r_distance < 694)
		{
			BaseMove_P2P(0,0,0);
			count++;
			if(count>5)
			{
				count=0;
				return 1;
			}						
		}
	}
	if(num==2)
	{
		if(r_distance>817)
		{
			BaseMove_P2P( -r_speed,0,0);
			count=0;
			return 0;
		}
		else if(r_distance<813)
		{
			BaseMove_P2P( r_speed,0,0);
			count=0;
			return 0;
		}
		else if(r_distance > 813&& r_distance < 817)
		{
			BaseMove_P2P(0,0,0);
			count++;
			if(count>5)
			{
				count=0;
				return 1;
			}						
		}
	}
	if(num==3)
	{
		if(r_distance>1525)
		{
			BaseMove_P2P( 0,-r_speed,0);
			count=0;
			return 0;
		}
		else if(r_distance<1521)
		{
			BaseMove_P2P( 0,r_speed,0);
			count=0;
			return 0;
		}
		else if(r_distance > 1521&& r_distance < 1525)
		{
			BaseMove_P2P(0,0,0);
			count++;
			if(count>5)
			{
				count=0;
				return 1;
			}						
		}
	}
}
