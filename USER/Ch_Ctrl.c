#include "motor_bus.h"
#include "Ch_Ctrl.h"

// RM2006 台架测试用的四个电机节点，共用工程选定的 CAN 总线。
#define RM2006_Test_CAN_GROUP       MOTOR_BUS_GROUP

#define RM2006_Test1_CAN_ID        1
#define RM2006_Test2_CAN_ID        2
#define RM2006_Test3_CAN_ID        3
#define RM2006_Test4_CAN_ID        4

Motor_Ctrl_Node RM2006_Test1;
Motor_Ctrl_Node RM2006_Test2;
Motor_Ctrl_Node RM2006_Test3;
Motor_Ctrl_Node RM2006_Test4;
// 四个节点各自保存速度环状态。
PID_Struct RM2006_Test1_Spd_Pid;
PID_Struct RM2006_Test2_Spd_Pid;
PID_Struct RM2006_Test3_Spd_Pid;
PID_Struct RM2006_Test4_Spd_Pid;

PID_Struct RM2006_Test2_angle_Pid;
PID_Struct RM2006_Test3_angle_Pid;

// 旧跑点函数 point2point_last 使用第一组参数，X、Y 控制平移，Z 控制航向。
	DacePID_Struct dace_pid_X = 
{
    .pid = 
	 {
        .P = 40.0f,
        .I = 0.0f,
        .D = 20.0f,
        .Last_Error = 0.0f,
        .Limit_Output = 3000.0f,
        .Limit_Integral = LIMIT_ERR,
        .Integral = 0
    },
    .max_acce = 5.0f,
    .max_dcce = 5.0f,
    .dead_zone = 0.0f,
    .last_output = 0.0f,
    .last_direction = 0
};

// Y 轴单独保存积分和上次输出，避免和 X 轴互相影响。
	DacePID_Struct dace_pid_Y = 
{
    .pid = 
	 {
        .P = 40.0f,
        .I = 0.0f,
        .D = 20.0f,
        .Last_Error = 0.0f,
        .Limit_Output = 3000.0f,
        .Limit_Integral = LIMIT_ERR,
        .Integral = 0
    },
    .max_acce = 5.0f,
    .max_dcce = 5.0f,
    .dead_zone = 0.0f,
    .last_output = 0.0f,

};

DacePID_Struct dace_pid_Z = 
{
    .pid = 
	 {
        .P = 20.0f,
        .I = 0.0f,
        .D = 0.0f,
        .Last_Error = 0.0f,
        .Limit_Output = 700.0f,
        .Limit_Integral = LIMIT_ERR,
        .Integral = 0
    },
    .max_acce = 10.0f,
    .max_dcce = 800.0f,
    .dead_zone = 0.0f,
    .last_output = 0.0f,
    .last_direction = 0
};


// point2point_last2 使用第二组参数，平移输出上限降为 1000。
	DacePID_Struct dace_pid_X2 = 
{
    .pid = 
	 {
        .P = 20.0f,
        .I = 0.0f,
        .D = 20.0f,
        .Last_Error = 0.0f,
        .Limit_Output = 1000.0f,
        .Limit_Integral = LIMIT_ERR,
        .Integral = 0
    },
    .max_acce = 5.0f,
    .max_dcce = 5.0f,
    .dead_zone = 0.0f,
    .last_output = 0.0f,
    .last_direction = 0
};

// 第二组 Y 轴参数。
	DacePID_Struct dace_pid_Y2 = 
{
    .pid = 
	 {
        .P = 20.0f,
        .I = 0.0f,
        .D = 20.0f,
        .Last_Error = 0.0f,
        .Limit_Output = 1000.0f,
        .Limit_Integral = LIMIT_ERR,
        .Integral = 0
    },
    .max_acce = 5.0f,
    .max_dcce = 5.0f,
    .dead_zone = 0.0f,
    .last_output = 0.0f,

};

DacePID_Struct dace_pid_Z2 = 
{
    .pid = 
	 {
        .P = 20.0f,
        .I = 0.0f,
        .D = 0.0f,
        .Last_Error = 0.0f,
        .Limit_Output = 700.0f,
        .Limit_Integral = LIMIT_ERR,
        .Integral = 0
    },
    .max_acce = 10.0f,
    .max_dcce = 800.0f,
    .dead_zone = 0.0f,
    .last_output = 0.0f,
    .last_direction = 0
};


// 台架测试入口。初始化前先确认电调 ID 与总线。
void RM2006_test_init()
{
	// 设定电机类型。
	RM2006_Test1.Motor_Type = 1;
	RM2006_Test2.Motor_Type = 1;
	RM2006_Test3.Motor_Type = 1;
	RM2006_Test4.Motor_Type = 1;
	// 按电调 ID 绑定 C610。
	MotorNode_Init_C610(RM2006_Test_CAN_GROUP, RM2006_Test1_CAN_ID, &RM2006_Test1);
	MotorNode_Init_C610(RM2006_Test_CAN_GROUP, RM2006_Test2_CAN_ID, &RM2006_Test2);
	MotorNode_Init_C610(RM2006_Test_CAN_GROUP, RM2006_Test3_CAN_ID, &RM2006_Test3);
	MotorNode_Init_C610(RM2006_Test_CAN_GROUP, RM2006_Test4_CAN_ID, &RM2006_Test4);
	// 四个节点都挂接速度环。
	RM2006_Test1_Spd_Pid = PID_Get_RM2006_Speed_Pid();	
  MotorNode_Add_SpeedPid(&RM2006_Test1, &RM2006_Test1_Spd_Pid);
	RM2006_Test2_Spd_Pid = PID_Get_RM2006_Speed_Pid();	
  MotorNode_Add_SpeedPid(&RM2006_Test2, &RM2006_Test2_Spd_Pid);
	RM2006_Test3_Spd_Pid = PID_Get_RM2006_Speed_Pid();	
  MotorNode_Add_SpeedPid(&RM2006_Test3, &RM2006_Test3_Spd_Pid);
	RM2006_Test4_Spd_Pid = PID_Get_RM2006_Speed_Pid();	
  MotorNode_Add_SpeedPid(&RM2006_Test4, &RM2006_Test4_Spd_Pid);
	
	// 仅 2 号和 3 号加角度环，这里沿用 RM3508 的角度参数。
	RM2006_Test2_angle_Pid=PID_Get_RM3508_Angle_Pid();
	RM2006_Test3_angle_Pid=PID_Get_RM3508_Angle_Pid();
	
	MotorNode_Add_AnglePid(&RM2006_Test2,&RM2006_Test2_angle_Pid);
	MotorNode_Add_AnglePid(&RM2006_Test3,&RM2006_Test3_angle_Pid);
	
	// 把节点加入同一 CAN 发送列表。
	MotorNode_Add(RM2006_Test_CAN_GROUP, &RM2006_Test1);
	MotorNode_Add(RM2006_Test_CAN_GROUP, &RM2006_Test2);
	MotorNode_Add(RM2006_Test_CAN_GROUP, &RM2006_Test3);
	MotorNode_Add(RM2006_Test_CAN_GROUP, &RM2006_Test4);
	
}

// 四轮速度测试。
void Motor_test_control(float sp1,float sp2,float sp3,float sp4)
{
	// 先更新四个节点的速度目标。
	MotorNode_Update_Spd(sp1, &RM2006_Test1);
	MotorNode_Update_Spd(sp2, &RM2006_Test2);
	MotorNode_Update_Spd(sp3, &RM2006_Test3);
	MotorNode_Update_Spd(sp4, &RM2006_Test4);
	// 同组电流一起发送。
	MotorList_Excute(RM2006_Test_CAN_GROUP);
}

void Motor_angle_ctrl(float ag1,float ag2)
{
	MotorNode_Update_Angle(ag1,&RM2006_Test2);
	MotorNode_Update_Angle(ag2,&RM2006_Test3);	
	
	MotorList_Excute(RM2006_Test_CAN_GROUP);
}

// 混合控制测试，2 号控速度，3 号控角度。
void up_motor_ctrl(float sp2,float ag3)
{
	MotorNode_Update_Spd(sp2, &RM2006_Test2);
	MotorNode_Update_Angle(ag3,&RM2006_Test3);
//	MotorNode_Update_AngleEasy(ag3,300,180,&RM2006_Test3);
	MotorList_Excute(RM2006_Test_CAN_GROUP);
}


// 旧版底盘点到点控制与测距测试。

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
  x_speed=output_spd_x*cosf(theta*DEG2RAD)+output_spd_y*sinf(theta*DEG2RAD);   // 根据当前航向，把场地速度旋转到车体坐标系。
  y_speed=output_spd_y*cosf(theta*DEG2RAD)-output_spd_x*sinf(theta*DEG2RAD);
	BaseMove_P2P( x_speed, y_speed,output_spd_z);
	printfxingxi[3]=xdistance;
	printfxingxi[4]=ydistance;
	printfxingxi[5]=zdistance;
	
	if ((fabsf(xdistance-target_x) <3.0f)&&(fabsf(ydistance-target_y) <3.0f)&&(fabsf(zdistance-target_z) <3.0f))   // X、Y 和航向误差都小于 3 才返回 1。
	return 1;
	else
	return 99; // 未到位时沿用旧返回值 99。
}

int point2point_last(float target_x1,float target_y1,float target_z)
{ 
	float target_x;
	float target_y;
	target_y=-target_x1*1.04; // 旧场地标定使用反向换轴，再分别乘以实测系数。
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
  x_speed=output_spd_x*cosf(theta*DEG2RAD)+output_spd_y*sinf(theta*DEG2RAD);   // 根据当前航向，把场地速度旋转到车体坐标系。
  y_speed=output_spd_y*cosf(theta*DEG2RAD)-output_spd_x*sinf(theta*DEG2RAD);
	BaseMove_P2P( x_speed, y_speed,output_spd_z);
	printfxingxi[3]=xdistance;
	printfxingxi[4]=ydistance;
	printfxingxi[5]=zdistance;
	
	if ((fabsf(xdistance-target_x) <3.0f)&&(fabsf(ydistance-target_y) <3.0f)&&(fabsf(zdistance-target_z) <3.0f))   // X、Y 和航向误差都小于 3 才返回 1。
	return 1;
	else
	return 99; // 未到位时沿用旧返回值 99。
}
*/
int point2point_last2(float target_x1,float target_y1,float target_z)
{ 
	float target_x;
	float target_y;
	target_y=-target_x1*1.04; // 旧场地标定使用反向换轴，再分别乘以实测系数。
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
