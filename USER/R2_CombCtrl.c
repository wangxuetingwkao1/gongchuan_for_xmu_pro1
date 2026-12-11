#include "R2_CombCtrl.h"
#include "Ch_Ctrl.h"

/*********************************************************************
 * 
 * @addtogroup:宏定义
 * 
 * *******************************************************************/
void pick_ball_init(void);
#define SCARA_MAX_SIZE 600.0f
#define ABSOLUTE_SCARA 1
#define RELATIVE_SCARA 0
#define Cup_Center_Pixcel 317
#define Cup_Window_Len    10
#define Cup_Tor_Valid_Percent 0.5f
#define Cup_Tor_Valid_Var_X   15
#define Cup_Tor_Valid_Var_D   50

#define GANTRY_FINDBALL_POS   700.0f

#define ACTOR_UP_POS    0.0f
#define ACTOR_DOWN_POS  -3900.0f//-3700.0f

#define SCARA_MAIN_CUPCMA_CENTER_DEG 150.0f   //奥比相机正视车体中心时的大臂角度
#define SCARA_END_FOLD_POS_DEG       -160.0f  //小臂完全折叠的角度
#define FINDBALL_SCAN_SPD            200.0f   //找球时扫描的速度
#define FINDBALL_SCAN_P_DEG                
extern Motor_Ctrl_Node R2_Scara_Main;
/*********************************************************************
 * 
 * @addtogroup:全局变量
 * 
 * *******************************************************************/

//桶框的位置
volatile float Pos_Silo[5][2][3];//[silo][zone][x/y/z]
//大臂找球PID
PID_Struct     FindBall_Main_Pid;
//底盘找球PID
DacePID_Struct FindBall_Chassis_Pid;
//底盘跑点PID
DacePID_Struct     agv_z_pid;
DacePID_Struct     agv_y_pid;
DacePID_Struct     agv_x_pid;

//传入底盘进行速度控制的值
float agv_target_x;
float agv_target_y;
float agv_target_z;

float agv_start_x;
float agv_start_y;

AGV_Speed HAL_AGV_Last_Output;

//复合动作日志
LogServer_t Combo_Log;

//上一次的输出值
float target_scara_x=450.0f;
float target_scara_y=0.0f;
float target_gantry;
float target_actor;
uint8_t punk_status;
uint8_t swiv_status;
float safe_x;
float safe_y;

//日志
int8_t scara_err;
int8_t comm_err;

//lasered xy
volatile float test_X;
volatile float test_Y1;
volatile float test_Y2;

//奥比中光返回的球位置的滑动窗口
volatile Comm_WindowData_t Vision_Cup_Window_X;
volatile Comm_WindowData_t Vision_Cup_Window_Y;
volatile Comm_WindowData_t Vision_Cup_Window_D;

volatile Comm_WindowData_t Vision_Pick_Window_X;
volatile Comm_WindowData_t Vision_Pick_Window_Y;

//奥比中光相机返回数据，经处理过后得到有效参数
float valid_cup_var_x;
float valid_cup_var_y;
float valid_cup_mean_x;
float valid_cup_mean_y;
float valid_cup_mean_d;
float valid_cup_percent;
float valid_vision_cup_xyd[3][60];

//面前8个球的相对坐标
float ball_id_pos[8][2];
//窗口内允许的最小有效数据比
float ball_min_valid_percent=VISION_MIN_VALID_PERCENT;
//为了看到球，允许的最高龙门架高度
float ball_gantry_max_pos=17000.0f;
//为了看到球，允许的最小龙门架高度
float ball_gantry_min_pos=14000.0f;
//捡球到球的龙门架高度
float ball_pick_gantry=500.0f;//400.0f;
//捡球scara的加减速pid
DacePID_Struct pick_x_pid;
DacePID_Struct pick_y_pid;
//捡球的目标中心点
uint16_t pick_center_pixcel_x;
uint16_t pick_center_pixcel_y;
//捡球窗口的大小
uint8_t pick_window_len=5;

//捡整球状态机
int8_t Pick_BlockBall_State;
//捡球摄像头窗口内的有效占比
volatile float  pick_valid_percent;
//捡球摄像头窗口内的有效方差
volatile float  pick_valid_var;
//捡球摄像头窗口内的均值
volatile float  pick_mean_x;
volatile float  pick_mean_y;
//scara闭环捡球输出值
float  pick_output_x;
float  pick_output_y;
//当前龙门架的高度
float  current_gantry;
//相机坐标系下球的位置
volatile DESCARTES_AXIS pick_camera_mean_pos;
volatile float pic_camera_pos_x;
volatile float pic_camera_pos_y;
//车体坐标系下球的位置
volatile DESCARTES_AXIS pick_chassis_mean_pos;
volatile float pic_chassis_pos_x;
volatile float pic_chassis_pos_y;

//isolate ball performance
volatile float isolate_ball_valid_percent;
volatile float isolate_ball_var_x;
volatile float isolate_ball_var_y;
volatile float isolate_ball_mean_x;
volatile float isolate_ball_mean_y;
volatile float isolate_ball_mean_d;
volatile float isolate_ball_scara_out_x;
volatile float isolate_ball_scara_out_y;

volatile float isolate_ball_chassis_output_r;
volatile float isolate_ball_chassis_output_x;
volatile float isolate_ball_chassis_output_y;
volatile float isolate_ball_scara_output_main;
volatile float isolate_ball_chassis_output_follow_main_x;
volatile float isolate_ball_chassis_output_follow_main_y;

int8_t Pick_IsolateBall_State;

/*********************************************************************
 * 
 * @addtogroup:初始化
 * 
 * *******************************************************************/

void CombCtrl_Param_Init(RCS_PIN_USART USARTx_MAP)
{
	//距离环PID参数
	FindBall_Main_Pid.P=-3.0f;
	FindBall_Main_Pid.Limit_Output=3200.0f;
	
	FindBall_Chassis_Pid.pid.P=10.0f;
	FindBall_Chassis_Pid.pid.Limit_Output=10000.0f;
	FindBall_Chassis_Pid.dead_zone=15.0f;
	FindBall_Chassis_Pid.max_acce=100.0f;
	FindBall_Chassis_Pid.max_dcce=200.0f;

	agv_x_pid.pid.P=0.1f;//0.2f;//0.1f;//
	agv_x_pid.pid.Limit_Output=150.0f;//330.0f;//600.0f;//330.0f;//60.0f;//
	agv_x_pid.max_acce=1.0f;//2.0f;//1.0f;//
	agv_x_pid.max_dcce=agv_x_pid.pid.Limit_Output*0.8;
	agv_x_pid.dead_zone=50.0f;
	
	agv_y_pid.pid.P=0.1f;//0.2f;//0.1f;//
	agv_y_pid.pid.Limit_Output=150.0f;//330.0f;//600.0f;//330.0f;//60.0f;//
	agv_y_pid.max_acce=1.0f;//2.0f;//1.0f;//
	agv_y_pid.max_dcce=agv_y_pid.pid.Limit_Output*0.8;
	agv_y_pid.dead_zone=50.0f;
	
	agv_z_pid.pid.P=6.0f;
	agv_z_pid.pid.Limit_Output=200.0f;//300.0f;//200.0f;
	agv_z_pid.max_acce=13.0f;
	agv_z_pid.max_dcce=50.0f;
	agv_z_pid.dead_zone=0.5f;

	
	//速度环PID参数

	//滑动窗口
	WindowFloat_Init_Slide(&Vision_Cup_Window_X,10);
	WindowFloat_Init_Slide(&Vision_Cup_Window_Y,10);
	WindowFloat_Init_Slide(&Vision_Cup_Window_D,10);
	WindowFloat_Init_Slide(&Vision_Pick_Window_X,15);
	WindowFloat_Init_Slide(&Vision_Pick_Window_Y,15);

	//日志系统
	LogServer_Init(&Combo_Log,USARTx_MAP.USARTx,"Combo\0");
	
	pick_ball_init();
}

void CombCtrl_Param_ReInit()
{
	agv_x_pid.pid.P=0.1f;//
	agv_x_pid.pid.Limit_Output=290.0f;//
	agv_x_pid.max_acce=1.0f;//
	agv_x_pid.max_dcce=agv_x_pid.pid.Limit_Output*0.8;
	agv_x_pid.dead_zone=50.0f;
	
	agv_y_pid.pid.P=0.1f;//
	agv_y_pid.pid.Limit_Output=290.0f;//
	agv_y_pid.max_acce=1.0f;//
	agv_y_pid.max_dcce=agv_y_pid.pid.Limit_Output*0.8;
	agv_y_pid.dead_zone=50.0f;
	
	agv_z_pid.pid.P=6.0f;
	agv_z_pid.pid.Limit_Output=200.0f;
	agv_z_pid.max_acce=13.0f;
	agv_z_pid.max_dcce=50.0f;
	agv_z_pid.dead_zone=0.5f;
}

/*********************************************************************
 * 
 * @addtogroup:HAL层-底盘
 * 
 * *******************************************************************/
//底盘控制函数根据此函数获取X坐标
float HAL_Chassis_Get_X(void)
{
	//return ChCtrl_DT35_Get_X();
	return Get_LaserGPS_X();
}
//底盘控制函数根据此函数获取Y坐标
float HAL_Chassis_Get_Y(void)
{
	return Get_LaserGPS_Y();
}
//底盘控制函数根据此函数获取Z坐标
float HAL_Chassis_Get_Z(void)
{
	return Get_GPS_Z();
}
//设置底盘上次的速度输出，一般用于速度控制转距离控制，避免控制不连续
void HAL_Chassis_Reset(float x_last_output,float y_last_output,float z_last_output)
{
	agv_x_pid.last_output=x_last_output;
	agv_y_pid.last_output=y_last_output;
	agv_z_pid.last_output=z_last_output;
}
//
uint8_t HAL_Chassis_Ctrl(float param_x,float param_y,float param_z,uint8_t ctrl_type)
{
    switch(ctrl_type)
    {
        //================直接速度控制==============================================
        case AGV_CTRL_TYPE_SPD:
            AGV_Re_Center_Move_v3_3(param_x,param_y,param_z);
            HAL_AGV_Last_Output=AGV_Get_Last_Spd();
        break;
        
        //==============锁z轴的xy速度控制============================================
        case AGV_CTRL_TYPE_LKZ_SPD:
            agv_target_z=PID_Normal_Ctrl(param_z,HAL_Chassis_Get_Z(),&agv_z_pid);
            AGV_Re_Center_Move_v3_3(param_x,param_y,agv_target_z);
            HAL_AGV_Last_Output=AGV_Get_Last_Spd();
            if (agv_target_z==0) return 2;
						else if (fabsf(param_z-HAL_Chassis_Get_Z())<=1.5f) return 1;
            else return 0;
        break;

        //====================跑点控制===============================================
        case AGV_CTRL_TYPE_POS:
            agv_target_x=DacePID_Normal_Ctrl(param_x,HAL_Chassis_Get_X(),&agv_x_pid);
            agv_target_y=DacePID_Normal_Ctrl(param_y,HAL_Chassis_Get_Y(),&agv_y_pid);
            agv_target_z=DacePID_Normal_Ctrl(param_z,HAL_Chassis_Get_Z(),&agv_z_pid);
            AGV_Re_Center_Move_v3_3(agv_target_x,agv_target_y,agv_target_z);
            HAL_AGV_Last_Output=AGV_Get_Last_Spd();
            if (agv_target_x==0 && agv_target_y==0 && agv_target_z==0)
                return 2;
						else if ((fabsf(param_x-HAL_Chassis_Get_X())<=50.0f)&&(fabsf(param_y-HAL_Chassis_Get_Y())<=50.0f))   //sz--pilo
                return 6;
            
            else if ((fabsf(param_x-HAL_Chassis_Get_X())<=500.0f)&&(fabsf(param_y-HAL_Chassis_Get_Y())<=500.0f))   
                return 7;
            else if ((fabsf(param_x-HAL_Chassis_Get_X())<=1000.0f)&&(fabsf(param_y-HAL_Chassis_Get_Y())<=1000.0f))   //last  
                return 5;
            else if ((fabsf(param_x-HAL_Chassis_Get_X())<=1500.0f)&&(fabsf(param_y-HAL_Chassis_Get_Y())<=1500.0f))   //2--3  
                return 3;
            else if ((fabsf(param_x-HAL_Chassis_Get_X())<=2000.0f)&&(fabsf(param_y-HAL_Chassis_Get_Y())<=2000.0f))   //3  
                return 4;
            else if ((fabsf(param_x-HAL_Chassis_Get_X())<=2100.0f)&&(fabsf(param_y-HAL_Chassis_Get_Y())<=2100.0f))  //2--2 
                return 1;
            else                                                       
                return 0;
        break;
    }
}

volatile uint8_t laser_reset_or_not;
void Laser_Reset_GPS_III(uint8_t zone)
{
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	test_X=zone_compensate*(5275.0f-ChCtrl_Laser_Get_cY());
	test_Y1=11000.0f-ChCtrl_Laser_Get_lX();
	test_Y2=11000.0f-ChCtrl_Laser_Get_rX();
	
	if (zone==ZONE_BLUE)
	{
		if ((fabsf(HAL_Chassis_Get_Z()-90.0f*zone_compensate)<1.0f)&&(HAL_Chassis_Get_X()<=3700.0f*zone_compensate))
		{
			Set_GPS_X(zone_compensate*(5475.0f-ChCtrl_Laser_Get_cY()));
			Set_GPS_Y(11000.0f-ChCtrl_Laser_Get_lX());
			laser_reset_or_not=1;
		}
		else laser_reset_or_not=0;
	}
	else
	{
		 if ((fabsf(HAL_Chassis_Get_Z()-90.0f*zone_compensate)<1.0f)&&(HAL_Chassis_Get_X()>=3700.0f*zone_compensate))
		{
			Set_GPS_X(zone_compensate*(5475.0f-ChCtrl_Laser_Get_cY()));
			Set_GPS_Y(11000.0f-ChCtrl_Laser_Get_rX());
			laser_reset_or_not=1;
		}
		else laser_reset_or_not=0;
	}
}

uint8_t Laser_Reset_Or_Not(void)
{
	if(laser_reset_or_not==1)
	{
		return 1;
	}
	else if(laser_reset_or_not==0)
	{
		return 0;
	}
}


	

/*********************************************************************
 * 
 * @addtogroup:HAL层-上层
 * 
 * *******************************************************************/
//大臂角度重映射函数
float Gyro_Main_Scara_Get_Angle(uint8_t id)
{
	return Get_Motor_Rad_Angle2_M3508(id)+HAL_Chassis_Get_Z()/R2_SCARA_MAIN_SLOWDOWN_RATE*DEG2RAD;
}
//判断尺寸是否即将超过
uint8_t HAL_Scara_Limit_Judge(void)
{
	DESCARTES_AXIS current_scara_pos=R2_Scara_Get_Pos();
	float size=sqrtf(current_scara_pos.x*current_scara_pos.x+current_scara_pos.y*current_scara_pos.y);
	if (size >=SCARA_MAX_SIZE)    return 1;
	else                          return 0;
}
//修正尺寸输出
uint8_t HAL_Scara_Limit_Param(float* x_or_main,float* y_or_end,uint8_t* ctrl_type)
{
	float direction;
	DESCARTES_AXIS current_scara_pos;
	volatile uint8_t ctrl_typer=*ctrl_type;
	if (HAL_Scara_Limit_Judge()==1)
	{
		switch(ctrl_typer)
		{	
			//笛卡尔坐标控制：同方向，收缩到限位
			case 0:
				if (sqrtf((*x_or_main)*(*x_or_main)+(*y_or_end)*(*y_or_end))>=SCARA_MAX_SIZE)
				{
					direction=atan2f(*y_or_end,*x_or_main);
					*x_or_main=cosf(direction)*SCARA_MAX_SIZE;
					*y_or_end=sinf(direction)*SCARA_MAX_SIZE;
				}
			break;

			//笛卡尔速度控制：同方向，不允许向半径外有速度
			case 1:
				current_scara_pos=R2_Scara_Get_Pos();
				float out_direction=atan2f(*y_or_end,*x_or_main);//output spd vector
				float cur_direction=atan2f(current_scara_pos.y,current_scara_pos.x);//current pos vector
				float oct_cur_dir_spd=sqrtf((*y_or_end)*(*y_or_end)+(*x_or_main)*(*x_or_main))*sinf(out_direction-cur_direction);
				float pct_cur_dir_spd=sqrtf((*y_or_end)*(*y_or_end)+(*x_or_main)*(*x_or_main))*cosf(out_direction-cur_direction);
				
				if (pct_cur_dir_spd>=0)
				{
					*y_or_end=cosf(cur_direction)*oct_cur_dir_spd;
					*x_or_main=-sinf(cur_direction)*oct_cur_dir_spd;
				}
			break;

			//Scara电机角度控制：不允许小臂大于-60度或小于-140度
			case 2:
				if (*y_or_end>=-60.0f) *y_or_end=-60.0f;
				if (*y_or_end<=-140.0f) *y_or_end=-140.0f;
			break;

			//Scara电机速度控制：超过限制，直接不允许小臂转动
			case 3:
				*y_or_end=0;
			break;
		}
		return 1;
	}
	else
	{
		return 0;
	}
}
//安全限制完善的Scara机械臂控制
int8_t HAL_Scara_Action(float x_or_main,float y_or_end,uint8_t ctrl_type,uint8_t is_absolute)
{
	
	volatile uint8_t safe_ct=ctrl_type;
	volatile int8_t  reval;
	safe_x=x_or_main;
	safe_y=y_or_end;
	//相对于底盘坐标系的scara控制
	if (is_absolute==RELATIVE_SCARA)
	{
		R2_Scara_Main.Get_Node_Angle=&Get_Motor_Rad_Angle2_M3508;
		scara_err=HAL_Scara_Limit_Param(&safe_x,&safe_y,&safe_ct);
		reval=R2_Scara_Action(safe_x,safe_y,safe_ct);
	}
	//相对于场地坐标系的scara控制
	else if (is_absolute==ABSOLUTE_SCARA)//bu yong
	{
		R2_Scara_Main.Get_Node_Angle=&Gyro_Main_Scara_Get_Angle;
		scara_err=HAL_Scara_Limit_Param(&safe_x,&safe_y,&safe_ct);
		reval=R2_Scara_Action(safe_x,safe_y,safe_ct);
	}
	
	return reval;
}
//安全限制完善的上层控制
int8_t HAL_Comm_Action(float gantry_pos,float actor_pos,uint8_t punk_status,uint8_t swiv_status,uint8_t gantry_ctrl_type)
{
	static float last_gantry_pos=0;
	float safe_gantry_pos;
	float safe_actor_pos;
	volatile int8_t reval;
	
	switch(gantry_ctrl_type)
	{
		case GANTRY_CTRL_TYPE_POS:
			if (gantry_pos<=100.0f) safe_gantry_pos=100.0f;
			else                    safe_gantry_pos=gantry_pos;
			if (safe_gantry_pos>=20000.0f) safe_gantry_pos=20000.0f;
//			if (actor_pos<=-2400.0f)  safe_actor_pos=-2400.0f;
//			else                     safe_actor_pos=actor_pos;
		safe_actor_pos=actor_pos;//替换上文
			reval=(int8_t)R2_Comm_Action(safe_gantry_pos,safe_actor_pos,punk_status,swiv_status);
			last_gantry_pos=safe_gantry_pos;
			return reval;
		break;
		
		case GANTRY_CTRL_TYPE_DIFF_POS:
			safe_gantry_pos=last_gantry_pos+gantry_pos;
			if (safe_gantry_pos<=100.0f)   safe_gantry_pos=100.0f;
			if (safe_gantry_pos>=20000.0f) safe_gantry_pos=20000.0f;
//			if (actor_pos<=-2400.0f)  safe_actor_pos=-2400.0f;
//			else                     safe_actor_pos=actor_pos;
		safe_actor_pos=actor_pos;//替换上文
			reval=(int8_t)R2_Comm_Action(safe_gantry_pos,safe_actor_pos,punk_status,swiv_status);
			last_gantry_pos=safe_gantry_pos;
			return reval;
		break;
	}
}


/*********************************************************************
 * 
 * @addtogroup:视觉数据处理
 * 
 * *******************************************************************/
//对奥比中光相机的数据做滑动窗口处理
void Vision_Cup_ValidCheck_Main(uint8_t window_size)
{
	//更新窗口参数
	WindowFloat_Update_Size(&Vision_Cup_Window_X,window_size);
	WindowFloat_Update_Size(&Vision_Cup_Window_Y,window_size);
	WindowFloat_Update_Size(&Vision_Cup_Window_D,window_size);

	//获取当前视觉数据
	volatile float Cup_X=Vision_Cup_Get_Ball_Pos_X();
	volatile float Cup_Y=Vision_Cup_Get_Ball_Pos_Y();
	volatile float Cup_D=Vision_Cup_Get_Ball_Dist();

	//将视觉数据送入窗口
	WindowFloat_Update_Member(&Vision_Cup_Window_X,Cup_X);
	WindowFloat_Update_Member(&Vision_Cup_Window_Y,Cup_Y);
	WindowFloat_Update_Member(&Vision_Cup_Window_D,Cup_D);

	//计算滑动窗口的性能参数
	volatile float temp_float_x;
	volatile float temp_float_y;
	volatile float temp_float_d;
	uint8_t valid_vision_count; 

	if (WindowFloat_Get_Redy_Flag(&Vision_Cup_Window_X))
	{
		valid_vision_count=0;
		//遍历整个窗口，收集有效数据
		for(int i=0;i<Vision_Cup_Window_X.window_size;i++)
		{
			//拷贝浮点数
			memcpy(&temp_float_x,WindowFloat_Get_Member_Ptr(&Vision_Cup_Window_X,i),sizeof(float));
			memcpy(&temp_float_y,WindowFloat_Get_Member_Ptr(&Vision_Cup_Window_Y,i),sizeof(float));
			memcpy(&temp_float_d,WindowFloat_Get_Member_Ptr(&Vision_Cup_Window_D,i),sizeof(float));

			//判断是否有效	
			if ((temp_float_x==0.0f)&&(temp_float_y==0.0f)&&(temp_float_d==0.0f))
			{
				//无效数据不做处理
				__NOP();
			}
			else
			{
				//有效数据加入数组中
				valid_vision_cup_xyd[0][valid_vision_count]=temp_float_x;
				valid_vision_cup_xyd[1][valid_vision_count]=temp_float_y;
				valid_vision_cup_xyd[2][valid_vision_count]=temp_float_d;
				valid_vision_count++;
			}		
		}

		//求有效数据的性能参数
		valid_cup_var_x =ArrayFloat_Get_Var(valid_vision_cup_xyd[0],valid_vision_count);
		valid_cup_var_y =ArrayFloat_Get_Var(valid_vision_cup_xyd[1],valid_vision_count);
		valid_cup_mean_x=ArrayFloat_Get_Mean(valid_vision_cup_xyd[0],valid_vision_count);
		valid_cup_mean_y=ArrayFloat_Get_Mean(valid_vision_cup_xyd[1],valid_vision_count);
		valid_cup_mean_d=ArrayFloat_Get_Mean(valid_vision_cup_xyd[2],valid_vision_count);
		
		if (window_size!=0) 
			valid_cup_percent=(1.0f*valid_vision_count)/(1.0f*window_size);
		else 
			valid_cup_percent=1.0f;
	}
}

//获取滑动窗口内的性能参数
void Vision_Cup_Valid_Get_Performance(float* valid_percent,float* var_x,float* var_y)
{
	*valid_percent=valid_cup_percent;
	*var_x=valid_cup_var_x;
	*var_y=valid_cup_var_y;
}

//获取滑动窗口处理过后的平滑数据
void Vision_Cup_Valid_Get_Data(float* mean_x,float* mean_y,float* mean_d)
{
	*mean_x=valid_cup_mean_x;
	*mean_y=valid_cup_mean_y;
	*mean_d=valid_cup_mean_d;
}

/*********************************************************************
 * 
 * @addtogroup:复合动作-捡球

//捡整球的前置条件：定位要准，不能把球撞散，也不能离太远。可以稍微撞一下，但是不能撞散
//如下捡整球策略中，完全没有考虑出乎该前置条件的情况，也不应该考虑这些情况

//龙门架高低问题：如果现在就能看到球，那么把龙门架升高是不必要的操作。
//但如果视野边缘的数据容易跳动，看到球，进入case1只是偶然，龙门架就需要升高。
//因为球不可能被撞散，所以龙门架升高后，一定能看到球，但又会出现看到取不到的球的情况
//因此不如就按变量最少的最低龙门高度作为跟球高度，出了问题，再根据结果另谈
//最低龙门高度的要求是，在定位精准的前提下，该龙门高度下，其他球不能取代目标球成为返回球

//底盘移动问题：机械臂抵达限位，此时就需要进行底盘移动
//抵达限位又分为两种情况：目标球被更远的球替代，追更远的球去了；球散了，追不到
//在理想情况下，这两种情况都是不会发生的，因此仍然选择最为简单的实现方式：球乱就乱，底盘跟上，出了其他问题，再根据结果另谈

//数据有效问题：视野边缘的球往往不具备高的识别率，但是强行忽视的话会导致视野缩小。
//跟随低识别率球，有可能会导致被误差吸引。
//解决方式是通过方差，区分乱跳的数据和只能偶尔看到的数据，因为随机误差不可能具有很小的方差。
//不同于上述两个问题，本答案不需要根据结果补全后续的解决方案，能想到的可能情况，本方案都完美解决了，但要注意，大部分时候都不是这样，在编写代码时，都需要强行假定某些不那么重要的情况作为前提，然后通过实验来验证

 * *******************************************************************/
/**
 * @name: pick_ball_init
 * @brief:捡球参数初始化
 **/
void pick_ball_init(void)
{
	ball_id_pos[0][0]=-285.0f;
	ball_id_pos[0][1]=295.0f;
	
	ball_id_pos[1][0]=-95.0f;
	ball_id_pos[1][1]=295.0f;
	
	ball_id_pos[2][0]=95.0f;
	ball_id_pos[2][1]=295.0f;
	
	ball_id_pos[3][0]=285.0f;
	ball_id_pos[3][1]=295.0f;
	
	ball_id_pos[4][0]=-285.0f;
	ball_id_pos[4][1]=495.0f;
	
	ball_id_pos[5][0]=-95.0f;
	ball_id_pos[5][1]=495.0f;
	
	ball_id_pos[6][0]=95.0f;
	ball_id_pos[6][1]=495.0f;
	
	ball_id_pos[7][0]=285.0f;
	ball_id_pos[7][1]=495.0f;
	
	pick_center_pixcel_x=CAMERA_AXIS_CENTER_X;
	pick_center_pixcel_y=CAMERA_AXIS_CENTER_Y;
	
	pick_x_pid.pid.P= -3.7f;
	pick_x_pid.pid.Limit_Output=3000.0f;
	pick_x_pid.max_acce=10.0f;
	pick_x_pid.max_dcce=90.0f;
	pick_x_pid.dead_zone=5.0f;//10.0f;
	 
	pick_y_pid.pid.P= -3.7f;
	pick_y_pid.pid.Limit_Output=3000.0f;
	pick_y_pid.max_acce=10.0f;
	pick_y_pid.max_dcce=90.0f;
	pick_y_pid.dead_zone=5.0f;//10.0f;
	
	WindowFloat_Init_Slide(&Vision_Pick_Window_X,pick_window_len);
	WindowFloat_Init_Slide(&Vision_Pick_Window_Y,pick_window_len);
}

int8_t Block1_to_Block2_State;
int8_t Block1_to_Block2(uint8_t zone)
{
	int8_t finish_flag[2];
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	switch(Block1_to_Block2_State)
	{
		//exit
		case 0:
			finish_flag[0]=HAL_Chassis_Ctrl(2300.0f*zone_compensate,8250.0f,45.0f*zone_compensate,AGV_CTRL_TYPE_POS);
			finish_flag[1]=HAL_Scara_Action(300.0f*zone_compensate,100.0f,SCARA_CTRL_TYPE_DPOS,ABSOLUTE_SCARA);
			if ((finish_flag[0])) 
				Block1_to_Block2_State++;
		break;
		
		//run
		case 1:
			finish_flag[0]=HAL_Chassis_Ctrl(2300.0f*zone_compensate,9750.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);
			finish_flag[1]=HAL_Scara_Action(300.0f*zone_compensate,100.0f,SCARA_CTRL_TYPE_DPOS,ABSOLUTE_SCARA);
			finish_flag[1]=1;
			if ((finish_flag[0])&&(finish_flag[1])) 
			{
				Block1_to_Block2_State=0;
				return 1;
			}
			else
			{
				return 0;
			}
		break;
	}
}

int8_t Block2_to_Block3_State;
int8_t Block2_to_Block3(uint8_t zone)
{
	int8_t finish_flag[2];
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	switch(Block2_to_Block3_State)
	{
		//exit
		case 0:
			finish_flag[0]=HAL_Chassis_Ctrl(1600.0f*zone_compensate,10250.0f,135.0f*zone_compensate,AGV_CTRL_TYPE_POS);
			finish_flag[1]=HAL_Scara_Action(300.0f*zone_compensate,100.0f,SCARA_CTRL_TYPE_DPOS,ABSOLUTE_SCARA);
			if ((finish_flag[0])) 
				Block2_to_Block3_State++;
		break;
		
		//run
		case 1:
			finish_flag[0]=HAL_Chassis_Ctrl(210.0f*zone_compensate,10250.0f,180.0f*zone_compensate,AGV_CTRL_TYPE_POS);
			finish_flag[1]=HAL_Scara_Action(300.0f*zone_compensate,100.0f,SCARA_CTRL_TYPE_DPOS,ABSOLUTE_SCARA);
			finish_flag[1]=1;
			if ((finish_flag[0])&&(finish_flag[1])) 
			{
				Block2_to_Block3_State=0;
				return 1;
			}
			else
			{
				return 0;
			}
		break;
	}
}

int8_t Block3_to_Block2_State;
int8_t Block3_to_Block2(uint8_t zone)
{
	int8_t finish_flag[2];
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	switch(Block3_to_Block2_State)
	{
		//exit
		case 0:
			finish_flag[0]=HAL_Chassis_Ctrl(210.0f*zone_compensate,10250.0f,225.0f*zone_compensate,AGV_CTRL_TYPE_POS);
			finish_flag[1]=HAL_Scara_Action(300.0f*zone_compensate,100.0f,SCARA_CTRL_TYPE_DPOS,ABSOLUTE_SCARA);
			if ((finish_flag[0])) 
				Block3_to_Block2_State++;
		break;
		
		//run
		case 1:
			finish_flag[0]=HAL_Chassis_Ctrl(1600.0f*zone_compensate,10250.0f,180.0f*zone_compensate,AGV_CTRL_TYPE_POS);
			finish_flag[1]=HAL_Scara_Action(300.0f*zone_compensate,100.0f,SCARA_CTRL_TYPE_DPOS,ABSOLUTE_SCARA);
			finish_flag[1]=1;
			if ((finish_flag[0])&&(finish_flag[1])) 
			{
				Block3_to_Block2_State=0;
				return 1;
			}
			else
			{
				return 0;
			}
		break;
	}
}

int8_t Block2_to_Block1_State;
int8_t Block2_to_Block1(uint8_t zone)
{
	int8_t finish_flag[2];
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	switch(Block2_to_Block1_State)
	{
		//exit
		case 0:
			finish_flag[0]=HAL_Chassis_Ctrl(1600.0f*zone_compensate,9750.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);
			finish_flag[1]=HAL_Scara_Action(300.0f*zone_compensate,100.0f,SCARA_CTRL_TYPE_DPOS,ABSOLUTE_SCARA);
			if ((finish_flag[0])) 
				Block2_to_Block1_State++;
		break;
		
		//run
		case 1:
			finish_flag[1]=1;
			finish_flag[0]=HAL_Chassis_Ctrl(1600.0f*zone_compensate,9250.0f,45.0f*zone_compensate,AGV_CTRL_TYPE_POS);
			finish_flag[1]=HAL_Scara_Action(300.0f*zone_compensate,100.0f,SCARA_CTRL_TYPE_DPOS,ABSOLUTE_SCARA);
			if ((finish_flag[0])&&(finish_flag[1])) 
			{
				Block2_to_Block1_State=0;
				return 1;
			}
			else
			{
				return 0;
			}
		break;
	}
}

int8_t SP_state;
int count_time = 2000;
//在storage123三个区循环找球（不去4以免撞散）
int8_t Silly_Pick(uint8_t zone)
{
	switch(SP_state)
	{
		case 0:
			if(Silo_to_Block1(zone,6) == 1)
				SP_state++;
			break;
		case 1:
			if(UpCh_Pick_BlockBall(6) == 1)
			{
				Count_Delay_Clear(31);
				return 1;
			}
			else
			{
				if(Count_Delay(count_time, 31))
					SP_state++;
			}
			break;
		case 2:
			if(Block1_to_Block2(zone) == 1)
				SP_state++;
			break;
		case 3:
			if(Silo_to_Block2(zone,6) == 1)
				SP_state++;
			break;
		case 4:
			if(UpCh_Pick_BlockBall(6) == 1)
			{
				Count_Delay_Clear(32);
				return 1;
			}
			else
			{
				if(Count_Delay(count_time, 32))
					SP_state++;
			}
			break;
		case 5:
			if(Block2_to_Block3(zone) == 1)
				SP_state++;
			break;
		case 6:
			if(Silo_to_Block3(zone,6) == 1)
				SP_state++;
			break;
		case 7:
			if(UpCh_Pick_BlockBall(6) == 1)
			{
				Count_Delay_Clear(33);
				return 1;
			}
			else
			{
				if(Count_Delay(count_time, 33))
					SP_state++;
			}
			break;
		case 8:
			if(Block3_to_Block2(zone) == 1)
				SP_state++;
			break;
		case 9:
			if(Silo_to_Block2(zone,6) == 1)
				SP_state++;
			break;
		case 10:
			if(UpCh_Pick_BlockBall(6) == 1)
			{
				Count_Delay_Clear(34);
				return 1;
			}
			else
			{
				if(Count_Delay(count_time, 34))
					SP_state++;
			}
			break;
		case 11:
			if(Block2_to_Block1(zone) == 1)
				SP_state = 0;
			break;
	}
	return 0;
}

uint8_t BS_state;
uint8_t Blind_Silo(uint8_t zone, uint8_t silo)
{
	switch(silo)
	{
		case 0:
			switch(BS_state)
			{
				case 0:
					test_all_flag=Choice_to_Silo1(zone);
					if (test_all_flag) BS_state++;
				break;
				
				case 1:
					test_all_flag=Choice_to_Silo1_ready(zone);
					if (test_all_flag) BS_state++;
				break;
				
				case 2:
					test_all_flag=Choice_to_Silo1_done(zone);
					if (test_all_flag) BS_state++;
				break;
				
				case 3:
					test_all_flag=siloing(zone);
					if (test_all_flag) return 1;
				break;
			}
		break;
		case 1:
			switch(BS_state)
			{
				case 0:
					test_all_flag=Choice_to_Silo2(zone);
					if (test_all_flag) BS_state++;
				break;
				
				case 1:
					test_all_flag=Choice_to_Silo2_ready(zone);
					if (test_all_flag) BS_state++;
				break;
				
				case 2:
					test_all_flag=Choice_to_Silo2_done(zone);
					if (test_all_flag) BS_state++;
				break;
				
				case 3:
					test_all_flag=siloing(zone);
					if (test_all_flag) return 1;
				break;
			}
		break;
		case 2:
			switch(BS_state)
			{
				case 0:
					test_all_flag=Choice_to_Silo3(zone);
					if (test_all_flag) BS_state++;
				break;
				
				case 1:
					test_all_flag=Choice_to_Silo3_ready(zone);
					if (test_all_flag) BS_state++;
				break;
				
				case 2:
					test_all_flag=Choice_to_Silo3_done(zone);
					if (test_all_flag) BS_state++;
				break;
				
				case 3:
					test_all_flag=siloing(zone);
					if (test_all_flag) return 1;
				break;
			}
		break;
		case 3:
			switch(BS_state)
			{
				case 0:
					test_all_flag=Choice_to_Silo4(zone);
					if (test_all_flag) BS_state++;
				break;
				
				case 1:
					test_all_flag=Choice_to_Silo4_ready(zone);
					if (test_all_flag) BS_state++;
				break;
				
				case 2:
					test_all_flag=Choice_to_Silo4_done(zone);
					if (test_all_flag) BS_state++;
				break;
				
				case 3:
					test_all_flag=siloing(zone);
					if (test_all_flag) return 1;
				break;
			}
		break;
		case 4:
			switch(BS_state)
			{
				case 0:
					test_all_flag=Choice_to_Silo5(zone);
					if (test_all_flag) BS_state++;
				break;
				
				case 1:
					test_all_flag=Choice_to_Silo5_ready(zone);
					if (test_all_flag) BS_state++;
				break;
				
				case 2:
					test_all_flag=Choice_to_Silo5_done(zone);
					if (test_all_flag) BS_state++;
				break;
				
				case 3:
					test_all_flag=siloing(zone);
					if (test_all_flag) return 1;
				break;
			}
		break;
	}
	return 0;
}

volatile int8_t comm_finish_flag;
volatile int8_t scara_flag;
volatile int8_t UpCh_Judge_Ball_State;
int8_t UpCh_Judge_Ball(void)
{
	R2_Actor_Vision_ValidCheck_Filter(VISION_WINDOW_SIZE,&pick_valid_percent,&pick_valid_var,&(pic_camera_pos_x),&(pic_camera_pos_y));
	pick_camera_mean_pos.x=pic_camera_pos_x;
	pick_camera_mean_pos.y=pic_camera_pos_y;
	pick_chassis_mean_pos=R2_Actor_Axis_Convert(pick_camera_mean_pos);           //将窗口的有效均值变换坐标系到车体
	
	switch(UpCh_Judge_Ball_State)
	{
		//goto ball 0 
		case 0:
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD);                                         //底盘不动
			scara_flag=HAL_Scara_Action(ball_id_pos[0][0],ball_id_pos[0][1],SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);//scara开环移动到目标球上方
			comm_finish_flag=HAL_Comm_Action(ball_gantry_min_pos,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);   
			
			if (scara_flag==1 && comm_finish_flag==1)
				UpCh_Judge_Ball_State++;
		break;
		
		//wait to judge
		case 1:
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD); 
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(ball_gantry_min_pos,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
		
			if (Count_Delay(200,15))
			{
				if (pick_valid_percent>=0.5f) 
				{
					UpCh_Judge_Ball_State=0;
					return 0;
				}
				else UpCh_Judge_Ball_State++;
			}
		break;
		
		case 2:
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD);                                         //底盘不动
			scara_flag=HAL_Scara_Action(ball_id_pos[5][0],ball_id_pos[5][1],SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);//scara开环移动到目标球上方
			comm_finish_flag=HAL_Comm_Action(ball_gantry_min_pos,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);   
			
			if (scara_flag==1 && comm_finish_flag==1)
				UpCh_Judge_Ball_State++;
		break;
		
		//wait to judge
		case 3:
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD); 
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(ball_gantry_min_pos,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
		
			if (Count_Delay(200,15))
			{
				if (pick_valid_percent>=0.5f) 
				{
					UpCh_Judge_Ball_State=0;
					return 5;
				}
				else UpCh_Judge_Ball_State++;
			}
		break;
		
		case 4:
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD);                                         //底盘不动
			scara_flag=HAL_Scara_Action(ball_id_pos[6][0],ball_id_pos[6][1],SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);//scara开环移动到目标球上方
			comm_finish_flag=HAL_Comm_Action(ball_gantry_min_pos,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);   
			
			if (scara_flag==1 && comm_finish_flag==1)
				UpCh_Judge_Ball_State++;
		break;
		
		//wait to judge
		case 5:
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD); 
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(ball_gantry_min_pos,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
		
			if (Count_Delay(200,15))
			{
				if (pick_valid_percent>=0.5f) 
				{
					UpCh_Judge_Ball_State=0;
					return 6;
				}
				else UpCh_Judge_Ball_State++;
			}
		break;
		
		//goto ball 3 
		case 6:
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD);                                         //底盘不动
			scara_flag=HAL_Scara_Action(ball_id_pos[3][0],ball_id_pos[3][1],SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);//scara开环移动到目标球上方
			comm_finish_flag=HAL_Comm_Action(ball_gantry_min_pos,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);   
			
			if (scara_flag==1 && comm_finish_flag==1)
				UpCh_Judge_Ball_State++;
		break;
		
		//wait to judge
		case 7:
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD); 
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(ball_gantry_min_pos,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
		
			if (Count_Delay(200,15))
			{
				if (pick_valid_percent>=0.5f) 
				{
					UpCh_Judge_Ball_State=0;
					return 3;
				}
				else 
				{
					UpCh_Judge_Ball_State=0;
					return -1;
				}
			}
		break;
			
	}
	return -2;
}

/**
 * @name: UpCh_Pick_BlockBall
 * @brief:当车停稳在整球区面前时，选择8棵球中的一棵取起来
 * 
 **/
int8_t UpCh_Pick_BlockBall(uint8_t id)
{
	

	switch(Pick_BlockBall_State)
	{
		//==================case 0: 等待球在视野中出现=======================================
		case 0:
			//-----输入---------------------------------------------------------------------
			R2_Actor_Vision_ValidCheck_Filter(VISION_WINDOW_SIZE,&pick_valid_percent,&pick_valid_var,&(pic_camera_pos_x),&(pic_camera_pos_y));
			pick_camera_mean_pos.x=pic_camera_pos_x;
			pick_camera_mean_pos.y=pic_camera_pos_y;
			pick_chassis_mean_pos=R2_Actor_Axis_Convert(pick_camera_mean_pos);           //将窗口的有效均值变换坐标系到车体
		
			//-----输出----------------------------------------------------------------------
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD);                                         //底盘不动
			scara_flag=HAL_Scara_Action(ball_id_pos[id][0],ball_id_pos[id][1],SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);//scara开环移动到目标球上方
			comm_finish_flag=HAL_Comm_Action(ball_gantry_min_pos,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);                          //龙门架持续向上移动
			//-----跳转-----------------------------------------------------------------------
			//当且仅当移动到位才能向下，避免被过远的球吸引走目标
			if ((scara_flag==1) && (comm_finish_flag==1))
			{
				if(Count_Delay(100,2))
				{
					Pick_BlockBall_State++;
				}
			}
		break;
		
		//=============case 1:数据有效时的追球==============================================
		case 1:
			//-----输入---------------------------------------------------------------------
			R2_Actor_Vision_ValidCheck_Filter(VISION_WINDOW_SIZE,&pick_valid_percent,&pick_valid_var,&(pic_camera_pos_x),&(pic_camera_pos_y));
			pick_camera_mean_pos.x=pic_camera_pos_x;
			pick_camera_mean_pos.y=pic_camera_pos_y;
			pick_chassis_mean_pos=R2_Actor_Axis_Convert(pick_camera_mean_pos);           //将窗口的有效均值变换坐标系到车体
		
			//-----输出----------------------------------------------------------------------
			pick_output_x=DacePID_Normal_Ctrl(0.0f,pick_chassis_mean_pos.x,&pick_x_pid);
			pick_output_y=DacePID_Normal_Ctrl(0.0f,pick_chassis_mean_pos.y,&pick_y_pid);
			comm_finish_flag=HAL_Scara_Action(pick_output_x,pick_output_y,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(ball_gantry_min_pos,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD);
			//-----跳转-----------------------------------------------------------------------
			
					//情况1：数据不再有效，可以分为两种情况，完全看不到，或者是偶尔看得到。不如先统一当成偶尔看得到(case2)处理，然后在case2中处理完全看不到的情况
				if ((pick_valid_percent<=VISION_MIN_VALID_PERCENT))//||(pick_valid_var>=VISION_MAX_VALID_VAR))
					Pick_BlockBall_State=2;
				
				//情况2：输出均进入死区，意味着球已经在吸盘底下了，此时开始捡球(case10)
				if ((pick_output_x==0)&&(pick_output_y==0))
					Pick_BlockBall_State=3;
				
				if(Count_Delay(1000, 39))
				{
					Count_Delay_Clear(39);
					return 2;
				}
			
		
		break;
		
		//==========case 2:数据无效时的追球==================================================
		case 2:
			R2_Actor_Vision_ValidCheck_Filter(VISION_WINDOW_SIZE,&pick_valid_percent,&pick_valid_var,&(pic_camera_pos_x),&(pic_camera_pos_y));
			pick_camera_mean_pos.x=pic_camera_pos_x;
			pick_camera_mean_pos.y=pic_camera_pos_y;
			pick_chassis_mean_pos=R2_Actor_Axis_Convert(pick_camera_mean_pos);           //将窗口的有效均值变换坐标系到车体
		
			//-----输出----------------------------------------------------------------------
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD);
			comm_finish_flag=HAL_Scara_Action(0.95f*pick_output_x,0.95f*pick_output_y,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);//将速度降低到原先的0.95倍，提供缓冲
			pick_output_x=0.95f*pick_output_x;//指数递减
			pick_output_y=0.95f*pick_output_y;
			HAL_Comm_Action(ball_gantry_min_pos,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
			//-----跳转-----------------------------------------------------------------------

			//情况1：数据再次有效，重新返回状态1
			if ((pick_valid_percent>=VISION_MIN_VALID_PERCENT))//&&(pick_valid_var<=VISION_MAX_VALID_VAR))
				Pick_BlockBall_State=1;
			
			if(Count_Delay(1000, 39))
			{
				Count_Delay_Clear(39);
				return 2;
			}
			//情况3：在数据无效时进入死区，不妨取了球试试？？？(待验证)
//			else if ((pick_output_x==0)&&(pick_output_y==0))
//				Pick_BlockBall_State=3;
		break;
		
		//==============case 3: 把球吸住========================================================
		case 3:
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD);
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			comm_finish_flag=HAL_Comm_Action(ball_pick_gantry,ACTOR_DOWN_POS,1,1,GANTRY_CTRL_TYPE_POS);
			
			if (comm_finish_flag==1 || Count_Delay(400, 37)) 
			{	
				Pick_BlockBall_State++;
				Count_Delay_Clear(37);
			}
		break;
		
		//==============case 4: 把球提起来=======================================================
		case 4:
			comm_finish_flag=0;
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD);
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			comm_finish_flag=HAL_Comm_Action(10500.0f,ACTOR_DOWN_POS,1,1,GANTRY_CTRL_TYPE_POS);
			if (comm_finish_flag==1 || Count_Delay(600, 37)) 
			{
				Pick_BlockBall_State=0;
				Count_Delay_Clear(37);
				return 1;
			}
		break;
	}
	return 0;
}

/**
 * @name: Up_Pick_BlockBall
 * @brief:仅控制上层机构移动到取球点上方，提高效率
 **/
int8_t Up_Pick_BlockBall_first(uint8_t id)
{
	int8_t finish_flag;
	HAL_Scara_Action(ball_id_pos[id][0],ball_id_pos[id][1],SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);//scara开环移动到目标球上方
	finish_flag=HAL_Comm_Action(600.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);                          //龙门架持续向上移动
	
	return finish_flag;
}

int8_t Up_Pick_BlockBall(uint8_t id)
{
	int8_t finish_flag;
	HAL_Scara_Action(ball_id_pos[id][0],ball_id_pos[id][1],SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);//scara开环移动到目标球上方
	finish_flag=HAL_Comm_Action(ball_gantry_min_pos,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);                          //龙门架持续向上移动
	
	return finish_flag;
}

//=======================================================================================
#define CUP_CAMERA_CENTER_SCARA_MAIN_DEG 150.0f

#define CHASSIS_STT_Y_BOREDER_POS 8000.0f
#define CHASSIS_MAX_Y_BORDER_POS 10000.0f
#define CHASSIS_MAX_Y_BORDER_SPD 60.0f
float Get_Pos_Spd_Limit_P(float shock_pos,float limit_start_pos,float limit_start_spd,float current_pos,float current_spd)
{
	if (current_spd<=0.0f)            return current_spd;
	if (current_pos<=limit_start_pos) return current_spd;
	else if (current_pos>=shock_pos)  return 0;
	else                              return limit_start_spd*((shock_pos-current_pos)/(shock_pos-limit_start_pos));
}

float Get_Pos_Spd_Limit_N(float shock_pos,float limit_start_pos,float limit_start_spd,float current_pos,float current_spd)
{
	if (current_spd>=0.0f)            return current_spd;
	if (current_pos>=limit_start_pos) return current_spd;
	else if (current_pos<=shock_pos)  return 0;
	else                              return limit_start_spd*((current_pos-shock_pos)/(shock_pos-limit_start_pos));
}

int8_t UpCh_Pick_IsolateBall(uint8_t zone)
{
	uint8_t finish_flag[3];
	float zone_compensate;
	
	if (zone==ZONE_RED) zone_compensate=1.0f;
	else                zone_compensate=-1.0f;
	//------------------------vision filter--------------------------------------------
	Vision_Cup_ValidCheck_Main(4);
	Vision_Cup_Valid_Get_Performance(&isolate_ball_valid_percent,&isolate_ball_var_x,&isolate_ball_var_y);
	Vision_Cup_Valid_Get_Data(&isolate_ball_mean_x,&isolate_ball_mean_y,&isolate_ball_mean_d);
	R2_Actor_Vision_ValidCheck_Filter(VISION_WINDOW_SIZE,&pick_valid_percent,&pick_valid_var,&(pic_camera_pos_x),&(pic_camera_pos_y));
	
	switch(Pick_IsolateBall_State)
	{
		//---------车体移动到只能看到外三分有效球的位置，并等待球的稳定------------------
		case 0:
			//输出
			HAL_Chassis_Ctrl(4100.0f,10250.0f,90.0f,AGV_CTRL_TYPE_POS);
			HAL_Scara_Action(150.0f,-159.0f,SCARA_CTRL_TYPE_SPOS,RELATIVE_SCARA);
			HAL_Comm_Action(7500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);

			//跳转
			if (isolate_ball_valid_percent>0.5f && isolate_ball_var_x<80.0f && isolate_ball_var_y<80.0f)
			{
				Pick_IsolateBall_State=1;
			}
		break;
		
		//----------------数据有效时底盘跟球---------------------------------
		case 1:
			//get pid diff output for chassis and scara_main
			isolate_ball_scara_output_main=DacePID_Normal_Ctrl(Cup_Center_Pixcel,Vision_Cup_Get_Ball_Pos_X(),&FindBall_Main_Pid);
			isolate_ball_chassis_output_r=60.0f;
		
			//get the camera bias of arena
			SCARA_AXIS scara_pos_now=R2_Scara_Get_SPos();
			float      camera_true_angle=scara_pos_now.joint_angle_main-60.f*DEG2RAD+HAL_Chassis_Get_Z()*DEG2RAD;
			//float camera_areana_angle=
		
			//get bias output of chassis along with scara_main
			isolate_ball_chassis_output_x=isolate_ball_chassis_output_r*cosf(camera_true_angle);
			isolate_ball_chassis_output_y=isolate_ball_chassis_output_r*sinf(camera_true_angle);
			isolate_ball_chassis_output_y=Get_Pos_Spd_Limit_N(7800.0f,8800.0f,60.0f,HAL_Chassis_Get_Y(),isolate_ball_chassis_output_y);
			isolate_ball_chassis_output_y=Get_Pos_Spd_Limit_P(10000.0f,11000.0f,60.0f,HAL_Chassis_Get_Y(),isolate_ball_chassis_output_y);
		
			//输出
			//HAL_Chassis_Ctrl(50.0f,isolate_ball_chassis_output_y,AGV_CTRL_TYPE_SPD);
			//HAL_Scara_Action(CUP_CAMERA_CENTER_SCARA_MAIN_DEG,-160.0f,SCARA_CTRL_TYPE_SPOS,RELATIVE_SCARA);
			HAL_Comm_Action(7500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);

			//跳转
			if (isolate_ball_valid_percent<0.5f || isolate_ball_var_x>=80.0f || isolate_ball_var_y>=80.0f)
			{
				Pick_IsolateBall_State=2;//数据存疑！
			}
			else if (Vision_Cup_Get_Ball_Pos_Y()<=100.0f)
			{
				Pick_IsolateBall_State=3;//数据有效+到达位置，允许捡球；数据无效+到达位置，不允许捡球
			}
		break;

		//----------------数据存疑时停车等待数据稳定---------------------------
		case 2:
			//输出
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD);
			HAL_Scara_Action(150.0f,-159.0f,SCARA_CTRL_TYPE_SPOS,RELATIVE_SCARA);
			HAL_Comm_Action(4500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);

			//跳转
			if (isolate_ball_valid_percent<0.2f || isolate_ball_var_x>=60.0f || isolate_ball_var_y>=60.0f)
			{
				Pick_IsolateBall_State=0;//数据丢失！回到出发点，等待球出现
			}
			else if (isolate_ball_valid_percent>0.5f && isolate_ball_var_x<30.0f && isolate_ball_var_y<30.0f)
			{
				Pick_IsolateBall_State=1;//数据回来了
			}
		break;

		//---------------------伸出手臂----------------------------------------------------
		case 3:
			//输出
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD);
			finish_flag[0]=HAL_Scara_Action(130.0f,-90.0f,SCARA_CTRL_TYPE_SPOS,RELATIVE_SCARA);
			finish_flag[1]=HAL_Comm_Action(7500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);

			//跳转
			if (finish_flag[0] && finish_flag[1])
			{
				Pick_IsolateBall_State=4;
			}
		break;

		//---------------------数据有效时，手臂跟球-------------------------------------------
		case 4:
			//输出
			pick_camera_mean_pos.x=pic_camera_pos_x;
			pick_camera_mean_pos.y=pic_camera_pos_y;
			pick_chassis_mean_pos=R2_Actor_Axis_Convert(pick_camera_mean_pos);           //将窗口的有效均值变换坐标系到车体

			isolate_ball_scara_out_x=DacePID_Normal_Ctrl(0.0f,pick_chassis_mean_pos.x,&pick_x_pid);
			isolate_ball_scara_out_y=DacePID_Normal_Ctrl(0.0f,pick_chassis_mean_pos.y,&pick_y_pid);

			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD);
			HAL_Scara_Action(isolate_ball_scara_out_x,isolate_ball_scara_out_x,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(7500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);

			//跳转
			if ((pick_valid_percent<VISION_MIN_VALID_PERCENT)||(pick_valid_var>VISION_MAX_VALID_VAR))
			{
				Pick_IsolateBall_State=5;//数据开始存疑
			}
			if (isolate_ball_scara_out_x==0.0f && isolate_ball_scara_out_x==0.0f)
			{
				Pick_IsolateBall_State=6;//输出进入死区，开始捡球
			}
		break;

		//---------------------数据存疑时，输出指数递减----------------------------------------
		case 5:
			//输出
			R2_Actor_Vision_ValidCheck_Filter(VISION_WINDOW_SIZE,&pick_valid_percent,&pick_valid_var,&(pic_camera_pos_x),&(pic_camera_pos_y));
			pick_camera_mean_pos.x=pic_camera_pos_x;
			pick_camera_mean_pos.y=pic_camera_pos_y;
			pick_chassis_mean_pos=R2_Actor_Axis_Convert(pick_camera_mean_pos);           //将窗口的有效均值变换坐标系到车体

			isolate_ball_scara_out_x=isolate_ball_scara_out_x*0.95f;
			isolate_ball_scara_out_y=isolate_ball_scara_out_y*0.95f;

			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD);
			HAL_Scara_Action(isolate_ball_scara_out_x,isolate_ball_scara_out_x,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(7500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);

			//跳转
			if ((pick_valid_percent>=VISION_MIN_VALID_PERCENT)&&(pick_valid_var<=VISION_MAX_VALID_VAR))
			{
				Pick_IsolateBall_State=4;//数据重新有效，继续跟球
			}
			if ((pick_valid_percent<=0.1f)||(pick_valid_var>=VISION_MAX_VALID_VAR*1.5f))
			{
				Pick_IsolateBall_State=0;//数据彻底丢失，回到高低，等待重新开始
			}
		break;

		//----------------------取球----------------------------------------------------------
		case 6:
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD);
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			finish_flag[0]=HAL_Comm_Action(0.0f,ACTOR_DOWN_POS,1,1,GANTRY_CTRL_TYPE_POS);

			if (finish_flag[0])
			{
				Pick_IsolateBall_State=7;
			}
		break;

		//----------------------抬球----------------------------------------------------------
		case 7:
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD);
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			finish_flag[0]=HAL_Comm_Action(2000.0f,ACTOR_DOWN_POS,1,1,GANTRY_CTRL_TYPE_POS);

			if (finish_flag[0] || Count_Delay(400, 37))
			{
				Pick_IsolateBall_State=0;
				Count_Delay_Clear(37);
				return 1;
			}
		break;
	}
	return 0;
}
/*********************************************************************
 * 
 * @addtogroup:复合动作-跑点
 * 
 * SZ到Block:     最后一段跑点把手臂伸出去
 * Block到Choice: 伸手臂到不挡视野而且重心尽可能低的位置，让底盘摆正；
 * 
 * --------------------------------------------
 *                               出发区SZ   
 *  Silo1    Choice_p
 *  Silo2    Choice_p       Block1 /\ Block4
 *  Silo3    Choice_p             /  \
 *  Silo4    Choice_p             \  /
 *  Silo5    Choice_p       Block2 \/ Block3
 * 
 * --------------------------------------------
 * 待测试：斜着出三区是否能避免将球带离三区，以及是否有必要考虑这种情况
 * 
 * *******************************************************************/
uint8_t arriver_flag;
/**
 * @addtogroup: SZ_tp_Block_x
 * @brief:本杰明跑点，指定面前的球和红蓝半区，实现从出发区前往取球区
 * @usage:本函数既控制底盘也控制上层
 **/
int8_t Run_to_Block1_State;
int8_t SZ_to_Block1(uint8_t zone,uint8_t ball_id)
{
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	switch(Run_to_Block1_State)
	{
		//to II
		case 0:
			arriver_flag=AGV_Init_Angle();
			if (arriver_flag==1) Run_to_Block1_State=1;//1
		break;
		//II at 1
		case 1:
			HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
			arriver_flag=HAL_Chassis_Ctrl(0.0f*zone_compensate,5400.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);
			if (arriver_flag==7) Run_to_Block1_State++;//1
		break;
		//II at 2
		case 2:
			HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
			if (zone==ZONE_RED) arriver_flag=HAL_Chassis_Ctrl(3750.0f*zone_compensate,6100.0f,0.0f,AGV_CTRL_TYPE_POS);//3950
			else                arriver_flag=HAL_Chassis_Ctrl(3750.0f*zone_compensate,6100.0f,0.0f,AGV_CTRL_TYPE_POS);
			if (arriver_flag==2) Run_to_Block1_State++;//5//3
		break;
		//go up
		case 3:
			HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
			if (zone==ZONE_RED) arriver_flag=HAL_Chassis_Ctrl(3750.0f*zone_compensate,8650.0f,0.0f,AGV_CTRL_TYPE_POS);//3950
			else                arriver_flag=HAL_Chassis_Ctrl(3750.0f*zone_compensate,8650.0f,0.0f,AGV_CTRL_TYPE_POS);
			if (arriver_flag==2) Run_to_Block1_State++;//3//4
		break;
		
		case 4:
			HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
			arriver_flag=HAL_Chassis_Ctrl(3750.0f*zone_compensate,8650.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);//970,8820
			if (arriver_flag==2) Run_to_Block1_State++;		//2				//8900
		break;
		
		case 5:
			CombCtrl_Param_ReInit();
			Up_Pick_BlockBall(ball_id);
			arriver_flag=HAL_Chassis_Ctrl(1200.0f*zone_compensate,8350.0f,45.0f*zone_compensate,AGV_CTRL_TYPE_POS);//850,8800
			if (arriver_flag==2) return 1;//2
		break;
	}
	return 0;
}

//int8_t Run_to_Block1_State;
//int8_t SZ_to_Block1(uint8_t zone,uint8_t ball_id)
//{
//	float zone_compensate;
//	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
//	else                 zone_compensate=1.0f;
//	
//	switch(Run_to_Block1_State)
//	{
//		//to II
//		case 0:
//			arriver_flag=AGV_Init_Angle();
//			if (arriver_flag==1) Run_to_Block1_State=1;//1
//		break;
//		//II at 1
//		case 1:
//			HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
//			HAL_Comm_Action(0.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
//			arriver_flag=HAL_Chassis_Ctrl(0.0f*zone_compensate,5400.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);
//			if (arriver_flag==7) Run_to_Block1_State++;//1
//		break;
//		//II at 2
//		case 2:
//			HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
//			HAL_Comm_Action(0.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
//			if (zone==ZONE_RED) arriver_flag=HAL_Chassis_Ctrl(3750.0f*zone_compensate,6100.0f,0.0f,AGV_CTRL_TYPE_POS);//3950
//			else                arriver_flag=HAL_Chassis_Ctrl(3750.0f*zone_compensate,6100.0f,0.0f,AGV_CTRL_TYPE_POS);
//			if (arriver_flag==2) Run_to_Block1_State++;//5//3
//		break;
//		//go up
//		case 3:
//			HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
//			HAL_Comm_Action(0.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
//			if (zone==ZONE_RED) arriver_flag=HAL_Chassis_Ctrl(3750.0f*zone_compensate,8650.0f,0.0f,AGV_CTRL_TYPE_POS);//3950
//			else                arriver_flag=HAL_Chassis_Ctrl(3750.0f*zone_compensate,8650.0f,0.0f,AGV_CTRL_TYPE_POS);
//			if (arriver_flag==2) Run_to_Block1_State++;//3//4
//		break;
//		
//		case 4:
//			HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
//			HAL_Comm_Action(0.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
//			arriver_flag=HAL_Chassis_Ctrl(1150.0f*zone_compensate,8900.0f+40.0f,45.0f*zone_compensate,AGV_CTRL_TYPE_POS);//970,8820
//			if (arriver_flag==2) Run_to_Block1_State++;		//2				//8900
//		break;
//		
//		case 5:
//			CombCtrl_Param_ReInit();
//			Up_Pick_BlockBall(ball_id);
//			arriver_flag=HAL_Chassis_Ctrl(950.0f*zone_compensate,8900.0f+40.0f,45.0f*zone_compensate,AGV_CTRL_TYPE_POS);//850,8800
//			if (arriver_flag==2) return 1;//2
//		break;
//	}
//	return 0;
//}


int8_t Run_to_Block2_State;
int8_t SZ_to_Block2(uint8_t zone,uint8_t ball_id)
{
		float zone_compensate;
		if (zone==ZONE_BLUE) zone_compensate=-1.0f;
		else                 zone_compensate=1.0f;
    
		switch(Run_to_Block2_State)
    {
        case 0:
            Get_IrZero_Pos(1);
            arriver_flag=AGV_Init_Angle();
            if (arriver_flag==1) Run_to_Block2_State++;
        break;
        
        case 1:
					HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
					HAL_Comm_Action(800.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
					arriver_flag=HAL_Chassis_Ctrl(0.0f*zone_compensate,5400.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);
					if (arriver_flag==1) Run_to_Block1_State++;
				break;
				//II at 2
				case 2:
					HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
					HAL_Comm_Action(800.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
					if (zone==ZONE_RED) arriver_flag=HAL_Chassis_Ctrl(4300.0f*zone_compensate,6000.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);//3950
					else                arriver_flag=HAL_Chassis_Ctrl(4300.0f*zone_compensate,6000.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);
					if (arriver_flag==3) Run_to_Block1_State++;
				break;
        
        case 3:
            HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
            HAL_Comm_Action(800.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
            arriver_flag=HAL_Chassis_Ctrl(3750.0f*zone_compensate,9000.0f+150.0f,60.0f,AGV_CTRL_TYPE_POS);
            if (arriver_flag==4) Run_to_Block2_State++;
        break;
        
        case 4:
			CombCtrl_Param_ReInit();
            Up_Pick_BlockBall(ball_id);
            arriver_flag=HAL_Chassis_Ctrl(950.0f*zone_compensate,9780.0f+150.0f,135.0f,AGV_CTRL_TYPE_POS);
        break;
    }
}

int8_t Run_to_Block3_State;
int8_t SZ_to_Block3(uint8_t zone,uint8_t ball_id)
{
		float zone_compensate;
		if (zone==ZONE_BLUE) zone_compensate=-1.0f;
		else                 zone_compensate=1.0f;
    
		switch(Run_to_Block3_State)
    {
        case 0:
            Get_IrZero_Pos(1);
            arriver_flag=AGV_Init_Angle();
            if (arriver_flag==1) Run_to_Block3_State++;
        break;
        
        case 1:
            HAL_Scara_Action(0.0f,-100.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
            HAL_Comm_Action(800.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
            arriver_flag=HAL_Chassis_Ctrl(0.0f,5400.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);
            if (arriver_flag==1) Run_to_Block3_State++;
        break;
        
        case 2:
            HAL_Scara_Action(0.0f,-100.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
            HAL_Comm_Action(800.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
            arriver_flag=HAL_Chassis_Ctrl(4300.0f*zone_compensate,6000.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);
            if (arriver_flag==3) Run_to_Block3_State++;
        break;
        
        case 3:
            HAL_Scara_Action(0.0f,-100.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
            HAL_Comm_Action(800.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
            arriver_flag=HAL_Chassis_Ctrl(3750.0f*zone_compensate,9000.0f+150.0f,80.0f,AGV_CTRL_TYPE_POS);
            if (arriver_flag==4) Run_to_Block3_State++;
        break;
        
        case 4:
            HAL_Scara_Action(0.0f,-100.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
            HAL_Comm_Action(800.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
            arriver_flag=HAL_Chassis_Ctrl(700.0f*zone_compensate,11200.0f+150.0f,200.0f,AGV_CTRL_TYPE_POS);
            if (arriver_flag==5) Run_to_Block3_State++;
        break;
        
        case 5:
			CombCtrl_Param_ReInit();
            Up_Pick_BlockBall(ball_id);
            arriver_flag=HAL_Chassis_Ctrl(210.0f*zone_compensate,9750.0f+150.0f,225.0f,AGV_CTRL_TYPE_POS);
        break;
    }
}


int8_t Run_to_Block4_State;
int8_t SZ_to_Block4(uint8_t zone,uint8_t ball_id)
{
		float zone_compensate;
		if (zone==ZONE_BLUE) zone_compensate=-1.0f;
		else                 zone_compensate=1.0f;
    
		switch(Run_to_Block4_State)
    {
        case 0:
            Get_IrZero_Pos(1);
            arriver_flag=AGV_Init_Angle();
            if (arriver_flag==1) Run_to_Block4_State++;
        break;
        
        case 1:
					HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
					HAL_Comm_Action(800.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
					arriver_flag=HAL_Chassis_Ctrl(0.0f*zone_compensate,5400.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);
					if (arriver_flag==1) Run_to_Block4_State++;
				break;
				//II at 2
				case 2:
					HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
					HAL_Comm_Action(800.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
					if (zone==ZONE_RED) arriver_flag=HAL_Chassis_Ctrl(4300.0f*zone_compensate,6000.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);//3950
					else                arriver_flag=HAL_Chassis_Ctrl(4300.0f*zone_compensate,6000.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);
					if (arriver_flag==3) Run_to_Block4_State++;
				break;
        
        case 3:
            HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
            HAL_Comm_Action(0.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
            arriver_flag=HAL_Chassis_Ctrl(3750.0f*zone_compensate,8000.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);
            if (arriver_flag==4) Run_to_Block4_State++;
        break;
        
        case 4:
            HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
            HAL_Comm_Action(0.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
            arriver_flag=HAL_Chassis_Ctrl(500.0f*zone_compensate,8900.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);
            if (arriver_flag==4) Run_to_Block4_State++;
        break;
        
        case 5:
			CombCtrl_Param_ReInit();
            Up_Pick_BlockBall(ball_id);
            arriver_flag=HAL_Chassis_Ctrl(210.0f*zone_compensate,8900.0f+150.0f,-45.0f,AGV_CTRL_TYPE_POS);
        break;
    }
}

int8_t Run_to_Center_State;
int8_t Retry_To_III_Center(uint8_t zone)
{
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	switch(Run_to_Center_State)
	{
		case 0:
			arriver_flag=AGV_Init_Angle();
			if (arriver_flag==1) Run_to_Center_State=1;//1
		break;
		case 1:
			HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
			arriver_flag=HAL_Chassis_Ctrl(0.0f*zone_compensate,7000.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);
			if (arriver_flag==7) Run_to_Center_State++;//1
		break;
		case 2:
			HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
			if (zone==ZONE_RED) arriver_flag=HAL_Chassis_Ctrl(3950.0f*zone_compensate,7000.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);//3950
			else                arriver_flag=HAL_Chassis_Ctrl(3950.0f*zone_compensate,7000.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);
			if (arriver_flag==2) Run_to_Center_State++;//3
		break;
		case 3:
			HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
			if (zone==ZONE_RED) arriver_flag=HAL_Chassis_Ctrl(3950.0f*zone_compensate,10000.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);//3950
			else                arriver_flag=HAL_Chassis_Ctrl(3950.0f*zone_compensate,10000.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);
			if (arriver_flag==2) Run_to_Center_State++;//4
		break;
		
		case 4:
			HAL_Scara_Action(0.0f,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
			if (zone==ZONE_RED) arriver_flag=HAL_Chassis_Ctrl(3950.0f*zone_compensate,10000.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);//3950
			else                arriver_flag=HAL_Chassis_Ctrl(3950.0f*zone_compensate,10000.0f+150.0f,0.0f,AGV_CTRL_TYPE_POS);
			if (arriver_flag==2) return 1;//4
		break;
		
		
	}
	return 0;
}





//============================================================================================

/**
 * @addtogroup: Blockx_to_Choice
 * @brief:前往离自己最近的决策点，即直行点
 * @usage:本函数既控制底盘也控制上层
 **/
int8_t Block1_to_Choice_State;
int8_t Block1_to_Choice(uint8_t zone)
{
	int8_t finish_flag[2];
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	switch(Block1_to_Choice_State)
	{
		//区域1直接转弯，不会撞球的
		case 0:
			finish_flag[0]=HAL_Chassis_Ctrl(60.0f*zone_compensate,0.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_LKZ_SPD);
			finish_flag[1]=HAL_Scara_Action(0.0f*zone_compensate,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_DIFF_POS);
			if ((finish_flag[0])&&(finish_flag[1])&& (fabsf(HAL_Chassis_Get_X()-2000.0f*zone_compensate)<=100.0f)) 
			{
				HAL_Chassis_Reset(60.0f*zone_compensate,0.0f,0.0f);
				return 1;
			}
			else
			{
				return 0;
			}
		break;
	}
}

int8_t Block2_to_Choice_State;
int8_t Block2_to_Choice(uint8_t zone)
{
	int8_t finish_flag[2];
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	switch(Block2_to_Choice_State)
	{
		//区域2直接转弯，不会撞球的
		case 0:
			finish_flag[0]=HAL_Chassis_Ctrl(60.0f*zone_compensate,0.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_LKZ_SPD);
			finish_flag[1]=HAL_Scara_Action(300.0f*zone_compensate,100.0f,SCARA_CTRL_TYPE_DPOS,ABSOLUTE_SCARA);
			finish_flag[1]=1;
			if ((finish_flag[0])&&(finish_flag[1])) 
			{
				HAL_Chassis_Reset(60.0f*zone_compensate,0.0f,0.0f);
				return 1;
			}
			else
			{
				return 0;
			}
		break;
	}
}

int8_t Block3_to_Choice_State;
int8_t Block3_to_Choice(uint8_t zone)
{
	int8_t finish_flag[2];
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	switch(Block3_to_Choice_State)
	{
		//exit
		case 0:
			finish_flag[0]=HAL_Chassis_Ctrl(850.0f*zone_compensate,10000.0f,225.0f*zone_compensate,AGV_CTRL_TYPE_POS);
			finish_flag[1]=HAL_Scara_Action(300.0f*zone_compensate,100.0f,SCARA_CTRL_TYPE_DPOS,ABSOLUTE_SCARA); //zuo biao xi
//			if ((finish_flag[0])) 
//				Block3_to_Choice_State++;
//		break;
//		
//		//run
//		case 1:
//			finish_flag[0]=HAL_Chassis_Ctrl(60.0f*zone_compensate,0.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_LKZ_SPD);
//			finish_flag[1]=HAL_Scara_Action(300.0f*zone_compensate,100.0f,SCARA_CTRL_TYPE_DPOS,ABSOLUTE_SCARA);
//			finish_flag[1]=1;
			if ((finish_flag[0])&&(finish_flag[1])) 
			{
//				HAL_Chassis_Reset(60.0f*zone_compensate,0.0f,0.0f);
//				Block3_to_Choice_State=0;
				return 1;
			}
			else
			{
				return 0;
			}
		break;
	}
}


int8_t Block4_to_Choice_State;
int8_t Block4_to_Choice(uint8_t zone)
{
	int8_t finish_flag[2];
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	switch(Block4_to_Choice_State)
	{
		//exit
		case 0:
			finish_flag[0]=HAL_Chassis_Ctrl(60.0f*zone_compensate,0.0f,45.0f*zone_compensate,AGV_CTRL_TYPE_LKZ_SPD);
			finish_flag[1]=HAL_Scara_Action(300.0f*zone_compensate,100.0f,SCARA_CTRL_TYPE_DPOS,ABSOLUTE_SCARA);
			if ((finish_flag[0])) 
				Block4_to_Choice_State++;
		break;
		
		//run
		case 1:
			finish_flag[0]=HAL_Chassis_Ctrl(60.0f*zone_compensate,0.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_LKZ_SPD);
			finish_flag[1]=HAL_Scara_Action(300.0f*zone_compensate,100.0f,SCARA_CTRL_TYPE_DPOS,ABSOLUTE_SCARA);
			finish_flag[1]=1;
			if ((finish_flag[0])&&(finish_flag[1])) 
			{
				HAL_Chassis_Reset(60.0f*zone_compensate,0.0f,0.0f);
				Block4_to_Choice_State=0;
				return 1;
			}
			else
			{
				return 0;
			}
		break;
	}
}

int8_t Isolate_to_Choice(uint8_t zone)
{
	int8_t finish_flag[2];
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	finish_flag[0]=HAL_Chassis_Ctrl(3700.0f*zone_compensate,10000.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);
	finish_flag[1]=HAL_Scara_Action(300.0f*zone_compensate,100.0f,SCARA_CTRL_TYPE_DPOS,ABSOLUTE_SCARA);
	if ((finish_flag[0])&&(finish_flag[1])) 
	{
		return 1;
	}
	else
	{
		return 0;
	}
	
}




//=================================================================================================

/**
 * @addtogroup: Choice_to_Silo_x
 * @brief:本杰明跑点，直行完成决策后冲向目标球
 * @usage:本函数既控制底盘也控制上层
 **/

int8_t siloing(uint8_t zone)
{
    HAL_Chassis_Ctrl(0.0,0.0,0.0,AGV_CTRL_TYPE_SPD);
    HAL_Scara_Action(0.0f,-500.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
    HAL_Comm_Action(13500.0f,ACTOR_UP_POS,0,0,GANTRY_CTRL_TYPE_POS);
    
    if (Count_Delay(500,40)) return 1;
    else                     return 0;
}

int8_t Choice_to_Silo1(uint8_t zone)
{
    uint8_t finish_flag[3];
    float zone_compensate;
    if (zone==ZONE_BLUE) zone_compensate=-1.0f;
    else                 zone_compensate=1.0f;
    
    
    //Laser_Reset_GPS_III(zone);
    
    finish_flag[0]=HAL_Chassis_Ctrl(4380.0f*zone_compensate,7350.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);
    finish_flag[1]=HAL_Scara_Action(0.0f*zone_compensate,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
    finish_flag[2]=HAL_Comm_Action(ball_pick_gantry + 100.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
    
    finish_flag[1]=1;
    finish_flag[2]=1;
    if ((finish_flag[0]==2) && finish_flag[1] && finish_flag[2])
        return 1;
    else 
        return 0;
}

int8_t Choice_to_Silo1_ready(uint8_t zone)
{
    uint8_t finish_flag[3];
    float zone_compensate;
    if (zone==ZONE_BLUE) zone_compensate=-1.0f;
    else                 zone_compensate=1.0f;
    
    
    //Laser_Reset_GPS_III(zone);
    
    finish_flag[0]=HAL_Chassis_Ctrl(4380.0f*zone_compensate,7350.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);
    finish_flag[1]=HAL_Scara_Action(0.0f*zone_compensate,-500.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
    finish_flag[2]=HAL_Comm_Action(14500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
    
    finish_flag[1]=1;
    if ((finish_flag[0]==2) && finish_flag[1] && finish_flag[2] == 1)
        return 1;
    else 
        return 0;
}

int8_t Choice_to_Silo1_done(uint8_t zone)
{
    uint8_t finish_flag[3];
    float zone_compensate;
    if (zone==ZONE_BLUE) zone_compensate=-1.0f;
    else                 zone_compensate=1.0f;
    
    
    //Laser_Reset_GPS_III(zone);
    
    finish_flag[0]=HAL_Chassis_Ctrl(5050.0f*zone_compensate,7350.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);//4780,8010
    finish_flag[1]=HAL_Scara_Action(0.0f*zone_compensate,-500.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
    finish_flag[2]=HAL_Comm_Action(14500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
    
    finish_flag[1]=1;
    if ((finish_flag[0]==2) && finish_flag[1] && finish_flag[2] == 1)
        return 1;
    else 
        return 0;
}

int8_t Choice_to_Silo2(uint8_t zone)
{
    uint8_t finish_flag[3];
    float zone_compensate;
    if (zone==ZONE_BLUE) zone_compensate=-1.0f;
    else                 zone_compensate=1.0f;
    
    //Laser_Reset_GPS_III(zone);
    
    finish_flag[0]=HAL_Chassis_Ctrl(4280.0f*zone_compensate,8150.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);//8550
    finish_flag[1]=HAL_Scara_Action(0.0f*zone_compensate,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
    finish_flag[2]=HAL_Comm_Action(ball_pick_gantry + 100.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
    
    finish_flag[1]=1;
    finish_flag[2]=1;
    if ((finish_flag[0]==2) && finish_flag[1] && finish_flag[2])
        return 1;
    else 
        return 0;
}

int8_t Choice_to_Silo2_ready(uint8_t zone)
{
    uint8_t finish_flag[3];
    float zone_compensate;
    if (zone==ZONE_BLUE) zone_compensate=-1.0f;
    else                 zone_compensate=1.0f;
    
    
    //Laser_Reset_GPS_III(zone);
    
    finish_flag[0]=HAL_Chassis_Ctrl(4280.0f*zone_compensate,8150.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);
    finish_flag[1]=HAL_Scara_Action(0.0f*zone_compensate,-500.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
    finish_flag[2]=HAL_Comm_Action(14500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
    
    finish_flag[1]=1;
    if ((finish_flag[0]==2) && finish_flag[1] && finish_flag[2] == 1)
        return 1;
    else 
        return 0;
}

int8_t Choice_to_Silo2_done(uint8_t zone)
{
    uint8_t finish_flag[3];
    float zone_compensate;
    if (zone==ZONE_BLUE) zone_compensate=-1.0f;
    else                 zone_compensate=1.0f;
    
    
    //Laser_Reset_GPS_III(zone);
    
    finish_flag[0]=HAL_Chassis_Ctrl(5050.0f*zone_compensate,8150.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);//4780,8900
    finish_flag[1]=HAL_Scara_Action(0.0f*zone_compensate,-500.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
    finish_flag[2]=HAL_Comm_Action(14500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
    
    finish_flag[1]=1;
    if ((finish_flag[0]==2) && finish_flag[1] && finish_flag[2] == 1)
        return 1;
    else 
        return 0;
}

int8_t Choice_to_Silo3(uint8_t zone)
{
    uint8_t finish_flag[3];
    float zone_compensate;
    if (zone==ZONE_BLUE) zone_compensate=-1.0f;
    else                 zone_compensate=1.0f;
    
    //Laser_Reset_GPS_III(zone);
    
    finish_flag[0]=HAL_Chassis_Ctrl(4380.0f*zone_compensate,8850.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);//9300
    finish_flag[1]=HAL_Scara_Action(0.0f*zone_compensate,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
    finish_flag[2]=HAL_Comm_Action(ball_pick_gantry + 100.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
    
    finish_flag[1]=1;
    finish_flag[2]=1;
    if ((finish_flag[0]==2) && finish_flag[1] && finish_flag[2])
        return 1;
    else 
        return 0;
}

int8_t Choice_to_Silo3_ready(uint8_t zone)
{
    uint8_t finish_flag[3];
    float zone_compensate;
    if (zone==ZONE_BLUE) zone_compensate=-1.0f;
    else                 zone_compensate=1.0f;
    
    //Laser_Reset_GPS_III(zone);
    
    finish_flag[0]=HAL_Chassis_Ctrl(4380.0f*zone_compensate,8850.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);//9300
    finish_flag[1]=HAL_Scara_Action(0.0f*zone_compensate,-500.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
    finish_flag[2]=HAL_Comm_Action(14500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
    
    finish_flag[1]=1;
    if ((finish_flag[0]==2) && finish_flag[1] && finish_flag[2])
        return 1;
    else 
        return 0;
}

int8_t Choice_to_Silo3_done(uint8_t zone)
{
    uint8_t finish_flag[3];
    float zone_compensate;
    if (zone==ZONE_BLUE) zone_compensate=-1.0f;
    else                 zone_compensate=1.0f;
    
    //Laser_Reset_GPS_III(zone);
    
    finish_flag[0]=HAL_Chassis_Ctrl(5050.0f*zone_compensate,8900.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);//9300
    finish_flag[1]=HAL_Scara_Action(0.0f*zone_compensate,-500.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
    finish_flag[2]=HAL_Comm_Action(14500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
    
    finish_flag[1]=1;
    if ((finish_flag[0]==2) && finish_flag[1] && finish_flag[2])
        return 1;
    else 
        return 0;
}

int8_t Choice_to_Silo4(uint8_t zone)
{
    uint8_t finish_flag[3];
    float zone_compensate;
    if (zone==ZONE_BLUE) zone_compensate=-1.0f;
    else                 zone_compensate=1.0f;
    
    //Laser_Reset_GPS_III(zone);
    
    finish_flag[0]=HAL_Chassis_Ctrl(4580.0f*zone_compensate,9600.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);//10050
    finish_flag[1]=HAL_Scara_Action(0.0f*zone_compensate,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
    finish_flag[2]=HAL_Comm_Action(ball_pick_gantry + 100.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
    
    finish_flag[1]=1;
    finish_flag[2]=1;
    if ((finish_flag[0]==2) && finish_flag[1] && finish_flag[2])
        return 1;
    else 
        return 0;
}

int8_t Choice_to_Silo4_ready(uint8_t zone)
{
    uint8_t finish_flag[3];
    float zone_compensate;
    if (zone==ZONE_BLUE) zone_compensate=-1.0f;
    else                 zone_compensate=1.0f;
    
    //Laser_Reset_GPS_III(zone);
    
    finish_flag[0]=HAL_Chassis_Ctrl(4580.0f*zone_compensate,9600.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);//10050
    finish_flag[1]=HAL_Scara_Action(0.0f*zone_compensate,-500.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
    finish_flag[2]=HAL_Comm_Action(14500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
    
    finish_flag[1]=1;
    if ((finish_flag[0]==2) && finish_flag[1] && finish_flag[2])
        return 1;
    else 
        return 0;
}

int8_t Choice_to_Silo4_done(uint8_t zone)
{
    uint8_t finish_flag[3];
    float zone_compensate;
    if (zone==ZONE_BLUE) zone_compensate=-1.0f;
    else                 zone_compensate=1.0f;
    
    //Laser_Reset_GPS_III(zone);
    
    finish_flag[0]=HAL_Chassis_Ctrl(4780.0f*zone_compensate,10400.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);//10050
    finish_flag[1]=HAL_Scara_Action(0.0f*zone_compensate,-500.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
    finish_flag[2]=HAL_Comm_Action(14500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
    
    finish_flag[1]=1;
    if ((finish_flag[0]==2) && finish_flag[1] && finish_flag[2])
        return 1;
    else 
        return 0;
}

int8_t Choice_to_Silo5(uint8_t zone)
{
    uint8_t finish_flag[3];
    float zone_compensate;
    if (zone==ZONE_BLUE) zone_compensate=-1.0f;
    else                 zone_compensate=1.0f;
    
    //Laser_Reset_GPS_III(zone);
    
    finish_flag[0]=HAL_Chassis_Ctrl(4580.0f*zone_compensate,11150.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);//10800
    finish_flag[1]=HAL_Scara_Action(0.0f*zone_compensate,-200.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
    finish_flag[2]=HAL_Comm_Action(ball_pick_gantry + 100.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
    
    finish_flag[1]=1;
    finish_flag[2]=1;
    if ((finish_flag[0]==2) && finish_flag[1] && finish_flag[2])
        return 1;
    else 
        return 0;
}

int8_t Choice_to_Silo5_ready(uint8_t zone)
{
    uint8_t finish_flag[3];
    float zone_compensate;
    if (zone==ZONE_BLUE) zone_compensate=-1.0f;
    else                 zone_compensate=1.0f;
    
    //Laser_Reset_GPS_III(zone);
    
    finish_flag[0]=HAL_Chassis_Ctrl(4580.0f*zone_compensate,11150.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);//10800
    finish_flag[1]=HAL_Scara_Action(0.0f*zone_compensate,-500.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
    finish_flag[2]=HAL_Comm_Action(14500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
    
    finish_flag[1]=1;
    if ((finish_flag[0]==2) && finish_flag[1] && finish_flag[2])
        return 1;
    else 
        return 0;
}


int8_t Choice_to_Silo5_done(uint8_t zone)
{
    uint8_t finish_flag[3];
    float zone_compensate;
    if (zone==ZONE_BLUE) zone_compensate=-1.0f;
    else                 zone_compensate=1.0f;
    
    //Laser_Reset_GPS_III(zone);
    
    finish_flag[0]=HAL_Chassis_Ctrl(4780.0f*zone_compensate,11150.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);//10800
    finish_flag[1]=HAL_Scara_Action(0.0f*zone_compensate,-500.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
    finish_flag[2]=HAL_Comm_Action(14500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
    
    finish_flag[1]=1;
    if ((finish_flag[0]==2) && finish_flag[1] && finish_flag[2])
        return 1;
    else 
        return 0;
}

//=================================================================================================
/**
 * @addtogroup: Silo_to_Block_x
 * @brief:本杰明跑点，从筒仓区到取整球区
 * @usage:本函数既控制底盘也控制上层
 **/
int8_t Silo_to_Block1_State;

int8_t silo_to_block_flag[2];
int8_t Silo_to_Block1(uint8_t zone,uint8_t ball_id)
{
	silo_to_block_flag[0]=Up_Pick_BlockBall_first(ball_id);
	if(silo_to_block_flag[0])
	{
		Up_Pick_BlockBall(ball_id);
	}
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	arriver_flag=HAL_Chassis_Ctrl(1300.0f*zone_compensate,8250.0f+150.0f,45.0f*zone_compensate,AGV_CTRL_TYPE_POS);
	if (arriver_flag==2)
		return 1;
	else 
		return 0;
}

int8_t Silo_to_Block2_State;
int8_t Silo_to_Block2(uint8_t zone,uint8_t ball_id)
 {
	silo_to_block_flag[0]=Up_Pick_BlockBall_first(ball_id);
	if(silo_to_block_flag[0])
	{
		Up_Pick_BlockBall(ball_id);
	}
	
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	 
	switch(Silo_to_Block2_State)
	{
		case 0:
			arriver_flag=HAL_Chassis_Ctrl(1100.0f*zone_compensate,9500.0f+150.0f,100.0f*zone_compensate,AGV_CTRL_TYPE_POS);
			if (arriver_flag==6) Silo_to_Block2_State++;
		break;
		
		case 1:
			arriver_flag=HAL_Chassis_Ctrl(1000.0f*zone_compensate,9800.0f+150.0f,135.0f*zone_compensate,AGV_CTRL_TYPE_POS);
			
			if (arriver_flag==2)
			{
				Silo_to_Block2_State=0;
				return 1;
			}
		break;
	}
	return 0;
}

int8_t Silo_to_Block3_State;
int8_t Silo_to_Block3(uint8_t zone,uint8_t ball_id)
{
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	switch(Silo_to_Block3_State)
	{
		case 0:
			silo_to_block_flag[0]=Up_Pick_BlockBall_first(ball_id);
	if(silo_to_block_flag[0])
	{
		Up_Pick_BlockBall(ball_id);
	}
			arriver_flag=HAL_Chassis_Ctrl(1700.0f*zone_compensate,10750.0f+150.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);
			if (arriver_flag==1)
				Silo_to_Block3_State++;
		break;
		
		case 1:
			silo_to_block_flag[0]=Up_Pick_BlockBall_first(ball_id);
	if(silo_to_block_flag[0])
	{
		Up_Pick_BlockBall(ball_id);
	}
			arriver_flag=HAL_Chassis_Ctrl(1000.0f*zone_compensate,9500.0f+150.0f,135.0f*zone_compensate,AGV_CTRL_TYPE_POS);
			if (arriver_flag==2)
				return 1;
			else 
				return 0;
		break;
	}
}

int8_t Silo_to_Block4_State;
int8_t Silo_to_Block4(uint8_t zone,uint8_t ball_id)
{
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	switch(Silo_to_Block4_State)
	{
		case 0:
			silo_to_block_flag[0]=Up_Pick_BlockBall_first(ball_id);
	if(silo_to_block_flag[0])
	{
		Up_Pick_BlockBall(ball_id);
	}
			arriver_flag=HAL_Chassis_Ctrl(1700.0f*zone_compensate,10750.0f+150.0f,90.0f*zone_compensate,AGV_CTRL_TYPE_POS);
			if (arriver_flag==1)
				Silo_to_Block4_State++;
		break;
		
		case 1:
			silo_to_block_flag[0]=Up_Pick_BlockBall_first(ball_id);
	if(silo_to_block_flag[0])
	{
		Up_Pick_BlockBall(ball_id);
	}
	
			arriver_flag=HAL_Chassis_Ctrl(1000.0f*zone_compensate,8750.0f+150.0f,45.0f*zone_compensate,AGV_CTRL_TYPE_POS);
			if (arriver_flag==2)
				return 1;
			else 
				return 0;
		break;
	}
}

//============================================================================
/**
 * @addtogroup: 跑点测试
 **/
int8_t all_route_test_state;
int8_t test_all_flag;
void All_Route_Test(uint8_t zone)
{
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	switch(all_route_test_state)
	{
		case -1:
			HAL_Chassis_Ctrl(0.0f,0.0f,0.0f,AGV_CTRL_TYPE_SPD);
		break;
		//===============================================
		case 0:
			test_all_flag=AGV_Init_Angle();
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 1:
			test_all_flag=Block1_to_Choice(zone);
			if ((test_all_flag)) all_route_test_state++;
		break;
		
		case 2:
			test_all_flag=Choice_to_Silo1(zone);
			if ((test_all_flag)) all_route_test_state++;
		break;
		//===============================================
		case 3:
			test_all_flag=Silo_to_Block2(zone,0);
			if (test_all_flag) all_route_test_state++;
		break;
		
		
		
		
		case 4:
			test_all_flag=Block2_to_Choice(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 5:
			test_all_flag=Choice_to_Silo2(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		//===============================================
		case 6:
			test_all_flag=Silo_to_Block2(zone,1);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 7:
			test_all_flag=Block3_to_Choice(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 8:
			test_all_flag=Choice_to_Silo3(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		//===============================================
		case 9:
			test_all_flag=Silo_to_Block1(zone,0);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 10:
			test_all_flag=Block4_to_Choice(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 11:
			test_all_flag=Choice_to_Silo4(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		//===============================================
		case 12:
			test_all_flag=Silo_to_Block1(zone,0);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 13:
			test_all_flag=Block1_to_Choice(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 14:
			test_all_flag=Choice_to_Silo5(zone);
			if (test_all_flag) all_route_test_state=-1;
		break;
		
	}
}

//============================================================================


void Block_Pick_Test(uint8_t zone)
{
	float zone_compensate;
	if (zone==ZONE_BLUE) zone_compensate=-1.0f;
	else                 zone_compensate=1.0f;
	
	switch(all_route_test_state)
	{
//		case 0:
//			test_all_flag=UpCh_Pick_BlockBall(2);
//			if (test_all_flag) all_route_test_state++;
//		break;
		
		//goto block1 and get scara ready
		case 0:
			test_all_flag=SZ_to_Block1(zone,2);
			if (test_all_flag) all_route_test_state++;
		break;
	
		case 1:
			test_all_flag=UpCh_Pick_BlockBall(2);
			if (test_all_flag) all_route_test_state++;
		break;
		//goto chose point
		case 2:
			test_all_flag=Block1_to_Choice(zone);
			if ((test_all_flag)) all_route_test_state++;
		break;
		//goto silo point and throw
		case 3:
			test_all_flag=Choice_to_Silo1(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 4:
			test_all_flag=Choice_to_Silo1_ready(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 5:
			test_all_flag=siloing(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		//------------------------------------------2
		
		case 6:
			test_all_flag=Silo_to_Block1(zone,3);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 7:
			test_all_flag=UpCh_Pick_BlockBall(3);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 8:
			test_all_flag=Block1_to_Choice(zone);
			if ((test_all_flag)) all_route_test_state++;
		break;
		
		case 9:
			test_all_flag=Choice_to_Silo2(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 10:
			test_all_flag=Choice_to_Silo2_ready(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 11:
			test_all_flag=siloing(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		//------------------------------------------3
		case 12:
			test_all_flag=Silo_to_Block1(zone,5);
			if (test_all_flag) all_route_test_state++;
		break;
	
		case 13:
			test_all_flag=UpCh_Pick_BlockBall(5);
			if (test_all_flag) all_route_test_state++;
		break;
		//goto chose point
		case 14:
			test_all_flag=Block1_to_Choice(zone);
			if ((test_all_flag)) all_route_test_state++;
		break;
		
		//goto silo point and throw
		case 15:
			test_all_flag=Choice_to_Silo3(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 16:
			test_all_flag=Choice_to_Silo3_ready(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 17:
			test_all_flag=siloing(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		//--------------------------------------------4
		case 18:
			test_all_flag=Silo_to_Block1(zone,7);
			if (test_all_flag) all_route_test_state++;
		break;
	
		case 19:
			test_all_flag=UpCh_Pick_BlockBall(7);
			if (test_all_flag) all_route_test_state++;
		break;
		//goto chose point
		case 20:
			test_all_flag=Block1_to_Choice(zone);
			if ((test_all_flag)) all_route_test_state++;
		break;
		
		//goto silo point and throw
		case 21:
			test_all_flag=Choice_to_Silo4(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 22:
			test_all_flag=Choice_to_Silo4_ready(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 23:
			test_all_flag=siloing(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		//--------------------------------------------5
		case 24:
			test_all_flag=Silo_to_Block2(zone,3);
			if (test_all_flag) all_route_test_state++;
		break;
	
		case 25:
			test_all_flag=UpCh_Pick_BlockBall(3);
			if (test_all_flag) all_route_test_state++;
		break;
		//goto chose point
		case 26:
			test_all_flag=Block2_to_Choice(zone);
			if ((test_all_flag)) all_route_test_state++;
		break;
		
		//goto silo point and throw
		case 27:
			test_all_flag=Choice_to_Silo5(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 28:
			test_all_flag=Choice_to_Silo5_ready(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 29:
			test_all_flag=siloing(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		//--------------------------------------------6
		case 30:
			test_all_flag=Silo_to_Block2(zone,6);
			if (test_all_flag) all_route_test_state++;
		break;
	
		case 31:
			test_all_flag=UpCh_Pick_BlockBall(6);
			if (test_all_flag) all_route_test_state++;
		break;
		//goto chose point
		case 32:
			test_all_flag=Block2_to_Choice(zone);
			if ((test_all_flag)) all_route_test_state++;
		break;
		
		//goto silo point and throw
		case 33:
			test_all_flag=Choice_to_Silo2(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 34:
			test_all_flag=Choice_to_Silo2_ready(zone);
			if (test_all_flag) all_route_test_state++;
		break;
		
		case 35:
			test_all_flag=siloing(zone);
			if (test_all_flag) all_route_test_state++;
		break;

	}
}







/*********************************************************************
 * 
 * @addtogroup:调试与性能测试
 * 
 * *******************************************************************/
int rc24_fsm;
int reval_flag;
uint8_t ball_count;

void RC24_FSM_Reset()
{
	rc24_fsm = 0;
}

void rc24_fsm_main(uint8_t zone)
{
	float zone_comp;
	if (zone==ZONE_RED) zone_comp=1.0f;
	else                zone_comp=-1.0f;
	
	switch(rc24_fsm)
	{
		//-----------------block1 to block2------------------------
		case -10:
			reval_flag=HAL_Chassis_Ctrl(2600.0f*zone_comp,8750.0f,90.0f*zone_comp,AGV_CTRL_TYPE_POS);
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,0,0,GANTRY_CTRL_TYPE_DIFF_POS);
			if (reval_flag==7)rc24_fsm=-11;
		break;
		
		
		case -11:
			reval_flag=HAL_Chassis_Ctrl(1300.0f*zone_comp,9300.0f,135.0f*zone_comp,AGV_CTRL_TYPE_POS);//630,9830.0f+350.0f
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,0,0,GANTRY_CTRL_TYPE_DIFF_POS);
			if (reval_flag==2) 
			{
				rc24_fsm=5;
				Count_Delay_Clear(4);
			}
				else if(Count_Delay(600,4)) rc24_fsm=5;		//这里原本是reval_flag == 7， 改成2泡点更准确
		break;
		
		
		
		//-----------------block2 to block3------------------------
		case -20:
			reval_flag=HAL_Chassis_Ctrl(400.0f*zone_comp,9800.0f,135.0f*zone_comp,AGV_CTRL_TYPE_POS);
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,0,0,GANTRY_CTRL_TYPE_DIFF_POS);
			if (Count_Delay(600,4)) rc24_fsm=-21;
		break;
		
		case -21:
			reval_flag=HAL_Chassis_Ctrl(400.0f*zone_comp,9200.0f,225.0f*zone_comp,AGV_CTRL_TYPE_POS);
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,0,0,GANTRY_CTRL_TYPE_DIFF_POS);
			//if (reval_flag==1) rc24_fsm=9;
		if (Count_Delay(600,4)) rc24_fsm=9;
		break;
		
		
		
		//------------------block3 to block1------------------------
		case -30:
			if(Block3_to_Choice(zone))
				rc24_fsm = -31;
		break;
			
		case -31:
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,0,0,GANTRY_CTRL_TYPE_DIFF_POS);
			reval_flag=HAL_Chassis_Ctrl(2600.0f*zone_comp,9050.0f,90.0f*zone_comp,AGV_CTRL_TYPE_POS);
			if (reval_flag==7) rc24_fsm = -32;//2
			break;
		
		case -32:
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,0,0,GANTRY_CTRL_TYPE_DIFF_POS);
			reval_flag=HAL_Chassis_Ctrl(1200.0f*zone_comp,8350.0f,45.0f*zone_comp,AGV_CTRL_TYPE_POS);//850,8800
			if (reval_flag==2) 
			{
				rc24_fsm=1;
				Count_Delay_Clear(4);
			}
				else if(Count_Delay(600,4)) rc24_fsm=1;	
			break;
		
		//------------------block3 to isolate------------------------
		case -40:
			Block3_to_Choice(zone);
		break;
		
		
		//----------------start------------------------------------
		case 0:
			if (SZ_to_Block1(zone,1))rc24_fsm++;
		break;
		
		
		//-----------------block1----------------------------------
		case 1:
			reval_flag=UpCh_Judge_Ball();
			
			if (reval_flag != -1 && reval_flag != -2)
				rc24_fsm = reval_flag + 100;
			else if (reval_flag==-1) 
				rc24_fsm=-10;
		break;
		
		case 100:
			if (UpCh_Pick_BlockBall(0) == 1)rc24_fsm=4;
			else if(UpCh_Pick_BlockBall(0) == 2)
			{
				rc24_fsm=-10;
			}
		break;
		
		case 105:
			if (UpCh_Pick_BlockBall(5) == 1)rc24_fsm=4;
			else if(UpCh_Pick_BlockBall(5) == 2)
			{
				rc24_fsm=-10;
			}
		break;
		
		case 106:
			if (UpCh_Pick_BlockBall(6) == 1)rc24_fsm=4;
			else if(UpCh_Pick_BlockBall(6) == 2)
			{
				rc24_fsm=-10;
			}
		break;
		
		case 103:
			if (UpCh_Pick_BlockBall(3) == 1)rc24_fsm=4;
			else if(UpCh_Pick_BlockBall(3) == 2)
			{
				rc24_fsm=-10;
			}
		break;
		
		case 4:
			if (Block1_to_Choice(zone))
			{
				ball_count++;
				
				if (ball_count<=3) rc24_fsm=40;
				else if (ball_count<=6) rc24_fsm=50;
				else if (ball_count<=9) rc24_fsm=60;
			}
		break;
		
		//-----------------block2----------------------------------
		case 5:
			reval_flag=UpCh_Judge_Ball();
			
			if (reval_flag != -1 && reval_flag != -2)
				rc24_fsm = reval_flag + 200;
			else if (reval_flag==-1) 
				rc24_fsm=-20;
		break;
		
		case 200:
			if (UpCh_Pick_BlockBall(0) == 1)rc24_fsm=4;
			else if(UpCh_Pick_BlockBall(0) == 2)
			{
				rc24_fsm=-20;
			}
		break;
		
		case 205:
			if (UpCh_Pick_BlockBall(5) == 1)rc24_fsm=4;
			else if(UpCh_Pick_BlockBall(5) == 2)
			{
				rc24_fsm=-20;
			}
		break;
		
		case 206:
			if (UpCh_Pick_BlockBall(6) == 1)rc24_fsm=4;
			else if(UpCh_Pick_BlockBall(6) == 2)
			{
				rc24_fsm=-20;
			}
		break;
		
		case 203:
			if (UpCh_Pick_BlockBall(3) == 1)rc24_fsm=4;
			else if(UpCh_Pick_BlockBall(3) == 2)
			{
				rc24_fsm=-20;
			}
		break;
		
		case 8:
			if (Block2_to_Choice(zone))
			{
				ball_count++;
				
				if (ball_count<=3) rc24_fsm=40;
				else if (ball_count<=6) rc24_fsm=50;
				else if (ball_count<=9) rc24_fsm=60;
			}
		break;
			
		//-----------------block3----------------------------------
		case 9:
			reval_flag=UpCh_Judge_Ball();
			
			if (reval_flag != -1 && reval_flag != -2)
				rc24_fsm = reval_flag + 300;
			else if (reval_flag==-1) 
				rc24_fsm=-30;
		break;
		
		case 300:
			if (UpCh_Pick_BlockBall(0) == 1)rc24_fsm=12;
			else if(UpCh_Pick_BlockBall(0) == 2)
			{
				rc24_fsm=-30;
			}
		break;
		
		case 305:
			if (UpCh_Pick_BlockBall(5) == 1)rc24_fsm=12;
			else if(UpCh_Pick_BlockBall(5) == 2)
			{
				rc24_fsm=-30;
			}
		break;
		
		case 306:
			if (UpCh_Pick_BlockBall(6) == 1)rc24_fsm=12;
			else if(UpCh_Pick_BlockBall(6) == 2)
			{
				rc24_fsm=-30;
			}
		break;
		
		case 303:
			if (UpCh_Pick_BlockBall(3) == 1)rc24_fsm=12;
			else if(UpCh_Pick_BlockBall(3) == 2)
			{
				rc24_fsm=-30;
			}
		break;
		
		case 12:
			if (Block3_to_Choice(zone))
			{
				ball_count++;
				
				if (ball_count<=3) rc24_fsm=40;
				else if (ball_count<=6) rc24_fsm=50;
				else if (ball_count<=9) rc24_fsm=60;
			}
		break;
		
			
		//-----------------silo1----------------------------------
		case 40:
			if (Choice_to_Silo1(zone)) rc24_fsm++;
		break;
		
		case 41:
			
			 Laser_Reset_GPS_III(zone);
			if (Choice_to_Silo1_ready(zone)) 
			{
				rc24_fsm++;
				//Laser_Reset_GPS_III(zone);
			}
		break;
		
		case 42:
			if (Choice_to_Silo1_done(zone)) rc24_fsm++;
		break;
		
//		case 43:
//			
//			HAL_Scara_Action(0.0f*1.0f,-500.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
//            HAL_Comm_Action(14500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
//		    CombCtrl_JoyStick();
//		   if(key_flag[5])
//			{
//				rc24_fsm++;
//			}
//			break;
		
		case 43:
			if (siloing(zone)) rc24_fsm++;
		break;
		
		case 44:
			if (Silo_to_Block1(zone,1))rc24_fsm=1;
		break;
		
		
		
		//-----------------silo2----------------------------------
		case 50:
			if (Choice_to_Silo2(zone)) rc24_fsm++;
		break;
		
		case 51:
			Laser_Reset_GPS_III(zone);
			if (Choice_to_Silo2_ready(zone)) 
			{
				//Laser_Reset_GPS_III(zone);
				rc24_fsm++;
			}
		break;
		
		case 52:
			if (Choice_to_Silo2_done(zone)) rc24_fsm++;
		break;
		
//		case 53:
//			HAL_Scara_Action(0.0f*1.0f,-500.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
//            HAL_Comm_Action(14500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
//		    CombCtrl_JoyStick();
//		   if(key_flag[5])
//			{
//				rc24_fsm++;
//			}
//			break;
		case 53:
			if (siloing(zone)) rc24_fsm++;
		break;
		
		case 54:
			if (Silo_to_Block1(zone,1))rc24_fsm=1;
		break;
			
			
			
		
		
			break;
		
		//-----------------silo3----------------------------------
		case 60:
			if (Choice_to_Silo3(zone)) rc24_fsm++;
		break;
		
		case 61:
			Laser_Reset_GPS_III(zone);
			if (Choice_to_Silo3_ready(zone)) 
			{
				rc24_fsm++;
			}
		break;
		
		case 62:
			if (Choice_to_Silo3_done(zone)) rc24_fsm++;
		break;
		
//		case 63:
//			
//			HAL_Scara_Action(0.0f*1.0f,-500.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
//            HAL_Comm_Action(14500.0f,ACTOR_UP_POS,1,1,GANTRY_CTRL_TYPE_POS);
//		    CombCtrl_JoyStick();
//		   if(key_flag[5])
//			{
//				rc24_fsm++;
//			}
//			break;
		
		case 63:
			if (siloing(zone)) rc24_fsm++;
		break;
		
		case 64:
			if (Silo_to_Block1(zone,1))rc24_fsm=1;
		break;
		
		
		
			break;
		
		
	}
	
}


int8_t rc24_fsm_test;
int8_t reval_flag_test;
uint8_t ball_count_test;
void rc24_fsm_main_test(uint8_t zone)
{
	float zone_comp;
	if (zone==ZONE_RED) zone_comp=1.0f;
	else                zone_comp=-1.0f;
	
	
	
	switch(rc24_fsm_test)
	{
		//-----------------block1 to block2------------------------
		case -10:
			reval_flag_test=HAL_Chassis_Ctrl(2500.0f*zone_comp,8750.0f,90.0f*zone_comp,AGV_CTRL_TYPE_POS);
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,0,0,GANTRY_CTRL_TYPE_DIFF_POS);
			if (reval_flag_test==7) rc24_fsm_test=-11;
		break;
		
		case -11:
			reval_flag_test=HAL_Chassis_Ctrl(630.0f*zone_comp,9830.0f+350.0f,135.0f*zone_comp,AGV_CTRL_TYPE_POS);
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,0,0,GANTRY_CTRL_TYPE_DIFF_POS);
			if (reval_flag_test==7) rc24_fsm_test=5;
		break;
		
		//-----------------block2 to block3------------------------
		case -20:
			reval_flag_test=HAL_Chassis_Ctrl(210.0f*zone_comp,10500.0f,135.0f*zone_comp,AGV_CTRL_TYPE_POS);
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,0,0,GANTRY_CTRL_TYPE_DIFF_POS);
			if (reval_flag_test==1) rc24_fsm_test=-21;
		break;
		
		case -21:
			reval_flag_test=HAL_Chassis_Ctrl(210.0f*zone_comp,9750.0f+150.0f,135.0f*zone_comp,AGV_CTRL_TYPE_POS);
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,0,0,GANTRY_CTRL_TYPE_DIFF_POS);
			if (reval_flag_test==1) rc24_fsm_test=-22;
		break;
		
		case -22:
			reval_flag_test=HAL_Chassis_Ctrl(210.0f*zone_comp,9750.0f+150.0f,225.0f*zone_comp,AGV_CTRL_TYPE_POS);
			HAL_Scara_Action(0.0f,0.0f,SCARA_CTRL_TYPE_DSPD,RELATIVE_SCARA);
			HAL_Comm_Action(0.0f,ACTOR_UP_POS,0,0,GANTRY_CTRL_TYPE_DIFF_POS);
			if (reval_flag_test==1) rc24_fsm_test=9;
		break;
		
		//------------------block3 to isolate------------------------
		case -30:
			
		break;
		
		
		//----------------start------------------------------------
		case 0:
			if (SZ_to_Block1(zone,1))rc24_fsm_test++;
		break;
		
		
		//-----------------block1----------------------------------
		case 1:
			reval_flag_test=UpCh_Judge_Ball();
			
			if (reval_flag_test==1)
				rc24_fsm_test=2;
			else if (reval_flag_test==2)
				rc24_fsm_test=3;
			else if (reval_flag_test==-1) 
				rc24_fsm_test=-10;
		break;
		
		case 2:
			if (UpCh_Pick_BlockBall(0))rc24_fsm_test=4;
		break;
		
		case 3:
			if (UpCh_Pick_BlockBall(2))rc24_fsm_test=4;
		break;
		
		case 4:
			if (Block1_to_Choice(zone))
			{
				ball_count_test++;
				
				if (ball_count_test<3) rc24_fsm_test=40;
				else if (ball_count_test<6) rc24_fsm_test=50;
				else if (ball_count_test<9) rc24_fsm_test=60;
			}
		break;
		
		//-----------------block2----------------------------------
		case 5:
			reval_flag_test=UpCh_Judge_Ball();
			
			if (reval_flag_test==1)
				rc24_fsm_test=2;
			else if (reval_flag_test==2)
				rc24_fsm_test=3;
			else if (reval_flag_test==-1) 
				rc24_fsm_test=-20;
		break;
		
		case 6:
			if (UpCh_Pick_BlockBall(0))rc24_fsm_test=4;
		break;
		
		case 7:
			if (UpCh_Pick_BlockBall(3))rc24_fsm_test=4;
		break;
		
		case 8:
			if (Block2_to_Choice(zone))
			{
				ball_count_test++;
				
				if (ball_count_test<3) rc24_fsm_test=40;
				else if (ball_count_test<6) rc24_fsm_test=50;
				else if (ball_count_test<9) rc24_fsm_test=60;
			}
		break;
			
		//-----------------block3----------------------------------
		case 9:
			reval_flag_test=UpCh_Judge_Ball();
			
			if (reval_flag_test==1)
				rc24_fsm_test=2;
			else if (reval_flag_test==2)
				rc24_fsm_test=3;
			else if (reval_flag_test==-1) 
				rc24_fsm_test=-30;
		break;
		
		case 10:
			if (UpCh_Pick_BlockBall(0))rc24_fsm_test=4;
		break;
		
		case 11:
			if (UpCh_Pick_BlockBall(3))rc24_fsm_test=4;
		break;
		
		case 12:
			if (Block3_to_Choice(zone))
			{
				ball_count_test++;
				
				if (ball_count<3) rc24_fsm_test=40;
				else if (ball_count<6) rc24_fsm_test=50;
				else if (ball_count<9) rc24_fsm_test=60;
			}
		break;
		
			
		//-----------------silo1----------------------------------
		case 40:
			if (Choice_to_Silo1(zone)) rc24_fsm_test++;
		break;
		
		case 41:
			
			//Laser_Reset_GPS_III(zone);
			if (Choice_to_Silo1_ready(zone)) 
			{
				rc24_fsm_test++;
				//Laser_Reset_GPS_III(zone);
			}
		break;
		
		case 42:
			if (Choice_to_Silo1_done(zone)) rc24_fsm_test++;
		break;
		
		case 43:
			//Laser_Reset_GPS_III(zone);
			HAL_Scara_Action(0.0f*zone_comp,-300.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
            HAL_Comm_Action(0.0f,ACTOR_UP_POS,0,0,GANTRY_CTRL_TYPE_POS);
			CombCtrl_JoyStick();
			if(key_flag[5])
			{
				rc24_fsm_test++;
			}
		
			break;
		
		case 44:
			if (siloing(zone)) rc24_fsm_test++;
		break;
		
		case 45:
			if (Silo_to_Block1(zone,1))rc24_fsm_test=1;
		break;
		
		//-----------------silo2----------------------------------
		case 50:
			if (Choice_to_Silo2(zone)) rc24_fsm_test++;
		break;
		
		case 51:
			//Laser_Reset_GPS_III(zone);
			if (Choice_to_Silo2_ready(zone)) 
			{
				//Laser_Reset_GPS_III(zone);
				rc24_fsm_test++;
			}
		break;
		
		case 52:
			if (Choice_to_Silo2_done(zone)) rc24_fsm_test++;
		break;
		
		case 53:
			//Laser_Reset_GPS_III(zone);
			HAL_Scara_Action(0.0f*zone_comp,-300.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
            HAL_Comm_Action(0.0f,ACTOR_UP_POS,0,0,GANTRY_CTRL_TYPE_POS);
			CombCtrl_JoyStick();
			if(key_flag[5])
			{
				rc24_fsm_test++;
			}
		
			break;
		
		case 54:
			if (siloing(zone)) rc24_fsm_test++;
		break;
		
		case 55:
			if (Silo_to_Block1(zone,1))rc24_fsm_test=1;
		break;
		
		//-----------------silo3----------------------------------
		case 60:
			if (Choice_to_Silo3(zone)) rc24_fsm_test++;
		break;
		
		case 61:
			//Laser_Reset_GPS_III(zone);
			if (Choice_to_Silo3_ready(zone)) 
			{
				rc24_fsm_test++;
			}
		break;
		
		case 62:
			if (Choice_to_Silo3_done(zone)) rc24_fsm_test++;
		break;
		
		case 63:
			//Laser_Reset_GPS_III(zone);
			HAL_Scara_Action(0.0f*zone_comp,-300.0f,SCARA_CTRL_TYPE_DPOS,RELATIVE_SCARA);
            HAL_Comm_Action(0.0f,ACTOR_UP_POS,0,0,GANTRY_CTRL_TYPE_POS);
			CombCtrl_JoyStick();
			if(key_flag[5])
			{
				rc24_fsm_test++;
			}
		
			break;
		
		case 64:
			if (siloing(zone)) rc24_fsm_test++;
		break;
		
		case 65:
			if (Silo_to_Block1(zone,1))rc24_fsm_test=1;
		break;
	}
	
}








void CombCtrl_JoyStick(void)
{
	
	
	static float agv_spd[3];
	
	if(abs(rocker_lx-125)<10) rocker_lx=125;
	if(abs(rocker_ly-128)<10) rocker_ly=128;
	if(abs(rocker_rx-133)<10) rocker_rx=133;
		

	agv_spd[0]=((float)(rocker_lx-125))*1;
	agv_spd[1]=((float)(rocker_ly-128))*1;
	agv_spd[2]=((float)(rocker_rx-133))*-1;
	
	if (key_flag[0]) target_gantry-=20;
	if (key_flag[1]) target_gantry+=20;
	if (key_flag[2]) target_actor-=4;
	if (key_flag[3]) target_actor+=4;
	punk_status = switch_key;
	swiv_status = key_flag[4];
		
	if (direction_key[0]) target_scara_y+=1;
	if (direction_key[1]) target_scara_y-=1;
	if (direction_key[2]) target_scara_x-=1;
	if (direction_key[3]) target_scara_x+=1;
	
	if (stop_key)
	{
		HAL_Chassis_Ctrl(agv_spd[0],agv_spd[1],agv_spd[2],AGV_CTRL_TYPE_SPD);
		// R2_Scara_Action(target_scara_x,target_scara_y,0);
		// R2_Comm_Action(target_gantry,target_actor,punk_status,swiv_status);
	}
	else
	{
		
	}
	
	
}


//void CombCtrl_JoyStick_Z_Locked(uint8_t color)
//{
//	static float z_locked_angle;
//	static float color_angle;
//	if(color==0)
//	{
//		color_angle=1;
//	}
//	else if(color==1)
//	{
//		color_angle=-1;
//	}
//	z_locked_angle=color_angle*90.0f;
//	
//	static float agv_spd[3];
//	
//	if(abs(rocker_lx-125)<10) rocker_lx=125;
//	if(abs(rocker_ly-128)<10) rocker_ly=128;
//	if(abs(rocker_rx-133)<10) rocker_rx=133;
//		

//	agv_spd[0]=((float)(rocker_lx-125))*1;
//	agv_spd[1]=((float)(rocker_ly-128))*1;
//	agv_spd[2]=((float)(rocker_rx-133))*-1;
//	
//	if (key_flag[0]) target_gantry-=20;
//	if (key_flag[1]) target_gantry+=20;
//	if (key_flag[2]) target_actor-=4;
//	if (key_flag[3]) target_actor+=4;
//	punk_status = switch_key;
//	swiv_status = key_flag[4];
//		
//	if (direction_key[0]) target_scara_y+=1;
//	if (direction_key[1]) target_scara_y-=1;
//	if (direction_key[2]) target_scara_x-=1;
//	if (direction_key[3]) target_scara_x+=1;
//	
//	if (stop_key)
//	{
//		HAL_Chassis_Ctrl(agv_spd[0],agv_spd[1],z_locked_angle,AGV_CTRL_TYPE_LKZ_SPD);
//		//HAL_Chassis_Ctrl(agv_spd[0],agv_spd[1],agv_spd[2],AGV_CTRL_TYPE_SPD);
//		// R2_Scara_Action(target_scara_x,target_scara_y,0);
//		// R2_Comm_Action(target_gantry,target_actor,punk_status,swiv_status);
//	}
//	else
//	{
//		
//	}
//	
//}

