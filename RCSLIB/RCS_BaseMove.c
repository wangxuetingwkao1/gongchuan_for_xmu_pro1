/*@filename: RCS_BaseMove.c
 *@author     机器人
 *@brief:     麦轮底盘速度解算(节点式控制)
 *@date: 2023-7-28
*/
#include "RCS_BaseMove.h"
#include "agv_navigation.h"

/*******************
X型底盘运动学，默认CAN1通讯
电机编号、相对坐标系及电机正转时轮子的有效方向如下
        ↑Y
        |
 1Ｊ----+---Ｋ2
   |    |   |
   |    +---+----→X
   |        |↓
 4Ｉ--------Ｌ3
        ↓

绝对坐标系定义如下
       ↑Y
       |
       |
       |
     Z +---------→ X      
********************/

/********全局变量********/
static float wheel_dir[4];		   //轮子正向运动的方向
static float wheel_distance;		 //轮子和底盘中心的距离
static float wheel_w_dir[4];		 //旋转时轮子切向速度的方向
static float last_wheel_speed[4];  //上一次下发轮速，用于加速度限幅
PID_Struct base_speed_pid[4];
Motor_Ctrl_Node base_move_node[4];

/********静态函数********/
static void Wheel_Init(void);


/************************/


/**
	@name: M_BaseMove_Init
	@brief: 麦轮底盘初始化(节点式,单独测底盘时Motor_Init只在此调用)
**/
void M_BaseMove_Init(void)
{
	for(int i=0;i<4;i++)
	{
		//RM2006用C610电调,速度环PID
		MotorNode_Init_C610(CAN_GROUP_1, i+1, &base_move_node[i]);
		base_speed_pid[i]=PID_Get_RM2006_Speed_Pid();
		MotorNode_Add_SpeedPid(&base_move_node[i], &base_speed_pid[i]);
		MotorNode_Add(CAN_GROUP_1, &base_move_node[i]);
	}

	Wheel_Init();		//轮子参数初始化
}

/**
	@name: BaseMove_P2P
	@brief: 麦轮底盘运动学(直线式)
	@param:float move_speed_x             底盘平移速度(mm/s)
	@param:float move_speed_y						底盘平移速度(mm/s)
	@param:float rotate_speed            旋转角速度(rad/s，顺时针为负)
**/
void BaseMove_P2P(float move_speed_x,float move_speed_y,float rotate_speed)
{
    /* 显式停车直接清四轮目标的斜坡历史；H、定位过期和视觉等待不再缓慢减速。
     * 只影响底盘轮速，不清升降/伸缩PID及其保持目标。 */
    if(move_speed_x==0 && move_speed_y==0 && rotate_speed==0)
        for(int i=0;i<4;i++)last_wheel_speed[i]=0;
    if(!AgvField_FilterBodyMotion(&move_speed_x,&move_speed_y,&rotate_speed))
    {
        move_speed_x=0;move_speed_y=0;rotate_speed=0;
        for(int i=0;i<4;i++)last_wheel_speed[i]=0;
    }
    float target_speed[4] = {0,0,0,0};			//目标转速
		float max_speed= 0;

    for(int i=0;i<4;i++)
		{
				target_speed[i] += move_speed_x * cos(-pi/2.0f - wheel_dir[i]) + move_speed_y * cos( 0 - wheel_dir[i]); //平移速度在轮子方向上的投影
				target_speed[i] += rotate_speed * wheel_distance * cos(wheel_w_dir[i] - wheel_dir[i]);				//旋转速度在轮子方向上的投影
				target_speed[i] *= MM_S2R_MIN;				//把轮子线速度(mm/s)转换为轮子转速(r/min)
				target_speed[i] *= SLOWDOWN_RATE_2006;	//把轮子转速转换为电机转速以便给PID
				if(fabsf(target_speed[i]) > max_speed)
					max_speed = fabsf(target_speed[i]);
		}
		
	if(max_speed > MAX_2006_SPEED)
	{
		for(int i=0;i<4;i++)
			target_speed[i] = target_speed[i] * MAX_2006_SPEED / max_speed;
	}
	
	/* 加速度限幅：每周期轮速变化不超过 BASEMOVE_SLEW_RATE，防冲击/打滑 */
	for(int i=0;i<4;i++)
	{
		float delta = target_speed[i] - last_wheel_speed[i];
		if ((field_limit == 0 || field_limit == 3) && delta > BASEMOVE_SLEW_RATE)
			target_speed[i] = last_wheel_speed[i] + BASEMOVE_SLEW_RATE;
		else if ((field_limit == 0 || field_limit == 3) && delta < -BASEMOVE_SLEW_RATE)
			target_speed[i] = last_wheel_speed[i] - BASEMOVE_SLEW_RATE;
		last_wheel_speed[i] = target_speed[i];
	}
	
	for(int i= 0;i<4;i++)
		MotorNode_Update_Spd((int16_t)target_speed[i], &base_move_node[i]); //更新各轮目标转速
	MotorList_Excute_RM_Group(CAN_GROUP_1, 1U);	//统一下发
}

/**
	@name: BaseMove_self_adjust
	@brief: 底盘平移过程中融入航向自校准控制，防止车身偏航偏移
	@param: move_speed_x     底盘X方向移动速度(mm/s)
	@param: move_speed_y     底盘Y方向移动速度(mm/s)
	@param: Target_angle     平移过程中需要保持的目标偏航角度(度)
	@note: Target_angle不会使车辆主动转到该角度，只是平移时保持该航向
	@note: 航向取自接续后的场地yaw，与平移使用同一坐标基准
**/
void BaseMove_self_adjust(float move_speed_x, float move_speed_y, float Target_angle)
{
	float Yaw = action_localization_pose.yaw;

	/* 当前角度误差【带符号】 */
	float angle_error = Target_angle - Yaw;

	/* 防止误差值跳变 */
	if (angle_error > 180.0f) angle_error -= 360.0f;
	if (angle_error < -180.0f) angle_error += 360.0f;

	/* 死区(度)：小偏差不拧，防抖 */
	const float dead_zone = 0.1f;
	if (fabsf(angle_error) < dead_zone) {
		BaseMove_P2P(move_speed_x, move_speed_y, 0);
		return;
	}

	/* 比例控制：angle_error是度，BaseMove_P2P的rotate_speed是rad/s，必须乘DEG2RAD */
	const float Kp = 6.0f;   /* 约：5°→0.5rad/s，10°→1.0rad/s，顺滑比例 */
	float rotate_speed = Kp * angle_error * DEG2RAD;

	/* 限制转速上限(rad/s)，不超过2 */
	const float max_rotate_speed = 2.0f;
	if (rotate_speed > max_rotate_speed)  rotate_speed =  max_rotate_speed;
	if (rotate_speed < -max_rotate_speed) rotate_speed = -max_rotate_speed;

	BaseMove_P2P(move_speed_x, move_speed_y, rotate_speed);
}

/**
	@name: BaseMove_self_adjust_gyro
	@brief: 底盘平移过程中锁航向，航向取自陀螺仪Z(顺时针为正)，不用全场定位
	@param: move_speed_x     底盘X方向移动速度(mm/s)
	@param: move_speed_y     底盘Y方向移动速度(mm/s)
	@param: Target_angle     需要保持的陀螺仪偏航角(度, 顺时针为正)
	@note: 陀螺顺时针正, 方向反了把 Target_angle 取负 或改 angle_error 符号
**/
void BaseMove_self_adjust_gyro(float move_speed_x, float move_speed_y, float Target_angle)
{
	float Yaw = Get_Gyro_Z();
	float angle_error = Yaw - Target_angle;   /* 陀螺顺时针正，误差取反才是负反馈 */

	if (angle_error > 180.0f) angle_error -= 360.0f;
	if (angle_error < -180.0f) angle_error += 360.0f;

	const float dead_zone = 0.1f;
	if (fabsf(angle_error) < dead_zone) {
		BaseMove_P2P(move_speed_x, move_speed_y, 0);
		return;
	}

	const float Kp = 6.0f;
	float rotate_speed = Kp * angle_error * DEG2RAD;

	const float max_rotate_speed = 2.0f;
	if (rotate_speed > max_rotate_speed)  rotate_speed =  max_rotate_speed;
	if (rotate_speed < -max_rotate_speed) rotate_speed = -max_rotate_speed;

	BaseMove_P2P(move_speed_x, move_speed_y, rotate_speed);
}

/**
	@name: BaseMove_Polar
	@brief:麦轮底盘运动学(极坐标式)
	@param:float direction_angle	行车方向(度)
	@param:float run_speed			行车速度(mm/s)
	@param:float rotate_speed		旋转角速度(rad/s)
**/
void BaseMove_Polar(float direction_angle,float run_speed,float rotate_speed)
{
    float a=direction_angle*DEG2RAD;
    BaseMove_P2P(-run_speed*sinf(a),run_speed*cosf(a),rotate_speed);
}


/**
	@name: BaseMove_Vision
	@brief:麦轮底盘运动学(视觉式)
	@param:float move_speed     	       	视觉方向平移速度(mm/s)
	@param:float rotate_speed            旋转角速度(rad/s)
**/
void BaseMove_Vision(float move_speed,float rotate_speed)
{
    BaseMove_P2P(0.0f,move_speed,rotate_speed);
}

/**
	@name: Wheel_Init
	@brief:轮子参数初始化
**/
static void Wheel_Init(void)
{
	//轮子正向运动方向（参考上方示意图）
		wheel_dir[0] = -pi/4.0f;			
		wheel_dir[1] = 3 * wheel_dir[0];
		wheel_dir[2] = -wheel_dir[1];
		wheel_dir[3] = -wheel_dir[0];
		//旋转时轮子切向速度方向
		wheel_w_dir[0] = atan2( BASE_WIDTH, BASE_LENGTH) + pi/2.0f;
		wheel_w_dir[1] = atan2(-BASE_WIDTH, BASE_LENGTH) + pi/2.0f;
		wheel_w_dir[2] = atan2(-BASE_WIDTH,-BASE_LENGTH) + pi/2.0f;
		wheel_w_dir[3] = atan2( BASE_WIDTH,-BASE_LENGTH) + pi/2.0f;
		//轮子和底盘中心的距离
		wheel_distance = sqrt(BASE_LENGTH * BASE_LENGTH + BASE_WIDTH * BASE_WIDTH) / 2.0f;
}
