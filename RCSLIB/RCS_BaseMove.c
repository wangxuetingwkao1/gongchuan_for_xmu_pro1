/*@filename: RCS_BaseMove.c
 *@author     机器人
 *@brief:     麦轮底盘速度解算(节点式控制)
 *@date: 2023-7-28
*/
#include "RCS_BaseMove.h"
#include "agv_navigation.h"
#include "motor_bus.h"

/*******************
X型底盘运动学，默认CAN1通讯
实际CAN电调ID、相对坐标系及轮子有效方向如下；数组逻辑顺序仍左前/右前/右后/左后。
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
volatile float base_body_vx, base_body_vy, base_body_w; /* 过滤后轮组输入：右/前mm/s、逆时针rad/s。 */
static uint8_t base_commanded; /* This cycle already has an owner command. */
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
void BaseMove_BeginCycle(void)
{
    base_commanded = 0;
}
void BaseMove_KeepIdle(void)
{
    if (!base_commanded)
        BaseMove_P2P(0, 0, 0); /* No command this cycle: keep the zero-speed loop alive. */
}

void M_BaseMove_Init(void)
{
    /* 逻辑1左前/2右前/3右后/4左后，实际电调ID分别1/2/3/4。 */
    static const uint8_t wheel_id[4] = {1, 2, 3, 4};
	for(int i=0;i<4;i++)
	{
		//RM2006用C610电调,速度环PID
		MotorNode_Init_C610(MOTOR_BUS_GROUP, wheel_id[i], &base_move_node[i]);
		base_speed_pid[i]=PID_Get_RM2006_Speed_Pid();
		base_speed_pid[i].P = 6.0f;
		base_speed_pid[i].I = 0.15f;
		base_speed_pid[i].D = 0.20f;
		MotorNode_Add_SpeedPid(&base_move_node[i], &base_speed_pid[i]);
		MotorNode_Add(MOTOR_BUS_GROUP, &base_move_node[i]);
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
/* 跑点模式3独立参数：沿用1000mm/s实测组，不读取横移专项的临时RAM配置。 */
volatile uint8_t nav_lat_enable = 1;
volatile uint8_t nav_lat_active;
volatile float nav_lat_error, nav_lat_turn;
volatile LatProfile nav_lat_cfg = {
    .mode = 3,
    .wheel_kv = {0, 0, 0, 0},
    .wheel_ka = {4, 4, 0, 0},
    .yaw_share = .8f,
    .sway_p = 3.5f,
    .sway_d = .18f,
    .slew_mix = .75f,
    .low_p = 4.0f,
    .low_d = .25f
};
/* 主表前后直行，0关闭。只分配轮速斜坡，不改航向指令或电流前馈。 */
volatile float nav_drive_mix = .5f;
static uint8_t nav_drive_request;
static uint8_t nav_comp_request;
static float nav_comp_error, nav_comp_speed, nav_comp_turn_limit;
void BaseMove_NavBegin(float target_yaw, float speed, float turn_limit)
{
    nav_drive_request = 0;
    nav_comp_request = nav_lat_enable;
    nav_comp_error = remainderf(target_yaw - action_localization_pose.yaw, 360.0f);
    nav_comp_speed = fabsf(speed);
    nav_comp_turn_limit = fabsf(turn_limit);
}
void BaseMove_NavDriveBegin(float target_yaw, float speed, float turn_limit)
{
    BaseMove_NavBegin(target_yaw, speed, turn_limit);
    nav_drive_request = 1;
}
void BaseMove_NavEnd(void)
{
    nav_drive_request = 0;
    nav_comp_request = 0;
}

#ifdef AGV_LAT_V1
/* 四轮转速均值对应转向。先算普通斜坡吃掉的转向量，再减小与纠航相抵的轮速增量。
 * 每轮只在上次输出和普通斜坡之间取值，不能为了纠航让静止轮反转。 */
static void NavDrive_Slew(float target[4])
{
    float mix = nav_drive_mix;
    if (!(mix > 0)) return;

    float delta[4], missing = 0, available = 0;
    for (int i = 0; i < 4; i++)
    {
        float d = target[i] - last_wheel_speed[i];
        delta[i] = fmaxf(-BASEMOVE_SLEW_RATE, fminf(BASEMOVE_SLEW_RATE, d));
        missing += (d - delta[i]) * .25f;
    }
    if (fabsf(missing) < .01f) return;
    for (int i = 0; i < 4; i++)
        if (delta[i] * missing < 0)
            available += fabsf(delta[i]) * .25f;
    if (available <= 0) return;

    float reserve = fminf(mix, 1.0f) * fminf(fabsf(missing), BASEMOVE_SLEW_RATE);
    float scale = 1.0f - fminf(1.0f, reserve / available);
    for (int i = 0; i < 4; i++)
        if (delta[i] * missing < 0)
            target[i] = last_wheel_speed[i] + delta[i] * scale;
}
#endif

static void BaseMove_Output(float move_speed_x,float move_speed_y,float rotate_speed)
{
#ifdef AGV_LAT_V1
    extern float EyeStation_GrabWheelKa(uint8_t index);
    extern float EyeStation_GrabWheelKv(uint8_t index);
    extern float EyeStation_GrabSlewMix(void);
    extern uint8_t EyeStation_GrabDriveActive(void);
    extern uint8_t EyeStation_PlaceDriveActive(void);
    extern uint8_t EyeStation_BackDriveActive(void);
    extern uint8_t EyeStation_StackDriveActive(void);
    extern float EyeStation_StackWheelKa(uint8_t index);
    extern float EyeStation_StackWheelKv(uint8_t index);
    extern float EyeStation_StackSlewMix(void);
    extern volatile float stack_sp_P, stack_sp_I, stack_sp_D;
    static float filtered;
    static float previous[4];
    static uint8_t tuned;
    uint8_t use = lat_phase && lat_run.mode == 1;
    /* 只在本次跑点调用且横移为主时接入模式3。 */
    uint8_t nav_ff = nav_comp_request && !lat_phase && field_limit == 0 &&
                     fabsf(move_speed_x) > .1f && fabsf(move_speed_x) >= fabsf(move_speed_y);
    LatProfile nav_profile;
    const LatProfile *ff = &lat_run;
    if (nav_ff)
    {
        nav_profile = nav_lat_cfg;
        nav_profile.speed = nav_comp_speed;
        ff = &nav_profile;
    }
    nav_lat_active = nav_ff;
    nav_lat_error = nav_ff ? nav_comp_error : 0;
    nav_lat_turn = 0;
    uint8_t wheel_ff = nav_ff || (lat_phase && (lat_run.mode == 2 || lat_run.mode == 3) && move_speed_x != 0 && field_limit == 0);
    /* P3/B7共用横移起步前馈。场地3仅提示，减速1或拦停2时不加。 */
    uint8_t align_ff = !lat_phase && !nav_comp_request && !nav_drive_request && (field_limit == 0 || field_limit == 3) &&
                       fabsf(move_speed_x) > .1f &&
                       (EyeStation_PlaceDriveActive() || EyeStation_BackDriveActive());
    uint8_t moving = use && move_speed_x != 0 && field_limit == 0;
    lat_request = rotate_speed;
    /* 模式3仅用于横移专项。定位yaw逆时针增加，回正时用角速度提前减力。
     * 直接差分实测航向，不对目标求导。40ms低通抑制量化噪声和重复采样。 */
    static uint8_t yaw_started;
    static uint32_t last_us;
    static float last_yaw, yaw_rate;
    if (wheel_ff && ff->mode == 3)
    {
        extern volatile float nav_yaw_error;
        extern volatile float lat_turn_cap;
        uint32_t now = RTOS_Get_RealTime_Us();
        uint32_t elapsed = now - last_us;
        float yaw = action_localization_pose.yaw;
        if (!yaw_started || elapsed > 100000U)
        {
            yaw_started = 1;
            yaw_rate = 0;
            last_yaw = yaw;
            last_us = now;
        }
        else if (elapsed)
        {
            float dt = elapsed * 1e-6f;
            float delta = remainderf(yaw - last_yaw, 360.0f);
            yaw_rate += (delta - yaw_rate * dt) / (.040f + dt);
            last_yaw = yaw;
            last_us = now;
        }
        float yaw_error = nav_ff ? nav_comp_error : nav_yaw_error;
        float error = fabsf(yaw_error) < .1f ? 0 : yaw_error;
        /* 按本趟设定限速选增益，高速刹车时不切回低速参数。100以下用低速组，200起用原高速组。 */
        float blend = fmaxf(0, fminf(1, (ff->speed - 100.0f) / 100.0f));
        float kp = ff->low_p + blend * (ff->sway_p - ff->low_p);
        float kd = ff->low_d + blend * (ff->sway_d - ff->low_d);
        float w = (kp * error - kd * yaw_rate) * .01745329252f;
        /* 纠航不挤掉横移轮速。平移到位后，原地回正仍由原位置环处理。 */
        float lever = (BASE_LENGTH + BASE_WIDTH) * .5f;
        float limit = ff->yaw_share * fabsf(move_speed_x) / lever;
        float turn_cap = nav_ff ? nav_comp_turn_limit : lat_turn_cap;
        if (turn_cap > 0) limit = fminf(limit, turn_cap);
        rotate_speed = fmaxf(-limit, fminf(limit, w));
        if (nav_ff) nav_lat_turn = rotate_speed;
    }
    else
        yaw_started = 0;
    if (moving)
    {
        extern volatile float nav_yaw_error;
        extern volatile float lat_turn_cap;
        float raw = (uint32_t)(RTOS_Get_RealTime_Us() - lat_gyro_stamp) < 100000U ? lat_rate : 0;
        filtered += 0.11111111f * (raw - filtered);
        float yaw = fabsf(nav_yaw_error) < 0.1f ? 0 : nav_yaw_error;
        float w = (lat_run.yaw_p * yaw - lat_run.yaw_d * filtered) * 0.01745329252f;
        float limit = lat_turn_cap;
        float lever = (BASE_LENGTH + BASE_WIDTH) * .5f;
        if (fabsf(move_speed_x) <= lat_run.low)
            limit = fminf(limit, lat_run.ratio * fabsf(move_speed_x) / lever);
        rotate_speed = fmaxf(-limit, fminf(limit, w));
    }
    else filtered = 0;
    if (tuned != use)
    {
        for (int i = 0; i < 4; i++)
        {
            base_speed_pid[i].Integral = 0;
            base_speed_pid[i].Last_Error = 0;
            base_speed_pid[i].Last_Diff = 0;
        }
        tuned = use;
    }
#endif
    base_commanded = 1;
    base_body_vx = move_speed_x;
    base_body_vy = move_speed_y;
    base_body_w = rotate_speed;
    /* 显式停车直接清四轮目标的斜坡历史；H、定位过期和视觉等待不再缓慢减速。
     * 只影响底盘轮速，不清升降/伸缩PID及其保持目标。 */
    if(move_speed_x==0 && move_speed_y==0 && rotate_speed==0)
        for(int i=0;i<4;i++)last_wheel_speed[i]=0;
    float target_speed[4] = {0,0,0,0};			//目标转速
		float max_speed= 0;

    for(int i=0;i<4;i++)
		{
                /* 实车横移：原(+,+,-,-)向左，故向右分量取反；前后、转向分量保持。 */
                target_speed[i] += -move_speed_x * cos(-pi/2.0f - wheel_dir[i]) + move_speed_y * cos(0 - wheel_dir[i]);
				target_speed[i] += rotate_speed * wheel_distance * cos(wheel_w_dir[i] - wheel_dir[i]);				//旋转速度在轮子方向上的投影
				target_speed[i] *= MM_S2R_MIN;				//把轮子线速度(mm/s)转换为轮子转速(r/min)
				target_speed[i] *= SLOWDOWN_RATE_2006;	//把轮子转速转换为电机转速以便给PID
				if(fabsf(target_speed[i]) > max_speed)
					max_speed = fabsf(target_speed[i]);
		}
		
#ifdef AGV_LAT_V1
    for (int i = 0; i < 4; i++)
    {
        previous[i] = last_wheel_speed[i];
        lat_raw[i] = target_speed[i];
    }
    /* 模式3按车身横移指令分配。100 mm/s及以下沿用原限幅，200起用完整权重。 */
    float mix = 0.0f;
    if (EyeStation_GrabDriveActive() && field_limit == 0 && fabsf(move_speed_x) > 100.0f)
        mix = EyeStation_GrabSlewMix() * fminf(1.0f, (fabsf(move_speed_x) - 100.0f) / 100.0f);
    if (EyeStation_StackDriveActive() && field_limit == 0 && fabsf(move_speed_x) > 100.0f)
        mix = EyeStation_StackSlewMix() * fminf(1.0f, (fabsf(move_speed_x) - 100.0f) / 100.0f);
    if (align_ff && fabsf(move_speed_x) > 100.0f)
        mix = .75f * fminf(1.0f, (fabsf(move_speed_x) - 100.0f) / 100.0f);
    if (wheel_ff && ff->mode == 3 && fabsf(move_speed_x) > 100.0f)
        mix = ff->slew_mix * fminf(1.0f, (fabsf(move_speed_x) - 100.0f) / 100.0f);

    if ((moving || mix > 0.0f) && max_speed <= MAX_2006_SPEED)
    {
        /* 四轮公共分量为转动；先分配纠偏变化，剩余斜率同比例给平移。 */
        float common = 0, scale = 1;
        for (int i = 0; i < 4; i++)
            common += (target_speed[i] - previous[i]) * .25f;
        float step = fmaxf(-BASEMOVE_SLEW_RATE, fminf(BASEMOVE_SLEW_RATE, common));
        for (int i = 0; i < 4; i++)
        {
            float d = fabsf(target_speed[i] - previous[i] - common);
            if (d > 0) scale = fminf(scale, (BASEMOVE_SLEW_RATE - fabsf(step)) / d);
        }
        for (int i = 0; i < 4; i++)
        {
            float priority = previous[i] + step + scale * (target_speed[i] - previous[i] - common);
            if (moving)
                target_speed[i] = priority;  /* 模式1保持原分配 */
            else if (scale < 1.0f || step != common)
            {
                /* 模式3仅在限幅时混合两种可执行的轮速，保留一部分平移加速度。 */
                float delta = target_speed[i] - previous[i];
                float normal = previous[i] + fmaxf(-BASEMOVE_SLEW_RATE, fminf(BASEMOVE_SLEW_RATE, delta));
                target_speed[i] = normal + mix * (priority - normal);
            }
        }
    }
#endif
	if(max_speed > MAX_2006_SPEED)
	{
		for(int i=0;i<4;i++)
			target_speed[i] = target_speed[i] * MAX_2006_SPEED / max_speed;
	}
	
#ifdef AGV_LAT_V1
    /* 必须先整组压到电机上限，再分配斜坡。原地转向、横移和场地减速沿用原控制。 */
    if (nav_drive_request && !lat_phase && (field_limit == 0 || field_limit == 3) &&
        fabsf(move_speed_y) > .1f && fabsf(move_speed_y) > fabsf(move_speed_x))
        NavDrive_Slew(target_speed);
#endif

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
    {
#ifdef AGV_LAT_V1
        PID_Struct *pid = &base_speed_pid[i];
        float p = pid->P, integral = pid->I, d = pid->D, sum = pid->Integral;
        if (use)
        {
            pid->P = i < 2 ? lat_run.fp : lat_run.rp;
            pid->I = i < 2 ? lat_run.fi : lat_run.ri;
            pid->D = i < 2 ? lat_run.fd : lat_run.rd;
        }
        else if (EyeStation_StackDriveActive())
        {
            pid->P = stack_sp_P;
            pid->I = stack_sp_I;
            pid->D = stack_sp_D;
        }
#endif
        MotorNode_Update_Spd((int16_t)target_speed[i], &base_move_node[i]);
#ifdef AGV_LAT_V1
        pid->P = p;
        pid->I = integral;
        pid->D = d;
        Motor_Ctrl_Node *node = &base_move_node[i];
        lat_pid[i] = node->Current;
        /* 仅横移专项。模式2、3沿用原航向环和原四轮PID，按斜坡后的有符号转速补电流。 */
        float kv = EyeStation_GrabWheelKv(i) + EyeStation_StackWheelKv(i);
        float ka = EyeStation_GrabWheelKa(i) + EyeStation_StackWheelKa(i);
        /* 放置P3、抓回B7沿用实测起步补偿，航向仍由各自状态机控制。 */
        if (align_ff)
        {
            kv = 0;
            ka = i < 2 ? 4.0f : 0;
        }
        else if (wheel_ff)
        {
            kv = ff->wheel_kv[i];
            ka = ff->wheel_ka[i];
        }
        else if (moving && i >= 2)
        {
            kv = lat_run.kv;
            ka = lat_run.ka;
        }
        if (node->Out_Spd && (kv || ka))
        {
            float delta_rpm = target_speed[i] - previous[i];
            float cur = node->Current + kv * node->Out_Spd + ka * delta_rpm;
            float cap = fminf(node->Max_Current, fabsf(pid->Limit_Output));
            if (fabsf(cur) > cap && cur * (node->Out_Spd - node->Now_Speed) > 0)
                pid->Integral = sum;
            MotorNode_Update_Current((int16_t)fmaxf(-cap, fminf(cap,cur)),node);
        }
#endif
    }
	MotorList_Excute_RM_Group(MOTOR_BUS_GROUP, 1U);	//统一下发
}

/* 保留旧接口和原来的场地过滤约定，不改变视觉逼近等已有调用。 */
void BaseMove_P2P(float vx, float vy, float omega)
{
    if (!AgvField_FilterBodyMotion(&vx, &vy, &omega))
        vx = vy = omega = 0.0f;
    BaseMove_Output(vx, vy, omega);
}

/* 新作业车体系：back向后、right向右，mm/s；omega逆时针rad/s。
 * 旧轮组接口X向右、Y向前，因此最终轮组输入为(right, -back)。
 * 场地过滤仍先用旧控制层的(-back, -right)，避免地图检查再错转90度。 */
void BaseMove_BackRight(float back, float right, float omega)
{
    float legacy_x = -back, legacy_y = -right;
    if (!AgvField_FilterBodyMotion(&legacy_x, &legacy_y, &omega))
        legacy_x = legacy_y = omega = 0.0f;
    BaseMove_Output(-legacy_y, legacy_x, omega);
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
