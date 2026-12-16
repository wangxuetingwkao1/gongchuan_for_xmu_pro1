#include "mechanism_control.h"
#include "arm_motor.h"
#include "mech_calibration.h"
#include "agv_mission.h"
#include "eye_station.h"

/* 五个机构设备，可直接加入Keil Watch查看当前角度。 */
/* 云台、夹爪和料盘分别调速。云台默认5倍。 */
volatile float gimbal_servo_scale = 5.0f;
volatile float claw_servo_scale = 10.0f; /* 夹爪独立响应倍率；默认给到最快 */
PWM_Device_t gimbal_servo;
PWM_Device_t tray_servo;
Motor_Ctrl_Node ext_motor;
Motor_Ctrl_Node lift_motor;
PWM_Device_t claw_servo;

/* ===== ??????: ???????, ???????=0??0?????????? ===== */

volatile Mech_Pose ring_tar[3];
volatile uint8_t ring_tar_ok;
float ring_lift;           /* 圆环放置时的升降电机绝对角度，标定后填写 */

/* 两个RM2006使用的速度环和角度环。 */
PID_Struct ext_spd_pid;
PID_Struct ext_ang_pid;
PID_Struct lift_spd_pid;
PID_Struct lift_ang_pid;

/* 三个舵机的绝对目标角度。 */
 float gimbal_tar;
volatile float tray_tar;
float claw_tar;

/* 每次开始调试流程时记录的起始角度，用于抓取后复位。 */
static float gimbal_start;
static float ext_start;
static float lift_start;

/* 调试前可在Keil Watch中填写，默认零值不会主动移动机构。 */
float dbg_gimbal;          /* 云台抓取时的相对角度，单位：度 */
float dbg_ext;             /* 伸缩电机相对角度，单位：电机转子度数 */
float dbg_lift;            /* 升降电机下降相对角度，方向由正负号决定 */
float dbg_tray;            /* 物料盘放置一个物料后的相对转角，单位：度 */
float dbg_store_lift;      /* 抓到物料后向车载物料盘下降的相对角度 */
float dbg_open = 20.0f;    /* 夹爪张开角度，单位：度 */
float dbg_close = 0.0f;    /* 夹爪闭合角度，单位：度 */
float dbg_err = 20.0f;     /* RM2006到位允许误差，单位：电机转子度数 */
float claw_dis = 280.0f;   /* 升降固定下降距离(mm) */

/* ---------- 手动调试输入(Keil Watch填写，置1执行一次) ---------- */
float dbg_ext_deg;            /* 伸缩电机相对角度(转子度)，测正反转 */
uint8_t dbg_ext_cmd;
float dbg_lift_deg;           /* 升降电机相对角度(转子度)，测正反转 */
uint8_t dbg_lift_cmd;
float dbg_ext_dist;           /* 伸缩按距离(毫米)移动，需先填ext_k */
uint8_t dbg_ext_dist_cmd;
float dbg_lift_dist;          /* 升降按距离(毫米)移动，需先填lift_k */
uint8_t dbg_lift_dist_cmd;
float dbg_gim_deg;            /* 云台舵机相对角度，测精度 */
uint8_t dbg_gim_cmd;
float dbg_tray_deg;           /* 物料盘舵机相对角度，测精度 */
uint8_t dbg_tray_cmd;
float dbg_claw_deg;           /* 夹爪舵机相对角度，测精度 */
uint8_t dbg_claw_cmd;

/* xyz→控制量验证：填假设物块云台坐标(mm)，置1计算，结果看dbg_calc_* */
float dbg_calc_x;
float dbg_calc_y;
float dbg_calc_z;
uint8_t dbg_calc_cmd;
float dbg_calc_gim;           /* 计算出的云台相对角度(度) */
float dbg_calc_ext;           /* 计算出的伸缩转子角度(度) */
float dbg_calc_lift;          /* 计算出的升降转子角度(度) */

/* 当前角度与换算距离，每周期刷新，用于标定mm/度 */
float dbg_ext_angle_now;
float dbg_ext_dist_now;
float dbg_lift_angle_now;
float dbg_lift_dist_now;

/* 标定辅助变量 */
float calib_obj_x;
float calib_obj_y;
float calib_obj_z;
uint8_t calib_grip_cmd;
uint8_t calib_c2g_cmd;
float calib_grip0;
float calib_grip1;
float calib_grip2;
float calib_c2g_x;
float calib_c2g_y;
float calib_c2g_z;

/*
 * 固定角度抓取流程：
 * 张开夹爪 -> 云台转向 -> 伸出 -> 下降 -> 夹紧 -> 抬起 -> 收回
 * -> 云台复位 -> 物料盘转动 -> 下降放置 -> 张开夹爪 -> 抬起 -> 完成
 *
 * grab_state在Keil Watch中的数值与下列顺序一致。
 */
enum
{
    GRAB_IDLE = 0,  /* 0：空闲 */
    GRAB_OPEN,      /* 1：等待夹爪张开 */
    GRAB_GIMBAL,    /* 2：等待云台转向抓取位置 */
    GRAB_EXT,       /* 3：等待伸缩机构伸出 */
    GRAB_DOWN,      /* 4：等待升降机构下降 */
    GRAB_CLOSE,     /* 5：等待夹爪闭合 */
    GRAB_UP,        /* 6：等待升降机构抬回起点 */
    GRAB_BACK,      /* 7：等待伸缩机构收回起点 */
    GRAB_HOME,      /* 8：等待云台回到起始角度 */
    GRAB_TRAY,      /* 9：等待物料盘转到放置位置 */
    GRAB_PDOWN,     /* 10：等待升降机构下降到放置高度 */
    GRAB_POPEN,     /* 11：等待夹爪张开放下物料 */
    GRAB_PUP,       /* 12：等待升降机构抬回起点 */
    GRAB_DONE       /* 13：发送完成响应 */
};

/* 当前调试状态，数值含义见上方状态表。 */
volatile uint8_t grab_state;
volatile uint8_t grab_done;

/**
 * @brief 初始化五个机构设备，不下发运动命令。
 */
void Mech_Init(void)
{
    /* 云台上电反馈作为0度；作业角由CW实测记录。 */
    gimbal_servo.Servo_Max_Angle=360; gimbal_servo.Servo_angle=0;
    Servo_Init_MG996r(&tray_servo, TIMER3_MAP, 1, 270.0f, 0.0f);
    Servo_Init_MG996r(&claw_servo, TIMER3_MAP, 0, 180.0f, 80.0f);

    ext_motor.Motor_Type = RMESC_M2006;
    lift_motor.Motor_Type = RMESC_M2006;
    MotorNode_Init_C610(MOTOR_BUS_GROUP, 6, &ext_motor);
    MotorNode_Init_C610(MOTOR_BUS_GROUP, 5, &lift_motor);

    ext_spd_pid = PID_Get_RM2006_Speed_Pid();
    ext_ang_pid = PID_Get_RM3508_Angle_Pid();
    lift_spd_pid = PID_Get_RM2006_Speed_Pid();
    lift_ang_pid = PID_Get_RM3508_Angle_Pid();
    /* ==================== mech 专属 PID 整定区(只影响升降/伸缩) ====================
     * 显式覆盖, 不改共享的 PID_Get_* 默认值, 底盘等其它模块不受影响。
     * mech 走 Mech_PID_Ctrl: D 是对测量值求导(相当于"刹车"), 可放心加大;
     * 角度环输出就是速度指令, 其 Limit_Output 即机构最高转速(rpm)。
     * 下面数值为起始值, 现场整定后请固化在此处。
     * -------------------------------------------------------------------------- */
    /* —— 伸缩 —— */
    ext_spd_pid.P  = 12.0f;   ext_spd_pid.I  = 0.02f;  ext_spd_pid.D  = 0.10f;   /* 速度环 */
    ext_ang_pid.P  = 18.0f;   ext_ang_pid.I  = 0.00f;  ext_ang_pid.D  = 0.05f;   /* 角度环 */
    ext_spd_pid.Limit_Output  = 10000.0f;                                        /* 速度环电流上限 */
    ext_ang_pid.Limit_Output  = 6000.0f;                                         /* 角度环速度上限(rpm) */
    /* —— 升降 —— */
    lift_spd_pid.P = 8.0f;    lift_spd_pid.I = 0.25f;   lift_spd_pid.D = 0.3f;   /* 速度环 */
    lift_ang_pid.P = 18.0f;   lift_ang_pid.I = 0.001f;  lift_ang_pid.D = 0.2f;    /* 角度环 */
    lift_spd_pid.Limit_Output = 12000.0f;                                        /* 速度环电流上限 */
    lift_ang_pid.Limit_Output = 6000.0f;                                         /* 角度环速度上限(rpm) */
    /* ========================================================================== */


    MotorNode_Add_SpeedPid(&ext_motor, &ext_spd_pid);
    MotorNode_Add_AnglePid(&ext_motor, &ext_ang_pid);
    MotorNode_Add_SpeedPid(&lift_motor, &lift_spd_pid);
    MotorNode_Add_AnglePid(&lift_motor, &lift_ang_pid);

    MotorNode_Add(MOTOR_BUS_GROUP, &ext_motor);
    MotorNode_Add(MOTOR_BUS_GROUP, &lift_motor);
    /* 四轮及三机构节点注册完后，统一初始化所选电机总线一次。 */
    ArmMotor_Init();
    MOTOR_CAN_INIT();

    /* 上电把目标锁在当前角，避免开电就驱动机构到0位(自己动)。
     * 注意: 电机总线初始化最后做了角度坐标归零(RM_Motor_Angle_Init), 但
     * Get_Motor_Float_Angle 要等"下一帧 CAN 反馈"才更新为归零后的值;
     * 若立刻读会拿到归零前的旧值(≈上电相位角), 导致上电小窜动。
     * 等几帧(5ms; 2006反馈周期1ms)再读, 确保锁到真正的当前角。 */
    delay_ms(5);
    ext_motor.Out_Angle  = MotorNode_Get_Angle(&ext_motor);
    lift_motor.Out_Angle = MotorNode_Get_Angle(&lift_motor);
    /* 升降/伸缩改用Mech_PID_Ctrl(微分先行+条件积分抗饱和), 其它电机仍用PID_Normal_Ctrl */
    ext_motor.Use_Mech_PID  = 1U;
    lift_motor.Use_Mech_PID = 1U;

    /* 微分先行初值对齐当前测量值, 避免首帧微分尖峰 */
    ext_ang_pid.Last_Current  = ext_motor.Out_Angle;
    lift_ang_pid.Last_Current = lift_motor.Out_Angle;
    ext_spd_pid.Last_Current  = (float)MotorNode_Get_Speed(&ext_motor);
    lift_spd_pid.Last_Current = (float)MotorNode_Get_Speed(&lift_motor);

    gimbal_tar = gimbal_servo.Servo_angle;
    tray_tar = tray_servo.Servo_angle;
    claw_tar = claw_servo.Servo_angle;
}

void Gimbal_Move_Rel(float delta_angle)
{
    /* 相对角度只在调用时计算一次，并限制在舵机有效范围内。 */
    gimbal_tar = gimbal_servo.Servo_angle + delta_angle;
}

void Gimbal_Move_Abs(float angle)
{
    /* RM2006云台目标为输出轴绝对角，相对上电零位；不是PWM舵机角。 */
    gimbal_tar = angle;
}

void Claw_Move_Abs(float angle)
{
    /* 直接使用绝对角：当前车盘张开160、作业张开140、闭爪10；角度由eye参数下发。 */
    claw_tar = angle;
    if (claw_tar < 0.0f) {
        claw_tar = 0.0f;
    } else if (claw_tar > claw_servo.Servo_Max_Angle) {
        claw_tar = claw_servo.Servo_Max_Angle;
    }
}



/**
 * @brief 设置料盘绝对角度(自动限幅到[0, Servo_Max_Angle])。
 * @note 与Gimbal_Move_Abs/Claw_Move_Abs一致: 目标角统一在本文件内写,
 *       避免从其它文件直接写tray_tar被优化器缓存/跨模块写不同步。
 */
void Tray_Move_Abs(float angle)
{
	tray_tar = angle;
	if (tray_tar < 0.0f) {
		tray_tar = 0.0f;
	} else if (tray_tar > tray_servo.Servo_Max_Angle) {
		tray_tar = tray_servo.Servo_Max_Angle;
	}
}

void Tray_Move_Rel(float delta_angle)
{
	tray_tar = tray_servo.Servo_angle + delta_angle;
	if (tray_tar < 0.0f) {
		tray_tar = 0.0f;
	} else if (tray_tar > tray_servo.Servo_Max_Angle) {
		tray_tar = tray_servo.Servo_Max_Angle;
	}
}

void Ext_Move_Rel(float delta_angle)
{
    /* RM2006编码器角度以上电位置为零点。 */
    ext_motor.Out_Angle = MotorNode_Get_Angle(&ext_motor) + delta_angle;
}

void Lift_Move_Rel(float delta_angle)
{
    /* delta_angle的正负号决定升降方向。 */
    lift_motor.Out_Angle = MotorNode_Get_Angle(&lift_motor) + delta_angle;
}

void Ext_Move_Dist(float dist_mm)
{
    /* 距离换算成转子角度：angle = dist_mm / ext_k * ext_dir。 */
    if (fabsf(ext_k) > FLOAT_ZERO) {
        Ext_Move_Rel(dist_mm / ext_k * ext_dir);
    }
}

void Lift_Move_Dist(float dist_mm)
{
    /* 距离换算成转子角度：angle = dist_mm / lift_k * lift_dir。 */
    if (fabsf(lift_k) > FLOAT_ZERO) {
        Lift_Move_Rel(dist_mm / lift_k * lift_dir);
    }
}

/**
 * @brief 按给定物块云台坐标计算控制量，并直接下发机构目标。
 * @param obj 物块在云台坐标系下的位置(mm)
 * @return 比例/参数有效且结果在行程内时返回1，并填充dbg_calc_gim/ext/lift。
 * @note 下发的是目标角度，实际运动仍需每周期调用Mech_Update()执行。
 */
uint8_t Mech_Calc_XYZ(Vec3 obj)
{
    float radius;
    float gim;
    float ext;
    float lift;

//    if ((fabsf(ext_k) < FLOAT_ZERO) || (fabsf(lift_k) < FLOAT_ZERO) ||
//        (fabsf(gim_dir) < FLOAT_ZERO)) {
//        return 0U;
//    }

    radius = sqrtf(obj.x * obj.x + obj.y * obj.y);
    gim = atan2f(obj.y, obj.x) * RAD2DEG;   /* 前向相对角度(0=正前方) */
    ext = (radius - grip_org[0]) / ext_k * ext_dir;
    lift = -claw_dis / lift_k * lift_dir;     /* 固定下降280mm，不再按物块z算 */
    /* 安全限位：不能越过初始点(ext=0缩回极限) */
    if (ext < 0.0f)  ext = 0.0f;   /* 伸缩只能往外(正) */
//    if ((!isfinite(gim)) || (!isfinite(ext)) || (!isfinite(lift)) ||
//        (gimbal_servo.Servo_angle + gim < 0.0f) ||
//        (gimbal_servo.Servo_angle + gim > gimbal_servo.Servo_Max_Angle)) {
//        return 0U;
//    }

    dbg_calc_gim = gim;
    dbg_calc_ext = ext;
    dbg_calc_lift = lift;

    /* 云台：绝对角(含gim_zero补偿) + 回差补偿(按转动方向超限) */
    {
        float gim_target = (gim - gim_zero) / gim_dir;
        if (gim_target > gimbal_servo.Servo_angle) {
            gim_target += gim_backlash;   /* 往增方向，多增 */
        } else if (gim_target < gimbal_servo.Servo_angle) {
            gim_target -= gim_backlash;   /* 往减方向，多减 */
        }
        Gimbal_Move_Abs(gim_target);
    }
    ext_motor.Out_Angle = ext;
    lift_motor.Out_Angle = lift;
    return 1U;
}

/**
 * @brief 手动调试：在Keil Watch填入相对量，把对应cmd置1，执行一次后自动清0。
 * @note 与Mech_Update配套周期调用，勿与Grab_Start/Grab_Update流程同时运行。
 */
void Mech_Dbg(void)
{
    if (dbg_gim_cmd) {
        Gimbal_Move_Rel(dbg_gim_deg);
        dbg_gim_cmd = 0;
    }
    if (dbg_tray_cmd) {
        tray_tar = tray_servo.Servo_angle + dbg_tray_deg;
        if (tray_tar < 0.0f) {
            tray_tar = 0.0f;
        } else if (tray_tar > tray_servo.Servo_Max_Angle) {
            tray_tar = tray_servo.Servo_Max_Angle;
        }
        dbg_tray_cmd = 0;
    }
    if (dbg_claw_cmd) {
        claw_tar = claw_servo.Servo_angle - dbg_claw_deg;
        if (claw_tar < 0.0f) {
            claw_tar = 0.0f;
        } else if (claw_tar > claw_servo.Servo_Max_Angle) {
            claw_tar = claw_servo.Servo_Max_Angle;
        }
        dbg_claw_cmd = 0;
    }
    if (dbg_ext_cmd) {
        Ext_Move_Rel(dbg_ext_deg);
        dbg_ext_cmd = 0;
    }
    if (dbg_lift_cmd) {
        Lift_Move_Rel(dbg_lift_deg);
        dbg_lift_cmd = 0;
    }
    if (dbg_ext_dist_cmd) {
        Ext_Move_Dist(dbg_ext_dist);
        dbg_ext_dist_cmd = 0;
    }
    if (dbg_lift_dist_cmd) {
        Lift_Move_Dist(dbg_lift_dist);
        dbg_lift_dist_cmd = 0;
    }
    if (dbg_calc_cmd) {
        /* 输入为云台系(x=伸缩方向, y=侧向, z=高度)，直接算，好标定 */
        Vec3 obj;
        obj.x = dbg_calc_x;
        obj.y = dbg_calc_y;
        obj.z = dbg_calc_z;
        Mech_Calc_XYZ(obj);
        dbg_calc_cmd = 0;
    }

    /* 每周期刷新当前角度/距离，便于Watch观察和标定mm/度。 */
    dbg_ext_angle_now = MotorNode_Get_Angle(&ext_motor);
    dbg_ext_dist_now = (dbg_ext_angle_now-arm_ext_zero) * ext_k/ext_dir;
    dbg_lift_angle_now = MotorNode_Get_Angle(&lift_motor);
    dbg_lift_dist_now = (dbg_lift_angle_now-arm_lift_zero) * lift_k/lift_dir;
}

extern volatile Vec3 obj_cam;   /* 视觉 0x33 相机系坐标，来自 vision_cmd.c */

/**
 * @brief 标定辅助：打点反算 grip_org 或 c2g_t。
 * @note 前提：机构已初始化(调用Mech_Init)，且 Mech_Dbg 每周期刷新了当前角度。
 *        grip_org：夹爪手动开到物体正上方后，填物体云台系坐标，置 calib_grip_cmd。
 *        c2g_t：视觉已工作，填物体云台系坐标，置 calib_c2g_cmd。
 */
void Calib_Update(void)
{
    if (calib_grip_cmd) {
        calib_grip_cmd = 0;
        float r = sqrtf(calib_obj_x * calib_obj_x + calib_obj_y * calib_obj_y);
        float ext = (dbg_ext_angle_now-arm_ext_zero) * ext_k/ext_dir;     /* 当前伸出距离(mm) */
        float lift = (dbg_lift_angle_now-arm_lift_zero) * lift_k/lift_dir;  /* 当前升降距离(mm) */
        calib_grip0 = r - ext;             /* grip_org[0]：伸缩0时夹爪到转轴水平距离 */
        calib_grip1 = calib_obj_y;         /* grip_org[1]：侧向偏移(对中则=0) */
        calib_grip2 = calib_obj_z - lift;  /* grip_org[2]：升降0时夹爪高度 */
    }

    if (calib_c2g_cmd) {
        calib_c2g_cmd = 0;
        /* c2g_t = 已知云台坐标 - c2g_r * 视觉相机坐标 */
        Vec3 g;
        g.x = c2g_r[0][0] * obj_cam.x + c2g_r[0][1] * obj_cam.y + c2g_r[0][2] * obj_cam.z;
        g.y = c2g_r[1][0] * obj_cam.x + c2g_r[1][1] * obj_cam.y + c2g_r[1][2] * obj_cam.z;
        g.z = c2g_r[2][0] * obj_cam.x + c2g_r[2][1] * obj_cam.y + c2g_r[2][2] * obj_cam.z;
        calib_c2g_x = calib_obj_x - g.x;
        calib_c2g_y = calib_obj_y - g.y;
        calib_c2g_z = calib_obj_z - g.z;
    }
}

void Mech_Dbg_Cancel(void)
{
    dbg_gim_cmd = dbg_tray_cmd = dbg_claw_cmd = 0U;
    dbg_ext_cmd = dbg_lift_cmd = dbg_ext_dist_cmd = dbg_lift_dist_cmd = 0U;
    dbg_calc_cmd = 0U;
}

void Mech_Update(void)
{
    /* 任务接管或软停止后丢弃手动运动，机构位置闭环仍每周期执行。 */
    if (AgvMission_OwnsActuators()) Mech_Dbg_Cancel();
    /* manual debug commands first, once per cycle */
    Mech_Dbg();

    /* servos approach their targets */
    ArmMotor_Update();
    /* 采集目标在MechCal_Request内检查范围，不回拉未选中的轴。 */
    eva_angle(&tray_servo, tray_tar);
    Servo_Ctrl(&claw_servo, claw_tar); /* 夹爪直接到目标，不再按倍率分步 */

    /* two RM2006 angle loops, one CAN group execute per cycle (ORIGINAL, no FF) */
    if (motor_rx_count[6]>=3 && MotorFeedback_AgeUs(6) < 100000U)
    {
        if (!MechCal_DriveSpeed(1))
        {
            /* 伸缩分段P：远段用面板值，1~5mm减半，1mm内降到20%慢收。 */
            float base_p = ext_ang_pid.P;
            float ae     = fabsf(arm_ext_error);
            float grab_p = eye_active && eye_station == 1 && eye_step < 250 ? eye_grab_ext_ang_p : base_p;
            ext_ang_pid.P = grab_p * ArmSegScale(ae);
            MotorNode_Update_Angle(ext_motor.Out_Angle, &ext_motor);
            ext_ang_pid.P = base_p;
        }
    }
    else MotorNode_Update_Current(0,&ext_motor);
    /* 同一周期只算一次升降PID，重复调用会改写I/D历史并覆盖待发电流。 */
    if (motor_rx_count[5]>=3 && MotorFeedback_AgeUs(5) < 100000U)
    {
        if (!MechCal_DriveSpeed(2))
        {
            /* 升降分段P：阈值同上；近目标降增益，抑制到位来回。 */
            float base_p = lift_ang_pid.P;
            float base_limit = lift_ang_pid.Limit_Output;
            if (eye_active && eye_station == 1 && eye_step < 250)
                lift_ang_pid.Limit_Output = eye_grab_lift_rpm;
            float ae     = fabsf(arm_lift_error);
            float grab_p = eye_active && eye_station == 1 && eye_step < 250 ? eye_grab_lift_ang_p : base_p;
            lift_ang_pid.P = grab_p * ArmSegScale(ae);
            float p = lift_spd_pid.P, integral = lift_spd_pid.I, d = lift_spd_pid.D;
            if (eye_active && !eye_paused && eye_station == 1 && eye_step == 3)
            {
                lift_spd_pid.P = eye_grab_drop_p;
                lift_spd_pid.I = eye_grab_drop_i;
                lift_spd_pid.D = eye_grab_drop_d;
            }
            MotorNode_Update_Angle(lift_motor.Out_Angle, &lift_motor);
            lift_spd_pid.P = p;
            lift_spd_pid.I = integral;
            lift_spd_pid.D = d;
            lift_ang_pid.P = base_p;
            lift_ang_pid.Limit_Output = base_limit;
        }
    }
    else MotorNode_Update_Current(0,&lift_motor);
    MotorList_Excute_RM_Group(MOTOR_BUS_GROUP, 5U);
}

void Grab_Start(void)
{
    /* 保存本轮起点，后续抬升、收回和云台复位都回到这些角度。 */
    gimbal_start = gimbal_servo.Servo_angle;
    ext_start = MotorNode_Get_Angle(&ext_motor);
    lift_start = MotorNode_Get_Angle(&lift_motor);
    claw_tar = dbg_open;
    grab_done = 0U;
    grab_state = GRAB_OPEN;
}

uint8_t Grab_Start_Vision(Vec3 cam)
{
    Vec3 obj = Cam_To_Gim(cam);
    float radius;
    float gim;
    float ext;
    float lift;

    if ((fabsf(ext_k) < FLOAT_ZERO) || (fabsf(lift_k) < FLOAT_ZERO) ||
        (fabsf(gim_dir) < FLOAT_ZERO)) {
        return 0U;
    }

    radius = sqrtf(obj.x * obj.x + obj.y * obj.y);
    gim = atan2f(obj.y, obj.x) * RAD2DEG / gim_dir;
    ext = (radius - grip_org[0]) / ext_k * ext_dir;
    lift = (obj.z - grip_org[2]) / lift_k * lift_dir;
    if ((!isfinite(gim)) || (!isfinite(ext)) || (!isfinite(lift)) ||
        (gimbal_servo.Servo_angle + gim < 0.0f) ||
        (gimbal_servo.Servo_angle + gim > gimbal_servo.Servo_Max_Angle)) {
        return 0U;
    }

    /* 将绝对目标换成现有抓取状态机使用的相对运动量。 */
    dbg_gimbal = gim;
    dbg_ext = ext - MotorNode_Get_Angle(&ext_motor);
    dbg_lift = lift - MotorNode_Get_Angle(&lift_motor);
    Grab_Start();
    return 1U;
}

void Grab_Update(void)
{
    /* 先执行上一周期设置的目标，再判断是否可以进入下一步。 */
    Mech_Update();

    switch (grab_state) {
    case GRAB_IDLE:
        break;

    /* 夹爪张开后，开始转动云台。 */
    case GRAB_OPEN:
        if (fabsf(claw_servo.Servo_angle - claw_tar) < 0.5f) {
            Gimbal_Move_Rel(dbg_gimbal);
            grab_state = GRAB_GIMBAL;
        }
        break;

    /* 云台到位后，设置伸缩机构相对目标。 */
    case GRAB_GIMBAL:
        if (fabsf(gimbal_servo.Servo_angle - gimbal_tar) < 0.5f) {
            Ext_Move_Rel(dbg_ext);
            grab_state = GRAB_EXT;
        }
        break;

    /* 伸缩到位后，设置下降相对目标。 */
    case GRAB_EXT:
        if (fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) {
            Lift_Move_Rel(dbg_lift);
            grab_state = GRAB_DOWN;
        }
        break;

    /* 下降到位后，闭合夹爪。 */
    case GRAB_DOWN:
        if (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err) {
            claw_tar = dbg_close;
            grab_state = GRAB_CLOSE;
        }
        break;

    /* 夹爪闭合后，升降机构回到本轮起始角度。 */
    case GRAB_CLOSE:
        if (fabsf(claw_servo.Servo_angle - claw_tar) < 0.5f) {
            lift_motor.Out_Angle = lift_start;
            grab_state = GRAB_UP;
        }
        break;

    /* 抬升到位后，伸缩机构回到本轮起始角度。 */
    case GRAB_UP:
        if (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err) {
            ext_motor.Out_Angle = ext_start;
            grab_state = GRAB_BACK;
        }
        break;

    /* 伸缩收回后，云台回到本轮起始角度。 */
    case GRAB_BACK:
        if (fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) {
            gimbal_tar = gimbal_start;
            grab_state = GRAB_HOME;
        }
        break;

    /* 云台复位后，物料盘转动一个调试角度。 */
    case GRAB_HOME:
        if (fabsf(gimbal_servo.Servo_angle - gimbal_tar) < 0.5f) {
            tray_tar = tray_servo.Servo_angle + dbg_tray;
            grab_state = GRAB_TRAY;
        }
        break;

    /* 物料盘到位后，再次下降到放置高度。 */
    case GRAB_TRAY:
        if (fabsf(tray_servo.Servo_angle - tray_tar) < 0.5f) {
            Lift_Move_Rel(dbg_store_lift);
            grab_state = GRAB_PDOWN;
        }
        break;

    /* 到达放置高度后，张开夹爪。 */
    case GRAB_PDOWN:
        if (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err) {
            claw_tar = dbg_open;
            grab_state = GRAB_POPEN;
        }
        break;

    /* 物料放下后，升降机构回到本轮起始角度。 */
    case GRAB_POPEN:
        if (fabsf(claw_servo.Servo_angle - claw_tar) < 0.5f) {
            lift_motor.Out_Angle = lift_start;
            grab_state = GRAB_PUP;
        }
        break;

    /* 升降复位后进入完成状态。 */
    case GRAB_PUP:
        if (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err) {
            grab_state = GRAB_DONE;
        }
        break;

    /* 只上报机构完成，串口响应由视觉命令执行层统一发送。 */
    case GRAB_DONE:
        grab_done = 1U;
        grab_state = GRAB_IDLE;
        break;

    default:
        grab_state = GRAB_IDLE;
        break;
    }
}

/*
 * 固定值抓取流程(底盘精定位后)：开爪 -> 伸 -> 降 -> 闭 -> 抬 -> 收回
 *
 * gfix_state在Keil Watch中的数值与下列顺序一致。
 */
enum
{
    GFIX_IDLE = 0,  /* 0：空闲 */
    GFIX_OPEN,      /* 1：等待夹爪张开 */
    GFIX_EXT,       /* 2：等待伸缩伸出(固定dbg_ext) */
    GFIX_DOWN,      /* 3：等待升降下降(固定dbg_lift) */
    GFIX_CLOSE,     /* 4：等待夹爪闭合 */
    GFIX_UP,        /* 5：等待升降抬回起点 */
    GFIX_BACK,      /* 6：等待伸缩收回起点 */
    GFIX_DONE       /* 7：完成 */
};

volatile uint8_t gfix_state;

void Grab_Fixed_Start(void)
{
    ext_start = MotorNode_Get_Angle(&ext_motor);
    lift_start = MotorNode_Get_Angle(&lift_motor);
    claw_tar = dbg_open;
    grab_done = 0U;
    gfix_state = GFIX_OPEN;
}

void Grab_Fixed_Update(void)
{
    /* 不自调Mech_Update：由主循环统一执行，避免重复发送CAN。 */
    switch (gfix_state) {
    case GFIX_IDLE:
        break;

    /* 夹爪张开后，伸出固定量。 */
    case GFIX_OPEN:
        if (fabsf(claw_servo.Servo_angle - claw_tar) <= 0.15f) {
            Ext_Move_Rel(dbg_ext);
            gfix_state = GFIX_EXT;
        }
        break;

    /* 伸缩到位后，下降固定量。 */
    case GFIX_EXT:
        if (fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) {
            Lift_Move_Rel(dbg_lift);
            gfix_state = GFIX_DOWN;
        }
        break;

    /* 下降到位后，闭合夹爪。 */
    case GFIX_DOWN:
        if (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err) {
            claw_tar = dbg_close;
            gfix_state = GFIX_CLOSE;
        }
        break;

    /* 夹爪闭合后，抬回起点。 */
    case GFIX_CLOSE:
        if (fabsf(claw_servo.Servo_angle - claw_tar) <= 0.15f) {
            lift_motor.Out_Angle = lift_start;
            gfix_state = GFIX_UP;
        }
        break;

    /* 抬升到位后，收回伸缩。 */
    case GFIX_UP:
        if (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err) {
            ext_motor.Out_Angle = ext_start;
            gfix_state = GFIX_BACK;
        }
        break;

    /* 伸缩收回后，完成。 */
    case GFIX_BACK:
        if (fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) {
            gfix_state = GFIX_DONE;
        }
        break;

    case GFIX_DONE:
        grab_done = 1U;
        gfix_state = GFIX_IDLE;
        break;

    default:
        gfix_state = GFIX_IDLE;
        break;
    }
}

uint8_t Ring_Save_3(Vec3 left, Vec3 middle, Vec3 right)
{
    Vec3 cam[3] = {left, middle, right};
    Mech_Pose tar[3];
    Vec3 obj;
    float delta;
    uint8_t i;

    ring_tar_ok = 0U;
    if ((fabsf(ext_k) < FLOAT_ZERO) || (fabsf(gim_dir) < FLOAT_ZERO)) {
        return 0U;
    }

    for (i = 0U; i < 3U; i++) {
        /* 三个圆心必须在云台未离开观察位时一次性换成绝对机构目标。 */
        obj = Cam_To_Gim(cam[i]);
        delta = atan2f(obj.y, obj.x) * RAD2DEG / gim_dir;
        tar[i].gim = gimbal_servo.Servo_angle + delta;
        tar[i].ext = (sqrtf(obj.x * obj.x + obj.y * obj.y) - grip_org[0]) / ext_k * ext_dir;
        tar[i].lift = ring_lift;

        if ((!isfinite(tar[i].gim)) || (!isfinite(tar[i].ext)) ||
            (tar[i].gim < 0.0f) ||
            (tar[i].gim > gimbal_servo.Servo_Max_Angle)) {
            return 0U;
        }
    }

    for (i = 0U; i < 3U; i++) {
        ring_tar[i].gim = tar[i].gim;
        ring_tar[i].ext = tar[i].ext;
        ring_tar[i].lift = tar[i].lift;
    }
    ring_tar_ok = 0x07U;
    return 1U;
}
