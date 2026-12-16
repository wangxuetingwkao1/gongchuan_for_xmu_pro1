#include "arm_motor.h"
#include "coord_tf.h"
#include "mech_calibration.h"
#include "eye_station.h"
#include "rcs.h"
const uint8_t motor_can_bus = MOTOR_CAN_BUS;
Motor_Ctrl_Node gimbal_motor;
PID_Struct gimbal_spd_pid, gimbal_ang_pid;

/* 转子度 / 云台输出度：RM2006内部减速36，电机主动41齿、云台从动69齿。 */
volatile float arm_yaw_ratio = 36.0f * 69.0f / 41.0f; /* ≈60.585 转子度/输出度 */
volatile float arm_yaw_dir   = 1.0f; /* 正=逆时针（实车实测） */
volatile float arm_yaw_min   = -10000.0f; /* 仅采集点动限幅；正常云台不再夹 */
volatile float arm_yaw_max   =  10000.0f;
volatile float arm_yaw_now, arm_ext_now, arm_lift_now;
volatile float arm_yaw_error, arm_ext_error, arm_lift_error;
volatile uint8_t arm_zeroed, arm_feedback_ok;
volatile uint8_t arm_ext_zeroed, arm_lift_zeroed;
volatile float arm_work_yaw = -155.0f; /* 相对上电0位；初始化转到此角，四状态机作业共用。 */
volatile float arm_ext_zero, arm_lift_zero;
/* 三轴共用分段PID参数：云台单位为输出deg，伸缩/升降为mm。 */
volatile float seg_near = 10.0f, seg_mid = 25.0f;
volatile float seg_near_scale = 0.20f, seg_mid_scale = 0.50f;

/* 连续分段倍率：近段(near_scale) → 中段(mid_scale) → 远段(1.0)线性过渡。 */
float ArmSegScale(float ae)
{
    if (seg_mid <= seg_near)
        return (ae <= seg_near) ? seg_near_scale : 1.0f;
    if (ae <= seg_near)
        return seg_near_scale;
    if (ae < seg_mid) {
        float t = (ae - seg_near) / (seg_mid - seg_near);
        return seg_near_scale + t * (seg_mid_scale - seg_near_scale);
    }
    if (ae < 2.0f * seg_mid) {
        float t = (ae - seg_mid) / seg_mid;
        return seg_mid_scale + t * (1.0f - seg_mid_scale);
    }
    return 1.0f;
}
static float yaw_origin;
static const uint8_t arm_ids[3] = {5, 6, ARM_GIMBAL_CAN_ID};

/* 伸缩/升降统一限位：所有位置目标和速度命令在进入PID前经过这里。
 * 只裁目标与外向速度，不清零电流，边界处仍保留速度环制动/升降支撑。 */
float ArmMotor_LimitMm(uint8_t axis, float mm)
{
    float cap = axis == 1 ? ARM_EXT_MAX_MM : ARM_LIFT_MAX_MM;
    float low = axis == 1 ? eye_ext_min : eye_lift_min;
    float high = axis == 1 ? eye_ext_max : eye_lift_max;
    low = isfinite(low) ? fmaxf(0, fminf(cap, low)) : 0;
    high = isfinite(high) ? fmaxf(low, fminf(cap, high)) : cap;
    return fmaxf(low, fminf(high, mm));
}
static uint8_t LimitAxis(Motor_Ctrl_Node *node, float *zero, float *scale)
{
    if (node == &ext_motor)
    {
        *zero = arm_ext_zero;
        *scale = ext_k / ext_dir;
        return 1;
    }
    if (node == &lift_motor)
    {
        *zero = arm_lift_zero;
        *scale = lift_k / lift_dir;
        return 2;
    }
    return 0; /* 底盘、云台不套用直线机构行程。 */
}
float ArmMotor_LimitAngle(float angle, Motor_Ctrl_Node *node)
{
    float zero, scale;
    uint8_t axis = LimitAxis(node, &zero, &scale);
    if (!axis) return angle;
    if ((axis == 1 && !arm_ext_zeroed) || (axis == 2 && !arm_lift_zeroed) ||
        !isfinite(scale) || fabsf(scale) < 1e-9f)
        return MotorNode_Get_Angle(node);
    if (!isfinite(angle)) angle = MotorNode_Get_Angle(node);
    return zero + ArmMotor_LimitMm(axis, (angle - zero) * scale) / scale;
}
int16_t ArmMotor_LimitSpeed(int16_t rpm, Motor_Ctrl_Node *node)
{
    float zero, scale;
    uint8_t axis = LimitAxis(node, &zero, &scale);
    if (!axis) return rpm;
    if ((axis == 1 && !arm_ext_zeroed) || (axis == 2 && !arm_lift_zeroed) ||
        !isfinite(scale) || fabsf(scale) < 1e-9f)
        return 0;
    float mm = (MotorNode_Get_Angle(node) - zero) * scale;
    float low = ArmMotor_LimitMm(axis, -1e9f), high = ArmMotor_LimitMm(axis, 1e9f);
    if (!isfinite(mm) || (mm <= low && rpm * scale < 0) ||
        (mm >= high && rpm * scale > 0))
        return 0;
    return rpm; /* 到边界仍允许向行程内退回。 */
}

void ArmMotor_Init(void)
{
    MotorNode_SetLimitHooks(ArmMotor_LimitAngle, ArmMotor_LimitSpeed);
    gimbal_motor.Motor_Type = RMESC_M2006;
    MotorNode_Init_C610(MOTOR_BUS_GROUP, ARM_GIMBAL_CAN_ID, &gimbal_motor);
    gimbal_spd_pid = PID_Get_RM2006_Speed_Pid();
    gimbal_ang_pid = PID_Get_RM3508_Angle_Pid();
    /* 起调值。速度环电流上限与位置环输出转速上限分别调。 */
    gimbal_spd_pid.P            = 8.0f;
    gimbal_spd_pid.I            = 0.1f;
    gimbal_spd_pid.D            = 0.2f;
    gimbal_spd_pid.Limit_Output = 8000;
    gimbal_ang_pid.P            = 12.0f;
    gimbal_ang_pid.I            = 0.1f;
    gimbal_ang_pid.D            = 0.5f;
    gimbal_ang_pid.Limit_Output = 4000;
    MotorNode_Add_SpeedPid(&gimbal_motor, &gimbal_spd_pid);
    MotorNode_Add_AnglePid(&gimbal_motor, &gimbal_ang_pid);
    MotorNode_Add(MOTOR_BUS_GROUP, &gimbal_motor);
    gimbal_motor.Use_Mech_PID = 1;
}

/* 记录本次检查中首个异常轴。1超时，2未收满三帧，3未建立上电零位。 */
uint8_t arm_bad_id, arm_bad_reason;
float arm_bad_age_ms;

static uint8_t FeedbackOk(uint8_t id)
{
    uint32_t count = motor_rx_count[id];
    uint32_t age = MotorFeedback_AgeUs(id);
    if (count >= 3 && age <= 100000U)
        return 1;
    if (!arm_bad_id)
    {
        arm_bad_id = id;
        arm_bad_reason = count < 3 ? 2 : 1;
        arm_bad_age_ms = count ? age * 0.001f : -1.0f;
    }
    return 0;
}

uint8_t ArmMotor_Ready(void)
{
    /* 保留本控制周期已发现的断流，即使此刻刚好恢复也能追溯。 */
    if (!arm_feedback_ok)
        return 0;
    arm_bad_id = 0;
    for (uint8_t i = 0; i < 3; i++)
        if (!FeedbackOk(arm_ids[i]))
            return 0;
    if (arm_zeroed && arm_ext_zeroed && arm_lift_zeroed)
        return 1;
    arm_bad_id = !arm_lift_zeroed ? 5 : !arm_ext_zeroed ? 6 : ARM_GIMBAL_CAN_ID;
    arm_bad_reason = 3;
    arm_bad_age_ms = MotorFeedback_AgeUs(arm_bad_id) * 0.001f;
    return 0;
}

void ArmMotor_Update(void)
{
    arm_bad_id = 0;
    uint8_t lift_ok = FeedbackOk(5);
    uint8_t ext_ok = FeedbackOk(6);
    uint8_t yaw_ok = FeedbackOk(ARM_GIMBAL_CAN_ID);
    arm_feedback_ok = lift_ok && ext_ok && yaw_ok;
    /* 各轴首组有效反馈分别记录上电初始位置，不执行机械寻零。 */
    if (!arm_ext_zeroed && ext_ok)
        ArmMotor_SetZero(1);
    if (!arm_lift_zeroed && lift_ok)
        ArmMotor_SetZero(2);
    if (!arm_zeroed && yaw_ok) {
        /* 云台同样以上电初始位置为0度；不使用PWM软件角。 */
        yaw_origin = MotorNode_Get_Angle(&gimbal_motor);
        arm_zeroed = 1;
        /* 四状态机版上电即到作业角；采集版仍保持0，避免上电自动动云台。 */
        gimbal_tar = MECH_COLLECTION_ONLY ? 0.0f : arm_work_yaw;
    }
    arm_ext_now              = (MotorNode_Get_Angle(&ext_motor) - arm_ext_zero) * ext_k / ext_dir;
    arm_lift_now             = (MotorNode_Get_Angle(&lift_motor) - arm_lift_zero) * lift_k / lift_dir;
    arm_yaw_now              = (MotorNode_Get_Angle(&gimbal_motor) - yaw_origin) / arm_yaw_ratio / arm_yaw_dir;
    gimbal_servo.Servo_angle = arm_yaw_now; /* 兼容原面板名称，值来自实际反馈 */
    float desired = gimbal_tar;
    gimbal_motor.Out_Angle = yaw_origin + desired * arm_yaw_ratio * arm_yaw_dir;
    arm_yaw_error          = desired - arm_yaw_now; /* 用户目标误差，用于显示/到位 */
    arm_ext_error            = (ext_motor.Out_Angle - arm_ext_zero) * ext_k / ext_dir - arm_ext_now;
    arm_lift_error           = (lift_motor.Out_Angle - arm_lift_zero) * lift_k / lift_dir - arm_lift_now;
    float base_p    = gimbal_ang_pid.P;
    gimbal_ang_pid.P = base_p * ArmSegScale(fabsf(arm_yaw_error));
    if (arm_zeroed && yaw_ok) {
        if (!MechCal_DriveSpeed(3))
            MotorNode_Update_Angle(gimbal_motor.Out_Angle, &gimbal_motor);
    } else
        MotorNode_Update_Current(0, &gimbal_motor);
    gimbal_ang_pid.P = base_p;
}

uint8_t ArmMotor_Settled(void)
{
    return ArmMotor_Ready() && fabsf(gimbal_tar - arm_yaw_now) < 0.6f &&
           fabsf((ext_motor.Out_Angle - arm_ext_zero) * ext_k / ext_dir - arm_ext_now) < 1.5f &&
           fabsf((lift_motor.Out_Angle - arm_lift_zero) * lift_k / lift_dir - arm_lift_now) < 1.5f &&
           abs(MotorNode_Get_Speed(&gimbal_motor)) < 80 &&
           abs(MotorNode_Get_Speed(&ext_motor)) < 80 && abs(MotorNode_Get_Speed(&lift_motor)) < 80;
}
void ArmMotor_Hold(void)
{
    ext_motor.Out_Angle    = MotorNode_Get_Angle(&ext_motor);
    lift_motor.Out_Angle   = MotorNode_Get_Angle(&lift_motor);
    arm_yaw_now            = (MotorNode_Get_Angle(&gimbal_motor) - yaw_origin) / arm_yaw_ratio / arm_yaw_dir;
    gimbal_tar             = arm_yaw_now;
    gimbal_motor.Out_Angle = MotorNode_Get_Angle(&gimbal_motor);
}

void ArmMotor_SetZero(uint8_t axis)
{
    if (axis == 1) {
        arm_ext_zero        = MotorNode_Get_Angle(&ext_motor);
        ext_motor.Out_Angle = arm_ext_zero;
        arm_ext_now         = 0;
        arm_ext_zeroed      = 1;
    }
    if (axis == 2) {
        arm_lift_zero        = MotorNode_Get_Angle(&lift_motor);
        lift_motor.Out_Angle = arm_lift_zero;
        arm_lift_now         = 0;
        arm_lift_zeroed      = 1;
    }
    if (axis == 3) {
        yaw_origin  = MotorNode_Get_Angle(&gimbal_motor);
        gimbal_tar  = 0;
        arm_yaw_now = 0;
        arm_zeroed  = 1;
    }
}
