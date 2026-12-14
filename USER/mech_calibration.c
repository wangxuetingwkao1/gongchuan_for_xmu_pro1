#include "mech_calibration.h"
#include "agv_actions.h"
#include "agv_mission.h"
#include "arm_motor.h"
#include "coord_tf.h"
#include "eye_station.h"
#include "rcs.h"
#include "route_exec.h"

volatile float mech_body_width = MECH_BODY_WIDTH_MM, mech_body_length = MECH_BODY_LENGTH_MM;
volatile uint8_t mech_cal_enabled, mech_cal_stream, mech_cal_axis = 1, mech_cal_state,
                                                    mech_cal_result;
volatile uint32_t mech_cal_trial, mech_cal_settle_ms;
volatile float mech_cal_target;
volatile float mech_cal_dead_mm       = 1.0f; /* 伸缩/升降到位窗口 mm */
volatile float mech_cal_dead_deg      = 0.5f; /* 云台输出轴到位窗口 deg */
volatile float mech_cal_dead_rpm      = 40;   /* 到位允许的转子转速 rpm */
volatile float mech_cal_timeout_s     = 15;
volatile float mech_cal_wheel_rpm_max = 500; /* 底盘单轮测试转子rpm上限 */
extern Motor_Ctrl_Node base_move_node[4];
/* 独立速度环：转子rpm，单次20~2000ms；测试结束恢复位置保持。 */
volatile uint8_t mech_cal_mode;
volatile float mech_cal_speed_rpm;
volatile uint32_t mech_cal_speed_ms = 500;
static uint32_t began, last_rx, stable_since;
static uint8_t samples;
static uint32_t last_sample;

static Motor_Ctrl_Node *Node(uint8_t a)
{
    if (a >= 6 && a <= 9) return &base_move_node[a - 6];
    return a == 1 ? &ext_motor : a == 2 ? &lift_motor
                                        : &gimbal_motor;
}
static uint8_t Id(uint8_t a)
{
    return a >= 6 ? Node(a)->CAN_ID : a == 1 ? 6
                        : a == 2   ? 5
                                   : ARM_GIMBAL_CAN_ID;
}
static float Position(uint8_t a)
{
    if (a >= 6 && a <= 9) return MotorNode_Get_Angle(Node(a));
    return a == 1 ? arm_ext_now : a == 2 ? arm_lift_now
                                         : arm_yaw_now;
}
static uint8_t Fresh(uint8_t a)
{
    uint8_t id = Id(a);
    return motor_rx_count[id] >= 3 && (uint32_t)(RTOS_Get_RealTime_Us() - motor_rx_us[id]) <= 100000U;
}
/* 独占底盘测试出口：只更新一次速度环，再发送ID1~4一组。 */
static uint8_t mech_cal_wheel_mask;
static void WheelsDrive(float rpm)
{
    for (uint8_t i = 0; i < 4; i++) {
        if (Fresh(i + 6))
            MotorNode_Update_Spd((mech_cal_wheel_mask & (1U << i)) ? (int16_t)rpm : 0, &base_move_node[i]);
        else {
            base_move_node[i].Out_Spd = 0;
            MotorNode_Update_Current(0, &base_move_node[i]);
        }
    }
    MotorList_Excute_RM_Group(MOTOR_BUS_GROUP, 1U);
}
uint8_t MechCal_Owns(void)
{
    /* 只有真正 CE1 进入采集才独占；平时不压制 Mech_Dbg 的 J/A 点动。
     * 上电保持不在这里，Mech_Update 每周期按反馈保持 ext/lift/gimbal。 */
    return mech_cal_enabled;
}
void MechCal_Keepalive(void)
{
    last_rx = RTOS_Get_RealTime_Us();
}
uint8_t MechCal_Enable(uint8_t enable)
{
    if (!enable) {
        MechCal_Stop();
        mech_cal_enabled = 0;
        return 0;
    }
    if (eye_test_active || eye_test_cmd || route_busy || eye_active || act_kind || base_rel_active)
        return mech_cal_result = 2;
    mech_cal_enabled = mech_cal_stream = 1;
    mech_cal_state                     = 0;
    mech_cal_mode                      = 0;
    mech_cal_result                    = 0;
    route_cmd = eye_cmd = 0;
    route_owner = route_owner_request = 2;
    route_estop = mis_stop = 0;
    ArmMotor_Hold();
    WheelsDrive(0);
    MechCal_Keepalive();
    return 0;
}
void MechCal_Stop(void)
{
    if (mech_cal_enabled) {
        ArmMotor_Hold();
        if (mech_cal_mode == 1 && mech_cal_axis <= 3) {
            PID_Struct *pid = Node(mech_cal_axis)->Motor_Angle_PID;
            if (pid) {
                pid->Integral     = 0;
                pid->Last_Error   = 0;
                pid->Last_Diff    = 0;
                pid->Last_Current = MotorNode_Get_Angle(Node(mech_cal_axis));
            }
        }
        tray_tar       = tray_servo.Servo_angle;
        claw_tar       = claw_servo.Servo_angle;
        mech_cal_state = 4;
    }
    mech_cal_wheel_mask = 0U;
    WheelsDrive(0);
}
uint8_t MechCal_Request(uint8_t axis, uint8_t relative, float value)
{
    if (!mech_cal_enabled || mis_stop || route_estop)
        return mech_cal_result = 1;
    if (axis < 1 || axis > 5 || relative > 1 || !isfinite(value))
        return mech_cal_result = 3;
    if (mech_cal_state >= 4)
        return mech_cal_result = 1;
    if (mech_cal_state == 1)
        return mech_cal_result = 2;
    if (axis <= 3 && !Fresh(axis))
        return mech_cal_result = 4;
    float current = axis <= 3   ? Position(axis)
                    : axis == 4 ? tray_servo.Servo_angle
                                : claw_servo.Servo_angle;
    float target  = relative ? current + value : value;
    float low = axis <= 2 ? ArmMotor_LimitMm(axis, -1e9f) : 0;
    float high = axis <= 2 ? ArmMotor_LimitMm(axis, 1e9f)
                          : axis == 3 ? arm_yaw_max
                          : axis == 4 ? 270
                                      : 180;
    if (axis == 3)
        low = arm_yaw_min;
    if (target < low || target > high)
        return mech_cal_result = 5;
    if (axis == 1)
        ext_motor.Out_Angle = arm_ext_zero + target / ext_k * ext_dir;
    if (axis == 2)
        lift_motor.Out_Angle = arm_lift_zero + target / lift_k * lift_dir;
    if (axis == 3)
        Gimbal_Move_Abs(target);
    if (axis == 4)
        Tray_Move_Abs(target);
    if (axis == 5)
        Claw_Move_Abs(target);
    mech_cal_mode   = 0;
    mech_cal_axis   = axis;
    mech_cal_target = target;
    mech_cal_trial++;
    mech_cal_settle_ms = 0;
    samples            = 0;
    last_sample = stable_since = 0;
    began                      = RTOS_Get_RealTime_Us();
    mech_cal_state             = 1;
    mech_cal_result            = 0;
    MechCal_Keepalive();
    return 0;
}
/* 独立速度环直接使用转子rpm；正负方向与CAN角度反馈一致。 */
uint8_t MechCal_RequestSpeed(uint8_t axis, float rotor_rpm, uint32_t duration_ms)
{
    if (!mech_cal_enabled || mis_stop || route_estop || mech_cal_state >= 4)
        return mech_cal_result = 1;
    if (mech_cal_state == 1)
        return mech_cal_result = 2;
    if (axis < 1 || axis > 9 || axis == 4 || axis == 5 || !isfinite(rotor_rpm) || rotor_rpm == 0 || duration_ms < 20 || duration_ms > 2000)
        return mech_cal_result = 3;
    if (!Fresh(axis))
        return mech_cal_result = 4;
    PID_Struct *pid = Node(axis)->Motor_Angle_PID;
    float cap       = axis >= 6 ? mech_cal_wheel_rpm_max : pid ? fminf(10000, pid->Limit_Output)
                                                               : 0;
    if (fabsf(rotor_rpm) > cap || fabsf(rotor_rpm) > 10000)
        return mech_cal_result = 5;
    if (rotor_rpm != (int16_t)rotor_rpm) return mech_cal_result = 3;
    float scale = axis == 1 ? ext_k / ext_dir : axis == 2 ? lift_k / lift_dir
                                                          : 1 / arm_yaw_ratio / arm_yaw_dir;
    float low   = axis <= 2 ? ArmMotor_LimitMm(axis, -1e9f) : arm_yaw_min;
    float high  = axis <= 2 ? ArmMotor_LimitMm(axis, 1e9f) : arm_yaw_max;
    float end   = Position(axis) + rotor_rpm * 6 * scale * duration_ms * 0.001f;
    if (axis <= 3 && (!isfinite(scale) || Position(axis) < low || Position(axis) > high || end < low || end > high))
        return mech_cal_result = 5;
    ArmMotor_Hold();
    mech_cal_wheel_mask = axis >= 6 ? (uint8_t)(1U << (axis - 6)) : 0U;
    mech_cal_mode      = 1;
    mech_cal_axis      = axis;
    mech_cal_target    = Position(axis);
    mech_cal_speed_rpm = rotor_rpm;
    mech_cal_speed_ms  = duration_ms;
    mech_cal_trial++;
    mech_cal_settle_ms = 0;
    mech_cal_result    = 0;
    began              = RTOS_Get_RealTime_Us();
    mech_cal_state     = 1;
    MechCal_Keepalive();
    return 0;
}
/* 在机构PID出口调用。限时/停止检查先于本周期速度输出。 */
uint8_t MechCal_DriveSpeed(uint8_t axis)
{
    if (axis < 1 || axis > 3) return 0;
    if (!mech_cal_enabled || mech_cal_mode != 1 || mech_cal_state != 1 || mech_cal_axis != axis)
        return 0;
    uint32_t now   = RTOS_Get_RealTime_Us();
    uint8_t finish = 0;
    if (mis_stop || route_estop)
        finish = 4;
    else if ((uint32_t)(now - last_rx) > 1000000U)
        finish = 5;
    else if (!Fresh(axis))
        finish = 6;
    else if ((uint32_t)(now - began) >= mech_cal_speed_ms * 1000U)
        finish = 2;
    else if ((uint32_t)(now - began) > mech_cal_timeout_s * 1e6f)
        finish = 7;
    float scale = axis == 1 ? ext_k / ext_dir : axis == 2 ? lift_k / lift_dir
                                                          : 1 / arm_yaw_ratio / arm_yaw_dir;
    float low   = axis <= 2 ? ArmMotor_LimitMm(axis, -1e9f) : arm_yaw_min;
    float high  = axis <= 2 ? ArmMotor_LimitMm(axis, 1e9f) : arm_yaw_max;
    if (!finish && ((Position(axis) <= low && mech_cal_speed_rpm * scale < 0) ||
                    (Position(axis) >= high && mech_cal_speed_rpm * scale > 0))) {
        finish          = 4;
        mech_cal_result = 5;
    }
    if (finish) {
        MechCal_Stop();
        mech_cal_state = finish;
        if (finish == 6)
            MotorNode_Update_Current(0, Node(axis));
        else
            MotorNode_Update_Angle(Node(axis)->Out_Angle, Node(axis));
    } else {
        MotorNode_Update_Spd((int16_t)mech_cal_speed_rpm, Node(axis));
    }
    return 1;
}
/* 轴6~9依次为左前/右前/右后/左后，实际所选总线ID3/4/1/2。只允许所选轮转动，其余轮目标为0。 */
static void WheelsUpdate(uint32_t now)
{
    uint8_t finish = 0;
    if (mis_stop || route_estop)
        finish = 4;
    else if ((uint32_t)(now - last_rx) > 1000000U)
        finish = 5;
    else {
        for (uint8_t i = 0; i < 4; i++)
            if ((mech_cal_wheel_mask & (1U << i)) && !Fresh(i + 6)) { finish = 6; break; }
    }
    if (!finish && (uint32_t)(now - began) >= mech_cal_speed_ms * 1000U)
        finish = 2;
    else if (!finish && (uint32_t)(now - began) > mech_cal_timeout_s * 1e6f)
        finish = 7;
    if (finish) {
        MechCal_Stop();
        mech_cal_state = finish;
        return;
    }
    WheelsDrive(mech_cal_speed_rpm);
}
uint8_t MechCal_RequestSpeedMask(uint8_t mask, float rotor_rpm, uint32_t duration_ms)
{
    if (!mech_cal_enabled || mis_stop || route_estop || mech_cal_state >= 4)
        return mech_cal_result = 1;
    if (mech_cal_state == 1)
        return mech_cal_result = 2;
    if (!mask || mask > 0x0FU || !isfinite(rotor_rpm) || rotor_rpm == 0 ||
        duration_ms < 20 || duration_ms > 2000)
        return mech_cal_result = 3;
    if (fabsf(rotor_rpm) > mech_cal_wheel_rpm_max || fabsf(rotor_rpm) > 10000)
        return mech_cal_result = 5;
    if (rotor_rpm != (int16_t)rotor_rpm)
        return mech_cal_result = 3;
    for (uint8_t i = 0; i < 4; i++)
        if ((mask & (1U << i)) && !Fresh(i + 6))
            return mech_cal_result = 4;
    ArmMotor_Hold();
    mech_cal_wheel_mask = mask;
    mech_cal_mode       = 1;
    mech_cal_axis       = 6U;
    mech_cal_target     = 0;
    mech_cal_speed_rpm  = rotor_rpm;
    mech_cal_speed_ms   = duration_ms;
    mech_cal_trial++;
    mech_cal_settle_ms  = 0;
    mech_cal_result     = 0;
    began               = RTOS_Get_RealTime_Us();
    mech_cal_state      = 1;
    MechCal_Keepalive();
    return 0;
}
uint8_t MechCal_Zero(uint8_t axis)
{
    if (!mech_cal_enabled || mech_cal_state == 1 || axis < 1 || axis > 3)
        return mech_cal_result = 2;
    if (!Fresh(axis))
        return mech_cal_result = 4;
    ArmMotor_SetZero(axis);
    mech_cal_axis          = axis;
    mech_cal_target        = 0;
    mech_cal_state         = 0;
    return mech_cal_result = 0;
}
uint8_t MechCal_RecordWork(void)
{
    if (!mech_cal_enabled || mech_cal_state == 1 || !Fresh(3))
        return 4;
    arm_work_yaw = arm_yaw_now;
    return 0;
}
/* 只有新反馈同时满足位置、低转速和稳定时间，才确认本次到位。 */
void MechCal_Update(void)
{
    route_cmd = eye_cmd = 0;
    if (mech_cal_enabled && mech_cal_mode == 1 && mech_cal_state == 1 && mech_cal_axis >= 6) {
        WheelsUpdate(RTOS_Get_RealTime_Us());
        return;
    }
    WheelsDrive(0);
    if (!mech_cal_enabled)
        return;
    uint32_t now = RTOS_Get_RealTime_Us();
    if (mech_cal_state < 4 && (uint32_t)(now - last_rx) > 1000000U) {
        MechCal_Stop();
        mech_cal_state = 5;
        return;
    }
    if (mech_cal_state != 1)
        return;
    if (mech_cal_axis <= 3 && !Fresh(mech_cal_axis)) {
        MechCal_Stop();
        mech_cal_state = 6;
        return;
    }
    if ((uint32_t)(now - began) > mech_cal_timeout_s * 1e6f) {
        MechCal_Stop();
        mech_cal_state = 7;
        return;
    }
    if (mech_cal_mode == 1)
        return;
    uint8_t axis = mech_cal_axis;
    float pos    = axis <= 3   ? Position(axis)
                   : axis == 4 ? tray_servo.Servo_angle
                               : claw_servo.Servo_angle;
    float dead   = axis <= 2 ? mech_cal_dead_mm : mech_cal_dead_deg;
    uint8_t in   = fabsf(pos - mech_cal_target) <= dead;
    if (axis <= 3)
        in = in && abs(MotorNode_Get_Speed(Node(axis))) <= mech_cal_dead_rpm;
    if (!in) {
        samples      = 0;
        stable_since = 0;
        return;
    }
    uint32_t stamp = axis <= 3 ? motor_rx_us[Id(axis)] : now;
    if (stamp == last_sample)
        return;
    last_sample = stamp;
    if (!samples)
        stable_since = now;
    if (samples < 255)
        samples++;
    if (samples >= 3 && (uint32_t)(now - stable_since) >= 50000U) {
        mech_cal_state     = 2;
        mech_cal_settle_ms = (uint32_t)(now - began) / 1000U;
    }
}
/* 指令电流和CAN返回电流分开；C610没有温度字段，PWM没有角度反馈。 */
void MechCal_Snapshot(float out[MECH_CAL_FIELDS])
{
    uint8_t a    = mech_cal_axis;
    uint32_t now = RTOS_Get_RealTime_Us();
    for (uint8_t i = 0; i < MECH_CAL_FIELDS; i++)
        out[i] = 0;
    out[0]  = 1;
    out[1]  = now;
    out[2]  = mech_cal_trial;
    out[3]  = a;
    out[4]  = mech_cal_state;
    out[5]  = mech_cal_target;
    out[15] = mech_cal_settle_ms;
    out[16] = mech_cal_result;
    if (a <= 3 || a >= 6) {
        Motor_Ctrl_Node *n = Node(a);
        uint8_t id         = Id(a);
        out[5]             = a >= 6 ? Position(a) : a == 1 ? (n->Out_Angle - arm_ext_zero) * ext_k / ext_dir
                                                : a == 2   ? (n->Out_Angle - arm_lift_zero) * lift_k / lift_dir
                                                           : gimbal_tar;
        out[6]             = Position(a);
        out[7]             = a >= 6 ? NAN : n->Out_Angle;
        out[8]             = MotorNode_Get_Angle(n);
        out[9]             = n->Out_Spd;
        out[10]            = MotorNode_Get_Speed(n);
        out[11]            = n->Out_Current;
        out[12]            = motor_feedback_current[id];
        out[13]            = NAN; /* C610字节6/7保留，不能伪报温度。 */
        out[14]            = motor_rx_count[id] ? (uint32_t)(now - motor_rx_us[id]) / 1000.0f : -1;
        out[17]            = Fresh(a);
    } else {
        out[5] = a == 4 ? tray_tar : claw_tar;
        out[6] = a == 4 ? tray_servo.Servo_angle : claw_servo.Servo_angle;
        out[7] = out[8] = out[9] = out[10] = out[11] = out[12] = out[13] = NAN;
        out[14]                                                          = -1;
        out[17]                                                          = 0; /* PWM仅软件角，不作为真实反馈。 */
    }
}
