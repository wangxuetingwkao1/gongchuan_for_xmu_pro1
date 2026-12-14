#include "arm_preset.h"
#include "agv_actions.h"
#include "arm_motor.h"
#include "coord_tf.h"
#include "rcs.h"
volatile uint8_t arm_preset_busy, arm_holding, arm_release_started;
static ArmPose goal;
static uint8_t close_claw, step, wait_tray;
static float safe_height;
static uint32_t began;
static uint8_t pickup_slot, pickup_moved;
static float pickup_angle;

/* 料盘提前转，不再计软延时；这里只检查软件角到目标。 */
static uint8_t PickupTrayReady(void)
{
    if (!pickup_moved)
    {
        Tray_Move_Abs(pickup_angle);
        pickup_moved = 1;
    }
    return fabsf(tray_servo.Servo_angle - pickup_angle) <= 1;
}

void ArmPose_Move(ArmPose p)
{
    Gimbal_Move_Abs(p.yaw);
    ext_motor.Out_Angle = arm_ext_zero+p.ext / ext_k * ext_dir;
    lift_motor.Out_Angle = arm_lift_zero+p.lift / lift_k * lift_dir;
}
uint8_t ArmPose_At(ArmPose p)
{
    return ArmMotor_Ready() && fabsf(p.yaw - arm_yaw_now) < 0.6f &&
           fabsf(p.ext - arm_ext_now) < 1.5f && fabsf(p.lift - arm_lift_now) < 1.5f &&
           abs(MotorNode_Get_Speed(&gimbal_motor)) < 80 &&
           abs(MotorNode_Get_Speed(&ext_motor)) < 80 && abs(MotorNode_Get_Speed(&lift_motor)) < 80;
}
static uint8_t PresetAt(ArmPose p)
{
    /* 码垛机构只判位置，不把三轴速度作为卡死条件。 */
    if (eye_station == 5)
        return ArmMotor_Ready() &&
               fabsf(p.yaw - arm_yaw_now) < 0.6f &&
               fabsf(p.ext - arm_ext_now) < 1.5f &&
               fabsf(p.lift - arm_lift_now) < 1.5f;
    return ArmPose_At(p);
}
void ArmPreset_Start(ArmPose p, uint8_t close, float safe, uint8_t tray)
{
    arm_release_started = 0;
    goal = p;
    close_claw = close;
    safe_height = safe;
    wait_tray = tray;
    /* 只修正从车盘闭爪取料；抓取/抓回的回盘张爪放料不修正。 */
    pickup_slot = close && tray ? eye_slot : 0;
    pickup_angle = pickup_slot == 1 ? eye_tray_pick1_deg : eye_tray_pick2_deg;
    pickup_moved = 0;
    if (pickup_slot)
        Claw_Move_Abs(eye_tray_pick_open_deg); /* 放置/码垛空爪回盘取料：边转云台边张开到165，不额外计时。 */
    if (pickup_slot == 2)
    {
        Tray_Move_Abs(pickup_angle); /* 2槽提前转117，利用机构回盘行程完成转盘。 */
        pickup_moved = 1;
    }
    step = 0;
    arm_preset_busy = 1;
    began = RTOS_Get_RealTime_Us();
}
void ArmPreset_Cancel(void)
{
    arm_preset_busy = 0;
    ArmMotor_Hold();
}
uint8_t ArmPreset_Update(void)
{
    if (!arm_preset_busy)
        return 1;
    if (!ArmMotor_Ready())
        return 0;
    ArmPose p = {arm_yaw_now, arm_ext_now, safe_height};
    switch (step)
    {
    case 0: /* 抬到最高位，再缩回伸缩原位。 */
        lift_motor.Out_Angle = arm_lift_zero+safe_height / lift_k * lift_dir;
        if (!PresetAt(p))
            break;
        p.ext = 0;
        ArmPose_Move(p);
        step = 1;
        break;
    case 1: /* 最高位缩回到原位。 */
        p.ext = 0;
        if (!PresetAt(p))
            break;
        p.yaw = goal.yaw;
        ArmPose_Move(p);
        step = 2;
        break;
    case 2: /* 必须在最高位转云台，不能边转边下降。 */
        p.ext = 0;
        p.yaw = goal.yaw;
        p.lift = safe_height;
        ArmPose_Move(p);
        if (!PresetAt(p))
            break;
        if (wait_tray && fabsf(tray_servo.Servo_angle - tray_tar) > 1)
            break;
        /* 取料和放料都一样：转到位后，升降和伸缩同时动。 */
        p.ext = goal.ext;
        p.lift = goal.lift;
        ArmPose_Move(p);
        step = 4;
        break;
    case 3: /* 云台到位后再下降，伸缩仍为0。 */
        p.ext = 0;
        p.yaw = goal.yaw;
        p.lift = goal.lift;
        ArmPose_Move(p);
        if (!PresetAt(p))
            break;
        if (pickup_slot == 2 && !PickupTrayReady())
            break;
        p.ext = goal.ext;
        ArmPose_Move(p);
        step = 4;
        break;
    case 4: /* 下降+伸出都到位后，立刻给夹爪目标角，再等软延时。 */
        p.ext = goal.ext;
        p.yaw = goal.yaw;
        p.lift = goal.lift;
        if (!PresetAt(goal))
            break;
        if (pickup_slot == 1 && !PickupTrayReady())
            break;
        Claw_Move_Abs(close_claw ? (wait_tray ? eye_tray_pick_close_deg : eye_close_deg)
                                 : (wait_tray ? eye_tray_open_deg : eye_release_deg));
        if (!close_claw)
            arm_release_started = 1;
        if (close_claw)
            arm_holding = 1;
        began = RTOS_Get_RealTime_Us();
        step = 5;
        break;
    case 5: /* 目标角已下发，等待软延时。 */
        if (!PresetAt(goal))
            break;
        if ((uint32_t)(RTOS_Get_RealTime_Us() - began) <
            (uint32_t)((close_claw ? eye_claw_close_ms : eye_claw_open_ms) * 1000))
            break;
        step = 6;
        break;
    case 6:
        if (!PresetAt(goal) || (eye_station != 5 && fabsf(claw_servo.Servo_angle - claw_tar) > 1))
            break;
        arm_holding = close_claw;
        arm_preset_busy = 0;
        return 1;
    }
    eye_substep = step;
    return 0;
}

static ArmPose transit_goal, transit_stage;
static uint8_t transit_step;
void ArmTransit_Start(ArmPose target, float safe)
{
    transit_goal = target;
    transit_step = 0;
    transit_stage = (ArmPose){arm_yaw_now, arm_ext_now, safe};
}
uint8_t ArmTransit_Update(void)
{
    ArmPose_Move(transit_stage);
    if (!PresetAt(transit_stage))
        return 0;
    if (transit_step >= 4)
        return 1;
    switch (transit_step++)
    {
    case 0:
        transit_stage.ext = 0;
        break;
    case 1:
        transit_stage.yaw = transit_goal.yaw;
        break;
    case 2:
        transit_stage.ext = transit_goal.ext;
        break;
    case 3:
        transit_stage = transit_goal;
        break;
    default:
        return 1;
    }
    return 0;
}
