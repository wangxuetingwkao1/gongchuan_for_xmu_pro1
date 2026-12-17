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
static uint8_t pickup_slot;
static float prepare_angle;
static uint8_t preset_station, preset_slot, last_grab_release;
static uint8_t preset_rear; /* 放置/暂存取车盘走后爪版姿态与舵机角。 */
static uint8_t pickup_before_down, pickup_ready;
static uint32_t pickup_ready_us;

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
/* 放置P3与单Case共用。先抬净车盘，转料盘并收至安全伸出，再转云台。 */
uint8_t ArmRear_View(volatile EyeSetting *p, uint8_t slot, volatile uint8_t *phase)
{
    if (!ArmMotor_Ready() || slot < 1 || slot > 3) return 0;
    if (*phase == 0)
    {
        lift_motor.Out_Angle = arm_lift_zero + p->safe_lift / lift_k * lift_dir;
        if (fabsf(arm_lift_now - p->safe_lift) >= 1.5f) return 0;
        Tray_Move_Abs(eye_tray_after_deg[slot - 1]);
        *phase = 1;
        return 0;
    }
    ArmPose view = {arm_work_yaw, p->observe_ext, p->observe_lift};
    if (*phase == 1)
    {
        ext_motor.Out_Angle = arm_ext_zero + eye_place_min_ext / ext_k * ext_dir;
        if (fabsf(arm_ext_now - eye_place_min_ext) >= 1.5f ||
            fabsf(tray_servo.Servo_angle - tray_tar) > 1) return 0;
        *phase = 2;
    }
    Gimbal_Move_Abs(view.yaw);
    if (fabsf(arm_yaw_now - view.yaw) >= .6f) return 0;
    ArmPose_Move(view);
    return ArmPose_At(view) && fabsf(arm_ext_now - view.ext) <= eye_place_pose_mm;
}
/* P4先在观察高度到固定伸出，实测到位后才能下降。 */
uint8_t ArmRear_Extended(ArmPose target, float observe_lift)
{
    target.lift = observe_lift;
    ArmPose_Move(target);
    return ArmMotor_Ready() && fabsf(arm_ext_now - target.ext) <= eye_place_pose_mm &&
           fabsf(arm_lift_now - target.lift) < 1.5f && fabsf(arm_yaw_now - target.yaw) < .6f;
}
void ArmPreset_Start(ArmPose p, uint8_t close, float safe, uint8_t tray)
{
    arm_release_started = 0;
    goal = p;
    close_claw = close;
    safe_height = safe;
    wait_tray = tray;
    /* 只修正从车盘闭爪取料；抓取/抓回的回盘张爪放料不修正。 */
    preset_station = eye_test_active ? eye_test_station : eye_station;
    preset_slot = eye_slot;
    last_grab_release = (preset_station == 1 || preset_station == 3) && !close && tray &&
                        (eye_test_active ? eye_test_slot == 3 : eye_item == 2);
    pickup_slot = close && tray ? eye_slot : 0;
    preset_rear = pickup_slot && (preset_station == 2 || preset_station == 4);
    /* 抓回提前转存料角；0/124/252避碰角留到放料抬高后再转。 */
    if (preset_station == 3 && !close && tray)
        Tray_Move_Abs(preset_slot == 1 ? tray_id1_deg : preset_slot == 2 ? tray_id2_deg : tray_id3_deg);
    /* 前两件取盘：回盘机构和准备角都到位后，再单独等100ms才下降。 */
    pickup_before_down = pickup_slot && (preset_station == 2 || preset_station == 4 || preset_station == 5) && eye_item < 2;
    pickup_ready = 0;
    if (pickup_slot)
    {
        /* 码垛取车盘料与放置用同一组准备角，旧独立0度参数仅兼容保留。 */
        prepare_angle = (preset_station == 2 || preset_station == 4 || preset_station == 5) ?
                        (eye_item == 0 ? eye_place_prepare_first : eye_place_prepare_next) :
                        eye_tray_pick_open_deg;
        if (preset_rear)
            prepare_angle = eye_place_pick_open_deg;
        Claw_Move_Abs(prepare_angle);
        Tray_Move_Abs(preset_rear ? eye_place_pick_tray_deg[pickup_slot - 1] : eye_pick_tray_deg[pickup_slot - 1]);
    }
    step = 0;
    if (preset_station == 3 && !close && tray)
    {
        /* 抓回B5抬高后留出转向净空，转到车盘上方再收至放料伸出。 */
        ArmBackTransit_Start((ArmPose){p.yaw, p.ext, safe}, safe, 0);
        step = 3;
    }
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
        p.ext = preset_rear ? eye_place_retract_ext : 0;
        ArmPose_Move(p);
        step = 1;
        break;
    case 1: /* 最高位缩回到原位；后爪放置用标定的绝对收回伸出。 */
        p.ext = preset_rear ? eye_place_retract_ext : 0;
        if (!PresetAt(p))
            break;
        p.yaw = goal.yaw;
        ArmPose_Move(p);
        step = 2;
        break;
    case 2: /* 必须在最高位转云台，不能边转边下降。 */
        p.ext = preset_rear ? eye_place_retract_ext : 0;
        p.yaw = goal.yaw;
        p.lift = safe_height;
        ArmPose_Move(p);
        if (!PresetAt(p) ||
            (wait_tray && fabsf(tray_servo.Servo_angle - tray_tar) > 1) ||
            (pickup_slot && fabsf(claw_servo.Servo_angle - prepare_angle) > 1))
        {
            pickup_ready = 0;
            break;
        }
        if (pickup_before_down)
        {
            if (!pickup_ready)
            {
                pickup_ready_us = RTOS_Get_RealTime_Us();
                pickup_ready = 1;
            }
            if ((uint32_t)(RTOS_Get_RealTime_Us() - pickup_ready_us) < eye_pick_prepare_ms * 1000)
                break;
        }
        else if (pickup_slot && (uint32_t)(RTOS_Get_RealTime_Us() - began) < eye_pick_prepare_ms * 1000)
            break;
        /* 取料和放料都一样：转到位后，升降和伸缩同时动。 */
        p.ext = goal.ext;
        p.lift = goal.lift;
        ArmPose_Move(p);
        step = 4;
        break;
    case 3: /* 仅抓回。高位转完、收至盘位并等料盘到位后，才允许下降。 */
        if (!ArmTransit_Update() || fabsf(tray_servo.Servo_angle - tray_tar) > 1)
            break;
        ArmPose_Move(goal);
        step = 4;
        break;
    case 4: /* 下降+伸出都到位后，立刻给夹爪目标角，再等软延时。 */
        p.ext = goal.ext;
        p.yaw = goal.yaw;
        p.lift = goal.lift;
        if (!PresetAt(goal))
            break;

        Claw_Move_Abs(close_claw ? (wait_tray ? (preset_rear ? eye_place_pick_close_deg : eye_tray_pick_close_deg) : eye_close_deg)
                                 : (wait_tray ? (last_grab_release ? eye_grab_last_clear_deg : eye_tray_open_deg) : eye_release_deg));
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
            (uint32_t)((close_claw ? (preset_rear ? eye_place_pick_hold_ms :
                                      (pickup_slot ? eye_pick_prepare_ms : eye_claw_close_ms)) :
                        (last_grab_release ? eye_grab_last_clear_ms : eye_claw_open_ms)) * 1000))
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
static uint8_t transit_step, transit_ring, transit_wide;
static float transit_turn_ext;
void ArmTransit_Start(ArmPose target, float safe)
{
    transit_goal = target;
    transit_step = transit_ring = transit_wide = 0;
    transit_turn_ext = 0;
    transit_stage = (ArmPose){arm_yaw_now, arm_ext_now, safe};
}
/* 仅抓回。ring=0 为高位转运，1~3 为即将下降到观察高度的地面环。
 * 旋转时留2mm行程，避免1.5mm到位容差使实测值停在20mm以下。 */
void ArmBackTransit_Start(ArmPose target, float safe, uint8_t ring)
{
    ArmTransit_Start(target, safe);
    transit_ring = ring;
    transit_wide = EyeBack_WideTurn(target.yaw) || EyeBack_WideTurn(arm_yaw_now);
    if (transit_wide)
        transit_turn_ext = fminf(eye_ext_max, eye_back_turn_min_ext_mm + 2.0f);
    if (ring)
    {
        /* B7转B0已有伸出时不用再收到底。 */
        transit_turn_ext = fmaxf(transit_turn_ext, fminf(arm_ext_now, target.ext));
    }
}
uint8_t ArmTransit_Update(void)
{
    if (transit_wide && (transit_step == 1 || transit_step == 2) && !EyeBack_TurnReady())
    {
        /* 到位容差不能替代转向门槛。转动中掉到门槛以下也立即停转。 */
        transit_stage.ext = fminf(eye_ext_max, eye_back_turn_min_ext_mm + 2.0f);
        transit_stage.yaw = arm_yaw_now;
        transit_step = 1;
        ArmPose_Move(transit_stage);
        return 0;
    }
    if (transit_ring && transit_step >= 3 && !EyeBack_LowerReady(transit_ring, transit_goal))
    {
        /* B0/B7预伸未够，继续伸出，保持最高位。 */
        transit_stage.lift = eye_back.safe_lift;
        transit_step = 3;
        ArmPose_Move(transit_stage);
        return 0;
    }
    ArmPose_Move(transit_stage);
    if (!PresetAt(transit_stage))
        return 0;
    if (transit_step >= 4)
        return 1;
    switch (transit_step++)
    {
    case 0:
        transit_stage.ext = transit_turn_ext;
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

/* 抓回放料收尾：先抬净空，再转料盘避碰角，最后回工作角和伸缩0。 */
static float back_tail_safe;
static uint8_t back_tail_slot, back_tail_last, back_tail_step;
void ArmBackTail_Start(float safe, uint8_t slot, uint8_t last)
{
    back_tail_safe = safe;
    back_tail_slot = slot;
    back_tail_last = last;
    back_tail_step = 0;
    arm_preset_busy = 1;
}
uint8_t ArmBackTail_Update(void)
{
    if (!arm_preset_busy)
        return 1;
    if (!ArmMotor_Ready())
        return 0;
    eye_substep = back_tail_step;
    if (back_tail_step == 0)
    {
        lift_motor.Out_Angle = arm_lift_zero + back_tail_safe / lift_k * lift_dir;
        if (fabsf(arm_lift_now - back_tail_safe) >= 1.5f)
            return 0;
        if (back_tail_last)
            Claw_Move_Abs(eye_release_deg); /* 第三件保持20度抬高后，才开140度。 */
        Tray_Move_Abs(eye_tray_after_deg[back_tail_slot - 1]);
        back_tail_step = 1;
    }
    if (back_tail_step == 1)
    {
        eye_substep = 1;
        if (fabsf(tray_servo.Servo_angle - tray_tar) > 1)
            return 0;
        ArmBackTransit_Start((ArmPose){arm_work_yaw, 0, back_tail_safe}, back_tail_safe, 0);
        back_tail_step = 2;
    }
    eye_substep = back_tail_step;
    if (!ArmTransit_Update())
        return 0;
    arm_preset_busy = 0;
    return 1;
}

/* 固定放料：最高位收回并转到固定工作角，然后伸缩和升降同时到目标。 */
static ArmPose fixed_place_target;
static uint8_t fixed_place_step;
void ArmFixedPlace_Start(ArmPose target, float safe)
{
    fixed_place_target = target;
    fixed_place_step = 0;
    ArmTransit_Start((ArmPose){target.yaw, 0, safe}, safe);
}
uint8_t ArmFixedPlace_Update(void)
{
    if (fixed_place_step == 0)
    {
        if (!ArmTransit_Update())
            return 0;
        fixed_place_step = 1;
    }
    ArmPose_Move(fixed_place_target);
    return ArmPose_At(fixed_place_target);
}
