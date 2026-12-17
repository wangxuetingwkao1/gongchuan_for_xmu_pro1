#include "eye_case_test.h"
#include "arm_motor.h"
#include "arm_preset.h"
#include "agv_actions.h"
#include "agv_mission.h"
#include "route_exec.h"
#include "mech_calibration.h"
#include "rcs.h"

/* 只调用正式流程共用的机械动作，不模拟视觉、不推进任务。
 * 模式：1到姿态，2到姿态再闭爪，3闭爪等待(可再抬高)，5共用取放。 */
static uint8_t mode, open_ready, lift_after;
static uint32_t started, claw_started;
static ArmPose goal;
static volatile EyeSetting *setting;

static ArmPose Current(void)
{
    return (ArmPose){arm_yaw_now, arm_ext_now, arm_lift_now};
}
static ArmPose Targets(void)
{
    return (ArmPose){gimbal_tar, (ext_motor.Out_Angle - arm_ext_zero) * ext_k / ext_dir,
                    (lift_motor.Out_Angle - arm_lift_zero) * lift_k / lift_dir};
}
/* 放置P3/P4单Case与正式放料采用同一组实际机构容差。 */
static uint8_t CasePoseAt(ArmPose p)
{
    if ((eye_test_station == 2 || eye_test_station == 4) && (eye_test_case == 3 || eye_test_case == 4))
        return ArmMotor_Ready() && fabsf(p.yaw - arm_yaw_now) <= eye_place_pose_deg &&
               fabsf(p.ext - arm_ext_now) <= eye_place_pose_mm &&
               fabsf(p.lift - arm_lift_now) <= eye_place_pose_mm;
    return ArmPose_At(p);
}
static uint8_t Range(ArmPose p)
{
    return isfinite(p.yaw) && isfinite(p.ext) && isfinite(p.lift) &&
           p.ext >= eye_ext_min && p.ext <= eye_ext_max &&
           p.lift >= eye_lift_min && p.lift <= eye_lift_max;
}
static void Finish(uint8_t state, uint8_t error)
{
    if (eye_test_active)
        ArmPreset_Cancel(); /* 保持三轴实际位置，不强制开爪、不把保持电流清零。 */
    eye_test_active = 0;
    eye_test_state = state;
    eye_test_error = error;
}
static void Move(ArmPose p, uint8_t transit, uint8_t open)
{
    goal = p;
    open_ready = open;
    mode = 1;
    if (transit)
    {
        if (setting == &eye_back)
        {
            uint8_t ring = eye_test_case == 7 ? 2 : eye_test_ring;
            if (EyeBack_DescentCheck(ring, goal.yaw, goal.ext))
            {
                Finish(5, 10);
                return;
            }
            ArmBackTransit_Start(goal, setting->safe_lift, ring);
            Claw_Move_Abs(eye_back_open_deg);
            claw_started = RTOS_Get_RealTime_Us();
        }
        else
            ArmTransit_Start(goal, setting->safe_lift);
        eye_test_phase = 1;
    }
    else
        eye_test_phase = 2;
}
static void Preset(ArmPose p, uint8_t close, uint8_t tray)
{
    goal = p;
    if (!Range(goal) || !Range((ArmPose){0, 0, setting->safe_lift}))
    {
        Finish(5, 4);
        return;
    }
    if (tray)
        Tray_Move_Abs(eye_test_slot == 1 ? tray_id1_deg : eye_test_slot == 2 ? tray_id2_deg : tray_id3_deg);
    uint8_t saved = eye_slot;
    eye_slot = eye_test_slot; /* 共用取盘流程在Start内锁定槽号，随后恢复正式入口。 */
    ArmPreset_Start(goal, close, setting->safe_lift, tray);
    eye_slot = saved;
    mode = 5;
}
static void Start(void)
{
    if (eye_active || eye_cmd || act_kind || route_busy || mis_nav_running || base_rel_active ||
        ring_shift_state == 1 || ring_shift_state == 2 || (mech_cal_enabled && mech_cal_state == 1))
    {
        eye_test_error = 1;
        eye_test_state = 5;
        return;
    }
    if (mis_stop || route_estop)
    {
        eye_test_error = 3;
        eye_test_state = 5;
        return;
    }
    if (eye_test_station < 1 || eye_test_station > 5 || eye_test_slot < 1 || eye_test_slot > 3 ||
        eye_test_ring < 1 || eye_test_ring > 3)
    {
        eye_test_error = 6;
        eye_test_state = 5;
        return;
    }
    if (!ArmMotor_Ready())
    {
        eye_test_error = 2;
        eye_test_state = 5;
        return;
    }
    if (mech_cal_enabled)
        (void)MechCal_Enable(0); /* 仅退出空闲采集；正在运动的采集在上面拒绝。 */
    setting = eye_test_station == 1 ? &eye_grab : eye_test_station == 2 ? &eye_place :
              eye_test_station == 3 ? &eye_back : eye_test_station == 4 ? &eye_temp : &eye_stack;
    started = RTOS_Get_RealTime_Us();
    eye_test_ms = eye_test_error = eye_test_phase = 0;
    eye_test_active = eye_test_state = 1;
    mode = open_ready = lift_after = 0;
    goal = Current();
    uint8_t st = eye_test_station, step = eye_test_case;
    if (st == 1)
    {
        switch (step)
        {
        case 0:
            Move((ArmPose){arm_work_yaw, setting->observe_ext, setting->observe_lift}, 1, 1);
            break;
        case 3:
            goal.lift = setting->contact_lift;
            mode = 2; eye_test_phase = 2;
            break;
        case 5: goal = Targets(); mode = 3; break;
        case 6: goal.lift = setting->safe_lift; Move(goal, 0, 0); break;
        case 7: Preset(eye_tray_pose, 0, 1); break;
        case 1: case 2: case 4: case 8: case 9: Finish(4, 0); return;
        default: Finish(5, 6); return;
        }
    }
    else if (st == 2 || st == 4)
    {
        switch (step)
        {
        case 0:
            Move((ArmPose){arm_work_yaw, setting->observe_ext, setting->observe_lift}, 1, 1);
            break;
        case 2: Preset(eye_place_pick_pose, 1, 1); break;
        case 3: /* 复用正式观察动作，单步不驱动底盘。 */
            goal = (ArmPose){arm_work_yaw, setting->observe_ext, setting->observe_lift};
            mode = 8;
            break;
        case 4: /* 先在观察高度伸到放料伸出，再下降，不松爪。 */
            goal = (ArmPose){arm_work_yaw, eye_place_fixed_ext, setting->contact_lift};
            mode = 9;
            break;
        case 1: Finish(4, 0); return;
        default: Finish(5, 6); return;
        }
    }
    else if (st == 3)
    {
        switch (step)
        {
        case 7: /* 只验证对中观察姿态，不动底盘。 */
            Move((ArmPose){arm_work_yaw, setting->observe_ext, setting->approach_lift}, 1, 1);
            break;
        case 0:
            Move((ArmPose){arm_work_yaw + setting->ring_yaw[eye_test_ring - 1],
                           setting->ring_ext[eye_test_ring - 1], setting->approach_lift}, 1, 1);
            break;
        case 2: goal.lift = setting->contact_lift; Move(goal, 0, 0); break;
        case 3: goal = Targets(); mode = 1; eye_test_phase = 2; break;
        case 4: goal = Targets(); mode = 3; lift_after = 1; break;
        case 5: Preset(eye_tray_pose, 0, 1); break;
        case 6:
            ArmBackTail_Start(setting->safe_lift, eye_test_slot, eye_test_slot == 3);
            mode = 6;
            break;
        case 1: Finish(4, 0); return;
        default: Finish(5, 6); return;
        }
    }
    else
    {
        switch (step)
        {
        case 0:
            Move((ArmPose){arm_work_yaw, setting->observe_ext, setting->observe_lift}, 1, 1);
            break;
        case 1: Preset(eye_tray_pick_pose, 1, 1); break;
        case 2:
            goal = (ArmPose){arm_work_yaw, eye_stack_view_ext, setting->contact_lift};
            ArmFixedPlace_Start(goal, setting->safe_lift);
            mode = 7;
            break;
        case 3:
            goal = (ArmPose){arm_work_yaw, eye_stack_view_ext, setting->contact_lift};
            Move(goal, 0, 0);
            break;
        case 4: case 5: Finish(4, 0); return;
        default: Finish(5, 6); return;
        }
    }
    if (!Range(goal) || !Range((ArmPose){0, 0, setting->safe_lift}))
    {
        Finish(5, 4);
        return;
    }
    /* G5/B4是闭爪步；必须先G3/B2到取料高度，不能在高位误合爪。 */
    if (mode == 3 && fabsf(arm_lift_now - setting->contact_lift) >= 1.5f)
        Finish(5, 8);
}
uint8_t EyeCaseTest_Update(void)
{
    uint8_t cmd = eye_test_cmd;
    eye_test_cmd = 0;
    if (cmd == 2)
    {
        if (eye_test_active) Finish(3, 0);
        return 1;
    }
    if (cmd == 1 || cmd == 3)
    {
        if (eye_test_active) { eye_test_error = 1; return 1; }
        if (cmd == 1) Start();
        else if (eye_active || act_kind || route_busy || base_rel_active || mis_nav_running ||
                 (mech_cal_enabled && mech_cal_state == 1))
            { eye_test_state = 5; eye_test_error = 1; }
        else if (!ArmMotor_Ready()) { eye_test_state = 5; eye_test_error = 2; }
        else if (eye_test_ring < 1 || eye_test_ring > 3 || !Range(Current()))
            { eye_test_state = 5; eye_test_error = 4; }
        else
        {
            eye_test_taught[eye_test_ring - 1] = Current();
            eye_test_mask |= (uint8_t)(1U << (eye_test_ring - 1));
            eye_test_state = 2; eye_test_error = 0;
        }
        if (!eye_test_active) return 1;
    }
    else if (cmd) { eye_test_error = 6; return eye_test_active; }
    if (!eye_test_active) return 0;
    if (eye_cmd)
    {
        uint8_t normal = eye_cmd;
        eye_cmd = 0;
        if (normal == 2 || normal == 3) { Finish(3, 0); return 1; }
    }
    eye_test_ms = (uint32_t)(RTOS_Get_RealTime_Us() - started) / 1000U;
    if (mis_stop || route_estop) { Finish(3, 3); return 1; }
    if (!ArmMotor_Ready()) { Finish(5, 2); return 1; }
    if (eye_test_ms > eye_timeout_ms) { Finish(5, 7); return 1; }
    if (mode == 8 || mode == 9)
    {
        if (!(eye_place_min_ext >= eye_ext_min && goal.ext >= eye_ext_min && goal.ext <= eye_place_fixed_ext) || !Range((ArmPose){goal.yaw, goal.ext, setting->observe_lift}))
        {
            Finish(5, 4);
            return 1;
        }
        if (mode == 8)
        {
            if (ArmRear_View(setting, eye_test_slot, &eye_test_phase)) Finish(2, 0);
            return 1;
        }
        if (!ArmRear_Extended(goal, setting->observe_lift)) return 1;
        eye_test_phase = 2;
        mode = 1;
    }
    if (mode == 7)
    {
        if (ArmFixedPlace_Update()) Finish(2, 0);
        return 1;
    }
    if (mode == 6)
    {
        if (ArmBackTail_Update()) Finish(2, 0);
        else eye_test_phase = eye_substep;
        return 1;
    }
    if (mode == 5)
    {
        if (ArmPreset_Update()) Finish(2, 0);
        else eye_test_phase = eye_substep;
        return 1;
    }
    if (eye_test_phase == 1)
    {
        if (!ArmTransit_Update()) return 1;
        eye_test_phase = 2;
    }
    if (eye_test_phase == 2 || eye_test_phase == 0)
    {
        /* 单步试机构没有视觉和底盘跟随，不足时提示手动伸出。 */
        if (eye_test_station == 1 && (mode == 2 || mode == 3) && eye_grab_min_ext > 0 &&
            (arm_ext_now < eye_grab_min_ext || goal.ext < eye_grab_min_ext))
        {
            Finish(5, 9);
            return 1;
        }
        /* B7只看中环。B0~B4按所选地面环，等开爪期间也复查。闭爪后的抬升不拦截。 */
        if (setting == &eye_back && (mode == 3 || (mode == 1 && !lift_after)) &&
            !EyeBack_LowerReady(eye_test_case == 7 ? 2 : eye_test_ring, goal))
        {
            Finish(5, 10);
            return 1;
        }
        ArmPose_Move(goal);
        if (!CasePoseAt(goal)) return 1;
        if (mode == 2 || mode == 3)
        {
            Claw_Move_Abs(eye_close_deg);
            arm_holding = 1;
            claw_started = RTOS_Get_RealTime_Us();
            eye_test_phase = 3;
        }
        else
        {
            if (open_ready && setting == &eye_back)
            {
                if (fabsf(claw_servo.Servo_angle - claw_tar) > 1 ||
                    (uint32_t)(RTOS_Get_RealTime_Us() - claw_started) < eye_back_open_ms * 1000.0f)
                    return 1;
            }
            else if (open_ready)
                Claw_Move_Abs(eye_open_deg);
            Finish(2, 0);
        }
    }
    if (eye_test_active && eye_test_phase == 3 && CasePoseAt(goal) &&
        fabsf(claw_servo.Servo_angle - claw_tar) <= 1 &&
        (uint32_t)(RTOS_Get_RealTime_Us() - claw_started) >= (setting == &eye_back ? eye_back_close_ms : eye_claw_close_ms) * 1000U)
    {
        if (lift_after)
        {
            goal.lift = setting->safe_lift;
            mode = 1;
            eye_test_phase = 2;
        }
        else Finish(2, 0);
    }
    return 1;
}
