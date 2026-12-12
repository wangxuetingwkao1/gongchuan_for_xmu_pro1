#include "agv_observe.h"
#include "agv_actions.h"
#include "eye_station.h"
#include "eye_link.h"
#include "arm_motor.h"
#include "action_localization.h"
#include "vision_cmd.h"
#include "mechanism_control.h"
#include "rcs.h"

/* 步骤切换立即入队；同一步内每50ms留一条，足够定位秒级停顿。
 * 队列满时丢新记录并计数，绝不等待串口，也不阻塞机械动作。 */
#define OBS_QUEUE_SIZE 32U
#define OBS_SAMPLE_US 50000U
static AgvObserve_State queue[OBS_QUEUE_SIZE];
static uint8_t enabled, read_index, write_index, have_state;
static uint8_t last_kind, last_stage, last_step;
static uint16_t last_reason;
static uint32_t step_start_us, wait_start_us, sample_us, sequence;
volatile uint32_t observe_queue_drops;

static float Angle_Error(float a)
{
    if (!isfinite(a)) return a;
    a = fmodf(a, 360.0f);
    if (a > 180.0f) a -= 360.0f;
    if (a < -180.0f) a += 360.0f;
    return a;
}

void AgvObserve_Enable(uint8_t on)
{
    if (on && enabled) return; /* 重拉参数表不重置本步计时。 */
    enabled = on;
    read_index = write_index = have_state = 0;
    observe_queue_drops = 0;
}

uint8_t AgvObserve_Pop(AgvObserve_State *s)
{
    if (read_index == write_index) return 0;
    *s = queue[read_index];
    read_index = (uint8_t)((read_index + 1U) % OBS_QUEUE_SIZE);
    return 1;
}

/* 与各状态机实际等待项逐步对应；这里只读误差，不调用任何执行函数。 */
static uint16_t Mechanical_Waits(uint8_t kind, uint8_t step)
{
    if (kind == AGV_ACT_GRAB)
    {
        switch (step)
        {
            case 1: case 4: case 5: case 8: case 14: return OBS_EXT | OBS_LIFT;
            case 6: return OBS_CLAW;
            case 7: return OBS_DELAY;
            case 9: return OBS_GIMBAL | OBS_DELAY;
            case 10: return OBS_LIFT;
            case 13: return OBS_CLAW | OBS_DELAY;
            default: return 0;
        }
    }
    if (kind == AGV_ACT_BACK)
    {
        switch (step)
        {
            case 4: case 8: return OBS_EXT | OBS_LIFT;
            case 6: case 12: return OBS_CLAW;
            case 7: return OBS_DELAY;
            case 9: case 15: return OBS_GIMBAL | OBS_DELAY;
            case 10: return OBS_LIFT;
            case 13: return OBS_CLAW | OBS_DELAY;
            default: return 0;
        }
    }
    switch (step) /* 放置与码垛共用的机械步骤。 */
    {
        case 4: return OBS_EXT | OBS_LIFT | OBS_CLAW | OBS_GIMBAL | OBS_DELAY;
        case 5: case 7: return OBS_EXT | OBS_LIFT;
        case 6: case 10: return OBS_CLAW;
        case 8: return OBS_GIMBAL | OBS_DELAY;
        case 9: return OBS_EXT | OBS_LIFT | OBS_DELAY;
        case 11: return OBS_EXT;
        default: return 0;
    }
}

static void Read_Alignment(AgvObserve_State *s, uint32_t now)
{
    Vec3 cam, e;
    float angle;
    uint32_t count, stamp;
    uint8_t yaw_ok;
    float visual_yaw_limit = s->kind == AGV_ACT_PLACE ? place_yaw_limit :
                             s->kind == AGV_ACT_BACK ? back_yaw_limit : yaw_limit;
    if (s->kind == AGV_ACT_PLACE)
    {
        cam = ring_off;
        cam.x -= place_tx; cam.y -= place_ty;
        count = ring_cnt; stamp = ring_us;
        angle = ring_yaw; yaw_ok = ring_yaw_ok;
        s->vision_code = 0x31U; s->vision_slot = ring_id;
        s->xy_limit = ring_sv_dead;
    }
    else
    {
        cam = obj_cam;
        count = obj_cnt; stamp = obj_us;
        angle = obj_yaw; yaw_ok = obj_yaw_ok;
        s->vision_code = 0x33U; s->vision_slot = obj_target_index;
        if (s->kind == AGV_ACT_GRAB)
        {
            s->xy_limit = servo_dead;
        }
        else if (s->kind == AGV_ACT_STACK)
        {
            cam.x -= stack_tx; cam.y -= stack_ty;
            s->xy_limit = stack_dead;
        }
        else
        {
            cam.x -= back_tx; cam.y -= back_ty;
            s->xy_limit = back_dead;
        }
    }
    s->vision_age_ms = count ? (uint32_t)(now - stamp) / 1000U : 0xffffffffU;
    if (!(s->kind == AGV_ACT_GRAB && vis_manual_en) &&
        (!count || (uint32_t)(now - stamp) > 500000U)) s->reason |= OBS_VISION;
    if (s->kind == AGV_ACT_GRAB)
    {
        s->xy_mm = Action_Vision_Error();
    }
    else
    {
        e = Cam_Vec_To_Base(cam);
        e.x *= s->kind == AGV_ACT_PLACE ? ring_dir_x : servo_dir_x;
        e.y *= s->kind == AGV_ACT_PLACE ? ring_dir_y : servo_dir_y;
        s->xy_mm = sqrtf(e.x * e.x + e.y * e.y);
    }
    if (!isfinite(s->xy_mm)) s->reason |= OBS_INVALID;
    else if (s->xy_mm >= s->xy_limit) s->reason |= OBS_XY;
    if (s->kind == AGV_ACT_GRAB)
    {
        s->yaw_mode = 3;
        s->yaw_deg = Angle_Error(-Action_Localization_GetYaw());
        s->yaw_limit = grab_yaw_dead;
        if (!isfinite(s->yaw_deg)) s->reason |= OBS_LOC_YAW;
        else if (fabsf(s->yaw_deg) > s->yaw_limit) s->reason |= OBS_YAW;
        if (!(s->reason & (OBS_XY | OBS_YAW | OBS_INVALID | OBS_VISION | OBS_LOC_YAW))) s->reason |= OBS_STABLE;
    }
    else if (yaw_ok && count && (uint32_t)(now - stamp) <= 500000U && fabsf(angle) <= visual_yaw_limit)
    {
        s->yaw_mode = 1; s->yaw_deg = angle;
        s->yaw_limit = s->kind == AGV_ACT_BACK ? back_yaw_dead : s->kind == AGV_ACT_PLACE ? place_yaw_dead : yaw_dead;
        if (fabsf(angle) >= s->yaw_limit) s->reason |= OBS_YAW;
    }
    else if (s->reason & OBS_XY)
    {
        float yaw = Action_Localization_GetYaw();
        s->yaw_mode = 3;
        s->yaw_deg = isfinite(servo_hold_yaw) ? Angle_Error(servo_hold_yaw - yaw) : 0.0f;
        if (!isfinite(yaw))
        {
            s->yaw_deg = NAN;
            s->reason |= OBS_LOC_YAW;
        }
        /* 备用航向只用于移动纠偏，XY到位时不增加航向放行条件。 */
    }
    if (s->kind == AGV_ACT_PLACE &&
        !(s->reason & (OBS_XY | OBS_YAW | OBS_INVALID | OBS_VISION)) && !place_align_ready)
        s->reason |= OBS_STABLE;

}

/* 新抓取诊断读取真实eye_step，不再把旧grab_test的0当作当前Case。 */
static void Read_Eye_Grab(AgvObserve_State *s, uint32_t now)
{
    s->step = eye_step;
    s->stage = 2;
    const EyeObservation *f = eye_step == 1 && !eye_front_valid ? &eye_circle : &eye_object;
    s->vision_code = 0x35;
    s->vision_slot = f->label;
    s->vision_age_ms = f->count ? (uint32_t)(now - f->received_us) / 1000U : 0xffffffffU;
    if ((eye_block >= 1 && eye_block <= 7) || (eye_block >= 11 && eye_block <= 16) || eye_wait == 105)
        s->reason |= OBS_VISION;
    if (eye_block == 21 || eye_block == 25)
    {
        s->reason |= OBS_XY;
        s->xy_mm = eye_block_actual;
        s->xy_limit = eye_block_limit;
    }
    if (eye_block == 22)
    {
        s->reason |= OBS_YAW;
        s->yaw_mode = 3;
        s->yaw_deg = eye_block_actual;
        s->yaw_limit = eye_block_limit;
    }
    if (eye_block == 23 || eye_block == 24 || eye_block == 26) s->reason |= OBS_STABLE;
    if (eye_block == 27 || eye_block == 32) s->reason |= OBS_LIFT;
    if (eye_block == 28 || eye_block == 33 || eye_block == 35) s->reason |= OBS_EXT;
    if (eye_block == 30) s->reason |= OBS_LOC_YAW;
    if (eye_block == 31) s->reason |= OBS_XY;
    if (eye_wait == 100 || eye_wait == 101)
    {
        if (fabsf(arm_ext_error) >= 1.5f || abs(MotorNode_Get_Speed(&ext_motor)) >= 80) s->reason |= OBS_EXT;
        if (fabsf(arm_lift_error) >= 1.5f || abs(MotorNode_Get_Speed(&lift_motor)) >= 80) s->reason |= OBS_LIFT;
        if (fabsf(gimbal_tar - arm_yaw_now) >= 0.6f || abs(MotorNode_Get_Speed(&gimbal_motor)) >= 80) s->reason |= OBS_GIMBAL;
    }
    if (eye_wait == 109) s->reason |= OBS_DELAY;
}

void AgvObserve_Update(void)
{
    AgvObserve_State s = {0};
    uint32_t now;
    uint16_t wanted;
    uint8_t changed, next;
    if (!enabled) return;
    now = RTOS_Get_RealTime_Us();
    s.time_us = now; s.kind = act_kind;
    s.step = act_kind == AGV_ACT_GRAB ? grab_test : act_kind == AGV_ACT_PLACE ? p_st :
             act_kind == AGV_ACT_STACK ? st_st : act_kind == AGV_ACT_BACK ? back_st : 0;
    s.stage = !s.kind ? 0 : act_wait ? 1 : !s.step ? 3 : 2;
    s.ext_err = fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle);
    s.lift_err = fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle);
    s.gimbal_err = fabsf(gimbal_servo.Servo_angle - gimbal_tar);
    s.tray_err = fabsf(tray_servo.Servo_angle - tray_tar);
    s.claw_err = fabsf(claw_servo.Servo_angle - claw_tar);
    if (eye_active && eye_station == 1)
        Read_Eye_Grab(&s, now);
    else
    {
        if (s.stage == 1) wanted = OBS_TRAY | Mechanical_Waits(s.kind,s.step);
        else if (s.stage == 3)
            wanted = OBS_EXT | OBS_LIFT | OBS_CLAW | (s.kind == AGV_ACT_GRAB ? 0 : OBS_GIMBAL) |
                     (act_tray_next ? 0 : OBS_TRAY);
        else if (s.stage == 2) wanted = Mechanical_Waits(s.kind, s.step);
        else wanted = 0;
        if ((wanted & OBS_EXT) && !(s.ext_err < dbg_err)) s.reason |= OBS_EXT;
        if ((wanted & OBS_LIFT) && !(s.lift_err < dbg_err)) s.reason |= OBS_LIFT;
        if ((wanted & OBS_GIMBAL) && !(s.gimbal_err <= 0.15f)) s.reason |= OBS_GIMBAL;
        if ((wanted & OBS_TRAY) && !(s.tray_err <= 0.15f)) s.reason |= OBS_TRAY;
        if ((wanted & OBS_CLAW) && !(s.claw_err <= 0.15f)) s.reason |= OBS_CLAW;
        s.delay_left_ms = AgvAction_DelayLeftMs();
        if ((wanted & OBS_DELAY) && s.delay_left_ms) s.reason |= OBS_DELAY;
        if (s.stage == 2 && !dbg_skip_align &&
            (((s.kind == AGV_ACT_GRAB || s.kind == AGV_ACT_BACK) && s.step == 2) ||
             ((s.kind == AGV_ACT_PLACE || s.kind == AGV_ACT_STACK) && s.step == 1))) Read_Alignment(&s, now);
        if (s.stage == 2 && dbg_hold_case &&
            dbg_hold_case == s.step) s.reason |= OBS_FREEZE;
    }
    changed = !have_state || s.kind != last_kind || s.stage != last_stage || s.step != last_step;
    if (changed) step_start_us = now;
    if (changed || s.reason != last_reason) wait_start_us = now;
    s.step_ms = (uint32_t)(now - step_start_us) / 1000U;
    s.wait_ms = s.reason ? (uint32_t)(now - wait_start_us) / 1000U : 0;
    last_kind = s.kind; last_stage = s.stage; last_step = s.step; last_reason = s.reason;
    have_state = 1;
    if (!changed && (uint32_t)(now - sample_us) < OBS_SAMPLE_US) return;
    sample_us = now; s.seq = ++sequence;
    next = (uint8_t)((write_index + 1U) % OBS_QUEUE_SIZE);
    if (next == read_index) {observe_queue_drops++; return;}
    queue[write_index] = s; write_index = next;
}
