#include "eye_station.h"
#include "agv_actions.h"
#include "agv_mission.h"
#include "agv_navigation.h"
#include "arm_motor.h"
#include "arm_preset.h"
#include "coord_tf.h"
#include "eye_link.h"
#include "loc_source.h"
#include "rcs.h"
#include "screen_hmi.h"
#include "vision_cmd.h"
#include <string.h>

/* 只读卡点说明：代码和数值由实际判断处更新，不参与动作控制。 */
volatile uint8_t eye_block;
volatile float eye_block_actual, eye_block_limit;
static void GrabBlock(uint8_t code, float actual, float limit)
{
    eye_block = code;
    eye_block_actual = actual;
    eye_block_limit = limit;
}
static void GrabVisionBlock(const EyeObservation *f, uint8_t circle)
{
    uint8_t base = circle ? 1U : 11U;
    uint32_t age = (uint32_t)(RTOS_Get_RealTime_Us() - f->received_us);
    if (!f->count) GrabBlock(base, 0, 0);
    else if (f->job != eye_job) GrabBlock(base + 1U, f->job, eye_job);
    else if (!(f->flags & 1U)) GrabBlock(base + 2U, f->flags, 1);
    /* 抓取允许贴边图。图停在贴边位置时，真正的卡点是帧过期。 */
    else if (eye_station == 1 && !circle && age > eye_frame_ms * 1000)
        GrabBlock(16, age * 0.001f, eye_frame_ms);
    else if (f->flags & 2U) GrabBlock(base + 3U, f->flags, 1);
    else if (f->flags & 4U) GrabBlock(base + 4U, f->flags, 1);
    else if (age > eye_frame_ms * 1000) GrabBlock(base + 5U, age * 0.001f, eye_frame_ms);
    else GrabBlock(circle ? 7U : 26U, 0, 0);
}
static uint32_t entered, last_count, last_good, close_started, back_open_started;
static uint8_t grab_window_miss; /* 高位确认允许中间一张有效图出窗，当前出窗不下降。 */
static uint8_t transit_started;
static uint8_t latched_station, latched_batch;
static ArmPose back_pick, drop_pose;
static uint32_t track_stamp, align_count;
static uint32_t back_track_us;
static uint32_t back_observation_us;
static uint8_t back_track_ready;
static float grab_prev_du, grab_prev_dv, grab_cmd_u, grab_cmd_v;
static float back_prev_du, back_prev_dv;
static float back_yaw_rate, back_ext_rate;
static float align_prev_x, align_prev_y, align_cmd_x, align_cmd_y;
static float align_rate_x, align_rate_y;
static float align_yaw_last, align_yaw_rate;
static uint32_t align_yaw_stamp;
static uint8_t align_yaw_ready;
static float align_target_x, align_target_y;
static uint32_t align_frame_us, align_tick_us;
static uint8_t align_prev_valid;
static uint8_t stack_move_active, stack_xy_held;
static float StackMoveYaw(float back, float right);
static float StackYaw(void);
static float PlaceHeading(uint8_t use_vision);
volatile float eye_back_goal_yaw, eye_back_goal_ext;
volatile float eye_back_cmd_yaw, eye_back_cmd_ext;
static uint8_t opening, contact_ready;
static float home_x, home_y, home_yaw, base_right, base_forward, forward_limit;
volatile float eye_work_yaw; /* 自动取路线角，手动取启动航向；放置首件视觉校正后本站沿用。 */
volatile float eye_place_yaw_error; /* 当前采用的航向误差deg，视觉或定位。 */
volatile uint8_t eye_place_yaw_mode; /* 0路线兜底，1首件视觉，2视觉校正后的定位保持。 */
static uint8_t place_yaw_seen;
static uint32_t place_yaw_count;
static float route_work_yaw;
static uint8_t route_work_station, route_work_batch, route_work_valid;
void EyeStation_SetRouteYaw(uint8_t station, uint8_t batch, float yaw)
{
    if ((station == 2 || station == 4 || station == 5) && isfinite(yaw))
    {
        route_work_station = station;
        route_work_batch = batch;
        route_work_yaw = remainderf(yaw, 360.0f);
        route_work_valid = 1;
    }
}
static float WorkYaw(uint8_t station, uint8_t batch, float fallback)
{
    if (route_work_valid && route_work_station == station && route_work_batch == batch)
    {
        route_work_valid = 0;
        return route_work_yaw;
    }
    /* 自动到站由路线入口显式给角。手动单测包括码垛，一律保持启动航向。 */
    return fallback;
}

/* 原料抓取：图像误差、轴速度与实测行程分开记录。 */
static float lock_ext, grab_ext_goal, grab_drop_min;
static uint8_t grab_retreat; /* G1 实际伸出不足，回退补伸中 */
static float retreat_x, retreat_ext, retreat_speed;
static float grab_rate_u, grab_rate_v, grab_goal_u, grab_goal_v;
static float reverse_limit, grab_feed, grab_dt;
static uint32_t grab_tick, drop_tick, verify_next_us;
static float drop_lift, grab_yaw_rate, grab_last_yaw;
static uint32_t grab_yaw_us;
static uint8_t grab_drive_active; /* 仅本次跟随下发的四轮共用，不给搜索或回边加前馈。 */
static uint8_t grab_tracking, grab_have_rate, grab_missed;
static float parked_x, parked_y;
static uint8_t storage_color[3];
static uint8_t run_colors[2][3], run_rings[2][3]; /* 本站启动时锁定，运行中改面板不换料。 */
static Loc_Pose place_reference;
static uint8_t place_reference_valid, place_reference_batch;
volatile uint8_t eye_place_ref_mask, eye_place_align_ring;
volatile float eye_place_ref_x[3], eye_place_ref_y[3];
volatile float eye_place_align_x, eye_place_align_y;
/* 后爪放置：固定观察姿态，底盘对环，随后固定伸出再下降。 */
static float place_y_goal, place_y_cmd, place_y_rate, place_prev_y;
static float place_lat_target, place_lat_cmd, place_lat_rate, place_lat_prev;
static void PlaceResetControl(void);
static uint32_t place_count, place_frame_us;
static uint8_t place_rate_valid, place_lat_valid, place_xy_held, place_turning;
static uint8_t place_lost_state; /* 0正常，1等图，2小退，3已退完。 */
static uint32_t place_lost_us;
static float place_lost_x, place_lost_y;
/* B7只允许在本次进站附近找中间物块。B0之后按本件视觉修机构。 */
static float back_center_origin_x, back_center_origin_y;
static uint8_t back_open_sent, back_find_reference;

static volatile EyeSetting *Setting(void)
{
    switch (eye_station)
    {
    case 1:
        return &eye_grab;
    case 2:
        return &eye_place;
    case 3:
        return &eye_back;
    case 4:
        return &eye_temp;
    default:
        return &eye_stack;
    }
}
static float Limit(float value, float maximum)
{
    return fmaxf(-maximum, fminf(maximum, value));
}
static void Enter(uint8_t step)
{
    back_track_ready = 0;
    transit_started = opening = contact_ready = 0;
    eye_substep = 0;
    eye_step = step;
    if (eye_station == 2 || eye_station == 4 || eye_station == 3)
        EyeLink_Observe(eye_station == 3 && step == 1);
    entered = RTOS_Get_RealTime_Us();
    eye_stable = 0;
    eye_wait = 0;
    GrabBlock(0, 0, 0);
    last_count = eye_object.count;
    align_count = eye_object.count;
    stack_xy_held = 0;
    /* 连续跟随跨过G1、G2，换步骤只清确认帧。 */
    if (eye_station == 1 && step != 2 && step != 3)
    {
        grab_missed = grab_tracking = grab_retreat = 0;
        grab_window_miss = 0;
        grab_drop_min = 0;
        retreat_speed = 0;
    }
    if (step != 1)
        back_prev_du = back_prev_dv = 0;
    if (step == 0)
        grab_yaw_us = 0;
    if (step == 0 || step == 7 || (step == 1 && (eye_station == 2 || eye_station == 4))) {
        align_yaw_ready = 0;
        align_prev_valid = 0;
        align_cmd_x = align_cmd_y = 0;
    }
}
static float Slew(float current, float target, float accel, float dt)
{
    float step = fabsf(accel) * fmaxf(dt, 0.001f);
    return current + Limit(target - current, step);
}
static ArmPose Pose(float yaw, float ext, float lift)
{
    ArmPose p = {yaw, ext, lift};
    return p;
}
static void Lift(float lift)
{
    lift_motor.Out_Angle = arm_lift_zero+lift / lift_k * lift_dir;
}
static uint8_t AtLift(float lift)
{
    return ArmMotor_Ready() && fabsf(arm_lift_now - lift) < 1.5f &&
           abs(MotorNode_Get_Speed(&lift_motor)) < 80;
}
/* 横移13.6mm/s与转速0.058rad/s相叠时，一对轮子的目标会接近零。
 * P3、B7平移时给转向分配部分轮速，单独转向时仍用原限速。 */
static float PlaceMoveYaw(float right, float back, float omega)
{
    float speed = fmaxf(fabsf(right), fabsf(back));
    if (eye_place_yaw_share <= 0 || speed <= .1f) return omega;
    return Limit(omega, speed * eye_place_yaw_share / 235.0f);
}

static float BackHoldYaw(const Loc_Pose *pos);
static uint8_t BaseAt(float x, float y)
{
    Loc_Pose p = Loc_Get();
    if (!p.valid)
    {
        BaseMove_P2P(0, 0, 0);
        return 0;
    }
    float distance = hypotf(x - p.x, y - p.y);
    float yaw_target = (eye_station == 2 || eye_station == 4 || eye_station == 5) ? eye_work_yaw : home_yaw;
    float yaw_err = remainderf(yaw_target - p.yaw, 360.0f);
    /* 位置和航向独立停修，避免底盘回位比视觉对中要求更严。 */
    uint8_t xy_ok = distance <= eye_base_dead;
    float yaw_dead = (eye_station == 2 || eye_station == 4) ? eye_stack_yaw_dead : eye_align_yaw_dead;
    uint8_t yaw_ok = fabsf(yaw_err) <= yaw_dead;
    /* 放置伸出/下降期间也持续更新同一套航向PD，不切成硬编码纯P。 */
    float place_yaw = (eye_station == 2 || eye_station == 4) ? PlaceHeading(0) : 0;
    if (xy_ok && yaw_ok)
    {
        BaseMove_P2P(0, 0, 0);
        return 1;
    }
    float vx = xy_ok ? 0 : (x - p.x) * 2; /* Loc_Get估计当前场坐标XY，这里按比例转速度 */
    float vy = xy_ok ? 0 : (y - p.y) * 2;
    float magnitude = hypotf(vx, vy);
    if (magnitude > eye_base_hold_speed)
    {
        vx *= eye_base_hold_speed / magnitude;
        vy *= eye_base_hold_speed / magnitude;
    }
    float wz = yaw_ok ? 0 : Limit(yaw_err * DEG2RAD * 2.0f, 0.7f);
    if (eye_station == 2 || eye_station == 4) wz = place_yaw;
    float body_x, body_y;
    Action_Localization_FieldVelocityToBody(vx, vy, &body_x, &body_y);
    if (eye_station == 3 && eye_step == 7)
        wz = PlaceMoveYaw(body_x, -body_y, BackHoldYaw(&p));
    BaseMove_BackRight(-body_y, body_x, wz);
    return 0;
}
static uint8_t ViewReady(ArmPose target, float safe)
{
    if (!transit_started)
    {
        if (eye_station == 3)
        {
            /* 首次回正只抬高；B7看中环，B0看本件的地面环。 */
            uint8_t ring = !eye_home_done ? 0 : (eye_step == 7 ? 2 : eye_ring);
            ArmBackTransit_Start(target, safe, ring);
        }
        else
            ArmTransit_Start(target, safe);
        transit_started = 1;
    }
    return ArmTransit_Update();
}
/* 相机转换结果：X车前、Y车左；轮组接口却是X车右、Y车前。
 * 统一走后/右接口，不能把前/左分量直接传给BaseMove_P2P。
 * 这是车体系转换，与全场定位yaw为0度还是180度无关。 */
static void AlignClearXY(void)
{
    align_prev_valid = 0;
    align_cmd_x = align_cmd_y = 0;
}
static void AlignStop(float omega)
{
    if (eye_station == 5) stack_move_active = 0;
    if (omega == 0 && eye_station != 3) align_yaw_ready = 0;
    AlignClearXY();
    BaseMove_P2P(0, 0, omega);
}

/* 图像按接收时间计算一次PD，控制循环只负责平滑。丢图和入窗立即停平移。 */
static void AlignCameraMove(Vec3 e, uint8_t stack, float omega)
{
    float kp = stack ? eye_stack_align_kp * eye_stack_base_gain : eye_align_kp;
    float kd = stack ? eye_stack_align_kd * eye_stack_base_gain : eye_align_kd;
    float speed = stack ? eye_stack_base_speed : eye_align_speed;
    float accel = stack ? eye_stack_align_accel : eye_align_accel;
    uint32_t now = RTOS_Get_RealTime_Us();
    float dt = align_prev_valid ? fminf(0.05f, (now - align_tick_us) * 1e-6f) : 0.005f;
    if (!align_prev_valid || align_frame_us != eye_object.received_us)
    {
        float interval = (eye_object.received_us - align_frame_us) * 1e-6f;
        float d = align_prev_valid && interval > 0 && interval <= eye_frame_ms * .001f ? kd / interval : 0;
        if (stack && eye_stack_align_filter_ms <= 0)
        {
            /* 码垛XY恢复原PD；本轮调参对象是抓取横移。 */
            align_target_x = -(kp * e.x + d * (e.x - align_prev_x));
            align_target_y = -(kp * e.y + d * (e.y - align_prev_y));
        }
        else
        {
            /* 仅滤D项；D不能把车推离目标，避免单帧跳点触发反向冲动。 */
            if (d == 0)
                align_rate_x = align_rate_y = 0;
            else
            {
                float filter = stack ? eye_stack_align_filter_ms : eye_align_d_filter_ms;
                float alpha = interval / (interval + fmaxf(0, filter) * .001f);
                align_rate_x += ((e.x - align_prev_x) / interval - align_rate_x) * alpha;
                align_rate_y += ((e.y - align_prev_y) / interval - align_rate_y) * alpha;
            }
            align_target_x = -(kp * e.x + kd * align_rate_x);
            align_target_y = -(kp * e.y + kd * align_rate_y);
            float dead = stack ? eye_stack_align_dead : eye_station == 3 ? 0 : eye_align_dead;
            if (align_target_x * e.x > 0 || fabsf(e.x) <= dead * .5f) align_target_x = 0;
            if (align_target_y * e.y > 0 || fabsf(e.y) <= dead * .5f) align_target_y = 0;
        }
        float v = hypotf(align_target_x, align_target_y);
        /* 窗外2~3mm只输出约1mm/s容易停滞；微移仍受限速/加速度约束。 */
        float minimum = fminf(speed, fmaxf(0, stack ? eye_stack_align_min_speed : eye_align_min_speed));
        if (v > 0 && v < minimum)
        {
            align_target_x *= minimum / v;
            align_target_y *= minimum / v;
            v = minimum;
        }
        if (v > speed && v > 0)
        {
            align_target_x *= speed / v;
            align_target_y *= speed / v;
        }
        align_prev_x = e.x;
        align_prev_y = e.y;
        align_frame_us = eye_object.received_us;
        align_prev_valid = 1;
    }
    align_tick_us = now;
    float dx = align_target_x - align_cmd_x, dy = align_target_y - align_cmd_y;
    float change = hypotf(dx, dy);
    float ratio = change > 0 ? fminf(1, fabsf(accel) * dt / change) : 0;
    align_cmd_x += dx * ratio;
    align_cmd_y += dy * ratio;
    if (eye_station == 3)
    {
        /* B7接近本站半径边界时减速。只限B7，不改码垛和放置。 */
        Loc_Pose pos = Loc_Get();
        float left = eye_back_center_limit_mm - hypotf(pos.x - back_center_origin_x, pos.y - back_center_origin_y);
        float vmax = sqrtf(2 * fabsf(accel) * fmaxf(left, 0));
        float speed_now = hypotf(align_cmd_x, align_cmd_y);
        if (speed_now > vmax)
        {
            align_cmd_x *= vmax / speed_now;
            align_cmd_y *= vmax / speed_now;
        }
        omega = PlaceMoveYaw(align_cmd_y, align_cmd_x, omega);
    }
    if (stack)
    {
        stack_move_active = hypotf(align_cmd_x, align_cmd_y) > .1f;
        omega = StackMoveYaw(align_cmd_x, align_cmd_y);
    }
    BaseMove_BackRight(align_cmd_x, align_cmd_y, omega);
}
/* 只对新定位帧算角速度，避免重复使用同一帧求导。 */
static void AlignYawRate(Loc_Pose pos)
{
    if (!pos.valid)
        align_yaw_ready = 0;
    else if (!align_yaw_ready || pos.t_us != align_yaw_stamp)
    {
        float dt = (uint32_t)(pos.t_us - align_yaw_stamp) * 1e-6f;
        if (!align_yaw_ready || dt <= 0 || dt > eye_frame_ms * .001f)
            align_yaw_rate = 0;
        else
        {
            float rate = remainderf(pos.yaw - align_yaw_last, 360.0f) / dt;
            float alpha = dt / (dt + fmaxf(0, eye_align_d_filter_ms) * .001f);
            align_yaw_rate += (rate - align_yaw_rate) * alpha;
        }
        align_yaw_last = pos.yaw;
        align_yaw_stamp = pos.t_us;
        align_yaw_ready = 1;
    }
}

/* 放置用视觉给的相对角作P，用实测车身角速度作D。 */
static float AlignPlaceYaw(float yaw)
{
    AlignYawRate(Loc_Get());
    if (fabsf(yaw) <= eye_align_yaw_dead)
        return 0;
    float omega = -yaw * eye_align_yaw_gain;
    if (align_yaw_ready) omega -= eye_align_yaw_kd * align_yaw_rate;
    return Limit(omega * DEG2RAD, fabsf(eye_align_yaw_max));
}
/* 码垛只锁路线作业航向；视觉yaw不用。仅产生角速度，不追回XY、不挡取料。 */
static uint32_t stack_yaw_stamp;
static float stack_last_yaw, stack_yaw_rate;
static uint8_t stack_yaw_ready;
/* 放置、暂存和码垛均纠向全场定位本站路线航向。 */
static float CarryYawError(float current)
{
    return remainderf(eye_work_yaw - current, 360.0f);
}
static float StackYaw(void)
{
    Loc_Pose pos = Loc_Get();
    if (!pos.valid) return 0;
    if (!stack_yaw_ready)
    {
        stack_yaw_rate = 0;
        stack_yaw_ready = 1;
    }
    else if (pos.t_us != stack_yaw_stamp)
    {
        float dt = (uint32_t)(pos.t_us - stack_yaw_stamp) * 1e-6f;
        if (dt > 0 && dt <= .5f)
            stack_yaw_rate += (remainderf(pos.yaw - stack_last_yaw, 360) - stack_yaw_rate * dt) / (.08f + dt);
        else stack_yaw_rate = 0;
    }
    stack_last_yaw = pos.yaw;
    stack_yaw_stamp = pos.t_us;
    float error = CarryYawError(pos.yaw);
    if (fabsf(error) <= fabsf(eye_stack_yaw_dead)) return 0;
    return Limit((eye_stack_yaw_p * error - eye_stack_yaw_d * stack_yaw_rate) * DEG2RAD,
                 fabsf(eye_stack_yaw_max));
}

/* 仅首件P3允许视觉更新航向。同一张图只更新一次；999不参与角度运算。 */
static float PlaceHeading(uint8_t use_vision)
{
    Loc_Pose pos = Loc_Get();
    if (use_vision && eye_item == 0 && eye_step == 3 && pos.valid && isfinite(pos.yaw) &&
        EyeLink_VisiblePlace(&eye_object) && isfinite(eye_object.yaw) && fabsf(eye_object.yaw) <= 45.0f)
    {
        if (eye_object.count != place_yaw_count)
        {
            /* 视觉正偏角按旧版取负纠正；记录相应的定位目标，不改Action原始数据。 */
            eye_work_yaw = remainderf(pos.yaw - eye_object.yaw, 360.0f);
            place_yaw_count = eye_object.count;
            place_yaw_seen = 1;
        }
        eye_place_yaw_mode = 1;
        /* 两张图之间按最新定位扣掉已转过的角，不重复追上张图的全部误差。 */
        eye_place_yaw_error = CarryYawError(pos.yaw);
        return AlignPlaceYaw(-eye_place_yaw_error);
    }
    eye_place_yaw_mode = place_yaw_seen ? 2 : 0;
    eye_place_yaw_error = pos.valid ? CarryYawError(pos.yaw) : NAN;
    return StackYaw();
}

/* S0平移纠航复用抓取同款：路线航向P/D、按平移速度给转向额度、低速保留最低额度。 */
static float StackMoveYaw(float back, float right)
{
    (void)StackYaw(); /* 同一定位新帧只更新一次角速度滤波。 */
    Loc_Pose pos = Loc_Get();
    if (!pos.valid) return 0;
    float speed = hypotf(back, right);
    float cap = eye_stack_yaw_share * speed / 235.0f;
    if (speed > .1f)
        cap = fmaxf(cap, fmaxf(0, eye_grab_yaw_floor));
    eye_stack_yaw_cap = fminf(fabsf(eye_stack_move_yaw_max), cap);
    float error = CarryYawError(pos.yaw);
    if (fabsf(error) <= fabsf(eye_stack_yaw_dead)) return 0;
    return Limit((eye_stack_move_yaw_p * error - eye_stack_move_yaw_d * stack_yaw_rate) * DEG2RAD,
                 eye_stack_yaw_cap);
}

static uint8_t AlignBase(uint8_t ring)
{
    (void)ring;
    uint32_t stamp = eye_object.received_us, count = eye_object.count;
    Vec3 raw = {eye_object.u, eye_object.v, 0};
    uint8_t is_stack = (eye_station == 5);
    float yaw = eye_object.yaw;
    if (is_stack)
    {
        Loc_Pose pos = Loc_Get();
        if (!pos.valid)
        {
            eye_stable = 0;
            eye_wait = 4;
            GrabBlock(53, eye_object.flags, 1);
            AlignStop(0);
            return 0;
        }
        /* S0使用全场定位本站路线航向，忽略物块相对yaw。 */
        yaw = CarryYawError(pos.yaw);
    }
    else if (!isfinite(yaw) || fabsf(yaw) > 30.0f)
    {
        eye_stable = 0;
        eye_wait = 4;
        AlignStop(0);
        return 0;
    }
    if (!EyeLink_Visible(&eye_object) || (uint32_t)(stamp - entered) >= 0x80000000U)
    {
        eye_stable = 0;
        eye_wait = 4;
        if (is_stack) GrabBlock(53, eye_object.flags, 1);
        AlignStop(is_stack ? StackYaw() : 0);
        return 0;
    }
    float align_x = is_stack ? eye_stack_align_x : eye_align_x;
    float align_y = is_stack ? eye_stack_align_y : eye_align_y;
    float align_dx = is_stack ? eye_stack_align_x_dir : eye_align_x_dir;
    float align_dy = is_stack ? eye_stack_align_y_dir : eye_align_y_dir;
    float align_dead = is_stack ? eye_stack_align_dead : eye_align_dead;
    raw.x = (eye_object.u - align_x) * align_dx;
    raw.y = (eye_object.v - align_y) * align_dy;
    eye_dv = -raw.x;
    eye_du = -raw.y;
    Vec3 e = Cam_Vec_To_Base(raw);
    float yaw_limit = is_stack ? fabsf(eye_stack_yaw_dead) : fabsf(eye_align_yaw_dead);
    uint8_t window = hypotf(e.x, e.y) <= align_dead && fabsf(yaw) <= yaw_limit;
    uint8_t min_frames = is_stack ? eye_stack_min_frames : eye_min_frames;
    uint8_t fresh = count != align_count;
    if (fresh)
    {
        align_count = count;
        eye_stable = window ? eye_stable + 1 : 0;
    }
    if (!window)
        eye_stable = 0;
    if (eye_stable >= min_frames)
    {
        AlignStop(is_stack ? StackYaw() : 0);
        return 1;
    }
    float distance = hypotf(e.x, e.y);
    float omega = is_stack ? 0 : AlignPlaceYaw(yaw);
    if (is_stack)
    {
        omega = StackYaw();
        /* XY入窗停车后，纠航可能把目标带出几毫米。先纠完再按新图补XY。
         * 超过两倍窗口立即恢复边走边纠。放行仍需XY和航向同时合格。 */
        if (distance <= align_dead) stack_xy_held = 1;
        if (distance > 2.0f * align_dead) stack_xy_held = 0;
        if (stack_xy_held && fabsf(yaw) > yaw_limit)
        {
            GrabBlock(51, fabsf(yaw), yaw_limit);
            AlignStop(omega);
            return 0;
        }
        if (distance > align_dead)
        {
            GrabBlock(50, distance, align_dead);
            if (stack_xy_held && !fresh)
            {
                AlignStop(omega);
                return 0;
            }
            stack_xy_held = 0;
        }
        else GrabBlock(52, eye_stable, min_frames);
    }
    if (!is_stack)
    {
        if (distance > align_dead) GrabBlock(91, distance, align_dead);
        else if (fabsf(yaw) > eye_align_yaw_dead) GrabBlock(92, fabsf(yaw), eye_align_yaw_dead);
        else GrabBlock(93, eye_stable, eye_min_frames);
    }
    if (distance <= align_dead)
        AlignStop(omega);
    else
        AlignCameraMove(e, is_stack, omega);
    return 0;
}
static uint8_t PrepOpen(void)
{
    if (eye_station == 3)
    {
        /* 同一件在回正、B7、B0之间只下发一次，不重复等待600ms。 */
        if (!back_open_sent)
        {
            Claw_Move_Abs(eye_back_open_deg);
            back_open_started = RTOS_Get_RealTime_Us();
            back_open_sent = 1;
        }
        return !eye_home_done || (fabsf(claw_servo.Servo_angle - eye_back_open_deg) <= 1 &&
               (uint32_t)(RTOS_Get_RealTime_Us() - back_open_started) >= eye_back_open_ms * 1000.0f);
    }
    if (!opening)
    {
        float angle = eye_station == 5 ? 100 : eye_open_deg;
        if (eye_station == 1 && eye_grab_open_deg > eye_close_deg && eye_grab_open_deg <= 180.0f)
            angle = eye_grab_open_deg;
        Claw_Move_Abs(angle);
        opening = 1;
    }
    return 1;
}
static uint8_t HomeStep(volatile EyeSetting *p)
{
    if (eye_home_done)
        return 1;
    ArmPose home = Pose(arm_work_yaw, 0, p->safe_lift);
    if (!ViewReady(home, p->safe_lift) || !PrepOpen())
        return 0;
    if (ArmPose_At(home))
    {
        eye_home_done = 1;
        transit_started = 0; /* 下一段重新规划到站姿态 */
        opening = 0;
    }
    return eye_home_done;
}
/* 原料站的前、右均以进站航向为准。每次读实测值，不积累底盘目标位置。 */
static void GrabPosition(Loc_Pose pos)
{
    float a = home_yaw * DEG2RAD;
    float dx = pos.x - home_x, dy = pos.y - home_y;
    base_forward = -cosf(a) * dx - sinf(a) * dy;
    base_right = -sinf(a) * dx + cosf(a) * dy;
}
static uint8_t FeedEnabled(void)
{
    return eye_grab_feed_enable && forward_limit > 0 && reverse_limit > 0 &&
           eye_grab_forward_max > 0 && eye_grab_back_max > 0;
}
/* 留停车余量，越靠边越慢，越界时只准往回。 */
static float TravelSpeed(float speed, float remaining)
{
    return Limit(speed, 4.0f * fmaxf(0, remaining - eye_base_dead));
}
/* 固定地图X边界，三件共用；运行中只允许收窄。 */
volatile float eye_grab_goal_x;
float EyeStation_GrabClampX(float requested)
{
    forward_limit = fmaxf(0, fminf(forward_limit, eye_grab_forward_max));
    reverse_limit = fmaxf(0, fminf(reverse_limit, eye_grab_back_max));
    eye_front_x = home_x + forward_limit;
    eye_grab_goal_x = fmaxf(home_x - reverse_limit, fminf(eye_front_x, requested));
    return eye_grab_goal_x;
}
/* 已越界时只回最近边界，不跟着外侧目标继续走。 */
static uint8_t GrabRecoverX(void)
{
    Loc_Pose pos = Loc_Get();
    if (!eye_front_valid || !FeedEnabled() || !pos.valid)
        return 0;
    float goal = EyeStation_GrabClampX(pos.x);
    if (goal == pos.x)
        return 0;
    float right, front;
    float vx = Limit(4.0f * (goal - pos.x), eye_base_feed_speed);
    Action_Localization_FieldVelocityToBody(vx, 0, &right, &front);
    BaseMove_BackRight(-front, right, 0);
    GrabBlock(37, pos.x, goal);
    return 1;
}
static void BaseGoal(void)
{
    Loc_Pose pos = Loc_Get();
    if (!pos.valid || !grab_tracking)
    {
        BaseMove_P2P(0, 0, 0);
        return;
    }
    GrabPosition(pos);
    float right = TravelSpeed(grab_cmd_v, eye_grab_lateral_max -
                              (grab_cmd_v > 0 ? base_right : -base_right));
    /* grab_feed>0朝转盘，受前限(朝转盘)约束；<0远离转盘，受后限约束。 */
    float feed = FeedEnabled() ? grab_feed : 0;
    float front = eye_grab_feed_dir * feed;
    float a = pos.yaw * DEG2RAD; /* 相机纠偏跟随当前车体朝向；行程预算仍按进站基准。 */
    float vx = -cosf(a) * front - sinf(a) * right;
    float vy = -sinf(a) * front + cosf(a) * right;
    /* 与前后限位同一坐标：离盘是场地X减小。横向跟随不抵消退车。 */
    if (grab_retreat)
    {
        if (feed == 0 && grab_cmd_v == 0)
        {
            BaseMove_P2P(0, 0, 0);
            return;
        }
        vx = feed;
        vy = cosf(a) * right;
    }
    /* 原跟随输出是速度。用原4/s位置增益反算目标，先合并横移产生的X再裁剪。 */
    if (eye_front_valid)
    {
        float requested = pos.x + vx * .25f;
        float edge = EyeStation_GrabClampX(pos.x);
        if (FeedEnabled() && edge != pos.x)
        {
            requested = edge;
            vx = Limit(4.0f * (edge - pos.x), eye_base_feed_speed);
            GrabBlock(37, pos.x, edge);
        }
        float goal = EyeStation_GrabClampX(requested);
        if (goal != requested)
        {
            GrabBlock(37, requested, goal);
            vx = vx > 0 ? fmaxf(0, 4 * (goal - pos.x)) : fminf(0, 4 * (goal - pos.x));
        }
    }
    float body_x, body_y;
    Action_Localization_FieldVelocityToBody(vx, vy, &body_x, &body_y);
    float yaw_err = remainderf(0.0f - pos.yaw, 360.0f);
    uint32_t now = RTOS_Get_RealTime_Us();
    float dt = (uint32_t)(now - grab_yaw_us) * 1e-6f;
    if (!grab_yaw_us || dt > .1f)
        grab_yaw_rate = 0;
    else if (dt > 0)
        grab_yaw_rate += (remainderf(pos.yaw - grab_last_yaw, 360) - grab_yaw_rate * dt) / (.04f + dt);
    grab_yaw_us = now;
    grab_last_yaw = pos.yaw;
    /* 与横移专项模式3一致：按设定横移限速选低速/高速纠航增益，刹车时不切回低速组。 */
    float set_speed = fabsf(eye_grab_speed_v);
    float blend = fmaxf(0.0f, fminf(1.0f, (set_speed - 100.0f) / 100.0f));
    float yaw_p = eye_grab_yaw_p + blend * (eye_grab_yaw_p_high - eye_grab_yaw_p);
    float yaw_d = eye_grab_yaw_d + blend * (eye_grab_yaw_d_high - eye_grab_yaw_d);
    /* 右移实测偏顺时针，左移相反。只给横移多于前后的部分加前馈，纯前后不加。 */
    float lateral = body_x - Limit(body_x, fabsf(body_y));
    float ff = eye_grab_yaw_ff * Limit(lateral, 100.0f) / 235.0f;
    float wz = (yaw_p * yaw_err - yaw_d * grab_yaw_rate) * DEG2RAD + ff;
    /* 纠航和前馈共用额度。慢横移时不再用0.04兜底，避免一对轮速被抵消。
     * 纯前后可用少量纠航，平移停下时转速也为0。 */
    float share = fminf(1.0f, fmaxf(0, eye_grab_yaw_share));
    float cap = share * fabsf(body_x) / 235.0f;
    float front_cap = fminf(fabsf(eye_grab_yaw_floor), share * fabsf(body_y) / 235.0f);
    cap = fminf(fabsf(eye_grab_yaw_max), fmaxf(cap, front_cap));
    wz = eye_grab_yaw_enable ? Limit(wz, cap) : 0;
    grab_drive_active = 1;
    BaseMove_BackRight(-body_y, body_x, wz);
    grab_drive_active = 0;
}
static void GrabHoldBase(void)
{
    BaseMove_P2P(0, 0, 0);
    grab_tracking = 0;
    Loc_Pose pos = Loc_Get();
    if (!pos.valid)
        return;
    GrabPosition(pos);
    parked_x = pos.x;
    parked_y = pos.y;
}
/* 视觉暂时不可用时只保持当前伸缩/升降，绝不自动抬升、回位或重开任务。 */
static void GrabPause(void)
{
    retreat_speed = 0;
    Lift(arm_lift_now);
    ext_motor.Out_Angle = MotorNode_Get_Angle(&ext_motor);
    GrabHoldBase();
    grab_missed = 0;
    eye_stable = 0;
    track_stamp = 0;
    grab_cmd_u = grab_cmd_v = 0;
    last_count = eye_object.count;
}
static uint8_t MetricErrors(volatile EyeSetting *p)
{
    uint8_t visible = eye_station == 1 ? EyeLink_VisibleGrab(&eye_object) :
                      ((eye_station == 2 || eye_station == 4) && eye_step == 3) ?
                      EyeLink_VisiblePlace(&eye_object) : EyeLink_Visible(&eye_object);
    if (!visible)
    {
        eye_stable = 0;
        return 0;
    }
    /* 旧名du为Y向下误差、dv为X向右误差；线上XY不交换。
     * 原料高位和下探全程共用抓取目标。 */
    eye_du = p->target_u - eye_object.v;
    eye_dv = p->target_v - eye_object.u;
    return 1;
}
static uint8_t NewObservation(void)
{
    if (eye_object.count == last_count)
        return 0;
    last_count = eye_object.count;
    return 1;
}
static uint8_t InWindow(volatile EyeSetting *p)
{
    return fabsf(eye_du) <= p->window_u && fabsf(eye_dv) <= p->window_v;
}
static uint8_t TraySlotForColor(uint8_t color)
{
    uint8_t batch = (eye_active ? latched_batch : eye_batch) - 1;
    for (uint8_t i = 0; i < 3; i++)
        if (run_colors[batch][i] == color)
            return (uint8_t)(i + 1);
    return 0; /* 不是本轮任务色，不能误转1号槽。 */
}
static void Slot(void)
{
    eye_slot = eye_item + 1;
    uint8_t batch = eye_batch - 1;
    eye_label = run_colors[batch][eye_item]; /* 当前动作颜色；35线上标签另用eye_slot。 */
    eye_ring = run_rings[batch][eye_item];
    if (eye_station == 5)
    {
        eye_ring = eye_item + 1;
        eye_slot = TraySlotForColor(storage_color[eye_item]);
        eye_label = storage_color[eye_item]; /* 码垛同样按颜色匹配视觉 */
    }
    Tray_Move_Abs(eye_slot == 1 ? tray_id1_deg : eye_slot == 2 ? tray_id2_deg : tray_id3_deg);
}
static void NewItem(void)
{
    back_open_sent = 0;
    Slot();
    if (eye_station == 1) EyeVerify_Cancel();
    EyeLink_Task(eye_station == 1   ? 1
                 : eye_station == 3 ? 3
                 : eye_station == 5 ? 4
                                    : 2,
                 eye_station == 2 || eye_station == 4 ? eye_ring : eye_slot, 1);
    last_good = RTOS_Get_RealTime_Us();
    track_stamp = 0;
    arm_holding = 0;
}
static void ItemComplete(uint8_t success)
{
    if (success)
    {
        eye_done++;
        eye_complete_count++;
        Vision_Comm_Send_Response(VISION_COMM_RESPONSE_CRANE_DONE);
        if (eye_station == 1)
            Screen_ReportGrabSuccess();
        if (eye_station == 2 || eye_station == 4 || eye_station == 5)
            Screen_ReportPlaceSuccess();
    }
    else
        eye_missing |= (uint8_t)(1U << eye_item);
    eye_item++;
    if (eye_item < 3)
    {
        NewItem();
        return;
    }
    uint8_t next = eye_station == 2 && eye_auto_back;
    eye_active = 0;
    act_kind = 0;
    EyeLink_Task(0, 0, 1);
    BaseMove_P2P(0, 0, 0);
    if (next)
    {
        eye_station = 3;
        eye_cmd = 1;
    }
}

/* 新指令集：type1/3存料槽，type4取料槽，type2地面环，type6圆心。
 * 颜色由任务码查出；接收帧只解释身份，不提前转盘或推进Case。 */
uint8_t EyeStation_ResolveObservation(uint8_t type, uint8_t label, volatile uint8_t *color,
                                     volatile uint8_t *slot, volatile uint8_t *ring)
{
    *color = *slot = *ring = 0;
    if (type == 6)
        return label == 0;
    uint8_t batch_number = eye_active ? latched_batch : eye_batch;
    if (!eye_task_valid || batch_number < 1 || batch_number > 2)
        return 0;
    uint8_t batch = batch_number - 1;
    for (uint8_t i = 0; i < 3; i++)
    {
        uint8_t c = eye_active ? run_colors[batch][i] : eye_colors[batch][i];
        uint8_t r = eye_active ? run_rings[batch][i] : eye_rings[batch][i];
        /* 码垛识别的是首批底块；取料槽仍查当前批次。 */
        if (type == 4)
            for (uint8_t j = 0; j < 3; j++)
                if ((eye_active ? run_colors[0][j] : eye_colors[0][j]) == c)
                    r = eye_active ? run_rings[0][j] : eye_rings[0][j];
        if ((type == 2 && r == label) || (type != 2 && i + 1 == label))
        {
            *color = c;
            *slot = i + 1;
            *ring = r;
            return 1;
        }
    }
    return 0;
}
static void Fail(uint8_t error)
{
    eye_error = error;
    ArmPreset_Cancel();
    BaseMove_P2P(0, 0, 0);
    Enter(251);
    eye_wait = error;
}
/* 机构故障在运行时停车锁定，在启动时直接拒绝。两处都保留首个异常轴和帧龄。
 * 65~67反馈超时，75~77缺帧，85~87未置零。 */
static void ArmFault(uint8_t running)
{
    uint8_t failed_step = running ? eye_step : 0;
    uint8_t code = 50U + 10U * arm_bad_reason + arm_bad_id;
    float age_ms = arm_bad_age_ms;
    if (running)
        Fail(20);
    else
        eye_error = 20;
    GrabBlock(code, age_ms, failed_step);
}
void EyeStation_Stop(void)
{
    route_work_valid = 0;
    place_reference_valid = back_find_reference = 0;
    EyeVerify_Cancel();
    verify_next_us = 0;
    eye_cmd = 0;
    eye_paused = 0;
    eye_hold_case = 0;
    eye_home_done = 0;
    if (eye_active)
    {
        ArmPreset_Cancel();
        eye_error = 30;
        Enter(250);
        EyeLink_Task(0, 0, 1);
    }
    BaseMove_P2P(0, 0, 0);
}
void EyeStation_Pause(void)
{
    if (!eye_active)
        return;
    eye_paused = 1;
    if (eye_station == 1) EyeVerify_Cancel();
    back_track_ready = align_prev_valid = 0;
    EyeLink_Observe(0);
    place_yaw_count = 0;
    align_cmd_x = align_cmd_y = 0;
    eye_stable = 0;
    if (eye_station == 1 && eye_step >= 1 && eye_step <= 3)
    {
        GrabPause();
        last_count = eye_object.count;
    }
    BaseMove_P2P(0, 0, 0);
    ArmMotor_Hold();
}
void EyeStation_Resume(void)
{
    if (eye_active && eye_paused)
    {
        if (eye_station == 3 && eye_step == 1)
            EyeLink_Observe(1);
        last_count = align_count = eye_object.count;
        if ((eye_station == 2 || eye_station == 4) && eye_step == 3)
        {
            PlaceResetControl();
            place_lost_state = 0;
        }
        eye_paused = 0;
    }
}
uint8_t EyeStation_Owns(void)
{
    return eye_active || eye_cmd != 0 || eye_test_active || eye_test_cmd != 0;
}

/* 原料区以本次进站位置为基准。搜索移动车身也不能重置前移预算。 */
uint8_t EyeStation_GrabBaseAllowed(float x, float y)
{
    Loc_Pose pos = Loc_Get();
    if (!pos.valid)
        return 0;
    float a = home_yaw * DEG2RAD;
    float side = -sinf(a) * (x - home_x) + cosf(a) * (y - home_y);
    if (fabsf(side) > eye_grab_lateral_max)
        return 0;
    if (!FeedEnabled())
        return fabsf(x - pos.x) < 0.01f;
    return x <= home_x + fminf(forward_limit, eye_grab_forward_max) &&
           x >= home_x - fminf(reverse_limit, eye_grab_back_max);
}

/* 只在新图上求导。 */
static float GrabPD(float error, float rate, float kp, float kd, float speed)
{
    return Limit(error * kp + rate * kd, speed);
}
static float GrabSideGoal(float error, float rate)
{
    /* 高位用入窗宽度，低位用独立闭爪宽度，不能用5mm死区挡住3mm闭爪。 */
    float window = eye_step == 3 ? eye_grab_close_x : eye_grab.window_v;
    if (fabsf(error) <= window)
        return 0;
    float raw = GrabPD(error, rate, eye_grab_kp_v, eye_grab_kd_v, eye_grab_speed_v);
    /* 当前目标在窗口右侧时，不执行过大的D产生的反向目标；继续制动即可。 */
    if (raw * error < 0) raw = 0;
    if (eye_step == 3) return Limit(raw, eye_grab_speed_v); /* 低位窗外用完整PD，不平方衰减。 */
    float boost = eye_grab_side_boost;
    if (!(boost > 1.0f && boost <= 3.0f))
        return raw;
    float distance = fabsf(error);
    window = fmaxf(0.0f, window);
    float weight = fminf(1.0f, distance / fmaxf(1.0f, window));
    float extra = (boost - 1.0f) * eye_grab_kp_v * Limit(error, window + 3.0f);
    return Limit((raw + extra) * weight * weight, eye_grab_speed_v);
}
/* 高位三张有效图中两张入窗；当前图必须入窗才放行，单帧漏检仍沿用原容忍。 */
static void GrabStable(void)
{
    if (grab_retreat || (eye_grab_min_ext > 0 && arm_ext_now < eye_grab_min_ext) ||
        fabsf(arm_lift_now - eye_grab.observe_lift) > eye_grab_lift_dead)
    {
        eye_stable = 0;
        grab_window_miss = 0;
        if (grab_retreat || (eye_grab_min_ext > 0 && arm_ext_now < eye_grab_min_ext))
            GrabBlock(45, arm_ext_now, eye_grab_min_ext);
        else GrabBlock(60, arm_lift_now, eye_grab.observe_lift);
        return;
    }
    if (!InWindow(&eye_grab))
    {
        GrabBlock(fabsf(eye_dv) > eye_grab.window_v ? 61 : 62,
                  fabsf(eye_dv) > eye_grab.window_v ? eye_dv : eye_du,
                  fabsf(eye_dv) > eye_grab.window_v ? eye_grab.window_v : eye_grab.window_u);
        if (eye_stable == 1 && !grab_window_miss)
            grab_window_miss = 1;
        else
        {
            eye_stable = 0;
            grab_window_miss = 0;
        }
        return;
    }
    /* 首次入窗后最多容忍中间一张出窗；第二张入窗到来即可下降。 */
    if (eye_stable == 0) grab_window_miss = 0;
    if (eye_stable < 2)
        eye_stable++;
    GrabBlock(38, eye_stable, 2);
}
/* G1 只在高位补伸。按实测退车量等量伸出，不能靠发出过退车指令就放行。
 * arm_ext_now 是从机构收回零点算的绝对伸出，跟底盘进站X不是同一个量。 */
static uint8_t GrabMinReach(float minimum)
{
    if (minimum <= 0 || (!grab_retreat && arm_ext_now >= minimum && minimum <= eye_ext_max))
    {
        grab_retreat = 0;
        retreat_speed = 0;
        return 0;
    }
    Loc_Pose pos = Loc_Get();
    eye_stable = 0;
    grab_feed = grab_cmd_u = 0;
    grab_ext_goal = arm_ext_now;
    if (!grab_retreat)
    {
        retreat_x = pos.x;
        retreat_ext = arm_ext_now;
        grab_retreat = 1;
    }
    float backed = fmaxf(0, retreat_x - pos.x);
    float need = fmaxf(0, minimum - retreat_ext);
    if (pos.valid && minimum <= eye_ext_max && arm_ext_now >= minimum &&
        backed >= need - fminf(1.0f, 0.1f * need))
    {
        /* 本周期仍清计数，下一张新图开始重新确认。 */
        grab_retreat = 0;
        retreat_speed = 0;
        return 0;
    }

    /* 不允许借补伸绕过前后开关、后限或机构限位。 */
    float rear = home_x - fminf(reverse_limit, eye_grab_back_max);
    float room = pos.x - rear;
    if (!pos.valid || !eye_front_valid || !FeedEnabled() || !AtLift(eye_grab.observe_lift) ||
        minimum > eye_ext_max || room <= 0.5f)
    {
        retreat_speed = grab_cmd_v = 0;
        ext_motor.Out_Angle = MotorNode_Get_Angle(&ext_motor);
        if (minimum > eye_ext_max) GrabBlock(48, minimum, eye_ext_max);
        else if (!eye_front_valid || !FeedEnabled()) GrabBlock(47, arm_ext_now, minimum);
        else if (room <= 0.5f) GrabBlock(46, arm_ext_now, minimum);
        else GrabBlock(45, arm_ext_now, minimum);
        return 1;
    }

    /* 目标留1mm给伸缩跟踪误差。退车和伸出互相等待，任何一侧卡住都不继续拉开。 */
    float target = fminf(eye_ext_max, minimum + 1.0f);
    float lead = eye_grab.max_step_mm;
    float speed = fminf(eye_grab_speed_u, eye_base_feed_speed);
    float remaining = fminf(room, target - retreat_ext - backed);
    /* 伸缩跟不上才降速，不能把每步允许的毫米数当成速度上限。 */
    float lag = fmaxf(0, retreat_ext + backed - arm_ext_now);
    float scale = lead > 0 ? fmaxf(0, 1.0f - lag / lead) : 0;
    retreat_speed = Slew(retreat_speed, speed, eye_grab_accel_u, grab_dt);
    grab_feed = -fminf(retreat_speed * scale, 8.0f * fmaxf(0, remaining));
    grab_ext_goal = fminf(target, retreat_ext + backed - grab_feed * grab_dt);
    grab_ext_goal = fmaxf(arm_ext_now, fminf(grab_ext_goal, arm_ext_now + lead));
    grab_ext_goal = fmaxf(eye_ext_min, fminf(eye_ext_max, grab_ext_goal));
    ext_motor.Out_Angle = arm_ext_zero + grab_ext_goal / ext_k * ext_dir;
    GrabBlock(45, arm_ext_now, minimum);
    return 1;
}

/* Y优先用伸缩。开关关闭时只动伸缩；开启后底盘分担，实测到端点再补剩余速度。
 * grab_feed>0为朝转盘（伸出方向），由BaseGoal按eye_grab_feed_dir换成车体前后。 */
static void GrabExtension(void)
{
    float minimum = eye_grab_min_ext;
    if (eye_step != 3 && GrabMinReach(minimum))
        return;
    /* 已达标时，往回收最多收到本件最低伸出，再近由底盘退。 */
    float lower = minimum > 0 ? fmaxf(eye_ext_min, minimum) : eye_ext_min;
    float rate = grab_cmd_u;
    uint8_t at_end = (rate > 0 && arm_ext_now >= eye_ext_max - eye_ext_margin) ||
                     (rate < 0 && arm_ext_now <= lower + eye_ext_margin);
    grab_feed = 0;
    if (FeedEnabled() && rate * eye_du > 0)
    {
        float part = at_end ? 1.0f : 1.0f - eye_grab_ext_share;
        grab_feed = Limit(rate * part, eye_base_feed_speed);
        if (!at_end)
            rate -= grab_feed;
        if (at_end)
        {
            GrabBlock(36, grab_feed, eye_base_feed_speed);
            if (minimum > 0 && rate < 0)
            {
                rate = 0;
                if (Loc_Get().x <= home_x - reverse_limit + 0.5f)
                {
                    grab_feed = 0;
                    GrabBlock(46, arm_ext_now, minimum);
                }
            }
        }
    }
    else if (at_end && !InWindow(&eye_grab))
        GrabBlock(41, arm_ext_now, rate > 0 ? eye_ext_max : lower);

    /* 实测越过旧目标或方向变化时，从当前位置接续，不能先往反方向拉。 */
    if ((grab_ext_goal - arm_ext_now) * rate <= 0)
        grab_ext_goal = arm_ext_now;
    grab_ext_goal += rate * grab_dt;
    grab_ext_goal = arm_ext_now + Limit(grab_ext_goal - arm_ext_now, eye_grab.max_step_mm);
    grab_ext_goal = fmaxf(lower, fminf(eye_ext_max, grab_ext_goal));
    ext_motor.Out_Angle = arm_ext_zero + grab_ext_goal / ext_k * ext_dir;
}

/* 仅容忍本件一次明确的不可见。相同帧的5ms轮询不重复计数。
 * 记住上张有效图及稳定进度，停平移、伸缩和下降。绝不拿丢失帧推进。 */
static uint8_t GrabSingleMiss(void)
{
    if (!grab_tracking || eye_object.job != eye_job || (eye_object.flags & 1U) ||
        (uint32_t)(RTOS_Get_RealTime_Us() - track_stamp) >
            (eye_step == 3 ? eye_frame_ms : fmaxf(eye_frame_ms, eye_grab_confirm_ms)) * 1000)
        return 0;
    if (grab_missed)
        return eye_object.count == last_count;
    if (eye_object.count - last_count != 1U)
        return 0;
    last_count = eye_object.count;
    grab_missed = 1;
    return 1;
}
static void GrabWaitImage(void)
{
    retreat_speed = 0;
    eye_wait = 105;
    if (!GrabSingleMiss())
    {
        if (!EyeLink_VisibleGrab(&eye_object))
            GrabVisionBlock(&eye_object, 0);
        GrabPause();
        (void)GrabRecoverX();
        return;
    }
    if (!GrabRecoverX())
        BaseMove_P2P(0, 0, 0);
    Lift(arm_lift_now);
    ext_motor.Out_Angle = MotorNode_Get_Angle(&ext_motor);
    grab_ext_goal = arm_ext_now;
    grab_cmd_u = grab_cmd_v = grab_feed = 0;
    grab_tick = RTOS_Get_RealTime_Us();
    GrabBlock(44, eye_stable, 2);
}

/* G1高位/G3低位跟随；新图更新PD，控制周期连续限加速度。 */
static uint8_t GrabTrack(void)
{
    /* MetricErrors遇到无效帧会清计数，单帧漏检先交给GrabWaitImage。 */
    if (!EyeLink_VisibleGrab(&eye_object) || !MetricErrors(&eye_grab))
        return 0;
    uint32_t now = RTOS_Get_RealTime_Us();
    uint8_t fresh = NewObservation();
    if (eye_step == 3)
    {
        float span = eye_grab.contact_lift - eye_grab.observe_lift;
        float blend = fabsf(span) > .001f ? (arm_lift_now - eye_grab.observe_lift) / span : 1;
        blend = fmaxf(0, fminf(1, blend));
        if (fabsf(arm_lift_now - eye_grab.contact_lift) <= eye_grab_lift_dead) blend = 1;
        eye_du = eye_grab.target_u + blend * (eye_grab_low_y - eye_grab.target_u) - eye_object.v;
        eye_dv = eye_grab.target_v + blend * (eye_grab_low_x - eye_grab.target_v) - eye_object.u;
    }
    if (!fresh && !grab_tracking)
    {
        GrabBlock(26, 0, 0);
        return 0;
    }
    if (fresh)
    {
        uint32_t gap = eye_object.received_us - track_stamp;
        uint8_t keep_confirm = eye_step != 3 && grab_tracking && grab_missed == 1 && gap &&
                               gap <= fmaxf(eye_frame_ms, eye_grab_confirm_ms) * 1000;
        if (!grab_tracking || !gap || gap > eye_frame_ms * 1000)
        {
            grab_have_rate = 0;
            grab_rate_u = grab_rate_v = 0;
            grab_cmd_u = grab_cmd_v = 0;
            grab_ext_goal = arm_ext_now;
            grab_tick = now - 5000U;
            if (!keep_confirm)
            {
                eye_stable = 0;
                grab_window_miss = 0;
            }
        }
        else
        {
            grab_have_rate = 1;
            float dt = fmaxf(0.001f, gap * 1e-6f);
            grab_rate_u = 0.5f * (grab_rate_u + (eye_du - grab_prev_du) / dt);
            grab_rate_v = 0.5f * (grab_rate_v + (eye_dv - grab_prev_dv) / dt);
        }
        grab_missed = 0;
        grab_tracking = 1;
        track_stamp = eye_object.received_us;
        grab_prev_du = eye_du;
        grab_prev_dv = eye_dv;
        grab_goal_u = GrabPD(eye_du, grab_rate_u, eye_grab_kp_u, eye_grab_kd_u, eye_grab_speed_u);
        grab_goal_v = GrabSideGoal(eye_dv, grab_rate_v);
        GrabBlock(31, eye_dv, eye_du);
        if (eye_step != 3) GrabStable();
    }
    /* 双轴入各自窗口就立即停修，不再由Y轴继续追中心或让旧速度缓慢拖行。 */
    float window_x = eye_step == 3 ? eye_grab_close_x : eye_grab.window_v;
    float window_y = eye_step == 3 ? eye_grab_close_y : eye_grab.window_u;
    if (fabsf(eye_dv) <= window_x)
        grab_goal_v = grab_cmd_v = 0;
    if (fabsf(eye_du) <= window_y)
    {
        grab_goal_u = grab_cmd_u = grab_feed = 0;
        grab_ext_goal = arm_ext_now;
    }
    grab_dt = fminf(0.020f, (uint32_t)(now - grab_tick) * 1e-6f);
    grab_tick = now;
    grab_cmd_u = Slew(grab_cmd_u, grab_goal_u, eye_grab_accel_u, grab_dt);
    grab_cmd_v = Slew(grab_cmd_v, grab_goal_v, eye_grab_accel_v, grab_dt);
    GrabExtension();
    return 1;
}
void EyeStation_Grab(void)
{
    volatile EyeSetting *p = &eye_grab;
    eye_wait = 0;
    /* 复核完成后，等待下一件的真实任务观测，旧job不能再次抓取。 */
    if (eye_verify_enable && verify_next_us)
    {
        if (eye_object.count && eye_object.job == eye_job)
        {
            verify_next_us = 0;
            if (eye_error == 44) eye_error = 0;
        }
        else if ((uint32_t)(RTOS_Get_RealTime_Us() - verify_next_us) >= 3000000U)
        {
            BaseMove_P2P(0, 0, 0);
            ArmMotor_Hold();
            eye_error = 44;
            eye_wait = 116;
            return;
        }
    }
    if (eye_step < 1 || eye_step > 3) GrabBlock(0, 0, 0);
    if (!HomeStep(p))
    {
        eye_wait = 100;
        return;
    }
    ArmPose view = Pose(arm_work_yaw, p->observe_ext, p->observe_lift);
    switch (eye_step)
    {
    case 0: /* G0观察位：复核失败也回此处，先转回工作角再等本件新图。 */
        eye_wait = eye_verify_state == 3 ? 117 : 101;
        GrabHoldBase();
        if (!ViewReady(view, p->safe_lift))
            break;
        if (!PrepOpen())
            break;
        if (ArmPose_At(view))
            Enter(1);
        break;
    case 1: /* 高位三张有效图内两次入窗且当前入窗即下降，不要求静止/yaw。 */
    case 2: /* G2旧步号兼容，与G1相同。 */
        eye_wait = 112;
        if (!GrabTrack())
        {
            GrabWaitImage();
            return;
        }
        Lift(p->observe_lift);
        if (eye_stable < 2 && GrabRecoverX())
        {
            eye_stable = 0;
            return;
        }
        if (eye_stable >= 2 && InWindow(p) && !grab_retreat &&
            (eye_grab_min_ext <= 0 || arm_ext_now >= eye_grab_min_ext))
        {
            grab_drop_min = eye_grab_min_ext;
            drop_lift = arm_lift_now;
            drop_tick = RTOS_Get_RealTime_Us();
            Enter(3); /* 保留XY跟随历史，下一周期开始按实际高度切换目标。 */
        }
        break;
    case 3: /* 下降同步跟随，高度到位且当前有效新图入窗即闭爪。 */
    {
        uint32_t now = RTOS_Get_RealTime_Us();
        float dt = fminf(.020f, (uint32_t)(now - drop_tick) * 1e-6f);
        drop_tick = now;
        eye_wait = 107;
        uint8_t visible = GrabTrack();
        if (!visible)
        {
            BaseMove_P2P(0, 0, 0);
            ext_motor.Out_Angle = MotorNode_Get_Angle(&ext_motor);
            grab_ext_goal = arm_ext_now;
            grab_cmd_u = grab_cmd_v = grab_feed = 0;
            drop_lift = arm_lift_now;
            Lift(drop_lift);
            GrabVisionBlock(&eye_object, 0);
            return; /* 停XY和下降，不抬回观察位；下一张有效图直接续跟。 */
        }
        if (grab_drop_min > 0 && arm_ext_now < grab_drop_min - fmaxf(0, eye_ext_margin))
        {
            drop_lift = arm_lift_now;
            Lift(drop_lift);
            GrabBlock(49, arm_ext_now, grab_drop_min);
            if (visible) BaseGoal();
            return;
        }
        drop_lift = Slew(drop_lift, p->contact_lift, eye_grab_drop_speed, dt);
        Lift(drop_lift);
        if (fabsf(arm_lift_now - p->contact_lift) > eye_grab_lift_dead)
            GrabBlock(27, fabsf(arm_lift_now - p->contact_lift), eye_grab_lift_dead);
        else if (visible)
        {
            /* 当前可见且未过期的帧即可，不要求图像到达恰逢高度到位的周期。 */
            float dx = eye_grab_low_x - eye_object.u;
            float dy = eye_grab_low_y - eye_object.v;
            if (fabsf(dx) <= eye_grab_close_x && fabsf(dy) <= eye_grab_close_y)
            {
                lock_ext = fmaxf(eye_ext_min, fminf(eye_ext_max, arm_ext_now));
                GrabHoldBase();
                ext_motor.Out_Angle = arm_ext_zero + lock_ext / ext_k * ext_dir;
                Lift(p->contact_lift);
                Claw_Move_Abs(eye_close_deg);
                close_started = now;
                Enter(5);
                break;
            }
            GrabBlock(fabsf(dx) > eye_grab_close_x ? 61 : 62,
                      fabsf(dx) > eye_grab_close_x ? dx : dy,
                      fabsf(dx) > eye_grab_close_x ? eye_grab_close_x : eye_grab_close_y);
        }
        if (!visible) GrabVisionBlock(&eye_object, 0);
        break;
    }
    case 4: /* G4保留：任何路径回到抓取都先回G1重新跟随。 */
        Enter(1);
        break;
    case 5: /* G5夹紧保持：闭合后机构保持，不再跟随 */
        eye_wait = 109;
        GrabHoldBase();
        ext_motor.Out_Angle = arm_ext_zero+lock_ext / ext_k * ext_dir;
        if (!arm_holding)
        {
            if ((uint32_t)(RTOS_Get_RealTime_Us() - close_started) <
                    eye_claw_close_ms * 1000 ||
                fabsf(claw_servo.Servo_angle - claw_tar) > 1)
                break;
            arm_holding = 1;
        }
        Enter(6);
        break;
    case 6: /* G6抬到最高位，再去放料。 */
        eye_wait = 111;
        GrabHoldBase();
        Lift(p->safe_lift);
        if (AtLift(p->safe_lift))
        {
            ArmPreset_Start(eye_tray_pose, 0, p->safe_lift, 1);
            Enter(7);
        }
        break;
    case 7: /* G7车盘处放下，本件释放完成后再推进。 */
        eye_wait = 110;
        GrabHoldBase();
        if (ArmPreset_Update())
            Enter(eye_item == 2 ? 10 : eye_verify_enable ? 11 : 8);
        break;
    case 10: /* 第三件已释放：先收空爪20度避碰，再抬最高，最后开140度。 */
        eye_wait = 113;
        GrabHoldBase();
        /* G7已在放料高度开20度并等完last_clear_ms，这里不再重复计时。 */
        if (fabsf(claw_servo.Servo_angle - eye_grab_last_clear_deg) > 1)
            break;
        Lift(eye_lift_min);
        if (AtLift(eye_lift_min))
        {
            Claw_Move_Abs(eye_release_deg);
            Enter(eye_verify_enable ? 11 : 8);
        }
        break;
    case 11: /* 槽内物块已释放，空爪移到车盘复核观察位。 */
        GrabHoldBase();
        eye_wait = 114;
        if (!transit_started)
        {
            eye_verify_pose.yaw = arm_yaw_now;
            ArmTransit_Start(eye_verify_pose, eye_lift_min);
            transit_started = 1;
        }
        if (ArmTransit_Update() && ArmPose_At(eye_verify_pose) &&
            fabsf(tray_servo.Servo_angle - tray_tar) <= 1)
        {
            EyeVerify_Begin(latched_batch, eye_item + 1, eye_slot,
                            run_colors[latched_batch - 1][eye_item]);
            Enter(12);
        }
        break;
    case 12: /* 匹配的0x37失败后自动重抓本件；超时仍保持，不能当成抓空。 */
        GrabHoldBase();
        eye_wait = 115;
        if (!ArmMotor_Ready() || fabsf(arm_yaw_now - eye_verify_pose.yaw) > .6f ||
            fabsf(arm_ext_now - eye_verify_pose.ext) > 1.5f ||
            fabsf(arm_lift_now - eye_verify_pose.lift) > 1.5f ||
            fabsf(tray_servo.Servo_angle - tray_tar) > 1)
        {
            EyeVerify_Cancel();
            eye_error = 43;
            break;
        }
        if (eye_verify_cmd == 1)
        {
            eye_verify_cmd = 0;
            eye_error = 0;
            EyeVerify_Begin(latched_batch, eye_item + 1, eye_slot,
                            run_colors[latched_batch - 1][eye_item]);
        }
        EyeVerify_Update(RTOS_Get_RealTime_Us());
        if (eye_verify_state == 2)
        {
            eye_error = 0;
            Enter(8);
        }
        else if (eye_verify_state == 3 && eye_verify_result != 255)
        {
            /* 保留失败记录；不发43、不建新任务、不重记进站点和前后限。 */
            eye_error = 0;
            eye_verify_cmd = 0;
            verify_next_us = 0;
            track_stamp = 0;
            arm_holding = 0;
            Enter(0); /* G0先安全回工作观察位，G1只接受回位后的新物块帧。 */
        }
        else if (eye_verify_state != 1)
            eye_error = eye_verify_state == 4 ? 42 : 41;
        break;
    case 8:
        GrabHoldBase();
        if (eye_verify_enable && eye_verify_state != 2)
        {
            Enter(11);
            break;
        }
        verify_next_us = eye_verify_enable && eye_item < 2 ? RTOS_Get_RealTime_Us() : 0;
        ItemComplete(1);
        if (eye_active)
            Enter(0);
        break;
    case 9: /* 旧步号兼容：原位等有效物块后回G1重新跟随。 */
        eye_wait = 105;
        GrabPause();
        if (EyeLink_VisibleGrab(&eye_object) && NewObservation())
        {
            Enter(1);
        }
        return;
    }
    if (eye_active && eye_step >= 1 && eye_step <= 3 && EyeLink_VisibleGrab(&eye_object))
        BaseGoal();

}

/* B0~B6：横向修云台、纵向修伸缩，再复核两轴。位置和窗口参数见eye_back。 */
/* 在逼近高度使用当前新观测；X向右修云台，Y向下修伸缩。
 * 每帧只修正一次，不在5ms循环里重复累加同一帧误差。 */
/* 抓回B1、放置P3、码垛S2共用：目标按实际反馈计算，不在尚未到达的旧目标上反复累加。
 * 新图只刷新目标和稳定帧；图与图之间每5ms继续平滑输出。
 * X只修云台、Y只修伸缩；各自进入窗口后停止该轴视觉修正。 */
static float ApproachStep(float delta, float *rate, float speed, float accel, float dt, float alpha)
{
    float desired = Limit(delta * alpha / dt, fabsf(speed));
    *rate = Limit(Slew(*rate, desired, accel, dt), fabsf(speed));
    if (*rate * delta <= 0)
    {
        *rate = 0;
        return 0;
    }
    return Limit(*rate * dt, fabsf(delta));
}
static uint8_t TrackBack(volatile EyeSetting *p)
{
    /* 分开调参，调放置、码垛不再改动抓回。暂存放置沿用放置PD。 */
    uint8_t stack = eye_station == 5;
    uint8_t place = eye_station == 2 || eye_station == 4;
#define TRACK_PARAM(name) (stack ? eye_stack_##name : place ? eye_place_##name : eye_back_##name)
#define TRACK_OUTPUT(name) (stack ? &eye_stack_##name : place ? &eye_place_##name : &eye_back_##name)
    volatile float *goal_yaw = TRACK_OUTPUT(goal_yaw);
    volatile float *goal_ext = TRACK_OUTPUT(goal_ext);
    volatile float *cmd_yaw = TRACK_OUTPUT(cmd_yaw);
    volatile float *cmd_ext = TRACK_OUTPUT(cmd_ext);
#undef TRACK_OUTPUT
    if (!MetricErrors(p))
    {
        back_track_ready = 0;
        GrabVisionBlock(&eye_object, 0);
        return 0;
    }
    uint32_t now = RTOS_Get_RealTime_Us();
    if (!back_track_ready)
    {
        *cmd_yaw = *goal_yaw = arm_yaw_now;
        *cmd_ext = *goal_ext = arm_ext_now;
        back_yaw_rate = back_ext_rate = 0;
        back_track_us = now;
        back_observation_us = eye_object.received_us;
        back_track_ready = 1;
        back_prev_du = eye_du; back_prev_dv = eye_dv;
    }
    if (NewObservation())
    {
        float frame_dt = fmaxf((float)(eye_object.received_us - back_observation_us) * 1e-6f, 0.02f);
        float ddu = (eye_du - back_prev_du) / frame_dt;
        float ddv = (eye_dv - back_prev_dv) / frame_dt;
        float yaw_step = fabsf(eye_dv) <= p->window_v ? 0 :
            Limit(TRACK_PARAM(kp_u) * eye_dv + TRACK_PARAM(kd_u) * ddv, p->max_step_deg);
        float ext_step = fabsf(eye_du) <= p->window_u ? 0 :
            Limit(TRACK_PARAM(kp_v) * eye_du + TRACK_PARAM(kd_v) * ddu, p->max_step_mm);
        back_prev_du = eye_du; back_prev_dv = eye_dv;
        back_observation_us = eye_object.received_us;
        *goal_yaw = arm_yaw_now + yaw_step;
        *goal_ext = fmaxf(eye_ext_min, fminf(eye_ext_max, arm_ext_now + ext_step));
        eye_stable = InWindow(p) ? eye_stable + 1 : 0;
        uint8_t frames = eye_station == 3 ? eye_back_min_frames : eye_min_frames;
        if (eye_stable > frames) eye_stable = frames;
        GrabBlock(31, eye_dv, eye_du);
    }
    float dt = fminf(0.02f, (uint32_t)(now - back_track_us) * 1e-6f);
    back_track_us = now;
    if (dt > 0)
    {
        float alpha = dt / (fmaxf(0, TRACK_PARAM(smooth_ms)) * 0.001f + dt);
        *cmd_yaw += ApproachStep(*goal_yaw - *cmd_yaw, &back_yaw_rate,
                                 TRACK_PARAM(yaw_speed), TRACK_PARAM(accel_yaw), dt, alpha);
        *cmd_ext += ApproachStep(*goal_ext - *cmd_ext, &back_ext_rate,
                                 TRACK_PARAM(ext_speed), TRACK_PARAM(accel_ext), dt, alpha);
        *cmd_ext = fmaxf(eye_ext_min, fminf(eye_ext_max, *cmd_ext));
        /* B1视觉修正同样不能在收紧时继续向侧面转。伸出不足先补到转向净空，
         * 保持实测角，清掉旧帧计数；侧环84.27只用于下降，不挪底盘补偿。 */
        if (p == &eye_back && (EyeBack_WideTurn(*goal_yaw) || EyeBack_WideTurn(*cmd_yaw) ||
                               EyeBack_WideTurn(arm_yaw_now)))
        {
            if (*cmd_ext < eye_back_turn_min_ext_mm)
            {
                *cmd_ext = eye_back_turn_min_ext_mm;
                back_ext_rate = 0;
            }
            if (!EyeBack_TurnReady())
            {
                *cmd_yaw = arm_yaw_now;
                back_yaw_rate = 0;
                eye_stable = 0;
                *cmd_ext = fmaxf(*cmd_ext, fminf(eye_ext_max, eye_back_turn_min_ext_mm + 2.0f));
            }
        }
        Gimbal_Move_Abs(*cmd_yaw);
        ext_motor.Out_Angle = arm_ext_zero + *cmd_ext / ext_k * ext_dir;
    }
#undef TRACK_PARAM
    last_good = now;
    return 1;
}
static uint8_t TrackArm(volatile EyeSetting *p)
{
    return TrackBack(p); /* 抓回、放置与码垛使用同一套方向、实际角基准、限速和平滑。 */
}
/* 抓回参数：safe_lift最高位，ring_ext为各环开始看料的伸出，
 * approach_lift开始看料，contact_lift实际闭爪高度；作业角用arm_work_yaw。
 * target_u/contact_u是相机Y，target_v/contact_v是相机X，单位都为mm。 */
static uint8_t BackPoseAt(ArmPose p)
{
    /* 抓回只按位置到位判定，不把电机速度作为卡死条件。 */
    return ArmMotor_Ready() &&
           fabsf(p.yaw - arm_yaw_now) < 0.6f &&
           fabsf(p.ext - arm_ext_now) < 1.5f &&
           fabsf(p.lift - arm_lift_now) < 1.5f;
}
static uint8_t BackLiftAt(float lift)
{
    return ArmMotor_Ready() && fabsf(arm_lift_now - lift) < 1.5f;
}

/* B7底盘对中时保持进站航向。 */
static float BackHoldYaw(const Loc_Pose *pos)
{
    float yaw_err = remainderf(home_yaw - pos->yaw, 360.0f);
    AlignYawRate(*pos);
    if (fabsf(yaw_err) <= eye_align_yaw_dead) return 0;
    return Limit((2.0f * yaw_err - eye_align_yaw_kd * align_yaw_rate) * DEG2RAD, 0.7f);
}
/* 任务码中物理2号环的槽位就是视觉type3的label。 */
static uint8_t BackMiddleLabel(void)
{
    uint8_t batch = (eye_batch >= 1 && eye_batch <= 2) ? (uint8_t)(eye_batch - 1) : 0;
    for (uint8_t i = 0; i < 3; i++)
        if (run_rings[batch][i] == 2) return (uint8_t)(i + 1);
    return 2;
}
/* 抓回相对正对角向两侧转。云台能不能转、夹爪能不能下探是两件事。 */
uint8_t EyeBack_WideTurn(float yaw)
{
    return fabsf(remainderf(yaw - arm_work_yaw, 360.0f)) >= eye_back_side_deg;
}
uint8_t EyeBack_TurnReady(void)
{
    if (ArmMotor_Ready() && arm_ext_now >= eye_back_turn_min_ext_mm)
    {
        if (eye_block == 130)
            GrabBlock(0, 0, 0);
        return 1;
    }
    GrabBlock(130, arm_ext_now, eye_back_turn_min_ext_mm);
    return 0;
}
static float BackLowerMin(uint8_t ring)
{
    return ring == 2 ? eye_back_center_min_ext_mm : eye_back_min_ext_mm;
}
uint8_t EyeBack_DescentCheck(uint8_t ring, float yaw, float ext)
{
    float min_ext = BackLowerMin(ring);
    const float floor_mm = ring == 2 ? 20.0f : 84.27f;
    if (ring < 1 || ring > 3 || !isfinite(yaw) || !isfinite(ext) ||
        !(min_ext >= floor_mm && min_ext <= eye_ext_max))
        return 128;
    return ext < min_ext ? 129 : 0;
}
/* B7按2号环，B0~B4按地面环，不按车盘槽号或微调后的云台角判断。 */
uint8_t EyeBack_LowerReady(uint8_t ring, ArmPose target)
{
    uint8_t reason = EyeBack_DescentCheck(ring, arm_yaw_now, arm_ext_now);
    if (!reason)
        reason = EyeBack_DescentCheck(ring, target.yaw, target.ext);
    if (!reason)
        return 1;
    GrabBlock(reason, fminf(arm_ext_now, target.ext), BackLowerMin(ring));
    return 0;
}

/* B7只有进站时允许用本轮2号环的实测落点找回视野。
 * 一旦看到过目标就由视觉接管，之后丢图不再去旧坐标。 */
static void BackCenter(volatile EyeSetting *p)
{
    eye_wait = 119;
    Loc_Pose pos = Loc_Get();
    ArmPose view = Pose(arm_work_yaw, p->observe_ext, p->approach_lift);
    if (!pos.valid || !isfinite(pos.yaw))
    {
        AlignStop(0);
        return;
    }
    float omega = BackHoldYaw(&pos);
    if (!eye_substep)
    {
        AlignStop(omega);
        if (!ViewReady(view, p->safe_lift) || !PrepOpen() || !BackPoseAt(view))
            return;
        eye_substep = 1;
        last_good = RTOS_Get_RealTime_Us();
        EyeLink_Observe(1);
        return;
    }
    ArmPose_Move(view);
    if (!BackPoseAt(view))
    {
        EyeLink_Observe(0);
        last_count = eye_stable = 0;
        AlignStop(omega);
        return;
    }
    EyeLink_Observe(1);
    float dist = hypotf(pos.x - back_center_origin_x, pos.y - back_center_origin_y);
    float limit = eye_back_center_limit_mm;
    if (!MetricErrors(p))
    {
        /* 等图、停车、回参考点三选一。先停再走会每周期把四轮起步斜坡清零。 */
        AlignClearXY();
        if (!back_find_reference || place_reference.src != pos.src ||
            (uint32_t)(RTOS_Get_RealTime_Us() - last_good) < eye_frame_ms * 1000U)
        {
            AlignStop(omega);
            GrabBlock(123, 0, 0);
            return;
        }
        float radius = hypotf(place_reference.x - back_center_origin_x, place_reference.y - back_center_origin_y);
        if (radius > limit || dist >= limit)
        {
            AlignStop(omega);
            GrabBlock(120, fmaxf(radius, dist), limit);
            return;
        }
        GrabBlock(122, hypotf(place_reference.x - pos.x, place_reference.y - pos.y), eye_base_dead);
        (void)BaseAt(place_reference.x, place_reference.y);
        return;
    }
    back_find_reference = 0;
    if (!InWindow(p))
    {
        eye_stable = 0;
        if (dist >= limit)
        {
            AlignStop(omega);
            GrabBlock(120, dist, limit);
            return;
        }
        GrabBlock(124, eye_dv, eye_du);
        Vec3 e = Cam_Vec_To_Base((Vec3){-eye_dv, -eye_du, 0});
        AlignCameraMove(e, 0, omega);
        return;
    }
    if (NewObservation() && eye_stable < eye_back_min_frames)
        eye_stable++;
    GrabBlock(126, eye_stable, eye_back_min_frames);
    if (eye_stable < eye_back_min_frames)
    {
        AlignStop(omega);
        return;
    }
    AlignClearXY(); /* 切到B0后由抓回公共收尾停车。 */
    home_x = pos.x;
    home_y = pos.y;
    /* job0只通知对中完成，实抓仍从任务第一件开始。 */
    Vision_Comm_Send_Response(VISION_COMM_RESPONSE_CRANE_DONE);
    EyeLink_Task(3, eye_slot, 1);
    Enter(0);
}
void EyeStation_Back(void)
{
    volatile EyeSetting *p = &eye_back;
    if (!HomeStep(p))
        return;
    if ((eye_step == 2 || eye_step == 3 || (eye_step == 4 && !eye_substep)) && !EyeBack_LowerReady(eye_ring, back_pick))
    {
        /* 下探中出现偏差也不继续向下，先原角原伸出抬回观察高度再看图。 */
        ArmMotor_Hold();
        Lift(p->approach_lift);
        Enter(1);
        EyeLink_Observe(0);
        BaseMove_P2P(0, 0, 0);
        return;
    }
    switch (eye_step)
    {
    case 7:
        BackCenter(p);
        break;
    case 0: /* B0抬高，实测伸出满足转向条件后预转，再到各环观察位。 */
    {
        uint8_t i = eye_ring - 1;
        ArmPose target = Pose(arm_work_yaw + p->ring_yaw[i], p->ring_ext[i], p->approach_lift);
        uint8_t opened = PrepOpen();
        GrabBlock(125, arm_yaw_now, target.yaw);
        if ((transit_started || !BackPoseAt(target)) && !ViewReady(target, p->safe_lift))
            break;
        if (opened && BackPoseAt(target) && EyeBack_LowerReady(eye_ring, target))
        {
            EyeLink_Task(3, eye_slot, 1);
            last_good = RTOS_Get_RealTime_Us();
            Enter(1);
        }
        break;
    }
    case 1: /* B1只用机构相对精调。伸缩到限或丢图都不挪底盘找料。 */
        if (!BackLiftAt(p->approach_lift))
        {
            EyeLink_Observe(0);
            last_count = eye_stable = back_track_ready = 0;
            Lift(p->approach_lift);
            break;
        }
        EyeLink_Observe(1);
        Lift(p->approach_lift);
        if (!TrackArm(p))
        {
            ArmMotor_Hold();
            break;
        }
        if (InWindow(p))
        {
            if (!EyeBack_LowerReady(eye_ring, Pose(arm_yaw_now, arm_ext_now, p->contact_lift)))
            {
                /* 标定或调整伸出后要重新看图，不能拿被拦截的两帧直接下探。 */
                ArmMotor_Hold();
                eye_stable = back_track_ready = 0;
                break;
            }
            if (eye_stable < eye_back_min_frames)
            {
                GrabBlock(127, eye_stable, eye_back_min_frames);
                break;
            }
            ArmMotor_Hold();
            back_pick = Pose(arm_yaw_now, arm_ext_now, p->contact_lift);
            Enter(2);
        }
        else if ((arm_ext_now >= eye_ext_max - 0.1f && eye_du > p->window_u) ||
                 (arm_ext_now <= eye_ext_min + 0.1f && eye_du < -p->window_u))
            GrabBlock(121, eye_du, p->window_u);
        break;
    case 2: /* B2锁定两轴下探，不用低位视觉再次精对齐。 */
        ArmPose_Move(back_pick);
        if (BackPoseAt(back_pick))
            Enter(3);
        break;
    case 3:
        if (BackPoseAt(back_pick))
            Enter(4);
        break;
    case 4: /* B4实际三轴到位后闭爪；夹物等待后才抬高。 */
        if (eye_substep == 0)
        {
            ArmPose_Move(back_pick);
            if (!BackPoseAt(back_pick))
                break;
            Claw_Move_Abs(eye_close_deg);
            arm_holding = 1;
            close_started = RTOS_Get_RealTime_Us();
            eye_substep = 1;
        }
        if (eye_substep == 1)
        {
            if (!BackPoseAt(back_pick) || fabsf(claw_servo.Servo_angle - claw_tar) > 1 ||
                (uint32_t)(RTOS_Get_RealTime_Us() - close_started) < eye_back_close_ms * 1000)
                break;
            Lift(p->safe_lift);
            eye_substep = 2;
        }
        if (eye_substep == 2 && BackLiftAt(p->safe_lift))
        {
            ArmPreset_Start(eye_tray_pose, 0, p->safe_lift, 1);
            Enter(5);
        }
        break;
    case 5: /* 存料角提前转好：前两件160度放料，第三件20度放料。 */
        if (ArmPreset_Update())
        {
            ArmBackTail_Start(p->safe_lift, eye_slot, eye_item == 2);
            Enter(6);
        }
        break;
    case 6: /* 三件均完成抬升、料盘避碰、云台回工作角后，才发本件43。 */
        eye_wait = 118;
        if (!ArmBackTail_Update())
            break;
        eye_home_done = 1;
        ItemComplete(1);
        if (eye_active)
            Enter(0);
        break;
    }
    /* B7结束后不给底盘平移或转向指令，定位漂移也不能让车去追旧中心。 */
    if (!eye_active || eye_step != 7)
        BaseMove_P2P(0, 0, 0);
}

/* 放置、暂存、码垛：空爪对中一次，每件回车盘取料，再走固定姿态。 */
static void CarryTarget(void)
{
    /* type2按地面环，type4按本轮车盘取料槽。切换时丢弃转云台前的图。 */
    if (eye_station == 5)
        EyeLink_Task(4, eye_slot, 1);
    else
        EyeLink_Task(2, eye_ring, 1);
}

static void SaveCarryBase(void)
{
    Loc_Pose pos = Loc_Get();
    home_x = parked_x = pos.x;
    home_y = parked_y = pos.y;
    home_yaw = pos.yaw;
}
static void CarryCenter(volatile EyeSetting *p)
{
    ArmPose view = Pose(arm_work_yaw, p->observe_ext, p->observe_lift);
    if (!ViewReady(view, p->safe_lift) || !PrepOpen() || !BackPoseAt(view))
    {
        BaseMove_P2P(0, 0, StackYaw());
        return;
    }
    if (!EyeLink_Visible(&eye_object))
    {
        eye_stable = 0;
        eye_wait = 4;
        AlignStop(StackYaw());
        return;
    }
    if (!AlignBase(0)) return;
    SaveCarryBase();
    CarryTarget();
    Enter(1); /* 码垛S0完成后回盘取料。 */
}

/* 放置落点只看真实机构位置，不要求电机速度恰好降到阈值。 */
static uint8_t CarryPoseAt(ArmPose p)
{
    if (eye_station != 2)
        return ArmPose_At(p);
    return ArmMotor_Ready() && fabsf(p.yaw - arm_yaw_now) <= eye_place_pose_deg &&
           fabsf(p.ext - arm_ext_now) <= eye_place_pose_mm &&
           fabsf(p.lift - arm_lift_now) <= eye_place_pose_mm;
}
/* P4 / S3~S5：三轴实际到位才松爪，软延时和抬升完成后仅回一次43。 */
static void CarryDrop(volatile EyeSetting *p)
{
    /* 码垛按旧版：底盘已对准，取盘/放料期间只停车，不回全场记录车位。 */
    uint8_t base_ready = 1;
    if (eye_station == 5)
        BaseMove_P2P(0, 0, StackYaw());
    else
        base_ready = BaseAt(home_x, home_y);
    if (eye_substep == 0)
    {
        ArmPose_Move(drop_pose);
        if (!CarryPoseAt(drop_pose))
            return;
        if (!base_ready)
        {
            Loc_Pose p = Loc_Get();
            eye_wait = 1;
            float distance = hypotf(home_x - p.x, home_y - p.y);
            float yaw_error = remainderf((eye_station == 5 ? 0 : home_yaw) - p.yaw, 360);
            GrabBlock(distance > eye_base_dead ? 70 : 71,
                      distance > eye_base_dead ? distance : yaw_error,
                      distance > eye_base_dead ? eye_base_dead : eye_align_yaw_dead);
            return;
        }
        if (eye_station == 5)
            Enter(4);
        Claw_Move_Abs(eye_release_deg);
        arm_release_started = 1;
        close_started = RTOS_Get_RealTime_Us();
        eye_substep = 1;
        return;
    }
    if (eye_substep == 1)
    {
        if (fabsf(claw_servo.Servo_angle - claw_tar) > 1 ||
            (uint32_t)(RTOS_Get_RealTime_Us() - close_started) < eye_claw_open_ms * 1000.0f)
            return;
        arm_holding = 0;
        drop_pose.lift = p->safe_lift;
        if (eye_station == 5) drop_pose.ext = 0; /* 旧码垛收尾：张爪后收回并抬高。 */
        eye_substep = 2;
    }
    ArmPose_Move(drop_pose);
    if (!CarryPoseAt(drop_pose))
        return;
    if (eye_station == 5 && eye_step != 5)
    {
        Enter(5);
        eye_substep = 2;
        return;
    }
    /* 放料机构动作结束后再补一次底盘偏移，然后才推进下一件。 */
    if (!base_ready)
    {
        eye_wait = 1;
        return;
    }
    arm_release_started = 0;
    ItemComplete(1);
    if (eye_active)
        Enter(eye_station == 5 ? 0 : 1);
}

/* 观察位固定伸缩。新图Y误差修底盘前后，X误差修横移。 */
static void PlaceAlignTargets(volatile EyeSetting *p, float img_dt)
{
    if (!place_rate_valid || img_dt <= 0 || img_dt > .2f)
        place_y_rate = 0;
    else
        place_y_rate = .5f * (place_y_rate + (eye_du - place_prev_y) / img_dt);
    place_prev_y = eye_du;
    place_rate_valid = 1;
    place_y_goal = fabsf(eye_du) <= eye_align_dead * .5f ? 0 :
                   Limit(eye_place_kp_v * eye_du + eye_place_kd_v * place_y_rate, eye_place_ext_speed);

    if (place_y_goal * eye_du < 0) place_y_goal = 0;

    /* 相机X先转换成车体左右误差，再算横向PD。 */
    Vec3 raw = {eye_object.u - p->target_v, 0, 0};
    Vec3 e = Cam_Vec_To_Base(raw);
    float ey = e.y;
    float kp = eye_align_kp;
    float kd = eye_align_kd;
    if (eye_align_d_filter_ms <= 0)
    {
        float d = place_lat_valid && img_dt > 0 && img_dt <= eye_frame_ms * .001f ? kd / img_dt : 0;
        place_lat_target = -(kp * ey + d * (ey - place_lat_prev));
    }
    else
    {
        if (place_lat_valid && img_dt > 0 && img_dt <= eye_frame_ms * .001f)
        {
            float alpha = img_dt / (img_dt + fmaxf(0, eye_align_d_filter_ms) * .001f);
            place_lat_rate += ((ey - place_lat_prev) / img_dt - place_lat_rate) * alpha;
        }
        else
            place_lat_rate = 0;
        place_lat_target = -(kp * ey + kd * place_lat_rate);
    }
    if (place_lat_target * ey > 0 || fabsf(ey) <= eye_align_dead * .5f)
        place_lat_target = 0;
    float v = fabsf(place_lat_target);
    float speed = fabsf(eye_align_speed);
    float minimum = fminf(speed, fmaxf(0, eye_align_min_speed));
    if (v == 0 && place_y_goal != 0 && fabsf(place_y_goal) < minimum)
        place_y_goal = copysignf(fminf(minimum, fabsf(eye_place_ext_speed)), place_y_goal);
    float lat_min = fminf(speed, fmaxf(0, eye_place_lat_min));
    /* 接近4mm窗口后，横向保底由12平滑降到8，减少越过环心后的反向起步。 */
    if (eye_align_dead > 0 && fabsf(ey) < 2 * eye_align_dead)
        lat_min *= (1.0f + fmaxf(1, fabsf(ey) / eye_align_dead)) / 3.0f;
    if (v > 0 && v < lat_min)
        place_lat_target = copysignf(lat_min, place_lat_target);
    if (fabsf(place_lat_target) > speed)
        place_lat_target = copysignf(speed, place_lat_target);
    place_lat_prev = ey;
    place_lat_valid = 1;
}
static void PlaceResetControl(void)
{
    place_y_goal = place_y_cmd = place_y_rate = 0;
    place_prev_y = 0;
    place_lat_target = place_lat_cmd = place_lat_rate = 0;
    place_lat_prev = 0;
    place_xy_held = place_turning = 0;
    place_rate_valid = place_lat_valid = 0;
    eye_stable = 0;
    place_count = eye_object.count;
    place_frame_us = eye_object.received_us;
}
/* 后爪P2：直接回车盘取料；取料期间停车。 */
static void PlaceRearPick(volatile EyeSetting *p)
{
    BaseMove_P2P(0, 0, 0);
    if (!arm_preset_busy)
        ArmPreset_Start(eye_place_pick_pose, 1, p->safe_lift, 1);
    if (ArmPreset_Update())
        Enter(3);
}
/* P3连续丢图150ms后小退一次。定位量行程，重新见环立即交还视觉。 */
static uint8_t PlaceLostBack(Loc_Pose pos, float omega)
{
    uint32_t now = RTOS_Get_RealTime_Us();
    if (!place_lost_state)
    {
        place_lost_state = 1;
        place_lost_us = now;
    }
    if (place_lost_state == 1 && (uint32_t)(now - place_lost_us) >= 150000U &&
        eye_place_lost_back_mm > 0 && eye_place_lost_back_speed > 0)
    {
        place_lost_x = pos.x;
        place_lost_y = pos.y;
        place_lost_state = 2;
        place_lost_us = now;
    }
    if (place_lost_state != 2) return 0;
    float moved = hypotf(pos.x - place_lost_x, pos.y - place_lost_y);
    GrabBlock(99, moved, eye_place_lost_back_mm);
    float timeout = fmaxf(500.0f, 2000.0f * eye_place_lost_back_mm / eye_place_lost_back_speed);
    if (moved >= eye_place_lost_back_mm || (uint32_t)(now - place_lost_us) >= timeout * 1000.0f)
    {
        place_lost_state = 3;
        return 0;
    }
    BaseMove_BackRight(eye_place_lost_back_speed, 0, PlaceMoveYaw(0, eye_place_lost_back_speed, omega));
    return 1;
}
/* P3观察姿态失效时，清掉工作图和确认进度。保留已校正的作业航向。 */
static void PlaceObserve(uint8_t ready)
{
    EyeLink_Observe(ready);
    place_yaw_count = 0;
    PlaceResetControl();
    place_lost_state = 0;
}
/* 只有入窗停车后才补低速纠航。已经回正、正在刹车或已在转动时不强加转速。 */
static float PlaceTurnYaw(float omega)
{
    uint8_t visual = eye_place_yaw_mode == 1;
    float cap = fabsf(visual ? eye_align_yaw_max : eye_stack_yaw_max);
    float floor = fminf(cap, fmaxf(0, eye_place_yaw_min));
    float rate = visual ? align_yaw_rate : stack_yaw_rate;
    if (omega * eye_place_yaw_error > 0 && fabsf(omega) < floor &&
        (rate * omega <= 0 || fabsf(rate) * DEG2RAD < floor * 0.4f))
        return copysignf(floor, omega);
    return omega;
}

/* P3抬到安全高度，再转料盘、回工作角并到观察位。只数到位后的新图。 */
static void PlaceRearAlign(volatile EyeSetting *p)
{
    if (!(eye_place_min_ext >= eye_ext_min && eye_place_fixed_ext >= eye_place_min_ext &&
          eye_place_fixed_ext <= eye_ext_max && p->observe_ext >= eye_ext_min &&
          p->observe_ext <= eye_place_fixed_ext &&
          p->observe_lift >= eye_lift_min && p->observe_lift <= eye_lift_max))
    {
        Fail(35);
        return;
    }
    if (eye_substep < 3)
    {
        BaseMove_P2P(0, 0, PlaceHeading(0));
        if (ArmRear_View(p, eye_slot, &eye_substep))
        {
            PlaceObserve(1);
            eye_substep = 3;
        }
        return;
    }
    /* P3保持独立观察姿态，两轴均交给底盘。对准后先伸再下降。 */
    ArmPose view = Pose(arm_work_yaw, p->observe_ext, p->observe_lift);
    ArmPose_Move(view);
    Loc_Pose pos = Loc_Get();
    uint8_t ready = BackPoseAt(view) && fabsf(arm_ext_now - view.ext) <= eye_place_pose_mm;
    if (!ready || !pos.valid || !isfinite(pos.yaw))
    {
        GrabBlock(95, arm_ext_now, view.ext);
        PlaceObserve(0);
        BaseMove_P2P(0, 0, PlaceHeading(0));
        return;
    }
    EyeLink_Observe(1);
    if (!MetricErrors(p))
    {
        GrabBlock(94, eye_object.label, eye_ring);
        PlaceResetControl();
        float hold = PlaceHeading(0);
        if (eye_object.flags & 4)
            place_lost_state = 0;
        else if (PlaceLostBack(pos, hold))
            return;
        BaseMove_P2P(0, 0, hold);
        return;
    }
    /* 重新见环后直接用新图控制，本周期不额外发停车。 */
    place_lost_state = 0;
    float omega = PlaceHeading(1);
    uint8_t fresh = (eye_object.count != place_count);
    float yaw_dead = fabsf(eye_place_yaw_mode == 1 ? eye_align_yaw_dead : eye_stack_yaw_dead);
    uint8_t yaw_ok = fabsf(eye_place_yaw_error) <= yaw_dead;
    if (!fresh && (place_xy_held || place_turning))
    {
        /* 纠航结束后也等新图，旧图不重新起步、不累计到位。 */
        if (!yaw_ok) eye_stable = 0;
        BaseMove_P2P(0, 0, PlaceTurnYaw(omega));
        return;
    }
    if (fresh)
    {
        place_count = eye_object.count;
        float img_dt = (uint32_t)(eye_object.received_us - place_frame_us) * 1e-6f;
        PlaceAlignTargets(p, img_dt);
        place_frame_us = eye_object.received_us;
        float distance = hypotf(eye_du, eye_dv);
        /* 入窗后若纠航带出一点，先纠完再补XY。两倍窗口只供纠航，不放宽到位判定。 */
        uint8_t xy_ok = distance <= eye_align_dead;
        place_xy_held = xy_ok || (place_xy_held && !yaw_ok && distance <= 2.0f * eye_align_dead);
        /* 实车慢横移时可能越纠越偏。近环大偏角先停XY，回正再用新图补位置。
         * 恢复平移与允许放料分开判；放料仍须同时满足原XY和航向窗口。 */
        float angle = fabsf(eye_place_yaw_error);
        float resume = fmaxf(yaw_dead, eye_place_turn_first * .5f);
        if (eye_place_turn_first <= 0 || angle <= resume || distance > 32.0f)
            place_turning = 0;
        else if (distance <= 24.0f && angle > eye_place_turn_first)
            place_turning = 1;
        if (place_xy_held || place_turning)
        {
            place_lat_target = place_lat_cmd = place_y_goal = place_y_cmd = 0;
            place_rate_valid = place_lat_valid = 0;
            BaseMove_P2P(0, 0, PlaceTurnYaw(omega));
            if (!yaw_ok)
            {
                eye_stable = 0;
                if (place_turning && !place_xy_held)
                    GrabBlock(131, angle, resume);
                else
                    GrabBlock(92, angle, yaw_dead);
                return;
            }
            /* 贴边图也能确认到位；仍按不同的新图累计，旧图不重复计数。 */
            if (eye_stable < eye_stack_min_frames) eye_stable++;
            GrabBlock(93, eye_stable, eye_stack_min_frames);
            if (eye_stable >= eye_stack_min_frames)
            {
                parked_x = pos.x;
                parked_y = pos.y;
                /* 只记本轮粗加工2号环。抓回无图时用来找回视野，不能代替视觉对中。 */
                if (eye_station == 2 && eye_ring == 2)
                {
                    place_reference = pos;
                    place_reference.yaw = eye_work_yaw;
                    place_reference_batch = eye_batch;
                    place_reference_valid = 1;
                }
                drop_pose = Pose(view.yaw, eye_place_fixed_ext, p->contact_lift);
                Enter(4);
            }
            return;
        }
        eye_stable = 0;
        GrabBlock((eye_object.flags & 2) ? 98 : 91, distance, eye_align_dead);
    }
    place_lat_cmd = Slew(place_lat_cmd, place_lat_target, eye_align_accel, .005f);
    place_y_cmd = Slew(place_y_cmd, place_y_goal, eye_place_accel_ext, .005f);
    float feed = place_y_cmd;
    float translation = hypotf(feed, place_lat_cmd);
    float speed = fabsf(eye_align_speed);
    if (translation > speed && translation > 0)
    {
        feed *= speed / translation;
        place_lat_cmd *= speed / translation;
        translation = speed;
    }
    BaseMove_BackRight(feed, place_lat_cmd, PlaceMoveYaw(place_lat_cmd, feed, omega));
}
/* 放置只有全场本站路线航向到位才下降/松爪，容差沿用面板yaw窗口。 */
static uint8_t PlaceYawReady(void)
{
    Loc_Pose pos = Loc_Get();
    float error = fabsf(CarryYawError(pos.yaw));
    if (pos.valid && isfinite(error) && error <= fabsf(eye_stack_yaw_dead)) return 1;
    GrabBlock(92, error, fabsf(eye_stack_yaw_dead));
    return 0;
}
/* P4每周期保持本件场地XY和路线航向PD；边伸出边纠航，下降/松爪前检查航向。 */
static void PlaceRearDrop(volatile EyeSetting *p)
{
    if (eye_substep <= 2)
        (void)BaseAt(parked_x, parked_y);
    else
        BaseMove_P2P(0, 0, PlaceHeading(0));
    if (eye_substep == 0)
    {
        if (!isfinite(drop_pose.ext) || drop_pose.ext < eye_place_min_ext ||
            drop_pose.ext < eye_ext_min || drop_pose.ext > eye_ext_max ||
            !isfinite(drop_pose.lift) || drop_pose.lift < eye_lift_min || drop_pose.lift > eye_lift_max)
        {
            Fail(35);
            return;
        }
        GrabBlock(96, arm_ext_now, drop_pose.ext);
        if (!ArmRear_Extended(drop_pose, p->observe_lift) || !PlaceYawReady()) return;
        eye_substep = 1;
    }
    if (eye_substep == 1)
    {
        if (!PlaceYawReady())
        {
            lift_motor.Out_Angle = arm_lift_zero + arm_lift_now / lift_k * lift_dir;
            return;
        }
        ArmPose_Move(drop_pose);
        GrabBlock(97, arm_lift_now, drop_pose.lift);
        if (!BackPoseAt(drop_pose) || !PlaceYawReady()) return;
        GrabBlock(0, 0, 0);
        Claw_Move_Abs(eye_place_release_deg);
        arm_release_started = 1;
        close_started = RTOS_Get_RealTime_Us();
        eye_substep = 2;
        return;
    }
    if (eye_substep == 2)
    {
        if (fabsf(claw_servo.Servo_angle - claw_tar) > 1 ||
            (uint32_t)(RTOS_Get_RealTime_Us() - close_started) < eye_place_release_ms * 1000.0f)
            return;
        arm_holding = 0;
        Lift(p->safe_lift);
        eye_substep = 3;
        return;
    }
    if (eye_substep == 3)
    {
        Lift(p->safe_lift);
        if (!AtLift(p->safe_lift))
            return;
        if (!isfinite(eye_place_retract_ext) ||
            eye_place_retract_ext < eye_ext_min || eye_place_retract_ext > eye_ext_max)
        {
            Fail(35);
            return;
        }
        ext_motor.Out_Angle = arm_ext_zero + eye_place_retract_ext / ext_k * ext_dir;
        eye_substep = 4;
        return;
    }
    if (eye_substep == 4)
    {
        ext_motor.Out_Angle = arm_ext_zero + eye_place_retract_ext / ext_k * ext_dir;
        if (!ArmMotor_Ready() || fabsf(arm_ext_now - eye_place_retract_ext) > 1.5f)
            return;
        Gimbal_Move_Abs(eye_place_pick_pose.yaw);
        eye_substep = 5;
        return;
    }
    if (eye_substep == 5)
    {
        Gimbal_Move_Abs(eye_place_pick_pose.yaw);
        if (!ArmMotor_Ready() || fabsf(arm_yaw_now - eye_place_pick_pose.yaw) > .6f)
            return;
        arm_release_started = 0;
        ItemComplete(1);
        if (eye_active)
            Enter(2);
    }
}
/* P2后爪取料 → P3观察位底盘对环 → P4固定伸出、下降、松爪、收回。 */
void EyeStation_Place(void)
{
    volatile EyeSetting *p = Setting();
    /* 后爪回盘已有独立抬高和收回动作，进站不再绕行空爪观察位。 */
    switch (eye_step)
    {
    case 2:
        PlaceRearPick(p);
        break;
    case 3:
        PlaceRearAlign(p);
        break;
    case 4:
        PlaceRearDrop(p);
        break;
    default:
        break;
    }
}
/* 旧版主体：S0底盘对物块 → 现有S1取盘 → 固定工作角/绝对伸出放料 → 收回抬高。 */
void EyeStation_Stack(void)
{
    volatile EyeSetting *p = &eye_stack;
    eye_wait = 0; /* 每周期刷新，避免恢复有效图后仍显示旧的等待4。 */
    stack_move_active = 0;
    eye_stack_yaw_cap = 0;
    if (!HomeStep(p))
    {
        BaseMove_P2P(0, 0, StackYaw());
        return;
    }
    if (eye_step == 1 || eye_step == 2) BaseMove_P2P(0, 0, StackYaw());
    switch (eye_step)
    {
    case 0: /* 每件由底盘对准当前底块，不记录/回放观察时的机构姿态。 */
        if (!isfinite(eye_stack_view_ext) || eye_stack_view_ext < eye_ext_min || eye_stack_view_ext > eye_ext_max)
        {
            Fail(35);
            break;
        }
        CarryCenter(p);
        break;
    case 1: /* 回车盘取料与放置同准备角/等待，实际取料到位才闭爪。 */
        if (!arm_preset_busy)
            ArmPreset_Start(eye_tray_pick_pose, 1, p->safe_lift, 1);
        if (ArmPreset_Update())
        {
            Enter(2);
            eye_substep = 1;
        }
        break;
    case 2: /* 沿用现有取盘避碰；回工作角后，绝对伸出与下降同时执行。 */
        if (eye_substep == 1)
        {
            Lift(p->safe_lift);
            if (!AtLift(p->safe_lift)) break;
            Tray_Move_Abs(eye_tray_after_deg[eye_slot - 1]);
            eye_substep = 2;
        }
        if (fabsf(tray_servo.Servo_angle - tray_tar) > 1) break;
        drop_pose = Pose(arm_work_yaw, eye_stack_view_ext, p->contact_lift);
        if (!isfinite(drop_pose.ext) || drop_pose.ext < eye_ext_min || drop_pose.ext > eye_ext_max)
        {
            Fail(35);
            break;
        }
        if (!transit_started)
        {
            ArmFixedPlace_Start(drop_pose, p->safe_lift);
            transit_started = 1;
        }
        if (ArmFixedPlace_Update())
        {
            Enter(3);
            ArmPose_Move(drop_pose);
        }
        break;
    case 3: case 4: case 5:
        CarryDrop(p);
        break;
    default:
        break;
    }
}

/* 与视觉task_code.py一致：两批颜色各不重复且集合相同，环号各为123排列。 */
static uint8_t TaskValid(const uint8_t colors[2][3], const uint8_t rings[2][3])
{
    uint8_t masks[2] = {0, 0};
    for (uint8_t batch = 0; batch < 2; batch++)
    {
        uint8_t ring_mask = 0;
        for (uint8_t i = 0; i < 3; i++)
        {
            uint8_t c = colors[batch][i], r = rings[batch][i];
            if (c < 1 || c > 6 || r < 1 || r > 3 || (masks[batch] & (1U << c)) ||
                (ring_mask & (1U << r)))
                return 0;
            masks[batch] |= 1U << c;
            ring_mask |= 1U << r;
        }
        if (ring_mask != 14)
            return 0;
    }
    return masks[0] == masks[1];
}

void EyeStation_OnQr(const char *text, uint8_t len)
{
    uint8_t colors[2][3], rings[2][3];
    eye_qr_count++;
    if (len != 15 || text[3] != '+' || text[7] != '+' || text[11] != '+')
        goto bad;
    for (uint8_t batch = 0; batch < 2; batch++)
        for (uint8_t i = 0; i < 3; i++)
        {
            colors[batch][i] = (uint8_t)(text[batch * 8 + i] - '0');
            rings[batch][i] = (uint8_t)(text[batch * 8 + 4 + i] - '0');
        }
    if (!TaskValid(colors, rings))
        goto bad;
    if (eye_active)
    {
        eye_qr_result = !memcmp(colors, run_colors, sizeof(colors)) &&
                        !memcmp(rings, run_rings, sizeof(rings)) ? 4 : 3;
        return;
    }
    for (uint8_t batch = 0; batch < 2; batch++)
        for (uint8_t i = 0; i < 3; i++)
        {
            eye_colors[batch][i] = colors[batch][i];
            eye_rings[batch][i] = rings[batch][i];
        }
    eye_task_valid = 1;
    eye_qr_result = 1;
    place_reference_valid = 0;
    return;
bad:
    eye_qr_bad++;
    eye_qr_result = 2; /* 非法新码不覆盖上一份完整任务。 */
}
/* 只核对本次会执行的实测行程；旧的150mm环姿态须先重采，不自动改写。 */
static uint8_t PoseRange(float ext, float lift)
{
    return isfinite(ext) && isfinite(lift) && ext >= eye_ext_min && ext <= eye_ext_max &&
           lift >= eye_lift_min && lift <= eye_lift_max;
}
static uint8_t StationRange(void)
{
    volatile EyeSetting *p = Setting();
    float view_ext = p->observe_ext;
    if (!PoseRange(eye_tray_pose.ext, eye_tray_pose.lift) || !PoseRange(0, p->safe_lift) ||
        !PoseRange(view_ext, p->observe_lift) || !PoseRange(view_ext, p->contact_lift))
        return 0;
    if ((eye_station == 1 || eye_station == 3 || eye_station == 5) &&
        !PoseRange(p->observe_ext, p->approach_lift))
        return 0;
    if (eye_station == 5 && !PoseRange(eye_tray_pick_pose.ext, eye_tray_pick_pose.lift))
        return 0;
    if ((eye_station == 2 || eye_station == 4) &&
        !PoseRange(eye_place_pick_pose.ext, eye_place_pick_pose.lift))
        return 0;
    if (eye_station == 1)
        return isfinite(p->target_u) && isfinite(p->target_v) && p->max_step_mm > 0 &&
               p->window_u > 0 && p->window_v > 0 &&
               isfinite(eye_grab_min_ext) && eye_grab_min_ext >= 0 && eye_grab_min_ext <= eye_ext_max &&
               eye_grab_ext_share >= 0 && eye_grab_ext_share <= 1;
    if (eye_station == 5)
        return PoseRange(eye_stack_view_ext, p->contact_lift);
    if (eye_station == 2 || eye_station == 4)
        return isfinite(p->target_u) && isfinite(p->target_v) &&
               eye_place_pose_mm > 0 && eye_stack_min_frames > 0 &&
               p->observe_ext <= eye_place_fixed_ext &&
               PoseRange(eye_place_fixed_ext, p->contact_lift) &&
               PoseRange(eye_place_min_ext, p->contact_lift) &&
               PoseRange(eye_place_retract_ext, p->contact_lift) &&
               eye_place_fixed_ext >= eye_place_min_ext &&
               eye_place_min_ext <= eye_place_pick_pose.ext &&
               isfinite(eye_place_pick_hold_ms) && eye_place_pick_hold_ms >= 0;
    for (uint8_t i = 0; i < 3; i++)
        if (!PoseRange(p->ring_ext[i], p->contact_lift))
            return 0;
    if (eye_station == 3)
    {
        if (!(eye_back_side_deg > 0 && eye_back_side_deg <= 20 &&
              eye_back_turn_min_ext_mm >= 20 && eye_back_turn_min_ext_mm <= eye_ext_max) ||
            EyeBack_DescentCheck(2, arm_work_yaw, p->observe_ext) ||
            !isfinite(eye_back_center_limit_mm) || eye_back_center_limit_mm < 0 ||
            !eye_back_min_frames || !isfinite(eye_back_close_ms) || eye_back_close_ms < 0 ||
            !isfinite(p->target_v) || !isfinite(p->target_u) || !(p->window_u > 0) || !(p->window_v > 0))
            return 0;
        for (uint8_t i = 0; i < 3; i++)
            if (EyeBack_DescentCheck(i + 1, p->ring_yaw[i], p->ring_ext[i]) ||
                !PoseRange(p->ring_ext[i], p->approach_lift))
                return 0;
    }
    return 1;
}
static uint8_t Begin(void)
{
    if (!eye_setup_ready || !eye_task_valid || eye_batch < 1 || eye_batch > 2 || eye_station < 1 ||
        eye_station > 5 || (eye_station != 3 && eye_min_frames < 1))
    {
        eye_error = 31;
        return 0;
    }
    if (eye_test_active || act_kind || mis_nav_running || base_rel_active || ring_shift_state == 2)
    {
        eye_error = 32;
        return 0;
    }
    if (!loc_zeroed)
    {
        eye_error = 3;
        return 0;
    }
    if (!Loc_Ready())
    {
        eye_error = 2;
        return 0;
    }
    if (!ArmMotor_Ready())
    {
        ArmFault(0);
        return 0;
    }
    if (!StationRange())
    {
        eye_error = 35; /* 本站姿态超出已标定行程，面板需重采该参数。 */
        return 0;
    }
    for (uint8_t batch = 0; batch < 2; batch++)
        for (uint8_t i = 0; i < 3; i++)
        {
            run_colors[batch][i] = eye_colors[batch][i];
            run_rings[batch][i] = eye_rings[batch][i];
        }
    if (!TaskValid(run_colors, run_rings))
    {
        eye_error = 33;
        return 0;
    }
    for (uint8_t i = 0; i < 3; i++)
        storage_color[run_rings[0][i] - 1] = run_colors[0][i];
    Loc_Pose pos = Loc_Get();
    /* 起点永远取当前定位。只有同轮放置自动切抓回，才允许回刚记的2号位置找图。 */
    back_find_reference = eye_station == 3 && latched_station == 2 && place_reference_valid &&
                          place_reference_batch == eye_batch && place_reference.src == pos.src;
    place_reference_valid = 0;
    home_x = parked_x = pos.x;
    home_y = parked_y = pos.y;
    home_yaw = back_find_reference ? place_reference.yaw : pos.yaw;
    eye_work_yaw = WorkYaw(eye_station, eye_batch, pos.yaw);
    place_yaw_seen = 0;
    place_yaw_count = 0;
    eye_place_yaw_mode = 0;
    eye_place_yaw_error = remainderf(eye_work_yaw - pos.yaw, 360.0f);
    eye_item = eye_done = eye_missing = eye_error = eye_teach_mask = 0;
    base_right = base_forward = 0;
    eye_front_valid = eye_station == 1;
    /* 行程只在本站启动时授权，运行中可以关闭或缩小，不允许临时扩大。 */
    forward_limit = reverse_limit = 0;
    if (eye_grab_feed_enable && eye_grab_forward_max > 0 && eye_grab_back_max > 0)
    {
        forward_limit = eye_grab_forward_max;
        reverse_limit = eye_grab_back_max;
    }
    if (eye_front_valid)
    {
        eye_front_y = home_y;
        eye_front_yaw = home_yaw;
        EyeStation_GrabClampX(home_x);
    }
    grab_tracking = 0;
    lock_ext = 0;
    eye_substep = 0;
    eye_home_done = 0;
    latched_station = eye_station;
    latched_batch = eye_batch;
    if (eye_station == 2 || eye_station == 4 || eye_station == 5) stack_yaw_ready = 0;
    arm_release_started = 0;
    eye_paused = 0;
    eye_active = 1;
    mis_stop = 0;
    act_kind = eye_station == 1 ? 1 : eye_station == 3 ? 4 : eye_station == 5 ? 3 : 2;
    back_center_origin_x = pos.x;
    back_center_origin_y = pos.y;
    NewItem();
    if (eye_station == 3)
    {
        EyeLink_Task(3, BackMiddleLabel(), 1);
        last_good = RTOS_Get_RealTime_Us();
    }
    /* 后爪放置不再做P0/P1空爪三环回准；每件直接回车盘取料。 */
    /* 码垛 NewItem 已按当前件设好车盘槽目标，不能再改成 2 号环颜色对应的槽。 */
    Action_PlaceAlign_Reset();
    Enter(eye_station == 2 || eye_station == 4 ? 2 : eye_station == 3 ? 7 : 0);
    return 1;
}
void EyeStation_Update(void)
{
    uint8_t cmd = eye_cmd;
    eye_cmd = 0;
    if (cmd == 1 && !eye_active)
    {
        (void)Begin();
        route_work_valid = 0; /* 启动被拒绝时也不能把这次的路线角留给下一次单测。 */
    }
    if (cmd == 2)
        EyeStation_Stop();
    if (cmd == 3)
    {
        EyeStation_Stop();
        eye_active = 0;
        act_kind = 0;
        eye_error = 0;
        eye_step = 0;
        eye_teach_mask = 0;
        eye_home_done = 0;
    }
    if (cmd == 4)
        EyeStation_Pause();
    if (cmd == 5)
    {
        eye_hold_case = 0;
        EyeStation_Resume();
    }
    if (!eye_active)
    {
        EyeLink_Tick(0);
        return;
    }
    if (eye_paused)
    {
        BaseMove_P2P(0, 0, 0);
        ArmMotor_Hold();
        return;
    }
    eye_station = latched_station;
    eye_batch = latched_batch;
    act_step = eye_step;
    act_slot = eye_slot;
    eye_state_ms = (uint32_t)(RTOS_Get_RealTime_Us() - entered) / 1000U;
    EyeLink_Tick(eye_station);
    if (eye_step >= 250)
    {
        BaseMove_P2P(0, 0, 0);
        return;
    }
    if (mis_stop)
    {
        EyeStation_Stop();
        return;
    }
    if (!Loc_Ready())
    {
        Fail(2);
        return;
    }
    if (!ArmMotor_Ready())
    {
        ArmFault(1);
        return;
    }
    /* Case暂停点：N+1对应Case N，执行该Case前冻结；清除或eye_cmd=5后继续。 */
    if (eye_hold_case != 0U && (uint8_t)(eye_hold_case - 1U) == eye_step)
    {
        if (eye_station == 2 || eye_station == 4)
            PlaceObserve(0);
        if (eye_station == 3)
        {
            EyeLink_Observe(0);
            back_track_ready = align_prev_valid = 0;
            align_cmd_x = align_cmd_y = 0;
            last_count = eye_stable = 0;
        }
        BaseMove_P2P(0, 0, 0);
        ArmMotor_Hold();
        return;
    }
    /* 原料抓取调试：各Case持续等待/跟随，不因步骤时间进入251；丢帧停止另行处理。 */
    switch (eye_station)
    {
    case 1:
        EyeStation_Grab();
        break;
    case 2:
    case 4:
        EyeStation_Place();
        break;
    case 3:
        EyeStation_Back();
        break;
    case 5:
        EyeStation_Stack();
        break;
    }
}

/* 23仅在空爪等待窗口抢占。盘槽取放、下探闭爪等主体动作继续完成。 */
uint8_t EyeStation_CanCoarse(void)
{
    if (!eye_active || eye_step >= 250 || arm_holding || arm_preset_busy)
        return 0;
    if (eye_station == 1)
        return eye_step == 1 || eye_step == 2;
    if (eye_station == 2 || eye_station == 4)
        return eye_step == 0 || eye_step == 1;
    if (eye_station == 3)
        return eye_step <= 1; /* 锁定两轴下探后不再被粗移打断。 */
    return eye_station == 5 && eye_step <= 1;
}
static ArmPose coarse_park;
void EyeStation_CoarseParkStart(void)
{
    coarse_park = Pose(arm_yaw_now, 17, Setting()->safe_lift);
    ArmTransit_Start(coarse_park, coarse_park.lift);
}
uint8_t EyeStation_CoarseParkUpdate(void)
{
    return ArmTransit_Update();
}
void EyeStation_CoarseDone(void)
{
    Loc_Pose p = Loc_Get();
    if (eye_station == 1)
        GrabHoldBase(); /* 搜索后沿用进站参考，不能再多给一段前移距离。 */
    else
    {
        home_x = p.x;
        home_y = p.y;
        home_yaw = p.yaw;
        base_forward = base_right = 0;
    }
    eye_teach_mask = 0;
    grab_tracking = 0;
    EyeLink_Task(eye_station == 1   ? 1
                 : eye_station == 3 ? 3
                 : eye_station == 5 ? 4
                                    : 2,
                 eye_station == 2 || eye_station == 4 ? eye_ring : eye_slot, 1);
    last_good = RTOS_Get_RealTime_Us();
    if (eye_station == 2 || eye_station == 4)
    {
        EyeLink_Task(2, eye_ring, 1);
        Enter(2); /* 后爪放置粗移后也回到取料入口，不再做P0/P1空爪回准。 */
        return;
    }
    else if (eye_station == 5 && eye_step != 0)
        return; /* 码垛粗移后沿用当前件/当前槽目标，不切到 2 号环颜色。 */
    Enter(0);
}

uint8_t EyeStation_VisionJob(void)
{
    if (!eye_active) return 0;
    /* 抓回先对中物理2号环；job0只占对中步骤，不占三件任务。 */
    if (eye_station == 3 && eye_step == 7) return 0;
    return eye_item < 3 ? eye_item + 1 : 0;
}

float EyeStation_GrabWheelKa(uint8_t index)
{
    if (index >= 4 || !grab_drive_active)
        return 0;
    return eye_grab_wheel_ka[index];
}
float EyeStation_GrabWheelKv(uint8_t index)
{
    if (index >= 4 || !grab_drive_active)
        return 0;
    return eye_grab_wheel_kv[index];
}
float EyeStation_GrabSlewMix(void)
{
    return eye_grab_slew_mix;
}

uint8_t EyeStation_GrabDriveActive(void)
{
    return grab_drive_active;
}

/* 后爪只在P3对环横移时用实测轮组补偿，停图、纯前后和保持位置不参与。 */
uint8_t EyeStation_PlaceDriveActive(void)
{
    return eye_active && !eye_paused && (eye_station == 2 || eye_station == 4) &&
           eye_step == 3 && eye_substep == 3 && fabsf(place_lat_cmd) > .1f &&
           ring_shift_state != 2 && EyeLink_VisiblePlace(&eye_object);
}

/* 抓回只给B7看见中心物块后的横移加起步电流。无图回找和B1逐件抓取不加。 */
uint8_t EyeStation_BackDriveActive(void)
{
    return eye_active && !eye_paused && eye_station == 3 && eye_step == 7 &&
           eye_substep == 1 && fabsf(align_cmd_y) > .1f && ring_shift_state != 2 &&
           EyeLink_Visible(&eye_object);
}

/* 码垛只在S0有效目标平移期间使用前馈，粗移/取盘/放料都不能串入。 */
uint8_t EyeStation_StackDriveActive(void)
{
    return eye_active && !eye_paused && eye_station == 5 && eye_step == 0 &&
           ring_shift_state != 2 && stack_move_active && EyeLink_Visible(&eye_object);
}
float EyeStation_StackWheelKv(uint8_t index)
{
    return index < 4 && EyeStation_StackDriveActive() ? eye_stack_wheel_kv[index] : 0;
}
float EyeStation_StackWheelKa(uint8_t index)
{
    return index < 4 && EyeStation_StackDriveActive() ? eye_stack_wheel_ka[index] : 0;
}
float EyeStation_StackSlewMix(void)
{
    return eye_stack_slew_mix;
}
