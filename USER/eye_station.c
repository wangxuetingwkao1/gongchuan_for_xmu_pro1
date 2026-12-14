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
    else if (f->flags & 2U) GrabBlock(base + 3U, f->flags, 1);
    else if (f->flags & 4U) GrabBlock(base + 4U, f->flags, 1);
    else if (age > eye_frame_ms * 1000) GrabBlock(base + 5U, age * 0.001f, eye_frame_ms);
    else GrabBlock(circle ? 7U : 26U, 0, 0);
}
static uint32_t entered, last_count, last_good, close_started;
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
static float align_target_x, align_target_y;
static uint32_t align_frame_us, align_tick_us;
static uint8_t align_prev_valid;
volatile float eye_back_goal_yaw, eye_back_goal_ext;
volatile float eye_back_cmd_yaw, eye_back_cmd_ext;
static uint8_t opening, contact_ready;
static float home_x, home_y, home_yaw, base_right, base_forward, forward_limit;
/* 原料抓取：图像误差、轴速度与实测行程分开记录。 */
static float lock_ext, still_u, still_v, grab_ext_goal;
static float grab_rate_u, grab_rate_v, grab_goal_u, grab_goal_v;
static float reverse_limit, grab_feed, grab_dt, feed_start, feed_distance;
static uint32_t grab_tick, grab_low_us;
static uint8_t grab_tracking, grab_have_rate, grab_missed, feed_blocked;
static float parked_x, parked_y;
static uint8_t storage_color[3];
static uint8_t run_colors[2][3], run_rings[2][3]; /* 本站启动时锁定，运行中改面板不换料。 */
static Loc_Pose place_reference;
static uint8_t place_reference_valid, place_reference_batch;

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
    entered = RTOS_Get_RealTime_Us();
    eye_stable = 0;
    eye_wait = 0;
    GrabBlock(0, 0, 0);
    last_count = eye_object.count;
    align_count = eye_object.count;
    /* 连续跟随跨过G1、G2，换步骤只清确认帧。 */
    if (eye_station == 1 && step != 2 && step != 3)
        grab_missed = grab_tracking = 0;
    if (step != 1)
        back_prev_du = back_prev_dv = 0;
    if (step == 0) {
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
static uint8_t BaseAt(float x, float y)
{
    Loc_Pose p = Loc_Get();
    if (!p.valid)
    {
        BaseMove_P2P(0, 0, 0);
        return 0;
    }
    float distance = hypotf(x - p.x, y - p.y);
    float yaw_target = (eye_station == 5) ? 0.0f : home_yaw;
    float yaw_err = remainderf(yaw_target - p.yaw, 360.0f);
    if (distance < eye_base_dead && fabsf(yaw_err) < 0.5f)
    {
        BaseMove_P2P(0, 0, 0);
        return 1;
    }
    float vx = (x - p.x) * 2; /* Loc_Get估计当前场坐标XY，这里按比例转速度 */
    float vy = (y - p.y) * 2;
    float magnitude = hypotf(vx, vy);
    if (magnitude > eye_base_hold_speed)
    {
        vx *= eye_base_hold_speed / magnitude;
        vy *= eye_base_hold_speed / magnitude;
    }
    float wz = Limit(yaw_err * DEG2RAD * 2.0f, 0.7f);
    float body_x, body_y;
    Action_Localization_FieldVelocityToBody(vx, vy, &body_x, &body_y);
    BaseMove_BackRight(-body_y, body_x, wz);
    return 0;
}
static uint8_t ViewReady(ArmPose target, float safe)
{
    if (!transit_started)
    {
        ArmTransit_Start(target, safe);
        transit_started = 1;
    }
    return ArmTransit_Update();
}
/* 相机转换结果：X车前、Y车左；轮组接口却是X车右、Y车前。
 * 统一走后/右接口，不能把前/左分量直接传给BaseMove_P2P。
 * 这是车体系转换，与全场定位yaw为0度还是180度无关。 */
static void AlignStop(float omega)
{
    align_prev_valid = 0;
    align_cmd_x = align_cmd_y = 0;
    BaseMove_P2P(0, 0, omega);
}

/* 图像按接收时间计算一次PD，控制循环只负责平滑。丢图和入窗立即停平移。 */
static void AlignCameraMove(Vec3 e, uint8_t stack, float omega)
{
    float kp = stack ? eye_stack_align_kp * eye_stack_base_gain : eye_align_kp;
    float kd = stack ? eye_stack_align_kd * eye_stack_base_gain : eye_align_kd;
    float speed = stack ? eye_stack_base_speed : eye_base_hold_speed;
    float accel = stack ? eye_stack_align_accel : eye_align_accel;
    uint32_t now = RTOS_Get_RealTime_Us();
    float dt = align_prev_valid ? fminf(0.05f, (now - align_tick_us) * 1e-6f) : 0.005f;
    if (!align_prev_valid || align_frame_us != eye_object.received_us)
    {
        float interval = (eye_object.received_us - align_frame_us) * 1e-6f;
        float d = align_prev_valid && interval > 0 && interval <= eye_frame_ms * .001f ? kd / interval : 0;
        align_target_x = -(kp * e.x + d * (e.x - align_prev_x));
        align_target_y = -(kp * e.y + d * (e.y - align_prev_y));
        float v = hypotf(align_target_x, align_target_y);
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
    BaseMove_BackRight(align_cmd_x, align_cmd_y, omega);
}
/* Empty-claw alignment uses new 0x35 x/right,y/down mm and relative yaw.
 * Missing, clipped, ambiguous or stale frames stop alignment immediately. */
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
        /* S0使用全场定位绝对0度，忽略物块相对yaw。 */
        yaw = remainderf(0.0f - pos.yaw, 360.0f);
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
        AlignStop(0);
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
    uint8_t window = hypotf(e.x, e.y) <= align_dead && fabsf(yaw) <= eye_align_yaw_dead;
    if (count != align_count)
    {
        align_count = count;
        eye_stable = window ? eye_stable + 1 : 0;
    }
    if (!window)
        eye_stable = 0;
    if (eye_stable >= eye_min_frames)
    {
        AlignStop(0);
        return 1;
    }
    float distance = hypotf(e.x, e.y);
    float omega = Limit(-yaw * eye_align_yaw_gain * DEG2RAD, 0.5f);
    if (is_stack)
    {
        omega = fabsf(yaw) <= eye_align_yaw_dead ? 0 : Limit(yaw * DEG2RAD * 2.0f, 0.7f);
        if (distance > align_dead) GrabBlock(50, distance, align_dead);
        else if (fabsf(yaw) > eye_align_yaw_dead) GrabBlock(51, fabsf(yaw), eye_align_yaw_dead);
        else GrabBlock(52, eye_stable, eye_min_frames);
    }
    if (distance <= align_dead)
        AlignStop(omega);
    else
        AlignCameraMove(e, is_stack, omega);
    return 0;
}
static uint8_t PrepOpen(void)
{
    if (!opening)
    {
        Claw_Move_Abs(eye_open_deg);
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
    float front = FeedEnabled() ? grab_feed : 0;
    float room = front > 0 ? fminf(forward_limit, eye_grab_forward_max) - base_forward
                           : fminf(reverse_limit, eye_grab_back_max) + base_forward;
    front = TravelSpeed(front, room);
    if (grab_feed != 0 && front == 0)
        GrabBlock(37, room, eye_base_dead);

    /* 发出前移量累计6mm却未看到1mm进展，本站禁止继续向前顶。 */
    if (front < 0)
        feed_distance = 0;
    if (front > 0 && !feed_blocked)
    {
        if (feed_distance == 0 || base_forward - feed_start >= 1.0f)
        {
            feed_start = base_forward;
            feed_distance = 0;
        }
        feed_distance += front * grab_dt;
        if (feed_distance >= 6.0f)
            feed_blocked = 1;
    }
    if (feed_blocked && front > 0)
    {
        front = 0;
        GrabBlock(40, base_forward - feed_start, 1);
    }
    float a = home_yaw * DEG2RAD;
    float vx = -cosf(a) * front - sinf(a) * right;
    float vy = -sinf(a) * front + cosf(a) * right;
    float body_x, body_y;
    Action_Localization_FieldVelocityToBody(vx, vy, &body_x, &body_y);
    float yaw_err = remainderf(home_yaw - pos.yaw, 360.0f);
    float wz = fabsf(yaw_err) < 0.5f ? 0 : Limit(yaw_err * DEG2RAD * 2.0f, 0.7f);
    BaseMove_BackRight(-body_y, body_x, wz);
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
    if (!EyeLink_Visible(&eye_object))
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
    Slot();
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
void EyeStation_Stop(void)
{
    eye_cmd = 0;
    eye_paused = 0;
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
    back_track_ready = align_prev_valid = 0;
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
        last_count = align_count = eye_object.count;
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
    float front = -cosf(a) * (x - home_x) - sinf(a) * (y - home_y);
    float add = -cosf(a) * (x - pos.x) - sinf(a) * (y - pos.y);
    if (fabsf(side) > eye_grab_lateral_max || (feed_blocked && add > 0.01f))
        return 0;
    if (!FeedEnabled())
        return fabsf(add) < 0.01f;
    return front <= fminf(forward_limit, eye_grab_forward_max) &&
           front >= -fminf(reverse_limit, eye_grab_back_max);
}

/* 只在新图上求导。误差小且相对运动很慢时消除量化抖动。 */
static float GrabPD(float error, float rate, float kp, float kd, float speed)
{
    if (fabsf(error) <= 1 && fabsf(rate) < 8)
        return 0;
    return Limit(error * kp + rate * kd, speed);
}
/* G2在高位计数，G3只计抓取高度到位后收到的图。允许跟着运动中的物块。 */
static void GrabStable(uint8_t mode)
{
    float speed = hypotf(grab_rate_u, grab_rate_v);
    if (!InWindow(&eye_grab) || speed > eye_grab_rel_speed ||
        (mode == 3 && (!eye_substep || (int32_t)(eye_object.received_us - grab_low_us) < 0)))
    {
        eye_stable = 0;
        if (speed > eye_grab_rel_speed)
            GrabBlock(39, speed, eye_grab_rel_speed);
        return;
    }
    if (!eye_stable || hypotf(eye_du - still_u, eye_dv - still_v) > eye_grab_still_mm)
    {
        still_u = eye_du;
        still_v = eye_dv;
        eye_stable = 1;
    }
    else if (eye_stable < 20)
        eye_stable++;
    GrabBlock(38, eye_stable, fmaxf(eye_min_frames, eye_grab_still_frames));
}
static uint8_t StillOk(void)
{
    return eye_stable >= eye_min_frames && eye_stable >= eye_grab_still_frames;
}

/* Y优先用伸缩。开关关闭时只动伸缩；开启后底盘分担，实测到端点再补剩余速度。 */
static void GrabExtension(void)
{
    float rate = grab_cmd_u;
    uint8_t at_end = (rate > 0 && arm_ext_now >= eye_ext_max - eye_ext_margin) ||
                     (rate < 0 && arm_ext_now <= eye_ext_min + eye_ext_margin);
    grab_feed = 0;
    if (FeedEnabled() && rate * eye_du > 0)
    {
        float part = at_end ? 1.0f : 1.0f - eye_grab_ext_share;
        grab_feed = Limit(rate * part, eye_base_feed_speed);
        if (!at_end && !(feed_blocked && rate > 0))
            rate -= grab_feed;
        if (at_end)
            GrabBlock(36, grab_feed, eye_base_feed_speed);
    }
    else if (at_end && !InWindow(&eye_grab))
        GrabBlock(41, arm_ext_now, rate > 0 ? eye_ext_max : eye_ext_min);

    /* 实测越过旧目标或方向变化时，从当前位置接续，不能先往反方向拉。 */
    if ((grab_ext_goal - arm_ext_now) * rate <= 0)
        grab_ext_goal = arm_ext_now;
    grab_ext_goal += rate * grab_dt;
    grab_ext_goal = arm_ext_now + Limit(grab_ext_goal - arm_ext_now, eye_grab.max_step_mm);
    grab_ext_goal = fmaxf(eye_ext_min, fminf(eye_ext_max, grab_ext_goal));
    ext_motor.Out_Angle = arm_ext_zero + grab_ext_goal / ext_k * ext_dir;
}

/* 仅容忍本件一次明确的不可见。相同帧的5ms轮询不重复计数。
 * 记住上张有效图及稳定进度，停平移、伸缩和下降。绝不拿丢失帧推进。 */
static uint8_t GrabSingleMiss(void)
{
    if (!grab_tracking || eye_object.job != eye_job || eye_object.flags != 0 ||
        (uint32_t)(RTOS_Get_RealTime_Us() - track_stamp) > eye_frame_ms * 1000)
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
    eye_wait = 105;
    if (!GrabSingleMiss())
    {
        if (!EyeLink_Visible(&eye_object))
            GrabVisionBlock(&eye_object, 0);
        GrabPause();
        return;
    }
    BaseMove_P2P(0, 0, 0);
    Lift(arm_lift_now);
    ext_motor.Out_Angle = MotorNode_Get_Angle(&ext_motor);
    grab_ext_goal = arm_ext_now;
    grab_cmd_u = grab_cmd_v = grab_feed = 0;
    grab_tick = RTOS_Get_RealTime_Us();
    GrabBlock(44, eye_stable, fmaxf(eye_min_frames, eye_grab_still_frames));
}

/* G1~G3同一个抓取XY，图像更新速度目标，控制周期连续限加速度。 */
static uint8_t GrabTrack(uint8_t mode)
{
    /* MetricErrors遇到无效帧会清计数，单帧漏检先交给GrabWaitImage。 */
    if (!EyeLink_Visible(&eye_object) || !MetricErrors(&eye_grab))
        return 0;
    uint32_t now = RTOS_Get_RealTime_Us();
    uint8_t fresh = NewObservation();
    if (!fresh && !grab_tracking)
    {
        GrabBlock(26, 0, 0);
        return 0;
    }
    if (fresh)
    {
        uint32_t gap = eye_object.received_us - track_stamp;
        if (!grab_tracking || !gap || gap > eye_frame_ms * 1000)
        {
            grab_have_rate = 0;
            grab_rate_u = grab_rate_v = 0;
            grab_cmd_u = grab_cmd_v = 0;
            grab_ext_goal = arm_ext_now;
            grab_tick = now - 5000U;
            eye_stable = 0;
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
        grab_goal_v = GrabPD(eye_dv, grab_rate_v, eye_grab_kp_v, eye_grab_kd_v, eye_grab_speed_v);
        GrabBlock(31, eye_dv, eye_du);
        GrabStable(mode);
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
    if (eye_step < 1 || eye_step > 3) GrabBlock(0, 0, 0);
    if (!HomeStep(p))
    {
        eye_wait = 100;
        return;
    }
    ArmPose view = Pose(arm_work_yaw, p->observe_ext, p->observe_lift);
    switch (eye_step)
    {
    case 0: /* G0观察位：固定观察伸出，张爪；不再先回一次高位。 */
        eye_wait = 101;
        GrabHoldBase();
        if (!ViewReady(view, p->safe_lift))
            break;
        if (!PrepOpen())
            break;
        if (ArmPose_At(view))
            Enter(1);
        break;
    case 1: /* G1高位跟随，实际进入抓取窗口再确认。 */
    case 2: /* G2仍在高位，图像相对稳定才允许下降。 */
        eye_wait = eye_step == 1 ? 112 : 106;
        if (!GrabTrack(eye_step))
        {
            GrabWaitImage();
            return;
        }
        Lift(p->observe_lift);
        if (eye_step == 1 && InWindow(p))
            Enter(2);
        else if (eye_step == 2 && StillOk() && AtLift(p->observe_lift))
            Enter(3);
        break;
    case 3: /* G3下探也跟随。失去目标立即保持，偏差大只修XY。 */
        eye_wait = 107;
        if (!AtLift(p->contact_lift))
            eye_stable = eye_substep = 0;
        else if (!eye_substep)
        {
            eye_substep = 1;
            eye_stable = 0;
            grab_low_us = RTOS_Get_RealTime_Us();
        }
        if (!GrabTrack(3))
        {
            GrabWaitImage();
            return;
        }
        /* 丢帧重获后，单张图无法判断相对速度。 */
        if (!grab_have_rate)
        {
            Lift(arm_lift_now);
            GrabBlock(43, 1, 2);
            break;
        }
        if (fabsf(eye_du) > eye_grab_drop_window || fabsf(eye_dv) > eye_grab_drop_window ||
            hypotf(grab_rate_u, grab_rate_v) > eye_grab_rel_speed)
        {
            Lift(arm_lift_now);
            eye_stable = 0;
            if (fabsf(eye_du) > eye_grab_drop_window || fabsf(eye_dv) > eye_grab_drop_window)
                GrabBlock(42, fmaxf(fabsf(eye_du), fabsf(eye_dv)), eye_grab_drop_window);
            break;
        }
        Lift(p->contact_lift);
        if (!eye_substep)
            GrabBlock(27, fabsf(arm_lift_now - p->contact_lift), 1.5f);
        if (eye_substep && StillOk() && InWindow(p))
        {
            GrabHoldBase();
            lock_ext = fmaxf(eye_ext_min, fminf(eye_ext_max, arm_ext_now));
            ext_motor.Out_Angle = arm_ext_zero + lock_ext / ext_k * ext_dir;
            Claw_Move_Abs(eye_close_deg);
            close_started = RTOS_Get_RealTime_Us();
            Enter(5);
        }
        break;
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
    case 7: /* G7机构回车盘放料；料盘在车上，底盘原位停车，不再回圆心XY。 */
        eye_wait = 110;
        GrabHoldBase();
        if (ArmPreset_Update())
            Enter(8);
        break;
    case 8:
        GrabHoldBase();
        ItemComplete(1);
        if (eye_active)
            Enter(0);
        break;
    case 9: /* 旧步号兼容：原位等有效物块后回G1重新跟随。 */
        eye_wait = 105;
        GrabPause();
        if (EyeLink_Visible(&eye_object) && NewObservation())
        {
            Enter(1);
        }
        return;
    }
    if (eye_active && eye_step >= 1 && eye_step <= 3)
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
        if (eye_stable > eye_min_frames) eye_stable = eye_min_frames;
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
void EyeStation_Back(void)
{
    volatile EyeSetting *p = &eye_back;
    if (!HomeStep(p))
        return;
    switch (eye_step)
    {
    case 0:
    {
        /* 作业角 -155 就是抓取方向，不再按环号粗转云台；只伸出到本环粗伸出。 */
        ArmPose target = Pose(arm_work_yaw, p->ring_ext[eye_ring - 1], p->approach_lift);
        if (!ViewReady(target, p->safe_lift))
            break;
        if (!PrepOpen())
            break;
        if (BackPoseAt(target))
        {
            EyeLink_Task(3, eye_slot, 1);
            Enter(1);
        }
        break;
    }
    case 1: /* B1只在逼近高度精对齐；锁定云台/伸缩，再下降。 */
        Lift(p->approach_lift);
        if (!TrackArm(p))
        {
            ArmMotor_Hold();
            break;
        }
        if (BackLiftAt(p->approach_lift) && eye_stable >= eye_min_frames)
        {
            back_pick = Pose(arm_yaw_now, arm_ext_now, p->contact_lift);
            Enter(2);
        }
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
                (uint32_t)(RTOS_Get_RealTime_Us() - close_started) < eye_claw_close_ms * 1000)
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
    case 5:
        if (ArmPreset_Update())
            Enter(6);
        break;
    case 6:
        ItemComplete(1);
        if (eye_active)
        {
            eye_home_done = 0; /* 每件回作业角、收回0、最高位，再去看下一件。 */
            Enter(0);
        }
        break;
    }
    (void)BaseAt(home_x, home_y);
}

/* 放置、暂存、码垛：空爪对中一次，每件先取料，再用带料视野对准。 */
static float CarryViewExt(void)
{
    if (eye_station == 5)
        return eye_stack_view_ext;
    return eye_station == 4 ? eye_temp_view_ext : eye_place_view_ext;
}
static float CarryExtra(void)
{
    if (eye_station == 5)
        return eye_stack_extra_mm;
    return eye_station == 4 ? eye_temp_extra_mm : eye_place_extra_mm;
}
static void CarryTarget(void)
{
    /* type2按地面环，type4按本轮车盘取料槽。切换时丢弃转云台前的图。 */
    if (eye_station == 5)
        EyeLink_Task(4, eye_slot, 1);
    else
        EyeLink_Task(2, eye_ring, 1);
}

static void CarryCenter(volatile EyeSetting *p)
{
    uint8_t stack = eye_station == 5;
    ArmPose view = Pose(arm_work_yaw, p->observe_ext, p->observe_lift);
    if (!ViewReady(view, p->safe_lift) || !PrepOpen() ||
        !(stack ? BackPoseAt(view) : ArmPose_At(view)))
    {
        BaseMove_P2P(0, 0, 0);
        return;
    }
    if (stack && !EyeLink_Visible(&eye_object))
    {
        eye_stable = 0;
        eye_wait = 4;
        AlignStop(0);
        return;
    }
    if (!AlignBase(!stack))
        return;

    Loc_Pose pos = Loc_Get();
    home_x = parked_x = pos.x;
    home_y = parked_y = pos.y;
    home_yaw = pos.yaw;
    if (eye_station == 2)
    {
        place_reference = pos;
        place_reference_batch = eye_batch;
        place_reference_valid = 1;
    }
    CarryTarget();
    Enter(stack ? 1 : 2); /* 0x29通知视觉切首件，不发送0x43。 */
}

/* P3 / S2：作业角、带料观察伸出、逼近高度。相机X修云台，Y修伸缩。 */
static void CarryAlign(volatile EyeSetting *p)
{
    if (!eye_substep)
    {
        ArmPose view = Pose(arm_work_yaw, CarryViewExt(), p->approach_lift);
        if (!ViewReady(view, p->safe_lift))
            return;
        CarryTarget();
        last_count = 0;
        eye_substep = 1;
        return;
    }
    Lift(p->approach_lift);
    if (!TrackArm(p))
    {
        ArmMotor_Hold();
        return;
    }
    if (!BackLiftAt(p->approach_lift) || eye_stable < eye_min_frames)
        return;

    /* 仅在锁定这一刻加一次。超出行程保持夹持，不截断到错误落点。 */
    float extra = CarryExtra();
    float end = arm_ext_now + extra;
    if (!isfinite(end) || extra < 0 || end < eye_ext_min || end > eye_ext_max)
    {
        GrabBlock(54, end, eye_ext_max);
        eye_wait = 54;
        ArmMotor_Hold();
        back_track_ready = eye_stable = 0;
        return;
    }
    drop_pose = Pose(arm_yaw_now, end, p->contact_lift);
    Enter(eye_station == 5 ? 3 : 4);
    ArmPose_Move(drop_pose); /* 同一周期补伸、下降。 */
}

/* P4 / S3~S5：三轴实际到位才松爪，软延时和抬升完成后仅回一次43。 */
static void CarryDrop(volatile EyeSetting *p)
{
    if (eye_substep == 0)
    {
        ArmPose_Move(drop_pose);
        if (!ArmPose_At(drop_pose))
            return;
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
        eye_substep = 2;
    }
    ArmPose_Move(drop_pose);
    if (!ArmPose_At(drop_pose))
        return;
    if (eye_station == 5 && eye_step != 5)
    {
        Enter(5);
        eye_substep = 2;
        return;
    }
    arm_release_started = 0;
    ItemComplete(1);
    if (eye_active)
        Enter(eye_station == 5 ? 1 : 2);
}

static void CarryStation(uint8_t pickup, uint8_t align)
{
    volatile EyeSetting *p = Setting();
    if (!HomeStep(p))
        return;
    if (eye_step == 0)
    {
        CarryCenter(p);
        return;
    }
    if (!BaseAt(home_x, home_y))
    {
        eye_wait = 1;
        if (eye_step == align && eye_substep == 1)
        {
            ArmMotor_Hold();
            back_track_ready = eye_stable = 0;
            last_count = eye_object.count;
        }
        return;
    }
    eye_wait = 0;
    if (eye_step == pickup)
    {
        /* 旧预留坐标、空爪示教坐标不能直接用作带料落点。 */
        uint8_t calibrated = eye_station == 5 ? eye_stack_calibrated :
                             eye_station == 4 ? eye_temp_calibrated : eye_place_calibrated;
        if (!calibrated && !arm_preset_busy)
        {
            eye_wait = 55;
            GrabBlock(55, eye_station, 1);
            return;
        }
        if (!arm_preset_busy)
            ArmPreset_Start(eye_tray_pick_pose, 1, p->safe_lift, 1);
        if (ArmPreset_Update())
            Enter(align);
    }
    else if (eye_step == align)
        CarryAlign(p);
    else if (eye_step >= align + 1 && eye_step <= (eye_station == 5 ? 5 : 4))
        CarryDrop(p);
}

/* P0对2号环 → P2取料 → P3带料逼近 → P4补伸下降、放料抬升。 */
void EyeStation_Place(void)
{
    CarryStation(2, 3);
}
/* S0对中间底块 → S1取料 → S2带料逼近 → S3补伸下降 → S4松爪抬升 → S5完成。 */
void EyeStation_Stack(void)
{
    CarryStation(1, 2);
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
    if (!PoseRange(eye_tray_pose.ext, eye_tray_pose.lift) || !PoseRange(0, p->safe_lift) ||
        !PoseRange(p->observe_ext, p->observe_lift) ||
        !PoseRange(p->observe_ext, p->contact_lift))
        return 0;
    if ((eye_station == 1 || eye_station == 3 || eye_station == 5) &&
        !PoseRange(p->observe_ext, p->approach_lift))
        return 0;
    if ((eye_station == 2 || eye_station == 4 || eye_station == 5) &&
        !PoseRange(eye_tray_pick_pose.ext, eye_tray_pick_pose.lift))
        return 0;
    if (eye_station == 1)
        return isfinite(p->target_u) && isfinite(p->target_v) && p->max_step_mm > 0 &&
               p->window_u > 0 && p->window_v > 0 && eye_grab_drop_window > 0 &&
               eye_grab_rel_speed > 0 && eye_grab_ext_share >= 0 && eye_grab_ext_share <= 1;
    if (eye_station == 2 || eye_station == 4 || eye_station == 5)
        return PoseRange(CarryViewExt(), p->approach_lift) && isfinite(p->target_u) &&
               isfinite(p->target_v) && p->window_u > 0 && p->window_v > 0 &&
               p->max_step_mm > 0 && p->max_step_deg > 0;
    for (uint8_t i = 0; i < 3; i++)
        if (!PoseRange(p->ring_ext[i], p->contact_lift))
            return 0;
    return 1;
}
static uint8_t Begin(void)
{
    if (!eye_setup_ready || !eye_task_valid || eye_batch < 1 || eye_batch > 2 || eye_station < 1 ||
        eye_station > 5 || eye_min_frames < 1)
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
        eye_error = 20;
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
    /* 自动抓回沿用刚才环2定位基准，不能把机构晃偏后的当前位置当新基准。 */
    if (eye_station == 3 && latched_station == 2 && place_reference_valid &&
        place_reference_batch == eye_batch && place_reference.src == pos.src)
        pos = place_reference;
    home_x = parked_x = pos.x;
    home_y = parked_y = pos.y;
    home_yaw = pos.yaw;
    eye_item = eye_done = eye_missing = eye_error = eye_teach_mask = 0;
    base_right = base_forward = 0;
    eye_front_valid = 0;                  /* 圆心不再参与前限 */
    /* 行程只在本站启动时授权，运行中可以关闭或缩小，不允许临时扩大。 */
    forward_limit = reverse_limit = 0;
    if (eye_grab_feed_enable && eye_grab_forward_max > 0 && eye_grab_back_max > 0)
    {
        forward_limit = eye_grab_forward_max;
        reverse_limit = eye_grab_back_max;
    }
    feed_blocked = grab_tracking = 0;
    feed_distance = 0;
    lock_ext = 0;
    eye_substep = 0;
    eye_home_done = 0;
    latched_station = eye_station;
    latched_batch = eye_batch;
    arm_release_started = 0;
    eye_paused = 0;
    eye_active = 1;
    mis_stop = 0;
    act_kind = eye_station == 1 ? 1 : eye_station == 3 ? 4 : eye_station == 5 ? 3 : 2;
    NewItem();
    if (eye_station == 2 || eye_station == 4)
        EyeLink_Task(2, 2, 1);
    else if (eye_station == 5)
        EyeLink_Task(4, TraySlotForColor(storage_color[1]), 1);
    Action_PlaceAlign_Reset();
    Enter(0);
    return 1;
}
void EyeStation_Update(void)
{
    uint8_t cmd = eye_cmd;
    eye_cmd = 0;
    if (cmd == 1 && !eye_active)
        (void)Begin();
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
        EyeStation_Resume();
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
        Fail(20);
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
        return eye_step == 0 || eye_step == 2;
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
    if (eye_station == 5 || eye_station == 2 || eye_station == 4)
    {
        if (eye_step != 0)
            return; /* 空爪取料前的粗移只更新基准，保留当前件号。 */
        EyeLink_Task(eye_station == 5 ? 4 : 2, eye_station == 5 ? TraySlotForColor(storage_color[1]) : 2, 1);
    }
    Enter(0);
}

uint8_t EyeStation_VisionJob(void)
{
    if(!eye_active)return 0;
    return eye_item<3?eye_item+1:0;
}
