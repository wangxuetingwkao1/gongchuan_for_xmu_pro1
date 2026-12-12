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
static uint8_t teach_index, circle_ready, recovering, transit_started;
static uint8_t latched_station, latched_batch;
static ArmPose back_pick, teach_pose;
static uint32_t track_stamp, align_count, circle_align_count;
static uint8_t opening, contact_ready, fixed_started;
static float home_x, home_y, home_yaw, base_right, base_forward, forward_limit;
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
    transit_started = opening = contact_ready = fixed_started = 0;
    eye_substep = 0;
    eye_step = step;
    entered = RTOS_Get_RealTime_Us();
    eye_stable = 0;
    eye_wait = 0;
    GrabBlock(0, 0, 0);
    last_count = eye_object.count;
    align_count = eye_object.count;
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
    if (distance < eye_base_dead && fabsf(remainderf(home_yaw - p.yaw, 360)) < 0.5f)
    {
        BaseMove_P2P(0, 0, 0);
        return 1;
    }
    float vx = (x - p.x) * 2; /* Loc_Get已是当前场地XY，不能再反转。 */
    float vy = (y - p.y) * 2;
    float magnitude = hypotf(vx, vy);
    if (magnitude > eye_base_hold_speed)
    {
        vx *= eye_base_hold_speed / magnitude;
        vy *= eye_base_hold_speed / magnitude;
    }
    float wz = Limit(remainderf(home_yaw - p.yaw, 360) * DEG2RAD * 2, 0.7f);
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
static void AlignCameraMove(Vec3 error, float gain, float omega)
{
    BaseMove_BackRight(-Limit(error.x * gain, eye_base_hold_speed),
                       -Limit(error.y * gain, eye_base_hold_speed), omega);
}
/* Empty-claw alignment uses new 0x35 x/right,y/down mm and relative yaw.
 * Missing, clipped, ambiguous or stale frames stop alignment immediately. */
static uint8_t AlignBase(uint8_t ring)
{
    (void)ring;
    uint32_t stamp = eye_object.received_us, count = eye_object.count;
    Vec3 raw = {eye_object.u, eye_object.v, 0};
    float yaw = eye_object.yaw;
    if (!EyeLink_Visible(&eye_object) || (uint32_t)(stamp - entered) >= 0x80000000U ||
        !isfinite(yaw) || fabsf(yaw) > 30)
    {
        eye_stable = 0;
        eye_wait = 4;
        BaseMove_P2P(0, 0, 0);
        return 0;
    }
    raw.x = (eye_object.u - eye_align_x) * eye_align_x_dir;
    raw.y = (eye_object.v - eye_align_y) * eye_align_y_dir;
    eye_dv = -raw.x;
    eye_du = -raw.y;
    Vec3 e = Cam_Vec_To_Base(raw);
    uint8_t window = hypotf(e.x, e.y) <= eye_align_dead && fabsf(yaw) <= eye_align_yaw_dead;
    if (count != align_count)
    {
        align_count = count;
        eye_stable = window ? eye_stable + 1 : 0;
    }
    if (!window)
        eye_stable = 0;
    if (eye_stable >= eye_min_frames)
    {
        BaseMove_P2P(0, 0, 0);
        return 1;
    }
    float yaw_dir = (eye_station == 2 || eye_station == 4) ? -1.0f : 1.0f;
    AlignCameraMove(e, eye_align_gain,
                    Limit(yaw_dir * yaw * eye_align_yaw_gain * DEG2RAD, 0.5f));
    return 0;
}/* 每个站启动先回初始姿态：云台作业角(-155)、伸缩完全收回、抬到最高、张爪。
 * 用独立标志，避免打乱原 case 编号。 */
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
static void BaseGoal(void)
{
    float a = home_yaw * DEG2RAD;
    parked_x =
        home_x + (-cosf(a) * base_forward + sinf(a) * base_right);
    parked_y =
        home_y + (-sinf(a) * base_forward - cosf(a) * base_right);
    /* 本车全场X负向前：原料跟随目标不能越过圆心标定出的最前X。 */
    if (eye_front_valid)
        parked_x = fmaxf(eye_front_x, parked_x);
    (void)BaseAt(parked_x, parked_y);
}
/* 原料区不回圆心记录点：停车后以实际位置接续下一次跟随，圆心只保留作前边界。 */
static void GrabHoldBase(void)
{
    BaseMove_P2P(0, 0, 0);
    Loc_Pose pos = Loc_Get();
    if (!pos.valid)
        return;
    float a = home_yaw * DEG2RAD;
    float dx = pos.x - home_x, dy = pos.y - home_y;
    base_forward = fminf(forward_limit, -cosf(a) * dx - sinf(a) * dy);
    base_right = sinf(a) * dx - cosf(a) * dy;
    parked_x = pos.x;
    parked_y = pos.y;
}
/* 视觉暂时不可用时只保持当前伸缩/升降，绝不自动抬升、回位或重开任务。 */
static void GrabPause(void)
{
    Lift(arm_lift_now);
    ext_motor.Out_Angle = MotorNode_Get_Angle(&ext_motor);
    GrabHoldBase();
    eye_stable = 0;
    track_stamp = 0;
}
static uint8_t MetricErrors(volatile EyeSetting *p)
{
    if (!EyeLink_Visible(&eye_object))
    {
        eye_stable = 0;
        return 0;
    }
    /* 旧名du为Y向下误差、dv为X向右误差；线上XY不交换。 */
    float f = 0;
    if (eye_station == 1 && fabsf(p->contact_lift - p->approach_lift) > 0.1f)
        f = (arm_lift_now - p->approach_lift) / (p->contact_lift - p->approach_lift);
    f = fmaxf(0, fminf(1, f));
    eye_du = p->target_u + (p->contact_u - p->target_u) * f - eye_object.v;
    eye_dv = p->target_v + (p->contact_v - p->target_v) * f - eye_object.u;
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
                 eye_station == 2 || eye_station == 4 ? 2 : eye_slot, 1);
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
    BaseMove_P2P(0, 0, 0);
    ArmMotor_Hold();
}
void EyeStation_Resume(void)
{
    if (eye_active)
        eye_paused = 0;
}
uint8_t EyeStation_Owns(void)
{
    return eye_active || eye_cmd != 0 || eye_test_active || eye_test_cmd != 0;
}

/* Grab 只有一条流程：观察位（固定伸出）→ 抓取位；只有“伸缩到最大限位
 * 且底盘到圆心标定后的前限”同时满足，才抬到 approach_lift 进入跟随；
 * 跟随后能跟到目标坐标，再下降到 contact_lift 执行抓取。
 * 动态/静态由 eye_grab_fixed_mode 决定；静态才在抓取高度用固定伸出。 */
static uint8_t ExtAtMax(void)
{
    return arm_ext_now >= eye_ext_max - eye_ext_margin;
}
static uint8_t BaseAtFront(void)
{
    Loc_Pose pos = Loc_Get();
    float a = home_yaw * DEG2RAD;
    float dx = (pos.x - home_x);
    float dy = (pos.y - home_y);
    float actual_forward = -cosf(a) * dx - sinf(a) * dy;
    return circle_ready && pos.valid && actual_forward >= forward_limit - eye_base_dead;
}
static uint8_t GrabAligned(volatile EyeSetting *p)
{
    return eye_stable >= eye_min_frames && InWindow(p);
}
/* 动态闭爪允许继续跟随，伸缩/升降必须到各自当前目标；云台保持正对，不加闭爪门槛。
 * 固定模式另等伸缩低速；动态模式不强制底盘/伸缩完全停下。 */
static uint8_t GrabMechanismReady(volatile EyeSetting *p)
{
    float ext = (ext_motor.Out_Angle - arm_ext_zero) * ext_k / ext_dir;
    return AtLift(p->contact_lift) && fabsf(ext - arm_ext_now) < 1.5f &&
           arm_ext_now >= eye_ext_min && arm_ext_now <= eye_ext_max &&
           (!eye_grab_fixed_mode || abs(MotorNode_Get_Speed(&ext_motor)) < 80);
}
/* 跟随已执行后的转步卡点，只读解释，不替代原来的到位判断。 */
static void GrabProgressBlock(volatile EyeSetting *p, float lift, uint8_t check_ext)
{
    if (!AtLift(lift))
    {
        float error = fabsf(arm_lift_now - lift);
        if (error >= 1.5f) GrabBlock(27, error, 1.5f);
        else GrabBlock(32, abs(MotorNode_Get_Speed(&lift_motor)), 80);
        return;
    }
    if (check_ext)
    {
        float ext = (ext_motor.Out_Angle - arm_ext_zero) * ext_k / ext_dir;
        if (fabsf(ext - arm_ext_now) >= 1.5f)
        {
            GrabBlock(28, fabsf(ext - arm_ext_now), 1.5f);
            return;
        }
        if (arm_ext_now < eye_ext_min || arm_ext_now > eye_ext_max)
        {
            GrabBlock(33, arm_ext_now, arm_ext_now < eye_ext_min ? eye_ext_min : eye_ext_max);
            return;
        }
        if (eye_grab_fixed_mode && abs(MotorNode_Get_Speed(&ext_motor)) >= 80)
        {
            GrabBlock(35, abs(MotorNode_Get_Speed(&ext_motor)), 80);
            return;
        }
    }
    if (InWindow(p)) GrabBlock(24, eye_stable, eye_min_frames);
    else if (eye_block != 26) GrabBlock(31, eye_dv, eye_du);
}
static uint8_t GrabTrack(void)
{
    volatile EyeSetting *p = &eye_grab;
    if (!MetricErrors(p))
    {
        GrabVisionBlock(&eye_object, 0);
        return 0;
    }
    last_good = RTOS_Get_RealTime_Us();
    if (!NewObservation())
    {
        GrabBlock(26, 0, 0);
        return 1;
    }
    GrabBlock(31, eye_dv, eye_du); /* 本帧已执行跟随；记录相机X/Y误差mm。 */
    float dt =
        track_stamp ? fminf(0.15f, (float)(eye_object.received_us - track_stamp) * 1e-6f) : 0;
    track_stamp = eye_object.received_us;
    base_right += Limit(p->gain_u * eye_dv, p->max_step_mm);
    base_right = Limit(base_right, eye_grab_lateral_max);
    float ext = arm_ext_now + Limit(p->gain_v * eye_du, p->max_step_mm);
    ext = fmaxf(eye_ext_min, fminf(eye_ext_max, ext));
    ext_motor.Out_Angle = arm_ext_zero+ext / ext_k * ext_dir;
    /* 伸缩到最长且底盘还没到前限：底盘继续向前；到最短：底盘后退。 */
    if (arm_ext_now >= eye_ext_max - eye_ext_margin && p->gain_v * eye_du > 0)
        base_forward += eye_base_feed_speed * dt;
    if (arm_ext_now <= eye_ext_min + eye_ext_margin && p->gain_v * eye_du < 0)
        base_forward -= eye_base_feed_speed * dt;
    base_forward = fmaxf(-eye_grab_back_max, fminf(forward_limit, base_forward));
    eye_stable = InWindow(p) ? eye_stable + 1 : 0;
    if (eye_stable > eye_min_frames)
        eye_stable = eye_min_frames;
    return 1;
}
/* G1：圆心X/Y同时参与底盘逼近；航向锁进入原料站时的方向。 */
static uint8_t AlignCircle(void)
{
    Loc_Pose pos = Loc_Get();
    if (!EyeLink_Visible(&eye_circle) || !pos.valid ||
        (uint32_t)(eye_circle.received_us - entered) >= 0x80000000U)
    {
        eye_stable = 0;
        eye_wait = 102;
        if (!pos.valid) GrabBlock(30, 0, 1);
        else GrabVisionBlock(&eye_circle, 1);
        BaseMove_P2P(0, 0, 0);
        return 0;
    }
    eye_dv = eye_circle_stop_v - eye_circle.u; /* 目标X减当前X，mm。 */
    eye_du = eye_circle_stop_u - eye_circle.v; /* 目标Y减当前Y，mm。 */
    float yaw_error = remainderf(home_yaw - pos.yaw, 360);
    uint8_t aligned = hypotf(eye_dv, eye_du) <= eye_circle_dead && fabsf(yaw_error) < 0.5f;
    eye_wait = 103;
    if (!aligned)
        eye_stable = 0;
    if (circle_align_count != eye_circle.count)
    {
        circle_align_count = eye_circle.count;
        if (aligned && eye_stable < eye_min_frames)
            eye_stable++;
    }
    if (eye_stable >= eye_min_frames)
    {
        BaseMove_P2P(0, 0, 0);
        eye_wait = 0;
        GrabBlock(0, 0, 0);
        return 1;
    }
    if (hypotf(eye_dv, eye_du) > eye_circle_dead)
        GrabBlock(21, hypotf(eye_dv, eye_du), eye_circle_dead);
    else if (fabsf(yaw_error) >= 0.5f)
        GrabBlock(22, fabsf(yaw_error), 0.5f);
    else
        GrabBlock(23, eye_stable, eye_min_frames);
    Vec3 error = Cam_Vec_To_Base((Vec3){-eye_dv, -eye_du, 0});
    AlignCameraMove(aligned ? (Vec3){0, 0, 0} : error, eye_circle_gain,
                    Limit(yaw_error * DEG2RAD * 2, 0.7f));
    return 0;
}
void EyeStation_Grab(void)
{
    volatile EyeSetting *p = &eye_grab;
    eye_wait = 0;
    GrabBlock(0, 0, 0);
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
    case 1: /* G1圆心XY逼近到位后，把实际定位记为最前限位。 */
        if (!circle_ready)
        {
            if (!AlignCircle())
                return; /* 本步拥有底盘输出，不能被尾部BaseGoal覆盖。 */
            Loc_Pose center = Loc_Get();
            home_x = parked_x = eye_front_x = center.x;
            home_y = parked_y = eye_front_y = center.y;
            home_yaw = eye_front_yaw = center.yaw;
            base_forward = base_right = forward_limit = 0;
            eye_front_valid = circle_ready = 1;
            eye_stable = 0;
            last_count = eye_object.count; /* 对圆心时看到的旧物块帧不直接用于抓取确认。 */
            return;
        }
        GrabHoldBase(); /* 圆心已标定，只等物块新帧；不把车拉回标定XY。 */
        if (MetricErrors(p) && NewObservation())
            eye_stable++;
        eye_wait = 106;
        GrabBlock(24, eye_stable, eye_min_frames);
        if (!EyeLink_Visible(&eye_object))
        {
            eye_wait = 105;
            eye_stable = 0;
            GrabVisionBlock(&eye_object, 0);
        }
        if (eye_stable >= eye_min_frames)
            Enter(2);
        return;
    case 2: /* G2：实际伸缩/升降和新帧窗口到位才闭爪；已对准的行程端点也允许抓。 */
        eye_wait = !AtLift(p->contact_lift) ? 107 : !GrabMechanismReady(p) ? 108 : 106;
        if (eye_grab_fixed_mode)
        {
            if (!fixed_started)
            {
                ext_motor.Out_Angle = arm_ext_zero + eye_grab_extend_mm / ext_k * ext_dir;
                fixed_started = 1;
            }
            Lift(p->contact_lift);
            if (AtLift(p->contact_lift) &&
                fabsf(arm_ext_now - eye_grab_extend_mm) < 1.5f &&
                abs(MotorNode_Get_Speed(&ext_motor)) < 80 &&
                GrabMechanismReady(p) && MetricErrors(p))
            {
                /* 固定伸出也必须在抓取高度收到连续新帧对准，不能盲闭爪。 */
                if (NewObservation())
                    eye_stable = InWindow(p) ? eye_stable + 1 : 0;
                if (GrabAligned(p))
                {
                    Claw_Move_Abs(eye_close_deg);
                    close_started = RTOS_Get_RealTime_Us();
                    Enter(5);
                    break;
                }
            }
            else
                eye_stable = 0;
            if (ExtAtMax() && BaseAtFront() && !InWindow(p))
            {
                Lift(p->approach_lift);
                Enter(3);
            }
            break;
        }
        if (!GrabTrack())
        {
            eye_wait = 105;
            GrabPause();
            return;
        }
        Lift(p->contact_lift);
        if (!GrabMechanismReady(p))
            eye_stable = 0;
        GrabProgressBlock(p, p->contact_lift, 1);
        if (GrabMechanismReady(p) && GrabAligned(p))
        {
            Claw_Move_Abs(eye_close_deg);
            close_started = RTOS_Get_RealTime_Us();
            Enter(5);
            break;
        }
        if (ExtAtMax() && BaseAtFront() && !InWindow(p))
        {
            Lift(p->approach_lift);
            Enter(3);
        }
        break;
    case 3: /* G3双限位后的跟随观察；即使仍在端点，对准后也允许回G2。 */
        eye_wait = 106;
        if (!GrabTrack())
        {
            eye_wait = 105;
            GrabPause();
            return;
        }
        Lift(p->approach_lift);
        GrabProgressBlock(p, p->approach_lift, 0);
        if (AtLift(p->approach_lift) && GrabAligned(p))
            Enter(2);
        break;
    case 4: /* G4保留：任何路径回到抓取都从G2重新执行。 */
        Enter(2);
        break;
    case 5: /* G5夹紧保持；动态在闭爪期间继续跟。 */
        eye_wait = 109;
        if (!arm_holding)
        {
            if ((uint32_t)(RTOS_Get_RealTime_Us() - close_started) <
                    eye_claw_close_ms * 1000 ||
                fabsf(claw_servo.Servo_angle - claw_tar) > 1)
            {
                if (!eye_grab_fixed_mode && !GrabTrack())
                {
                    /* 闭爪遮住物块时停止跟随，完成已有闭爪等待，不假报丢物。 */
                    GrabPause();
                    return;
                }
                break;
            }
            arm_holding = 1;
        }
        if (arm_holding)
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
    case 9: /* 旧步号兼容：原位等有效物块，不再抬高或回观察位。 */
        eye_wait = 105;
        GrabPause();
        if (EyeLink_Visible(&eye_object) && NewObservation())
        {
            recovering = 0;
            Enter(2);
        }
        return;
    }
    if (eye_active && (eye_step == 2 || eye_step == 3 || eye_step == 5))
        BaseGoal();

}

/* 放置参数：eye_align_x/y是2号环在相机里的目标mm，只做一次观察位精定位。
 * observe_lift是对准2号环的高度；approach_lift为旧参数，本版不再使用。
 * ring_yaw是相对作业角偏移，ring_ext是相对上电收回零位的伸出；
 * contact_lift是三个环共用的放料高度。固定车盘取料口用eye_tray_pose。 */
void EyeStation_Place(void)
{
    volatile EyeSetting *p = Setting();
    if (!HomeStep(p))
        return;
    /* 第二/三件必须先回记录的底盘XY/yaw，再推进取料、下降与张爪。 */
    if (eye_step >= 2 && !BaseAt(home_x, home_y))
    {
        eye_wait = 1;
        return;
    }
    ArmPose view = Pose(arm_work_yaw, p->observe_ext, p->observe_lift);
    switch (eye_step)
    {
    case 0:
    case 1:
        /* P1只保留旧步号兼容；不再下降做第二次精定位。 */
        if (!ViewReady(view, p->safe_lift))
        {
            BaseAt(home_x, home_y);
            break;
        }
        if (eye_step == 0 && !PrepOpen())
        {
            BaseAt(home_x, home_y);
            break;
        }
        if (!ArmPose_At(view))
        {
            BaseAt(home_x, home_y);
            break;
        }
        if (!EyeLink_Visible(&eye_object))
        {
            eye_wait = 4;
            BaseMove_P2P(0, 0, 0);
            break;
        }
        if (AlignBase(1))
        {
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
            Enter(2);
        }
        return; /* 底盘视觉精定位拥有本周期输出。 */
    case 2:
        if (!arm_preset_busy)
            ArmPreset_Start(eye_tray_pose, 1, p->safe_lift, 1);
        if (ArmPreset_Update())
        {
            ArmPose target =
                Pose(arm_work_yaw+p->ring_yaw[eye_ring - 1], p->ring_ext[eye_ring - 1], p->contact_lift);
            ArmPreset_Start(target, 0, p->safe_lift, 0);
            Enter(3);
        }
        break;
    case 3:
        if (ArmPreset_Update())
            Enter(4);
        break;
    case 4:
        ItemComplete(1);
        if (eye_active)
            Enter(2);
        break;
    }
}

/* B0~B6：横向修云台、纵向修伸缩，再复核两轴。位置和窗口参数见eye_back。 */
/* 空爪在逼近高度使用当前新观测；X向右修云台，Y向下修伸缩。
 * 每帧只修正一次，不在5ms循环里重复累加同一帧误差。 */
static uint8_t TrackArm(volatile EyeSetting *p)
{
    if (!MetricErrors(p))
    {
        GrabVisionBlock(&eye_object, 0);
        return 0;
    }
    last_good = RTOS_Get_RealTime_Us();
    if (!NewObservation())
    {
        GrabBlock(26, 0, 0);
        return 1;
    }
    GrabBlock(31, eye_dv, eye_du); /* 本帧已执行跟随；记录相机X/Y误差mm。 */
    Gimbal_Move_Abs(gimbal_tar + Limit(p->gain_u * eye_dv, p->max_step_deg));
    float ext = arm_ext_now + Limit(p->gain_v * eye_du, p->max_step_mm);
    ext = fmaxf(eye_ext_min, fminf(eye_ext_max, ext));
    ext_motor.Out_Angle = arm_ext_zero + ext / ext_k * ext_dir;
    eye_stable = InWindow(p) ? eye_stable + 1 : 0;
    if (eye_stable > eye_min_frames)
        eye_stable = eye_min_frames;
    return 1;
}
/* 抓回参数：safe_lift最高位，ring_ext为各环开始看料的伸出，
 * approach_lift开始看料，contact_lift实际闭爪高度；作业角用arm_work_yaw。
 * target_u/contact_u是相机Y，target_v/contact_v是相机X，单位都为mm。 */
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
        if (ArmPose_At(target))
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
        if (AtLift(p->approach_lift) && eye_stable >= eye_min_frames && ArmMotor_Settled())
        {
            back_pick = Pose(arm_yaw_now, arm_ext_now, p->contact_lift);
            Enter(2);
        }
        break;
    case 2: /* B2锁定两轴下探，不用低位视觉再次精对齐。 */
        ArmPose_Move(back_pick);
        if (ArmPose_At(back_pick))
            Enter(3);
        break;
    case 3:
        if (ArmPose_At(back_pick))
            Enter(4);
        break;
    case 4: /* B4实际三轴到位后闭爪；夹物等待后才抬高。 */
        if (eye_substep == 0)
        {
            ArmPose_Move(back_pick);
            if (!ArmPose_At(back_pick))
                break;
            Claw_Move_Abs(eye_close_deg);
            arm_holding = 1;
            close_started = RTOS_Get_RealTime_Us();
            eye_substep = 1;
        }
        if (eye_substep == 1)
        {
            if (!ArmPose_At(back_pick) || fabsf(claw_servo.Servo_angle - claw_tar) > 1 ||
                (uint32_t)(RTOS_Get_RealTime_Us() - close_started) < eye_claw_close_ms * 1000)
                break;
            Lift(p->safe_lift);
            eye_substep = 2;
        }
        if (eye_substep == 2 && AtLift(p->safe_lift))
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

/* 码垛参数：observe_lift/observe_ext先看中间底块；approach_lift开始示教。
 * 每件S1精对齐并记录当前环，再S2取盘料、S3放料；S5完成后发43换下一件。
 * S1不使用ring_yaw/ring_ext固定表；相对视觉偏差逐帧修正后，
 * eye_taught按地面环1~3存实测绝对姿态，S3回放，不拿目标高度冒充测量。 */
void EyeStation_Stack(void)
{
    volatile EyeSetting *p = &eye_stack;
    if (!HomeStep(p))
        return;
    if (eye_step >= 2 && eye_step <= 4)
    {
        Loc_Pose pos = Loc_Get();
        if (recovering || hypotf(pos.x - home_x, pos.y - home_y) > eye_teach_drift ||
            fabsf(remainderf(pos.yaw - home_yaw, 360)) > 0.5f)
        {
            /* Release may already have placed a block; do not replay the same item blindly. */
            if (arm_release_started && !recovering)
            {
                Fail(34);
                return;
            }
            eye_error = 13;
            /* 有料时先回原槽，重新空爪示教。 */
            if (!recovering)
            {
                ArmPreset_Cancel();
                if (arm_holding)
                    ArmPreset_Start(eye_tray_pose, 0, p->safe_lift, 1);
                recovering = 1;
            }
            if (recovering == 1)
            {
                if (!ArmPreset_Update())
                {
                    BaseMove_P2P(0, 0, 0);
                    return;
                }
                /* 从车盘回到本件刚记录的看料位置，不使用固定三环伸出表。 */
                ArmPose view = eye_taught[eye_ring - 1];
                view.lift = p->approach_lift;
                ArmTransit_Start(view, p->safe_lift);
                recovering = 2;
            }
            if (recovering == 2)
            {
                if (!ArmTransit_Update())
                {
                    BaseMove_P2P(0, 0, 0);
                    return;
                }
                recovering = 3;
            }
            /* 回原底盘基准后，只重新示教本件；不向视觉索取已切走的2号底块。 */
            if (!BaseAt(home_x, home_y))
                return;
            eye_teach_mask &= (uint8_t)~(1U << (eye_ring - 1));
            teach_index = eye_item;
            recovering = arm_release_started = 0;
            Enter(1);
            return;
        }
    }
    switch (eye_step)
    {
    case 0:
    {
        ArmPose view = Pose(arm_work_yaw, p->observe_ext, p->observe_lift);
        if (!ViewReady(view, p->safe_lift))
        {
            BaseAt(home_x, home_y);
            break;
        }
        if (!PrepOpen())
        {
            BaseAt(home_x, home_y);
            break;
        }
        /* S0用0x35空爪定位2号底块，目标颜色查第一轮任务码。 */
        EyeLink_Task(4, TraySlotForColor(storage_color[1]), 0);
        if (!ArmPose_At(view) || !EyeLink_Visible(&eye_object))
        {
            BaseAt(home_x, home_y);
            break;
        }
        if (AlignBase(0))
        {
            Loc_Pose pos = Loc_Get();
            home_x = pos.x;
            home_y = pos.y;
            home_yaw = pos.yaw;
            teach_index = eye_item;
            eye_teach_mask = 0;
            Enter(1);
            eye_substep = 0;
        }
        return;
    }
    case 1:
        if (eye_substep == 0)
        {
            /* 从当前实际姿态开始下一环示教，不走三环固定伸出/云台表。
             * 先只抬回逼近高度，后续由视觉相对XY修正云台和伸缩。 */
            if (!transit_started)
            {
                teach_pose = Pose(arm_yaw_now, arm_ext_now, p->approach_lift);
                transit_started = 1;
            }
            ArmPose_Move(teach_pose);
            if (ArmPose_At(teach_pose))
            {
                EyeLink_Task(4, TraySlotForColor(storage_color[teach_index]), 1);
                eye_substep = 1;
            }
        }
        else if (eye_substep == 1)
        {
            Lift(p->approach_lift);
            if (!TrackArm(p))
            {
                ArmMotor_Hold();
                break;
            }
            if (AtLift(p->approach_lift) && eye_stable >= eye_min_frames && ArmMotor_Settled())
            {
                teach_pose = Pose(arm_yaw_now, arm_ext_now, p->contact_lift);
                eye_substep = 2;
            }
        }
        else /* 已精对齐：锁定云台/伸缩下降，只等实际反馈到位。 */
        {
            ArmPose_Move(teach_pose);
            if (ArmPose_At(teach_pose))
            {
                eye_taught[teach_index] = Pose(arm_yaw_now, arm_ext_now, arm_lift_now);
                eye_teach_mask |= (uint8_t)(1U << teach_index);
                /* 当前环记好就取本件物料，不等另外两环；这里不发43。 */
                Enter(2);
            }
        }
        break;
    case 2:
        if (!arm_preset_busy)
            ArmPreset_Start(eye_tray_pose, 1, p->safe_lift, 1);
        if (ArmPreset_Update())
        {
            ArmPreset_Start(eye_taught[eye_ring - 1], 0, p->safe_lift, 0);
            Enter(3);
        }
        break;
    case 3:
        if (ArmPreset_Update())
            Enter(4);
        break;
    case 4:
        Enter(5);
        break;
    case 5:
        ItemComplete(1); /* 物料已放好且机构抬起，才回真实完成43。 */
        if (eye_active)
        {
            teach_index = eye_item;
            arm_release_started = 0;
            Enter(1); /* 视觉收到43后切下一底块，本机再示教下一环。 */
        }
        break;
    }
    (void)BaseAt(home_x, home_y);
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
    if (eye_station == 1)
        return !eye_grab_fixed_mode || PoseRange(eye_grab_extend_mm, p->contact_lift);
    if (eye_station == 5)
        return 1; /* 码垛由相对视觉修正示教，不读取固定三环姿态表。 */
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
    circle_ready = recovering = 0;
    circle_align_count = 0;
    eye_front_valid = 0;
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
        return eye_step <= 2;
    if (eye_station == 3)
        return eye_step <= 1; /* 锁定两轴下探后不再被粗移打断。 */
    return eye_station == 5 && eye_step <= 2 && !(eye_step == 1 && eye_substep == 2);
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
    home_x = p.x;
    home_y = p.y;
    home_yaw = p.yaw;
    base_forward = base_right = 0;
    eye_teach_mask = 0;
    circle_ready = 0;
    EyeLink_Task(eye_station == 1   ? 1
                 : eye_station == 3 ? 3
                 : eye_station == 5 ? 4
                                    : 2,
                 eye_station == 2 || eye_station == 4 ? 2 : eye_slot, 1);
    last_good = RTOS_Get_RealTime_Us();
    if (eye_station == 5 && eye_item > 0)
    {
        teach_index = eye_item;
        Enter(1);
    }
    else
        Enter(0);
}

uint8_t EyeStation_VisionJob(void)
{
    if(!eye_active)return 0;
    if(eye_station==5 && eye_step==1)return teach_index+1;
    return eye_item<3?eye_item+1:0;
}
