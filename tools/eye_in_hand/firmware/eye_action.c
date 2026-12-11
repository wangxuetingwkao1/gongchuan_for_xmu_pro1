#include "eye_action.h"

#include <string.h>

static void Enter(EyeAction *a, EyeStage stage, uint32_t now)
{
    a->stage = stage;
    a->entered_ms = now;
    a->epoch++;
    a->lower_started = 0U;
}

void EyeAction_Init(EyeAction *a, uint32_t max_frame_age_ms)
{
    memset(a, 0, sizeof(*a));
    a->max_frame_age_ms = max_frame_age_ms;
}

int EyeAction_Start(EyeAction *a, EyeActionKind kind, uint32_t item,
                    uint8_t slot, uint32_t now)
{
    if ((a->stage != EYE_IDLE && a->stage != EYE_DONE) ||
        item <= a->item || slot < 1U || slot > 3U ||
        a->max_frame_age_ms == 0U || a->max_frame_age_ms >= 0x80000000U)
        return 0;

    switch (kind) {
    case EYE_GRAB:  a->pick = EYE_TURNTABLE_BLOCK; a->drop = EYE_TRAY_SLOT; break;
    case EYE_PLACE: a->pick = EYE_TRAY_SLOT; a->drop = EYE_GROUND_RING; break;
    case EYE_STACK: a->pick = EYE_TRAY_SLOT; a->drop = EYE_STACK_BASE_BLOCK; break;
    case EYE_BACK:  a->pick = EYE_PROCESS_BLOCK; a->drop = EYE_TRAY_SLOT; break;
    default: return 0;
    }

    a->item = item;
    a->kind = kind;
    a->slot = slot;
    Enter(a, EYE_LIFT_PICK, now);
    return 1;
}

void EyeAction_Stop(EyeAction *a, uint32_t now)
{
    if (a->stage != EYE_STOPPED)
        Enter(a, EYE_STOPPED, now);
}

static int IsPickStage(EyeStage stage)
{
    return (stage >= EYE_LIFT_PICK && stage <= EYE_CLOSE) || stage == EYE_STOP_PICK;
}

static int Applied(const EyeAction *a, const EyeActionInput *in, EyeGoal goal)
{
    return in->applied_epoch == a->epoch && in->applied_goal == goal;
}

static int Positioned(const EyeActionInput *in)
{
    return in->axes_at_goal && in->axes_slow && in->base_still;
}

static int Fresh(const EyeAction *a, const EyeActionInput *in, EyeTarget target)
{
    const EyeObservation *o = &in->obs;
    /* 比较使用无符号毫秒差，允许板端计时器回卷。 */
    return o->item == a->item && o->epoch == a->epoch && o->target == target &&
           in->now_ms - o->capture_ms <= a->max_frame_age_ms &&
           o->capture_ms - a->entered_ms < 0x80000000U;
}

static int CanLower(const EyeAction *a, const EyeActionInput *in, EyeTarget target)
{
    if (target == EYE_TRAY_SLOT)
        return 1;
    if (!Fresh(a, in, target))
        return 0;
    if (in->obs.status == EYE_VISIBLE)
        return in->obs.locked;
    return a->stage == EYE_DOWN_DROP && in->obs.status == EYE_EXPECTED_OCCLUSION &&
           in->blind_drop_ok && in->blind_epoch == a->epoch;
}

static EyeActionOutput Output(const EyeAction *a, const EyeActionInput *in)
{
    EyeActionOutput out = {0};
    out.item = a->item;
    out.epoch = a->epoch;
    out.slot = a->slot;
    out.stage = a->stage;
    out.target = IsPickStage(a->stage) ? a->pick : a->drop;
    out.goal = EYE_HOLD;
    if (!in->axes_valid || !in->base_valid)
        return out;

    switch (a->stage) {
    case EYE_LIFT_PICK: case EYE_LIFT_CARRY: case EYE_LIFT_EXIT:
        out.goal = EYE_LIFT_VERTICAL; break;
    case EYE_TRAY_PICK: case EYE_TRAY_DROP:
        out.goal = EYE_INDEX_TRAY; break;
    case EYE_ABOVE_PICK: case EYE_ABOVE_DROP:
        if (out.target == EYE_TRAY_SLOT)
            out.goal = EYE_MOVE_ABOVE_SLOT;
        else if (Fresh(a, in, out.target) && in->obs.status == EYE_VISIBLE)
            out.goal = EYE_TRACK_ABOVE;
        break;
    case EYE_OPEN_FOR_PICK:
        if (out.target == EYE_TRAY_SLOT ||
            (Fresh(a, in, out.target) && in->obs.status == EYE_VISIBLE && in->obs.locked))
            out.goal = EYE_OPEN_CLAW;
        break;
    case EYE_RELEASE:
        out.goal = EYE_OPEN_CLAW; break;
    case EYE_DOWN_PICK: case EYE_DOWN_DROP:
        if (in->base_still && CanLower(a, in, out.target))
            out.goal = EYE_LOWER_VERTICAL;
        break;
    case EYE_CLOSE: out.goal = EYE_CLOSE_CLAW; break;
    case EYE_PARK:  out.goal = EYE_PARK_ABOVE; break;
    default: break;
    }
    return out;
}

EyeActionOutput EyeAction_Tick(EyeAction *a, const EyeActionInput *in)
{
    EyeActionOutput out = Output(a, in);
    EyeGoal goal = out.goal;
    int applied = Applied(a, in, goal);
    int arrived = applied && Positioned(in);
    uint8_t item_done = 0U, motion_ready = 0U;
    int pick = IsPickStage(a->stage);
    EyeStage recovery = pick ? EYE_STOP_PICK : EYE_STOP_DROP;

    if (!in->axes_valid || !in->base_valid) {
        if (a->stage == EYE_DOWN_PICK || a->stage == EYE_DOWN_DROP ||
            a->stage == EYE_OPEN_FOR_PICK || a->stage == EYE_ABOVE_PICK ||
            a->stage == EYE_ABOVE_DROP)
            Enter(a, recovery, in->now_ms);
        return Output(a, in);
    }

    switch (a->stage) {
    case EYE_STOP_PICK: case EYE_STOP_DROP:
        if (applied && in->axes_slow && in->base_still)
            Enter(a, pick ? EYE_LIFT_PICK : EYE_LIFT_CARRY, in->now_ms);
        break;
    case EYE_LIFT_PICK: case EYE_LIFT_CARRY:
        if (arrived) {
            if (pick)
                Enter(a, a->pick == EYE_TRAY_SLOT ? EYE_TRAY_PICK : EYE_ABOVE_PICK, in->now_ms);
            else
                Enter(a, a->drop == EYE_TRAY_SLOT ? EYE_TRAY_DROP : EYE_ABOVE_DROP, in->now_ms);
        }
        break;
    case EYE_TRAY_PICK: case EYE_TRAY_DROP:
        if (arrived && in->servo_wait_done)
            Enter(a, pick ? EYE_ABOVE_PICK : EYE_ABOVE_DROP, in->now_ms);
        break;
    case EYE_ABOVE_PICK: case EYE_ABOVE_DROP:
        if (goal != EYE_HOLD && arrived &&
            (out.target == EYE_TRAY_SLOT || in->obs.locked))
            Enter(a, pick ? EYE_OPEN_FOR_PICK : EYE_DOWN_DROP, in->now_ms);
        break;
    case EYE_OPEN_FOR_PICK:
        if (goal == EYE_OPEN_CLAW && arrived && in->servo_wait_done)
            Enter(a, EYE_DOWN_PICK, in->now_ms);
        else if (goal == EYE_HOLD && ((Fresh(a, in, out.target) &&
                 in->obs.status != EYE_NO_FRAME) ||
                 in->now_ms - a->entered_ms > a->max_frame_age_ms))
            Enter(a, recovery, in->now_ms);
        break;
    case EYE_DOWN_PICK: case EYE_DOWN_DROP:
        if (goal == EYE_LOWER_VERTICAL) {
            if (arrived)
                Enter(a, pick ? EYE_CLOSE : EYE_RELEASE, in->now_ms);
        } else if (a->lower_started || !in->base_still ||
                   (Fresh(a, in, out.target) && in->obs.status != EYE_NO_FRAME) ||
                   in->now_ms - a->entered_ms > a->max_frame_age_ms) {
            /* 撤下行目标，先等底盘和三轴停稳，再只提 Z 到观察高度。 */
            Enter(a, recovery, in->now_ms);
        }
        break;
    case EYE_CLOSE: case EYE_RELEASE:
        if (arrived && in->servo_wait_done) {
            item_done = (uint8_t)(a->stage == EYE_RELEASE);
            Enter(a, pick ? EYE_LIFT_CARRY : EYE_LIFT_EXIT, in->now_ms);
        }
        break;
    case EYE_LIFT_EXIT:
        if (arrived) Enter(a, EYE_PARK, in->now_ms);
        break;
    case EYE_PARK:
        if (arrived) {
            Enter(a, EYE_DONE, in->now_ms);
            motion_ready = 1U;
        }
        break;
    default: break;
    }

    out = Output(a, in);
    if (out.goal == EYE_LOWER_VERTICAL)
        a->lower_started = 1U;
    out.item_done = item_done;
    out.motion_ready = motion_ready;
    return out;
}

