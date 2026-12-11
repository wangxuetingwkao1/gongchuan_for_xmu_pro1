/* 主机测试只模拟执行器回执，不向硬件发指令。 */
#include "eye_action.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    EyeAction action;
    EyeActionInput in;
    EyeActionOutput out;
    uint32_t now;
    int item_count, ready_count, saw_close, saw_tray;
} Bench;

static void Start(Bench *b, EyeActionKind kind)
{
    memset(b, 0, sizeof(*b));
    b->now = 1000U;
    EyeAction_Init(&b->action, 80U);
    assert(EyeAction_Start(&b->action, kind, 15U, 2U, b->now));
}

static void Inputs(Bench *b)
{
    EyeAction *a = &b->action;
    EyeActionInput *in = &b->in;
    memset(in, 0, sizeof(*in));
    in->now_ms = ++b->now;
    in->applied_goal = b->out.goal;
    in->applied_epoch = b->out.epoch;
    in->axes_valid = in->base_valid = 1U;
    in->axes_at_goal = in->axes_slow = in->base_still = 1U;
    in->servo_wait_done = 1U;
    in->obs.item = a->item;
    in->obs.epoch = a->epoch;
    in->obs.capture_ms = b->now;
    in->obs.status = EYE_VISIBLE;
    in->obs.target = (a->stage >= EYE_LIFT_PICK && a->stage <= EYE_CLOSE) ?
                     a->pick : a->drop;
    in->obs.locked = 1U;
}

static void Tick(Bench *b)
{
    b->out = EyeAction_Tick(&b->action, &b->in);
    assert(b->out.stage == b->action.stage);
    assert(b->out.epoch == b->action.epoch);
    if (b->out.goal == EYE_CLOSE_CLAW) b->saw_close = 1;
    if (b->out.goal == EYE_INDEX_TRAY) b->saw_tray = 1;
    if (b->out.item_done) {
        assert(b->out.stage == EYE_LIFT_EXIT && b->ready_count == 0);
        b->item_count++;
    }
    if (b->out.motion_ready) {
        assert(b->out.stage == EYE_DONE && b->item_count == 1);
        b->ready_count++;
    }
}

static void Until(Bench *b, EyeStage stage)
{
    int i;
    for (i = 0; i < 100 && b->action.stage != stage; ++i) {
        Inputs(b);
        Tick(b);
    }
    assert(b->action.stage == stage);
}

static void Full(EyeActionKind kind, EyeTarget pick, EyeTarget drop)
{
    Bench b;
    int i;
    Start(&b, kind);
    assert(b.action.pick == pick && b.action.drop == drop);
    assert(!EyeAction_Start(&b.action, kind, 16U, 2U, b.now));
    Until(&b, EYE_DONE);
    for (i = 0; i < 3; ++i) { Inputs(&b); Tick(&b); }
    assert(b.saw_close && b.saw_tray && b.ready_count == 1 && b.item_count == 1);
    assert(!EyeAction_Start(&b.action, kind, 15U, 2U, b.now));
    assert(!EyeAction_Start(&b.action, kind, 16U, 0U, b.now));
    assert(EyeAction_Start(&b.action, kind, 16U, 3U, b.now));
}

static void CheckSettle(void)
{
    Bench b;
    Start(&b, EYE_PLACE);
    Until(&b, EYE_TRAY_PICK);
    Inputs(&b);
    b.in.servo_wait_done = 0U;
    Tick(&b);
    assert(b.out.stage == EYE_TRAY_PICK && b.out.goal == EYE_INDEX_TRAY);
    Inputs(&b);
    b.in.applied_epoch--;
    Tick(&b);
    assert(b.out.stage == EYE_TRAY_PICK);
    Inputs(&b);
    b.in.applied_goal = EYE_HOLD;
    Tick(&b);
    assert(b.out.stage == EYE_TRAY_PICK);

    Until(&b, EYE_DOWN_PICK);
    Inputs(&b);
    b.in.axes_slow = 0U;
    Tick(&b);
    assert(b.out.stage == EYE_DOWN_PICK && !b.saw_close);
    Inputs(&b);
    b.in.axes_at_goal = 0U;
    Tick(&b);
    assert(b.out.stage == EYE_DOWN_PICK && !b.saw_close);
    Inputs(&b);
    b.in.base_still = 0U;
    Tick(&b);
    assert(b.out.stage == EYE_STOP_PICK && b.out.goal == EYE_HOLD && !b.saw_close);
}

/* 低位丢帧、错件、未锁稳、超时、位姿无效均不许闭爪。 */
static void LoseBeforeClose(int fault)
{
    Bench b;
    Start(&b, EYE_GRAB);
    Until(&b, EYE_DOWN_PICK);
    Inputs(&b);
    b.in.axes_at_goal = 0U;
    Tick(&b);
    assert(b.out.goal == EYE_LOWER_VERTICAL);
    Inputs(&b);
    switch (fault) {
    case 0: b.in.obs.status = EYE_LOST; break;
    case 1: b.in.obs.epoch--; break;
    case 2: b.in.obs.item--; break;
    case 3: b.in.obs.locked = 0U; break;
    case 4: b.in.obs.capture_ms -= 81U; break;
    case 5: b.in.axes_valid = 0U; break;
    case 6:
        b.in.obs.status = EYE_EXPECTED_OCCLUSION;
        b.in.blind_drop_ok = 1U; b.in.blind_epoch = b.action.epoch;
        break;
    case 7: b.in.obs.capture_ms++; break;
    case 8: b.in.obs.target = EYE_PROCESS_BLOCK; break;
    case 9: b.in.base_valid = 0U; break;
    }
    Tick(&b);
    assert(b.out.stage == EYE_STOP_PICK && b.out.goal == EYE_HOLD && !b.saw_close);
    Inputs(&b);
    b.in.axes_slow = 0U;
    Tick(&b);
    assert(b.out.stage == EYE_STOP_PICK && b.out.goal == EYE_HOLD);
    Inputs(&b); Tick(&b);
    assert(b.out.stage == EYE_LIFT_PICK && b.out.goal == EYE_LIFT_VERTICAL);
    Inputs(&b);
    b.in.axes_at_goal = 0U;
    Tick(&b);
    assert(b.out.stage == EYE_LIFT_PICK && b.out.goal == EYE_LIFT_VERTICAL);
    Until(&b, EYE_DONE);
    assert(b.item_count == 1 && b.ready_count == 1);
}

static void BlindDrop(int allowed)
{
    Bench b;
    Start(&b, EYE_PLACE);
    Until(&b, EYE_DOWN_DROP);
    Inputs(&b);
    b.in.obs.status = EYE_EXPECTED_OCCLUSION;
    b.in.obs.locked = 0U;
    b.in.blind_drop_ok = 1U;
    b.in.blind_epoch = allowed ? b.action.epoch : b.action.epoch - 1U;
    Tick(&b);
    if (!allowed) {
        assert(b.out.stage == EYE_STOP_DROP && b.out.goal == EYE_HOLD);
        return;
    }
    assert(b.out.goal == EYE_LOWER_VERTICAL);
    Inputs(&b);
    b.in.obs.status = EYE_EXPECTED_OCCLUSION;
    b.in.blind_drop_ok = 1U;
    b.in.blind_epoch = b.action.epoch;
    Tick(&b);
    assert(b.out.goal == EYE_OPEN_CLAW && b.out.stage == EYE_RELEASE);
    Inputs(&b);
    b.in.servo_wait_done = 0U;
    Tick(&b);
    assert(!b.out.item_done && b.out.stage == EYE_RELEASE);
    Until(&b, EYE_DONE);
}

static void StopAndClock(void)
{
    Bench b;
    Start(&b, EYE_BACK);
    Until(&b, EYE_CLOSE);
    EyeAction_Stop(&b.action, b.now);
    Inputs(&b); Tick(&b);
    assert(b.out.stage == EYE_STOPPED && b.out.goal == EYE_HOLD);
    assert(!EyeAction_Start(&b.action, EYE_BACK, 16U, 1U, b.now));
    assert(!b.out.item_done && !b.out.motion_ready);

    Start(&b, EYE_GRAB);
    b.now = UINT32_MAX - 6U;
    b.action.entered_ms = b.now;
    Until(&b, EYE_DONE);
}

int main(void)
{
    int i;
    Full(EYE_GRAB, EYE_TURNTABLE_BLOCK, EYE_TRAY_SLOT);
    Full(EYE_PLACE, EYE_TRAY_SLOT, EYE_GROUND_RING);
    Full(EYE_BACK, EYE_PROCESS_BLOCK, EYE_TRAY_SLOT);
    Full(EYE_STACK, EYE_TRAY_SLOT, EYE_STACK_BASE_BLOCK);
    CheckSettle();
    for (i = 0; i < 10; ++i) LoseBeforeClose(i);
    BlindDrop(0);
    BlindDrop(1);
    StopAndClock();
    puts("eye_action: PASS (four actions, settle, loss, blind drop, stop, timer wrap)");
    return 0;
}

