#ifndef EYE_ACTION_H
#define EYE_ACTION_H

#include <stdint.h>

/* 与桌面板原动作编号一致。一个 item 表示一次取、转运、放、退出。 */
typedef enum {
    EYE_GRAB = 1, EYE_PLACE, EYE_STACK, EYE_BACK
} EyeActionKind;

typedef enum {
    EYE_TURNTABLE_BLOCK, EYE_TRAY_SLOT, EYE_GROUND_RING,
    EYE_STACK_BASE_BLOCK, EYE_PROCESS_BLOCK
} EyeTarget;

typedef enum {
    EYE_IDLE, EYE_LIFT_PICK, EYE_TRAY_PICK, EYE_ABOVE_PICK,
    EYE_OPEN_FOR_PICK, EYE_DOWN_PICK, EYE_CLOSE, EYE_LIFT_CARRY,
    EYE_TRAY_DROP, EYE_ABOVE_DROP, EYE_DOWN_DROP, EYE_RELEASE,
    EYE_LIFT_EXIT, EYE_PARK, EYE_DONE,
    EYE_STOP_PICK, EYE_STOP_DROP, EYE_STOPPED
} EyeStage;

typedef enum {
    EYE_HOLD, EYE_LIFT_VERTICAL, EYE_INDEX_TRAY, EYE_TRACK_ABOVE,
    EYE_MOVE_ABOVE_SLOT, EYE_OPEN_CLAW, EYE_LOWER_VERTICAL,
    EYE_CLOSE_CLAW, EYE_PARK_ABOVE
} EyeGoal;

typedef enum {
    EYE_NO_FRAME, EYE_VISIBLE, EYE_LOST, EYE_EXPECTED_OCCLUSION
} EyeVisibility;

typedef struct {
    uint32_t item, epoch, capture_ms;    /* 曝光已换算到板端单调时钟 */
    EyeTarget target;
    EyeVisibility status;
    uint8_t locked;                     /* 本件正确颜色/环/跟踪，位置、相对速度稳定 */
} EyeObservation;

typedef struct {
    uint32_t now_ms, applied_epoch;
    EyeGoal applied_goal;               /* 实际下发给控制器的目标，不可填期望值 */
    uint8_t axes_valid, base_valid;
    uint8_t axes_at_goal, axes_slow, base_still;
    uint8_t servo_wait_done;            /* 从本 epoch 实际发 PWM 起计时 */
    /* 只对本阶段静态落放有效，适配层已验证短行程、时限及平面误差。 */
    uint32_t blind_epoch;
    uint8_t blind_drop_ok;
    EyeObservation obs;
} EyeActionInput;

typedef struct {
    uint32_t item, epoch, entered_ms, max_frame_age_ms;
    EyeActionKind kind;
    EyeStage stage;
    EyeTarget pick, drop;
    uint8_t slot;
    uint8_t lower_started;
} EyeAction;

typedef struct {
    uint32_t item, epoch;
    uint8_t slot;
    EyeTarget target;
    EyeStage stage;
    EyeGoal goal;
    uint8_t item_done, motion_ready;    /* 单次事件，先后两次返回 */
} EyeActionOutput;

/* 每次启动会话先 Init。本会话 item 从 1 严格递增，slot 是车槽 1..3。
 * Tick 无等待，不访问硬件。每周期按返回的 epoch/goal 更新执行器；
 * HOLD 撤销上周期运动、保持当前夹爪状态。LOWER/LIFT 只动 Z；
 * 运动中保持当前夹持状态，任何舵机命令都只在新 epoch 第一次发 PWM。
 * 低层接收器过滤乱序/重复图像，按采集时刻给图像标记当时的件和 epoch。
 * 开闭爪为一次提交的动作，输出后保持指令，等待估计时间届满。 */
void EyeAction_Init(EyeAction *action, uint32_t max_frame_age_ms);
int EyeAction_Start(EyeAction *action, EyeActionKind kind, uint32_t item,
                    uint8_t slot, uint32_t now_ms);
EyeActionOutput EyeAction_Tick(EyeAction *action, const EyeActionInput *input);
void EyeAction_Stop(EyeAction *action, uint32_t now_ms);

#endif

