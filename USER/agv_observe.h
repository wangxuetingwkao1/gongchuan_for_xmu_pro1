#ifndef AGV_OBSERVE_H
#define AGV_OBSERVE_H
#include <stdint.h>

/* 仅观测，不改机构目标、到位条件或动作延时。位可同时置1，表示同时等待。 */
enum
{
    OBS_XY = 1U, OBS_YAW = 2U, OBS_VISION = 4U,
    OBS_EXT = 8U, OBS_LIFT = 16U, OBS_GIMBAL = 32U,
    OBS_TRAY = 64U, OBS_CLAW = 128U, OBS_DELAY = 256U,
    OBS_STABLE = 512U, OBS_FREEZE = 1024U, OBS_INVALID = 2048U, OBS_LOC_YAW = 4096U
};

typedef struct
{
    uint32_t seq, time_us;
    uint8_t kind, stage, step, yaw_mode; /* stage:0空闲/1选槽/2执行/3收尾；yaw:0不用/1视觉/2旧版陀螺/3全场定位 */
    uint16_t reason;
    uint32_t step_ms, wait_ms, delay_left_ms;
    float xy_mm, xy_limit, yaw_deg, yaw_limit;
    uint8_t vision_code;
    uint16_t vision_slot;
    uint32_t vision_age_ms;
    float ext_err, lift_err, gimbal_err, tray_err, claw_err;
} AgvObserve_State;

extern volatile uint32_t observe_queue_drops;
void AgvObserve_Enable(uint8_t enabled);
void AgvObserve_Update(void);
uint8_t AgvObserve_Pop(AgvObserve_State *state);
#endif
