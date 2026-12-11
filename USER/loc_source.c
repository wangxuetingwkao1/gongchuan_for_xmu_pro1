#include "loc_source.h"
#include "route_exec.h"
#include "G431_GPS.h"
#include "GPS_Action.h"
#include "action_localization.h"
#include "agv_actions.h"
#include "agv_mission.h"
#include "eye_station.h"
#include "rcs.h"

/* 两种模块共用USART2 PD5/PD6，115200。换模块后停车切源，再清零。 */
volatile uint8_t loc_src = 0;
volatile uint8_t loc_request;
volatile uint8_t loc_zero_cmd;
volatile uint8_t loc_result;
volatile uint8_t loc_valid, loc_zeroed;
volatile uint32_t loc_age_ms = 0xffffffffU;
volatile float zone2_x, zone2_y, zone2_yaw;
volatile float loc_x, loc_y, loc_yaw;
volatile float g431_dir_x = 1, g431_dir_y = 1, g431_yaw_dir = 1;
volatile float g431_yaw_off;
volatile float field_rot_deg = 45; /* loc frame -> current field frame (CCW); +x left-up,+y left-down = +45 */
static Loc_Pose current;
static Action_Pose backend, zero, anchor;
static uint32_t source_stamp;
static uint8_t source_fresh;

void Action_Source_Update(uint8_t running);
uint8_t Action_Source_Ready(void);

static uint8_t Idle(void)
{
    return !EyeStation_Owns() && !mis_nav_running && !act_kind && !base_rel_active && !route_busy &&
           ring_shift_state != 2U;
}

void Loc_Init(void)
{
    current = (Loc_Pose){0};
    loc_valid = loc_zeroed = source_fresh = 0;
    backend = zero = anchor = (Action_Pose){0};
    source_stamp = 0;
    action_localization_pose = backend;
    Action_Localization_ClearAlignment();
    if (loc_src == 1)
        G431GPS_Init(USART2_MAP, ACTION_PRI);
    else
        GPS_Action_Init(USART2_MAP);
}

uint8_t Loc_Select(uint8_t src)
{
    if (src > 1 || !Idle())
    {
        loc_result = 2;
        return 0;
    }
    BaseMove_P2P(0, 0, 0);
    loc_src = src;
    Loc_Init();
    loc_result = 1;
    return 1;
}

void Loc_Zero(uint8_t zone)
{
    if (zone < 1 || zone > 2 || !Idle() || !source_fresh)
    {
        loc_result = 3;
        return;
    }
    zero = backend;
    anchor = zone == 2 ? (Action_Pose){zone2_x, zone2_y, zone2_yaw} : (Action_Pose){0};
    loc_zeroed = 1;
    loc_result = 1;
}

void Loc_Update(void)
{
    uint32_t now = RTOS_Get_RealTime_Us();
    if (loc_request)
    {
        uint8_t request = loc_request;
        loc_request = 0;
        Loc_Select(request - 1U); /* 1=Action，2=G431 */
    }
    if (loc_src == 0)
    {
        /* Action恢复算法在自己的坐标基准下运行。对外仍发布统一位姿。 */
        action_localization_pose = backend;
        Action_Source_Update(mis_nav_running && !mis_stop);
        backend = action_localization_pose;
        source_stamp = gps_action_rx_us;
        source_fresh = Action_Source_Ready();
    }
    else
    {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        backend.x = G431GPS_Get_X() * g431_dir_x;
        backend.y = G431GPS_Get_Y() * g431_dir_y;
        backend.yaw = G431GPS_Get_Z() * g431_yaw_dir + g431_yaw_off;
        source_stamp = g431_rx_us;
        source_fresh =
            g431_rx_count && (uint32_t)(now - source_stamp) <= 500000U && (g431_status & 7U) == 0U;
        if (!mask)
            __enable_irq();
    }
    if (field_rot_deg != 0.0f)
    {
        float a = field_rot_deg * DEG2RAD;
        float c = cosf(a), s = sinf(a);
        float bx = backend.x, by = backend.y;
        backend.x = c * bx - s * by;
        backend.y = s * bx + c * by;
        backend.yaw = remainderf(backend.yaw + field_rot_deg, 360.0f);
    }
    source_fresh =
        source_fresh && isfinite(backend.x) && isfinite(backend.y) && isfinite(backend.yaw);
    loc_age_ms =
        source_stamp || source_fresh ? (uint32_t)(now - source_stamp) / 1000U : 0xffffffffU;
    if (loc_zero_cmd)
    {
        uint8_t zone = loc_zero_cmd;
        loc_zero_cmd = 0;
        Loc_Zero(zone);
    }
    float angle = (anchor.yaw - zero.yaw) * DEG2RAD;
    float dx = backend.x - zero.x, dy = backend.y - zero.y;
    current.x = anchor.x + cosf(angle) * dx - sinf(angle) * dy;
    current.y = anchor.y + sinf(angle) * dx + cosf(angle) * dy;
    current.yaw = remainderf(backend.yaw - zero.yaw + anchor.yaw, 360);
    current.t_us = source_stamp;
    current.src = loc_src;
    loc_valid = source_fresh && loc_zeroed;
    current.valid = loc_valid;
    loc_x = current.x;
    loc_y = current.y;
    loc_yaw = current.yaw;
    action_localization_pose = (Action_Pose){current.x, current.y, current.yaw};
}
Loc_Pose Loc_Get(void)
{
    Loc_Pose p = current;
    p.valid = Loc_Ready();
    return p;
}
uint8_t Loc_Ready(void)
{
    return loc_valid && (uint32_t)(RTOS_Get_RealTime_Us() - source_stamp) <= 500000U;
}
float Loc_GetYaw(void)
{
    return Loc_Ready() ? current.yaw : NAN;
}
