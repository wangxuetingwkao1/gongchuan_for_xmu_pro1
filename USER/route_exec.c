#include "route_exec.h"
#include "mech_calibration.h"
#include "agv_actions.h"
#include "agv_mission.h"
#include "agv_navigation.h"
#include "arm_motor.h"
#include "arm_preset.h"
#include "eye_station.h"
#include "loc_source.h"
#include "rcs.h"
#include "vision_comm.h"
#include <string.h>

/* 只执行上位机给的路径，不存边表、不做路径规划。未采节点不会运行。 */
volatile RouteNode route_nodes[ROUTE_NODE_COUNT];
volatile uint8_t route_cmd, route_owner = 2, route_owner_request = 2, route_owner_cmd;
volatile uint8_t route_auto_work = 1, route_batch = 1, route_state, route_stage, route_busy;
volatile uint8_t route_error, route_phase, route_path_id, route_count, route_index;
volatile uint8_t route_node_now, route_node_next, route_station_owned, route_estop;
volatile uint8_t route_panel_id = 1, route_panel_count = 1,
                 route_panel_nodes[ROUTE_PATH_MAX] = {14};
volatile uint8_t route_edit_node = 1, route_edit_cmd, route_edit_ready, route_edit_result;
volatile uint8_t route_import_point = 1;
volatile float route_edit_x, route_edit_y, route_edit_yaw;
/* 平移mm/s，转速rad/s，加速度mm/s²。中间点只在同方向直线段不停。 */
volatile float route_speed = 300, route_turn_speed = 1, route_accel = 300;
volatile float route_node_radius = 20, route_final_dead = 5, route_yaw_dead = 2;
volatile float route_timeout_s = 30;
volatile float route_safe_lift = 0, route_park_ext = 17, route_park_yaw = 0;
volatile float route_target_x, route_target_y, route_target_yaw;
volatile uint32_t route_rx_us, route_event_drops;

static uint8_t fault_reason, run_batch, station_started, legacy_loc_wait;
static uint32_t legacy_loc_started;
static uint8_t path[ROUTE_PATH_MAX], have_path, mode, stowed, arrivals;
static RouteNode points[ROUTE_PATH_MAX];
static uint32_t started, last_pose, last_tick;
static float velocity, heading;
static uint8_t heading_locked; /* 自定义节点只在进段时计算一次航向 */
static uint8_t legacy_step, legacy_pending, legacy_leg, legacy_point, scan_wait;
static const uint8_t legacy_zones[8] = {1, 2, 3, 4, 2, 3, 4, 0};
static const uint8_t legacy_points[8] = {1, 2, 4, 5, 6, 8, 9, 11};
static uint8_t map_send; /* 上电发布节点表，未采点仍带ready=0，不冒充实测点。 */
static uint32_t map_sent;
static uint32_t pose_sent;
static uint8_t pose_seq;

/* 23保留原载荷/24反馈。22沿用场地增量与旧39响应，不借用23字段。 */
static uint8_t shift_payload[6], shift_have, shift_pending, shift_station, shift_item;
static uint8_t previous_shift[6], previous_have, previous_state, previous_reason, previous_zone;
static uint8_t shift_parking, shift_samples, search_active, search_parking;
static uint32_t shift_began, shift_queued, shift_pose, shift_good, shift_limit, search_began;
static float shift_speed, search_x, search_y, search_yaw, search_speed, search_limit;

typedef struct
{
    uint8_t code, length, data[10];
} RouteEvent;
static RouteEvent events[12];
static uint8_t event_read, event_write;
static float Clamp(float v, float limit)
{
    return fmaxf(-limit, fminf(limit, v));
}
static void Event(uint8_t code, const uint8_t *p, uint8_t n)
{
    uint8_t next = (event_write + 1U) % 12U;
    if (next == event_read)
    {
        route_event_drops++;
        return;
    }
    events[event_write].code = code;
    events[event_write].length = n;
    memcpy(events[event_write].data, p, n);
    event_write = next;
}
static void Ack(uint8_t id, uint8_t event, uint8_t node, uint8_t index, uint8_t reason)
{
    uint8_t p[10] = {id, event, node, index, reason, 0, 0, 0, 0, 0};
    Event(0x2a, p, 10);
}
static void ShiftReply(uint8_t id, uint8_t state, uint8_t reason, uint8_t zone)
{
    uint8_t p[6] = {id, state, reason, zone, 0, 0};
    Event(0x24, p, 6);
}
static void ShiftState(uint8_t state, uint8_t reason)
{
    ring_shift_state = state;
    ring_shift_reason = reason;
    ShiftReply(ring_shift_id, state, reason, ring_shift_zone);
}
uint8_t RouteExec_ShiftResend(void)
{
    if (!shift_have)
        return 0;
    ShiftReply(ring_shift_id, ring_shift_state, ring_shift_reason, ring_shift_zone);
    return 1;
}
static void Fault(uint8_t error, uint8_t reason)
{
    legacy_loc_wait = 0;
    fault_reason = reason;
    route_error = error;
    route_state = 5;
    route_busy = mis_nav_running = 0;
    BaseMove_P2P(0, 0, 0);
    ArmMotor_Hold();
    Ack(route_path_id, 5, route_node_next, route_index, reason);
}
void RouteExec_Stop(void)
{
    if (route_busy)
        ArmMotor_Hold();
    legacy_loc_wait = 0;
    route_cmd = 0;
    route_estop = 1;
    route_error = 30;
    route_state = 5;
    route_busy = mis_nav_running = 0;
    legacy_pending = 0;
    search_active = 0;
    have_path = 0;
    if (shift_pending || ring_shift_state == 2)
        ShiftState(6, 9);
    shift_pending = 0;
    BaseMove_P2P(0, 0, 0);
}
void RouteExec_OnRx(uint32_t stamp)
{
    route_rx_us = stamp;
}
static uint8_t Idle(void)
{
    return !MechCal_Owns() && !route_busy && !EyeStation_Owns() && !shift_pending && ring_shift_state != 2 &&
           !search_active && !base_rel_active;
}
uint8_t RouteExec_StartVisionFlow(void)
{
    if (!Idle() || mis_stop || route_estop)
        return 0;
    route_owner = route_owner_request = 1;
    route_batch = 1;
    route_phase = 1;
    legacy_step = legacy_pending = scan_wait = 0;
    route_station_owned = 0;
    route_error = route_state = route_path_id = 0;
    have_path = 0;
    return 1;
}
static uint8_t NodeValid(uint8_t id)
{
    if (id < 1 || id > ROUTE_NODE_COUNT)
        return 1;
    RouteNode n = route_nodes[id - 1];
    return !n.ready || !isfinite(n.x) || !isfinite(n.y) || !isfinite(n.yaw) ? 2 : 0;
}
static void StartMotion(uint8_t kind)
{
    legacy_loc_wait = 0;
    run_batch = route_batch;
    mode = kind;
    route_busy = mis_nav_running = 1;
    route_state = 1;
    route_stage = 0;
    started = last_tick = RTOS_Get_RealTime_Us();
    velocity = 0;
    arrivals = 0;
    stowed = 0;
    route_error = 0;
    route_station_owned = 0;
    scan_wait = 0;
    last_pose = 0;
    ArmTransit_Start((ArmPose){route_park_yaw, route_park_ext, route_safe_lift}, route_safe_lift);
}
static uint8_t RequestPath(const uint8_t *d, uint8_t visual)
{
    uint8_t reason = 0, id = d[0], count = d[1];
    if (visual && route_owner != 1)
        reason = 4;
    else if (base_rel_active || EyeStation_Owns() || shift_pending || ring_shift_state == 2 || search_active)
        reason = 3;
    else if (route_estop || mis_stop)
        reason = 6;
    else if (!Loc_Ready())
        reason = 5;
    else if (!id || !count || count > ROUTE_PATH_MAX)
        reason = 7;
    else if (route_batch < 1 || route_batch > 2)
        reason = 15;
    if (!reason)
        for (uint8_t i = 0; i < count; i++)
        {
            reason = NodeValid(d[i + 2]);
            if (reason)
                break;
        }
    if (reason)
    {
        Ack(id, 2, 0, 0, reason);
        return 0;
    }
    if (have_path && id == route_path_id)
    {
        if (count != route_count || memcmp(path, d + 2, count))
            Ack(id, 2, 0, 0, 16);
        else
            Ack(id,
                route_state == 5   ? 5
                : route_state == 3 ? 4
                                   : 1,
                route_node_now, route_index, route_state == 5 ? fault_reason : 0);
        return 1;
    }
    if (route_busy)
        Ack(route_path_id, 6, route_node_next, route_index, 0);
    legacy_pending = 0;
    memcpy(path, d + 2, count);
    route_count = count;
    route_path_id = id;
    route_index = 0;
    have_path = 1;
    for (uint8_t i = 0; i < count; i++)
        points[i] = route_nodes[path[i] - 1];
    route_node_next = path[0];
    StartMotion(1);
    Ack(id, 1, path[0], 0, 0);
    return 1;
}
static void LegacyRegion(uint8_t zone)
{
    if (base_rel_active || route_owner != 1 || mis_stop || route_estop)
    {
        mis_reject_count++;
        return;
    }
    if (legacy_step && zone == legacy_zones[legacy_step - 1])
    {
        mis_duplicate_count++;
        return;
    }
    if (legacy_step >= 8 || zone != legacy_zones[legacy_step] || legacy_pending)
    {
        mis_reject_count++;
        return;
    }
    legacy_pending = legacy_step + 1; /* 作业中可排一条下一站请求，不抢占机构。 */
}
static void ShiftCommand(const uint8_t *d)
{
    int16_t dx = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
    int16_t dy = (int16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8));
    uint8_t id = d[5], zone = dx == 0 ? 3 : 4, reason = 0;
    if (shift_have && id == ring_shift_id)
    {
        if (memcmp(d, shift_payload, 6))
            ShiftReply(id, 4, 7, zone);
        else
            RouteExec_ShiftResend();
        return;
    }
    if (previous_have && id == previous_shift[5])
    {
        uint8_t same = !memcmp(d, previous_shift, 6);
        ShiftReply(id, same ? previous_state : 4, same ? previous_reason : 7,
                   same ? previous_zone : zone);
        return;
    }
    uint8_t station = eye_station;
    if (base_rel_active || shift_pending || ring_shift_state == 2 || route_busy || search_active)
        reason = 2;
    else if (route_estop || mis_stop)
        reason = 10;
    else if (!EyeStation_Owns() || station < 2 || station > 5 || eye_step >= 250)
        reason = 1;
    else if (!id || !isfinite(ring_shift_max_mm) || ring_shift_max_mm <= 0 || hypotf(dx, dy) <= 0 ||
             hypotf(dx, dy) > ring_shift_max_mm ||
             ((station == 2 || station == 3) ? (dx != 0 || dy == 0) : (dy != 0 || dx == 0)))
        reason = 3;
    if (reason)
    {
        ring_shift_reject_id = id;
        ring_shift_reject_reason = reason;
        ShiftReply(id, 4, reason, zone);
        return;
    }
    if (shift_have)
    {
        memcpy(previous_shift, shift_payload, 6);
        previous_have = 1;
        previous_state = ring_shift_state;
        previous_reason = ring_shift_reason;
        previous_zone = ring_shift_zone;
    }
    memcpy(shift_payload, d, 6);
    shift_have = shift_pending = 1;
    shift_station = station;
    shift_item = eye_item;
    ring_shift_id = id;
    ring_shift_zone = station <= 3 ? 3 : 4;
    shift_parking = 0;
    shift_queued = RTOS_Get_RealTime_Us();
    ring_shift_wait_ms = 0;
    ring_shift_wait_cause = 2;
    ShiftState(1, 0);
}
static void SearchCommand(const uint8_t *d)
{
    int16_t dx = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
    int16_t dy = (int16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8));
    float distance = hypotf(dx, dy);
    uint8_t raw = eye_active && eye_station == 1 && eye_step <= 2;
    if (base_rel_active || route_estop || mis_stop || route_busy || shift_pending || search_active ||
        (!scan_wait && !raw) || !Loc_Ready() || distance <= 0 || distance > (raw ? 100 : 600))
    {
        mis_reject_count++;
        return;
    }
    Loc_Pose p = Loc_Get();
    search_x = p.x + dx;
    search_y = p.y + dy;
    if (raw)
        search_x = EyeStation_GrabClampX(search_x);
    if (raw && !EyeStation_GrabBaseAllowed(search_x, search_y))
    {
        mis_reject_count++;
        return;
    }
    search_yaw = p.yaw;
    search_speed = d[4] ? distance * 10 / d[4] : 30;
    search_speed = fminf(200, search_speed);
    search_limit = fmaxf(3, distance / search_speed + 2);
    search_active = 1;
    search_parking = 0;
    BaseMove_P2P(0, 0, 0);
    search_began = RTOS_Get_RealTime_Us();
    mis_search_state = 1;
}
uint8_t RouteExec_OnFrame(uint8_t code, const uint8_t *d, uint8_t len)
{
    if((MechCal_Owns() || eye_test_active || eye_test_cmd) && (code==0x21||code==0x22||code==0x23||code==0x36)) {
        if(code==0x23 && len==6)ShiftReply(d[5],4,10,eye_station<=3?3:4);
        else if(code==0x36 && len==10)Ack(d[0],2,0,0,4);
        return 1;
    }
    if (code == 0x36 && len == 10)
    {
        RequestPath(d, 1);
        return 1;
    }
    if (code == 0x46 && len == 6)
    {
        /* 视觉强启：与板端启动/45同走视觉全流程入口，不当作未知区域。 */
        if (d[0] == 1U)
            (void)RouteExec_StartVisionFlow();
        return 1;
    }
    if (len != 6)
        return 0;
    if (code == 0x21)
    {
        LegacyRegion(d[0]);
        return 1;
    }
    if (code == 0x22)
    {
        SearchCommand(d);
        return 1;
    }
    if (code == 0x23)
    {
        ShiftCommand(d);
        return 1;
    }
    return 0; /* 0x38已按用户最新要求停用。 */
}

static void EditMap(void)
{
    uint8_t cmd = route_edit_cmd;
    route_edit_cmd = 0;
    if (!cmd)
        return;
    route_edit_result = 3;
    if (route_edit_node < 1 || route_edit_node > ROUTE_NODE_COUNT)
        return;
    volatile RouteNode *n = &route_nodes[route_edit_node - 1];
    if (cmd == 1)
    {
        route_edit_x = n->x;
        route_edit_y = n->y;
        route_edit_yaw = n->yaw;
        route_edit_ready = n->ready;
        route_edit_result = 1;
        return;
    }
    if (!Idle())
    {
        route_edit_result = 2;
        return;
    }
    if (cmd == 3)
    {
        Loc_Pose p = Loc_Get();
        if (!p.valid)
        {
            route_edit_result = 4;
            return;
        }
        route_edit_x = p.x;
        route_edit_y = p.y;
        route_edit_yaw = p.yaw;
        route_edit_ready = 1;
    }
    if (cmd == 4)
    {
        if (route_import_point < 1 || route_import_point > AGV_NAV_POINT_COUNT)
            return;
        Action_Pose p = AgvNav_Get_Target(route_import_point);
        route_edit_x = p.x;
        route_edit_y = p.y;
        route_edit_yaw = p.yaw;
        route_edit_ready = nav_points[route_import_point - 1].setting->ready;
    }
    if (!isfinite(route_edit_x) || !isfinite(route_edit_y) || !isfinite(route_edit_yaw) ||
        fabsf(route_edit_x) > 32767 || fabsf(route_edit_y) > 32767 || fabsf(route_edit_yaw) > 180)
        return;
    n->x = route_edit_x;
    n->y = route_edit_y;
    n->yaw = route_edit_yaw;
    n->ready = route_edit_ready != 0;
    map_send = 0;
    route_edit_result = 1;
}
static void Put16(uint8_t *p, int16_t n)
{
    p[0] = (uint8_t)n;
    p[1] = (uint16_t)n >> 8;
}
static int16_t Round16(float f)
{
    return (int16_t)lroundf(fmaxf(-32767, fminf(32767, f)));
}
static void Publish(void)
{
    uint32_t now = RTOS_Get_RealTime_Us();
    /* 新指令集28：25Hz全场位姿；有效性单独放flags，不拿旧坐标冒充有效。 */
    if ((uint32_t)(now - pose_sent) >= 40000U)
    {
        Loc_Pose p = Loc_Get();
        uint8_t d[10] = {0};
        uint8_t finite = isfinite(p.x) && isfinite(p.y) && isfinite(p.yaw);
        if (finite)
        {
            Put16(d, Round16(p.x));
            Put16(d + 2, Round16(p.y));
            Put16(d + 4, Round16(remainderf(p.yaw, 360) * 100));
        }
        d[6] = (p.valid && finite ? 1 : 0) | ((p.src & 1U) << 1) |
               (route_busy || ring_shift_state == 2 || search_active ? 4 : 0) |
               (route_busy && route_stage == 1 ? 8 : 0);
        d[7] = pose_seq;
        d[8] = route_node_now;
        d[9] = route_node_next;
        if (Vision_Comm_Send_Data(0x28, d, 10))
        {
            pose_sent = now;
            pose_seq++;
        }
    }
    if (event_read != event_write)
    {
        RouteEvent *e = &events[event_read];
        if (Vision_Comm_Send_Data(e->code, e->data, e->length))
        {
            if (e->code == 0x24)
                ring_shift_tx_count++;
            event_read = (event_read + 1U) % 12U;
        }
    }
    if (map_send < ROUTE_NODE_COUNT && (uint32_t)(now - map_sent) >= 10000)
    {
        RouteNode n = route_nodes[map_send];
        uint8_t d[10] = {map_send + 1, ROUTE_NODE_COUNT};
        Put16(d + 2, Round16(n.x));
        Put16(d + 4, Round16(n.y));
        Put16(d + 6, Round16(n.yaw * 100));
        d[8] = (n.ready ? 1 : 0) | (map_send >= 13 ? 2 : 0);
        if (Vision_Comm_Send_Data(0x2b, d, 10))
        {
            map_send++;
            map_sent = now;
        }
    }
}
static uint8_t StraightNext(void)
{
    if (mode != 1 || route_index + 1 >= route_count)
        return 0;
    RouteNode a = points[route_index], b = points[route_index + 1];
    float dx = a.x - b.x;
    float dy = a.y - b.y;
    if (hypotf(dx, dy) < .1f)
        return 0;
    return fabsf(remainderf(atan2f(dy, dx) / DEG2RAD - heading, 360)) <= route_yaw_dead;
}
static uint8_t Move(float x, float y, float yaw, float speed, float dead)
{
    Loc_Pose p = Loc_Get();
    float dx = x - p.x, dy = y - p.y, dist = hypotf(dx, dy);
    float err = remainderf(yaw - p.yaw, 360);
    /* 0x22 搜索、0x23 粗移沿用各自的精度。 */
    float yaw_dead = (shift_pending || ring_shift_state == 2 || search_active) ? 1.0f : route_yaw_dead;
    if (dist <= dead && fabsf(err) <= yaw_dead)
    {
        BaseMove_P2P(0, 0, 0);
        return 1;
    }
    float v = dist <= dead ? 0 : fminf(speed, sqrtf(2 * route_accel * dist));
    if (route_busy && route_stage == 2 && StraightNext() && dist > dead)
        v = speed;
    /* 与相对移动、逐点试跑共用场地X后/Y右变换，0x23也走这条链。 */
    float right, front;
    float scale = dist > 0 ? v / dist : 0;
    Action_Localization_FieldVelocityToBody(dx * scale, dy * scale, &right, &front);
    /* 节点跑点也使用同组补偿；搜索22/粗移23继续走各自原控制。 */
#ifdef AGV_LAT_V1
    if (route_busy && !shift_pending && ring_shift_state != 2 && !search_active)
        BaseMove_NavBegin(yaw, route_speed, route_turn_speed);
#endif
    BaseMove_BackRight(-front, right, Clamp(err * 2 * DEG2RAD, route_turn_speed));
#ifdef AGV_LAT_V1
    BaseMove_NavEnd();
#endif
    return 0;
}
static void StationAt(uint8_t station, uint8_t batch)
{
    route_station_owned = 0;
    if (station == 1)
        route_phase = batch == 1 ? 3 : 6;
    if (station == 2 || station == 3)
        route_phase = batch == 1 ? 4 : 7;
    if (station == 4)
        route_phase = 5;
    if (station == 5)
        route_phase = 8;
    if (!station || !route_auto_work)
        return;
    /* 路径模式用本次路径终点角；原跑点模式用最终作业点表角。 */
    float work_yaw = mode == 1 ? points[route_count - 1].yaw : AgvNav_Get_Target(legacy_point).yaw;
    EyeStation_SetRouteYaw(station, batch, work_yaw);
    eye_station = station;
    eye_batch = batch;
    eye_cmd = 1;
    route_station_owned = 1;
    station_started = 0;
}
static void Arrived(void)
{
    route_busy = mis_nav_running = 0;
    route_state = 3;
    BaseMove_P2P(0, 0, 0);
    Vision_Comm_Send_Response(VISION_COMM_RESPONSE_MOVE_DONE);
    mis_tx39_count++;
    uint8_t station = 0;
    if (mode == 1)
    {
        route_node_now = path[route_count - 1];
        route_node_next = 0;
        Ack(route_path_id, 4, route_node_now, route_index, 0);
        if (route_node_now == 14 || route_node_now == 15)
            route_phase = 10;
        station = route_node_now == 16   ? 1
                  : route_node_now == 17 ? 2
                  : route_node_now == 18 ? (route_batch == 1 ? 4 : 5)
                                         : 0;
    }
    else
    {
        scan_wait = legacy_step == 1;
        mis_phase = legacy_step == 8 ? 3 : 2;
        route_phase = legacy_step == 1 ? 2 : legacy_step == 8 ? 10 : legacy_step + 1;
        route_batch = legacy_step >= 5 && legacy_step <= 7 ? 2 : 1;
        station = (legacy_step == 2 || legacy_step == 5)   ? 1
                  : (legacy_step == 3 || legacy_step == 6) ? 2
                  : legacy_step == 4                       ? 4
                  : legacy_step == 7                       ? 5
                                                           : 0;
    }
    StationAt(station, mode == 1 ? run_batch : route_batch);
}
static uint8_t CoarseUpdate(void)
{
    uint32_t now = RTOS_Get_RealTime_Us();
    if ((shift_parking && shift_pending) || ring_shift_state == 2 || search_active)
    {
        if (!ArmMotor_Ready())
        {
            if (shift_pending || ring_shift_state == 2)
            {
                ShiftState(5, 10);
                shift_pending = 0;
            }
            search_active = 0;
            route_error = 20;
            EyeStation_Stop();
            BaseMove_P2P(0, 0, 0);
            return 1;
        }
    }
    if (shift_pending)
    {
        ring_shift_wait_ms = (uint32_t)(now - shift_queued) / 1000;
        if (!eye_active && eye_cmd == 1)
            return 0;
        if (!eye_active || eye_station != shift_station || eye_item > shift_item + 1 ||
            eye_step >= 250)
        {
            ShiftState(6, 1);
            shift_pending = 0;
            return 0;
        }
        if (!EyeStation_CanCoarse())
            return 0;
        if (!shift_parking)
        {
            EyeStation_CoarseParkStart();
            shift_parking = 1;
        }
        if (!EyeStation_CoarseParkUpdate())
        {
            BaseMove_P2P(0, 0, 0);
            return 1;
        }
        if (!Loc_Ready())
        {
            ring_shift_wait_cause = 4;
            BaseMove_P2P(0, 0, 0);
            return 1;
        }
        int16_t dx = (int16_t)((uint16_t)shift_payload[0] | ((uint16_t)shift_payload[1] << 8));
        int16_t dy = (int16_t)((uint16_t)shift_payload[2] | ((uint16_t)shift_payload[3] << 8));
        Loc_Pose p = Loc_Get();
        ring_shift_target_x = p.x + dx;
        ring_shift_target_y = p.y + dy;
        ring_shift_target_yaw = p.yaw;
        if (!AgvField_PathSafe(p.x, p.y, p.x + dx, p.y + dy, p.yaw, p.yaw))
        {
            ShiftState(5, 5);
            shift_pending = 0;
            EyeStation_Stop();
            return 1;
        }
        float distance = hypotf(dx, dy);
        shift_speed = fminf(ring_shift_vmax,
                            shift_payload[4] ? distance * 10 / shift_payload[4] : ring_shift_speed);
        if (!isfinite(shift_speed) || shift_speed <= 0)
        {
            ShiftState(5, 3);
            shift_pending = 0;
            EyeStation_Stop();
            return 1;
        }
        shift_limit = (uint32_t)(fmaxf(3, distance / shift_speed + 2) * 1e6f);
        shift_pending = 0;
        shift_began = now;
        shift_good = shift_pose = shift_samples = 0;
        ring_shift_wait_cause = 0;
        ShiftState(2, 0);
    }
    if (ring_shift_state == 2)
    {
        if (!Loc_Ready() || route_estop || mis_stop || (uint32_t)(now - shift_began) > shift_limit)
        {
            ShiftState(5, !Loc_Ready() ? 4 : route_estop || mis_stop ? 9 : 6);
            BaseMove_P2P(0, 0, 0);
            EyeStation_Stop();
            return 1;
        }
        Loc_Pose p = Loc_Get();
        uint8_t in = Move(ring_shift_target_x, ring_shift_target_y, ring_shift_target_yaw,
                          shift_speed, ring_shift_dead_mm);
        if (!in)
        {
            shift_samples = 0;
            shift_good = now;
        }
        else if (p.t_us != shift_pose)
        {
            shift_pose = p.t_us;
            if (!shift_samples)
                shift_good = now;
            if (shift_samples < 255)
                shift_samples++;
            if (shift_samples >= 3 && (uint32_t)(now - shift_good) >= 100000)
            {
                ShiftState(3, 0);
                EyeStation_CoarseDone();
            }
        }
        return 1;
    }
    if (search_active)
    {
        if (!Loc_Ready() || route_estop || mis_stop)
        {
            search_active = 0;
            mis_search_state = 5;
            EyeStation_Stop();
            BaseMove_P2P(0, 0, 0);
            return 1;
        }
        if (eye_active)
        {
            if (!search_parking)
            {
                EyeStation_CoarseParkStart();
                search_parking = 1;
            }
            if (!EyeStation_CoarseParkUpdate())
            {
                BaseMove_P2P(0, 0, 0);
                return 1;
            }
        }
        if ((uint32_t)(now - search_began) > search_limit * 1e6f)
        {
            search_active = 0;
            mis_search_state = 3;
            EyeStation_Stop();
            BaseMove_P2P(0, 0, 0);
            return 1;
        }
        if (eye_active && eye_station == 1)
            search_x = EyeStation_GrabClampX(search_x);
        if (Move(search_x, search_y, search_yaw, search_speed, 3.0f))
        {
            search_active = 0;
            mis_search_state = 2;
            Vision_Comm_Send_Response(VISION_COMM_RESPONSE_MOVE_DONE);
            if (eye_active)
                EyeStation_CoarseDone();
        }
        return 1;
    }
    return 0;
}
uint8_t RouteExec_Update(void)
{
    uint32_t now = RTOS_Get_RealTime_Us();
    if (route_busy && eye_cmd)
    {
        if (eye_cmd == 2 || eye_cmd == 3)
        {
            RouteExec_Stop();
            EyeStation_Stop();
        }
        else
        {
            eye_cmd = 0;
            eye_error = 32;
        }
    }
    Publish();
    EditMap();
    AgvNav_Edit(!Idle());
    if (route_owner_cmd)
    {
        route_owner_cmd = 0;
        if (Idle() && (route_owner_request == 1 || route_owner_request == 2))
            route_owner = route_owner_request;
    }
    uint8_t cmd = route_cmd;
    route_cmd = 0;
    if (cmd == 2)
    {
        RouteExec_Stop();
        EyeStation_Stop();
    }
    if (cmd == 5 && Idle())
    {
        route_estop = mis_stop = 0;
        route_error = 0;
        route_state = 0;
        legacy_step = legacy_pending = 0;
    }
    if (cmd == 6)
        map_send = 0;
    if (cmd == 3 && route_busy)
    {
        route_state = 4;
        BaseMove_P2P(0, 0, 0);
    }
    if (cmd == 4 && route_busy && route_state == 4)
    {
        route_state = 1;
        heading_locked = 0;
        route_stage = 1;
        started = now;
    }
    if (cmd == 1)
    {
        uint8_t d[10] = {route_panel_id, route_panel_count};
        for (uint8_t i = 0; i < ROUTE_PATH_MAX; i++)
            d[i + 2] = route_panel_nodes[i];
        RequestPath(d, 0);
    }
    if (ring_shift_test_cmd)
    {
        ring_shift_test_cmd = 0;
        int16_t dx = Round16(ring_shift_test_dx), dy = Round16(ring_shift_test_dy);
        uint8_t d[6] = {0};
        Put16(d, dx);
        Put16(d + 2, dy);
        d[4] = ring_shift_test_time;
        d[5] = ring_shift_test_id;
        ShiftCommand(d);
    }
    if (route_station_owned && eye_active)
        station_started = 1;
    if (route_station_owned && !EyeStation_Owns())
    {
        if (!station_started || eye_item < 3)
        {
            legacy_pending = 0;
            route_station_owned = 0;
            Fault(eye_error ? eye_error : 31, 3);
            return 1;
        }
        if (eye_station == 4 && eye_item >= 3)
            route_batch = 2;
        route_station_owned = 0;
    }
    if (CoarseUpdate())
        return 1;
    if (legacy_pending && Idle() && !route_estop && !mis_stop)
    {
        legacy_step = legacy_pending;
        legacy_pending = 0;
        legacy_leg = 0;
        have_path = 0;
        /* 原料→粗加工不再经过过渡点3/7；返程过渡点10仍保留。 */
        legacy_point = legacy_step == 8 ? 10 : legacy_points[legacy_step - 1];
        mis_station = legacy_step;
        mis_zone = legacy_zones[legacy_step - 1];
        mis_phase = 1;
        route_path_id = 0;
        route_count = route_index = route_node_next = 0;
        AgvNav_Reset();
        StartMotion(2);
    }
    if (!route_busy)
        return 0;
    if (route_state == 4)
    {
        BaseMove_P2P(0, 0, 0);
        return 1;
    }
    if (!Loc_Ready())
    {
        /* 原21路线的Action断流接续保留；新36路径交上位机重新确认。 */
        if (mode == 2 && loc_src == 0 && action_recovery.state != ACTION_LOC_NORMAL)
        {
            if (!legacy_loc_wait)
            {
                legacy_loc_wait = 1;
                legacy_loc_started = now;
            }
            BaseMove_P2P(0, 0, 0);
            return 1;
        }
        Fault(2, 11);
        return 1;
    }
    if (legacy_loc_wait)
    {
        started += (uint32_t)(now - legacy_loc_started);
        legacy_loc_wait = 0;
    }
    if (!ArmMotor_Ready())
    {
        Fault(20, 17);
        return 1;
    }
    if ((uint32_t)(now - started) > route_timeout_s * 1e6f)
    {
        Fault(4, 12);
        return 1;
    }
    if (route_estop || mis_stop)
    {
        Fault(30, 6);
        return 1;
    }
    if (!stowed)
    {
        if (!ArmTransit_Update())
            return 1;
        stowed = 1;
        heading_locked = 0;
        route_stage = 1;
    }
    if (mode == 2)
    {
        mis_nav_point = legacy_point;
        if (AgvNav_Run(legacy_point, route_speed, route_turn_speed))
        {
            if (!legacy_leg && legacy_point != legacy_points[legacy_step - 1])
            {
                legacy_leg = 1;
                legacy_point = legacy_points[legacy_step - 1];
                AgvNav_Reset();
                started = now;
            }
            else
                Arrived();
        }
        else if (nav_fault)
            Fault(5, 13);
        return 1;
    }
    Loc_Pose p = Loc_Get();
    RouteNode target = points[route_index];
    route_target_x = target.x;
    route_target_y = target.y;
    float dx = target.x - p.x, dy = target.y - p.y, dist = hypotf(dx, dy);
    uint8_t last = route_index + 1 == route_count;
    if (route_stage == 1)
    {
        if (!heading_locked)
        {
            heading = dist > route_final_dead ? atan2f(-dy, -dx) / DEG2RAD : p.yaw;
            heading_locked = 1;
        }
        if (!AgvField_PathSafe(p.x, p.y, target.x, target.y, p.yaw, heading))
        {
            Fault(5, 13);
            return 1;
        }
        route_target_yaw = heading;
        float err = remainderf(heading - p.yaw, 360);
        if (fabsf(err) > route_yaw_dead)
        {
            BaseMove_P2P(0, 0, Clamp(err * 2 * DEG2RAD, route_turn_speed));
            return 1;
        }
        BaseMove_P2P(0, 0, 0);
        route_stage = 2;
        route_state = 2;
        started = now;
        last_tick = now;
        return 1;
    }
    if (route_stage == 2)
    {
        float radius = last ? route_final_dead : route_node_radius;
        if (dist <= radius)
        {
            if (!last)
            {
                uint8_t straight = StraightNext();
                Ack(route_path_id, 3, path[route_index], route_index, 0);
                route_node_now = path[route_index++];
                route_node_next = path[route_index];
                started = now;
                if (!straight)
                {
                    heading_locked = 0;
                    route_stage = 1;
                    route_state = 1;
                    velocity = 0;
                    BaseMove_P2P(0, 0, 0);
                }
                return 1;
            }
            route_stage = 3;
            arrivals = 0;
            last_pose = 0;
        }
        else
        {
            float dt = fminf(.05f, (uint32_t)(now - last_tick) * 1e-6f);
            last_tick = now;
            velocity = fminf(route_speed, velocity + route_accel * dt);
            Move(target.x, target.y, heading, velocity, radius);
            return 1;
        }
    }
    float final_yaw = path[route_index] >= 14 ? target.yaw : heading;
    route_target_yaw = final_yaw;
    if (!Move(target.x, target.y, final_yaw, route_speed, route_final_dead))
    {
        arrivals = 0;
        return 1;
    }
    if (p.t_us != last_pose)
    {
        last_pose = p.t_us;
        if (++arrivals >= 5)
            Arrived();
    }
    return 1;
}
void RouteExec_Status(uint8_t *d)
{
    d[0] = route_owner == 2 ? 20 : route_phase;
    if (route_estop || (eye_active && eye_step >= 250))
        d[0] = 30;
    d[5] = route_error ? route_error : eye_error;
    d[6] = legacy_loc_wait ? 4 : ring_shift_state == 2 || search_active ? 2 : route_state;
    d[7] = eye_active ? 0 : route_owner;
    d[8] = route_path_id;
}

uint8_t RouteExec_Owns(void)
{
    return route_busy || shift_pending || ring_shift_state == 2 || search_active || route_estop;
}

/* 已到站的收尾、排队的下一站也需要轮询。急停锁存本身不抢面板复位。 */
uint8_t RouteExec_HasWork(void)
{
    return route_busy || shift_pending || search_active || route_station_owned ||
           legacy_pending || (legacy_step && route_owner == 1 && !route_estop) ||
           route_cmd == 5 || route_cmd == 2;
}
