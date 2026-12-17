#include "eye_link.h"
#include "eye_station.h"
#include "rcs.h"
#include "route_exec.h"
#include "vision_comm.h"
#include <string.h>
EyeObservation eye_object, eye_circle, eye_wire, eye_circle_wire;
EyeObservation eye_ring_view[3];
/* 0x35 yaw：有效为-18000~18000（0.01度）；32767及任何越界值都按无效丢弃yaw，XY仍有效。 */
#define EYE_YAW_VALID_MIN_CDEG (-18000)
#define EYE_YAW_VALID_MAX_CDEG (18000)
#define EYE_YAW_INVALID_CDEG (32767)
#define EYE_YAW_INVALID_DEG (999.0f)
static float EyeYawFromWire(int16_t yaw_cdeg)
{
    if (yaw_cdeg == EYE_YAW_INVALID_CDEG ||
        yaw_cdeg < EYE_YAW_VALID_MIN_CDEG || yaw_cdeg > EYE_YAW_VALID_MAX_CDEG)
        return EYE_YAW_INVALID_DEG;
    return yaw_cdeg * 0.01f;
}
void EyeLink_ResetRings(void)
{
    memset(eye_ring_view, 0, sizeof(eye_ring_view));
}
volatile uint32_t eye_wire_count;
volatile uint32_t eye_rx_count, eye_rx_bad, eye_rx_old, eye_tx26_count;
volatile uint8_t eye_target, eye_target_label;
volatile uint8_t eye_rx_reason, eye_wire_color, eye_wire_slot, eye_wire_ring;

/* 观察位到位后才用图。时间戳来自串口收帧，队列中更早的图也不能进控制。 */
static uint8_t observe_ready;
static uint32_t observe_from_us;
void EyeLink_Observe(uint8_t ready)
{
    if (observe_ready == ready)
        return;
    observe_ready = ready;
    observe_from_us = RTOS_Get_RealTime_Us();
    eye_object = (EyeObservation){0};
}
void EyeLink_Task(uint8_t target, uint8_t label, uint8_t new_job)
{
    if (target == eye_target && label == eye_target_label && !new_job)
        return;
    observe_ready = 0;
    eye_target = target;
    eye_target_label = label;
    eye_job++;
    if (!eye_job)
        eye_job = 1;
    eye_object = (EyeObservation){0};
    eye_circle = (EyeObservation){0};
}
void EyeLink_Tick(uint8_t station)
{
    (void)station;
    return; /* New protocol has no 0x26 request. State is reported in 0x29. */
}
uint8_t EyeLink_Frame(uint8_t code, const uint8_t *d, uint8_t len, uint32_t stamp)
{
    if (code != 0x35)
        return 0;
    if (len != 12)
    {
        eye_rx_reason = 2;
        eye_rx_bad++;
        return 1;
    }
    uint8_t type = d[2] >> 4;
    int16_t wire_yaw = (int16_t)((uint16_t)d[8] | ((uint16_t)d[9] << 8));
    if (d[1] > 3 || d[10] > 5 || d[11] ||
        (type != 1 && type != 2 && type != 3 && type != 4 && type != 6) ||
        (type == 6 ? d[3] != 0 : (d[3] < 1 || d[3] > 3)) || (d[2] & 8))
    {
        eye_rx_reason = 2;
        eye_rx_bad++;
        return 1;
    }
    eye_wire.u = (int16_t)((uint16_t)d[4] | ((uint16_t)d[5] << 8));
    eye_wire.v = (int16_t)((uint16_t)d[6] | ((uint16_t)d[7] << 8));
    eye_wire.yaw = EyeYawFromWire(wire_yaw);
    eye_wire.seq = d[0];
    eye_wire.wire_job = d[1];
    eye_wire.station = d[10];
    eye_wire.type = type;
    eye_wire.label = d[3];
    eye_wire.flags = d[2] & 15;
    eye_wire.received_us = stamp;
    eye_wire.count = ++eye_wire_count;
    if (type == 6)
        eye_circle_wire = eye_wire; /* 未启动也保留圆心XY，调试显示与动作采用分开。 */
    uint8_t mapped = EyeStation_ResolveObservation(type, d[3], &eye_wire_color,
                                                   &eye_wire_slot, &eye_wire_ring);
    if (!eye_active)
    {
        eye_rx_reason = 1; /* 未启动也记原始帧和任务码映射，不启动电机。 */
        return 1; /* Record only; calibration owns actuators. */
    }
    eye_rx_reason = !eye_task_valid ? 3
                    : d[10] != eye_station ? 5
                    : d[1] != EyeStation_VisionJob() ? 4
                    : (type != eye_target && !(type == 6 && eye_station == 1)) ? 6
                    : !mapped ? 9
                    : (type != 6 && d[3] != eye_target_label) ? 7 : 0;
    if (eye_rx_reason)
    {
        eye_rx_bad++;
        return 1;
    }
    uint8_t place = eye_station == 2 || eye_station == 4;
    if ((place || eye_station == 3) &&
        (!observe_ready || (uint32_t)(stamp - observe_from_us) >= 0x80000000U))
    {
        /* 机械还在转动时继续记原始帧，不污染序号、首件航向或入窗计数。 */
        eye_rx_reason = place ? 10 : 11;
        return 1;
    }
    EyeObservation *f = type == 6 ? &eye_circle : &eye_object;
    uint8_t distance = (uint8_t)(d[0] - f->seq);
    /* 目标与圆心分别去重；抓取跟踪期间不再按序号丢弃重复/回退帧，其余状态保持原去重。 */
    uint8_t grab_frame = eye_active && eye_station == 1 && eye_step >= 1 && eye_step <= 3;
    if (!grab_frame && f->count && (distance == 0 || distance >= 128))
    {
        eye_rx_reason = 8;
        eye_rx_old++;
        return 1;
    }
    int16_t u = (int16_t)((uint16_t)d[4] | ((uint16_t)d[5] << 8));
    int16_t v = (int16_t)((uint16_t)d[6] | ((uint16_t)d[7] << 8));
    int16_t yaw = (int16_t)((uint16_t)d[8] | ((uint16_t)d[9] << 8));
    if (type == 6 && d[3] != 0)
    {
        eye_rx_bad++;
        return 1;
    }
    f->u = u;
    f->v = v;
    f->yaw = EyeYawFromWire(yaw);
    f->wire_job = d[1];
    f->station = d[10];
    f->seq = d[0];
    f->job = eye_job; /* Internal cache generation, not wire piece number. */
    f->type = type;
    f->label = d[3];
    f->flags = d[2] & 15;
    f->diameter = 0;
    f->received_us = stamp;
    f->count++;
    eye_rx_count++;
    return 1;
}
uint8_t EyeLink_Visible(const EyeObservation *f)
{
    return f->count && f->job == eye_job && (f->flags & 1) && !(f->flags & 6) &&
           (uint32_t)(RTOS_Get_RealTime_Us() - f->received_us) <= eye_frame_ms * 1000;
}
/* 后爪P3允许贴边图纠偏，同色歧义、不可见和过期仍停。 */
uint8_t EyeLink_VisiblePlace(const EyeObservation *f)
{
    return f->count && f->job == eye_job && (f->flags & 1) && !(f->flags & 4) &&
           (uint32_t)(RTOS_Get_RealTime_Us() - f->received_us) <= eye_frame_ms * 1000;
}
uint8_t EyeLink_VisibleGrab(const EyeObservation *f)
{
    /* 抓取只要求目标可见、属于当前任务且未过期；贴边/同色多个标志不再拒收。 */
    return f->count && f->job == eye_job && (f->flags & 1) &&
           (uint32_t)(RTOS_Get_RealTime_Us() - f->received_us) <= eye_frame_ms * 1000;
}

volatile uint32_t eye_wire_age_ms;
void EyeLink_Status(void)
{
    static uint8_t previous[10];
    static uint32_t sent_us;
    uint32_t now = RTOS_Get_RealTime_Us();
    eye_wire_age_ms = eye_wire_count ? (now - eye_wire.received_us) / 1000U : 0xffffffffU;
    uint8_t data[10] = {20, eye_station, eye_step, EyeStation_VisionJob(), eye_done, eye_error, 0,
                        2,  0,           0};
    RouteExec_Status(data);
    if (eye_active && eye_step >= 250)
        data[0] = 30;
    /* 变化立即回传，等待期间每200ms补发，视觉晚连接也能读到当前Case。 */
    if (memcmp(data, previous, 10) || (uint32_t)(now - sent_us) >= 200000U)
    {
        if (Vision_Comm_Send_Data(0x29, data, 10))
        {
            memcpy(previous, data, 10);
            sent_us = now;
        }
    }
}

/* 0x2C/0x37均为6字节载荷。状态0空闲、1等应答、2通过、3明确失败、4超时、5取消。 */
volatile uint8_t eye_verify_state, eye_verify_seq, eye_verify_result, eye_verify_seen, eye_verify_retries;
volatile uint32_t eye_verify_ignored;
static uint8_t verify_payload[6], verify_started, verify_sent;
static uint32_t verify_start_us, verify_last_us;
void EyeVerify_Cancel(void)
{
    verify_started = verify_sent = 0;
    eye_verify_cmd = 0;
    eye_verify_state = 0;
    eye_verify_seen = 0;
}
void EyeVerify_Begin(uint8_t batch, uint8_t job, uint8_t slot, uint8_t color)
{
    EyeVerify_Cancel();
    if (++eye_verify_seq == 0) eye_verify_seq = 1;
    verify_payload[0] = eye_verify_seq;
    verify_payload[1] = batch;
    verify_payload[2] = job;
    verify_payload[3] = slot;
    verify_payload[4] = color;
    verify_payload[5] = 0;
    eye_verify_result = 255;
    eye_verify_retries = 0;
    verify_start_us = RTOS_Get_RealTime_Us();
    eye_verify_state = batch >= 1 && batch <= 2 && job >= 1 && job <= 3 &&
                       slot >= 1 && slot <= 3 && color >= 1 && color <= 6 ? 1 : 3;
}
void EyeVerify_Update(uint32_t now)
{
    if (eye_verify_state != 1) return;
    if ((uint32_t)(now - verify_start_us) >= 3000000U)
    {
        eye_verify_state = 4;
        return;
    }
    if (!verify_started || (!verify_sent && eye_verify_retries < 2 &&
                            (uint32_t)(now - verify_last_us) >= 1000000U))
    {
        if (Vision_Comm_Send_Data(0x2C, verify_payload, 6))
        {
            if (verify_started) eye_verify_retries++;
            verify_started = 1;
            verify_sent = eye_verify_retries >= 2;
            verify_last_us = now;
        }
    }
}
uint8_t EyeVerify_Frame(const uint8_t *d, uint8_t length, uint32_t now)
{
    if (length != 6 || eye_verify_state != 1 || !verify_started ||
        (uint32_t)(now - verify_start_us) >= 3000000U ||
        memcmp(d, verify_payload, 4))
    {
        eye_verify_ignored++;
        return 0;
    }
    eye_verify_seen = d[4];
    eye_verify_result = d[5];
    eye_verify_state = d[5] == 0 && d[4] == verify_payload[4] &&
                       d[4] >= 1 && d[4] <= 6 ? 2 : 3;
    return 1;
}
