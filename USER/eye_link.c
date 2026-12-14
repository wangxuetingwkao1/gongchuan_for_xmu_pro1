#include "eye_link.h"
#include "eye_station.h"
#include "rcs.h"
#include "route_exec.h"
#include "vision_comm.h"
#include <string.h>
EyeObservation eye_object, eye_circle, eye_wire, eye_circle_wire;
volatile uint32_t eye_wire_count;
volatile uint32_t eye_rx_count, eye_rx_bad, eye_rx_old, eye_tx26_count;
volatile uint8_t eye_target, eye_target_label;
volatile uint8_t eye_rx_reason, eye_wire_color, eye_wire_slot, eye_wire_ring;

void EyeLink_Task(uint8_t target, uint8_t label, uint8_t new_job)
{
    if (target == eye_target && label == eye_target_label && !new_job)
        return;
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
    if (d[1] > 3 || d[10] > 5 || d[11] || wire_yaw < -18000 || wire_yaw > 18000 ||
        (type != 1 && type != 2 && type != 3 && type != 4 && type != 6) ||
        (type == 6 ? d[3] != 0 : (d[3] < 1 || d[3] > 3)) || (d[2] & 8))
    {
        eye_rx_reason = 2;
        eye_rx_bad++;
        return 1;
    }
    eye_wire.u = (int16_t)((uint16_t)d[4] | ((uint16_t)d[5] << 8));
    eye_wire.v = (int16_t)((uint16_t)d[6] | ((uint16_t)d[7] << 8));
    eye_wire.yaw = wire_yaw * 0.01f;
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
    EyeObservation *f = type == 6 ? &eye_circle : &eye_object;
    uint8_t distance = (uint8_t)(d[0] - f->seq);
    /* 目标与圆心分别去重。同seq两种消息都能收。超过127帧需重新发任务。 */
    if (f->count && (distance == 0 || distance >= 128))
    {
        eye_rx_reason = 8;
        eye_rx_old++;
        return 1;
    }
    int16_t u = (int16_t)((uint16_t)d[4] | ((uint16_t)d[5] << 8));
    int16_t v = (int16_t)((uint16_t)d[6] | ((uint16_t)d[7] << 8));
    int16_t yaw = (int16_t)((uint16_t)d[8] | ((uint16_t)d[9] << 8));
    if (yaw < -18000 || yaw > 18000 || (type == 6 && d[3] != 0))
    {
        eye_rx_bad++;
        return 1;
    }
    f->u = u;
    f->v = v;
    f->yaw = yaw * 0.01f;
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
