#ifndef EYE_LINK_H
#define EYE_LINK_H
#include <stdint.h>
typedef struct
{
    float u, v; /* Camera x/right and y/down, millimetres; historical member names. */
    float yaw;
    uint32_t received_us, count;
    uint8_t seq, job, type, label, flags, diameter;
    uint8_t wire_job, station;
} EyeObservation;
extern EyeObservation eye_object, eye_circle, eye_wire, eye_circle_wire; /* 圆心原始记录不参与控制。 */
/* P0三环参考缓存，各环独立去重，不覆盖当前控制环。 */
extern EyeObservation eye_ring_view[3];
void EyeLink_ResetRings(void);
void EyeLink_Observe(uint8_t ready); /* 只切换站内动作采用窗口，不影响原始串口记录。 */
extern volatile uint32_t eye_wire_count, eye_wire_age_ms;
extern volatile uint32_t eye_rx_count, eye_rx_bad, eye_rx_old, eye_tx26_count;
extern volatile uint8_t eye_target, eye_target_label;
extern volatile uint8_t eye_rx_reason, eye_wire_color, eye_wire_slot, eye_wire_ring;
void EyeLink_Task(uint8_t target, uint8_t label, uint8_t new_job);
void EyeLink_Status(void);
void EyeLink_Tick(uint8_t station);
uint8_t EyeLink_Frame(uint8_t code, const uint8_t *data, uint8_t len, uint32_t received_us);
uint8_t EyeLink_Visible(const EyeObservation *frame);
uint8_t EyeLink_VisiblePlace(const EyeObservation *frame); /* 放置P3贴边图可纠偏并确认，仍拒不可见/同色歧义/过期。 */
uint8_t EyeLink_VisibleGrab(const EyeObservation *frame); /* 抓取：目标可见即用，不因贴边/多目标标志丢弃。 */
#endif

/* 可选抓取入槽复核。任务job使用批内件号1~3，与内部eye_job计数分开。 */
extern volatile uint8_t eye_verify_enable, eye_verify_cmd, eye_verify_state, eye_verify_seq;
extern volatile uint8_t eye_verify_result, eye_verify_seen, eye_verify_retries;
extern volatile uint32_t eye_verify_ignored;
void EyeVerify_Begin(uint8_t batch, uint8_t job, uint8_t slot, uint8_t color);
void EyeVerify_Cancel(void);
void EyeVerify_Update(uint32_t now);
uint8_t EyeVerify_Frame(const uint8_t *data, uint8_t length, uint32_t now);
