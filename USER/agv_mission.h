#ifndef AGV_MISSION_H
#define AGV_MISSION_H
#include <stdint.h>
#include "action_localization.h"

#include "agv_navigation.h"

extern volatile uint8_t mis_station;
uint8_t AgvMission_ManualTakeover(void);
extern volatile uint8_t mis_batch;
extern volatile uint8_t mis_phase;
extern volatile uint8_t mis_zone;
extern volatile uint8_t mis_allowed;
extern volatile uint8_t mis_count;
extern volatile uint8_t mis_wait;
extern volatile uint8_t mis_pending_station;
extern volatile uint8_t mis_reset;
extern volatile uint8_t mis_stop;
extern volatile uint8_t mis_next;
extern volatile uint8_t mis_auto_nav;
extern volatile uint8_t mis_skip_vision; /* 1跳过本站视觉作业，0全流程 */
extern volatile uint8_t mis_debug_station;
extern volatile uint8_t mis_debug_enter;
extern volatile uint8_t mis_rx_code;
extern volatile uint8_t mis_rx_zone;
extern volatile uint8_t mis_rx_slot;
extern volatile uint8_t mis_nav_point;
extern volatile uint8_t mis_nav_running;
extern volatile uint8_t mis_debug_action; /* 三件调试：1抓取2放置3码垛4抓回 */
extern volatile uint8_t mis_debug_slot; /* 旧符号保留，选槽统一取视觉ID */
extern volatile uint8_t mis_debug_start; /* 旧启动入口，同样执行三件 */
extern volatile uint32_t mis_rx_count;
extern volatile uint32_t mis_nav_rx_count;
extern volatile uint32_t mis_nav_accept_count;
extern volatile uint32_t mis_duplicate_count;
extern volatile uint32_t mis_reject_count;
extern volatile uint32_t mis_tx39_count;
extern volatile uint32_t mis_vision_age_ms;
extern volatile uint32_t mis_loc_age_ms;
extern volatile uint8_t mis_search_state; /* 原料搜索0空闲1移动2到位3超时4拒绝5定位过期 */
extern volatile float mis_rx_x;
extern volatile float mis_rx_y;
extern volatile float mis_rx_yaw;
extern volatile float mis_target_x;
extern volatile float mis_target_y;
extern volatile float mis_target_yaw;
extern volatile uint8_t mis_qr_valid;
extern volatile uint32_t mis_qr_rx_count;
extern char mis_qr_text[16];
extern volatile uint8_t nav_edit_point;
extern volatile uint8_t nav_edit_cmd;
extern volatile float nav_edit_x;
extern volatile float nav_edit_y;
extern volatile float nav_edit_yaw;
extern volatile float mis_nav_speed;
extern volatile float mis_nav_turn_speed;
void AgvMission_Update(void);
uint8_t AgvMission_RelativeUpdate(void); /* 本周期执行相对单测时返回1。 */
uint8_t AgvMission_StartVisionFlow(void); /* 0x45前准备；0占用/停止，1已进入全流程待命。 */
void AgvMission_OnCommand(uint8_t code, const uint8_t *data);
void AgvMission_OnVision(uint8_t code);
void AgvMission_OnQr(const char *text, uint8_t len);
void AgvMission_Stop(void);
uint8_t AgvMission_OwnsActuators(void);
extern volatile uint8_t mis_debug_grabback;
extern volatile uint8_t mis_debug_visual_start; /* 写1启动所选动作三件，自动清0 */
/* 底盘相对移动单测，场地坐标mm、相对转角度。 */
extern volatile float base_rel_dx, base_rel_dy, base_rel_dyaw;
extern volatile float base_rel_speed, base_rel_turn_speed, base_rel_timeout_s;
extern const uint8_t base_rel_axes_version;
extern volatile uint8_t base_rel_block; /* 启动拒绝原因位图。 */
extern volatile uint8_t base_rel_unmapped, base_rel_cmd, base_rel_state, base_rel_active;
extern volatile float base_rel_target_x, base_rel_target_y, base_rel_target_yaw;
uint8_t AgvMission_HeartbeatState(void);
uint8_t AgvMission_ResendShiftStatus(void); /* 0无记录，1入队，2队列忙。 */
extern volatile float ring_shift_test_dx, ring_shift_test_dy;
extern volatile uint8_t ring_shift_test_time, ring_shift_test_id, ring_shift_test_cmd;
extern volatile float ring_shift_max_mm, ring_shift_speed, ring_shift_vmax, ring_shift_dead_mm;
extern volatile uint32_t ring_shift_queue_ms, ring_shift_tx_count;
extern volatile uint8_t ring_shift_state, ring_shift_reason, ring_shift_id, ring_shift_zone;
extern volatile uint8_t ring_shift_wait_cause;
extern volatile uint32_t ring_shift_wait_ms;
extern volatile uint8_t ring_shift_reject_id, ring_shift_reject_reason;
extern volatile float ring_shift_target_x, ring_shift_target_y, ring_shift_target_yaw;
#endif
