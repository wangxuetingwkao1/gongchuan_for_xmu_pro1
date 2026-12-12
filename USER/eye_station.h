#ifndef EYE_STATION_H
#define EYE_STATION_H
#include <stdint.h>
typedef struct
{
    float yaw, ext, lift;
} ArmPose;
typedef struct
{
    float observe_lift, approach_lift, contact_lift, safe_lift, observe_ext;
    float target_u, target_v, contact_u, contact_v; /* 旧名：u存Y下，v存X右。 */
    float window_u, window_v, gain_u, gain_v, max_step_mm, max_step_deg; /* 窗口u=Y/v=X；增益u=横向X，v=伸缩Y。 */
    float ring_yaw[3], ring_ext[3];
} EyeSetting;
/* 无视觉单Case检查：独立于正式站内流程，不推进任务、不发送43。 */
extern volatile uint8_t eye_test_cmd, eye_test_station, eye_test_case, eye_test_slot, eye_test_ring;
extern volatile uint8_t eye_test_active, eye_test_state, eye_test_error, eye_test_phase, eye_test_mask;
extern volatile uint32_t eye_test_ms;
extern volatile ArmPose eye_test_taught[3];
extern const uint8_t eye_test_version;
extern volatile EyeSetting eye_grab, eye_place, eye_back, eye_stack, eye_temp;
extern volatile ArmPose eye_tray_pose, eye_taught[3];
extern volatile uint8_t eye_cmd, eye_station, eye_active, eye_step, eye_substep;
extern volatile uint8_t eye_paused;
extern volatile uint8_t eye_block; /* 只读：抓取实际卡点，见面板grab_diagnostics.py。 */
extern volatile float eye_block_actual, eye_block_limit;
extern volatile uint8_t eye_batch, eye_item, eye_done, eye_missing, eye_error, eye_wait;
extern volatile uint8_t eye_setup_ready, eye_auto_back, eye_teach_mask, eye_job;
extern volatile uint8_t eye_colors[2][3], eye_rings[2][3];
extern volatile uint8_t eye_task_valid, eye_slot, eye_label, eye_ring, eye_stable;
extern volatile uint8_t eye_min_frames, eye_second_align;
extern volatile uint8_t eye_grab_fixed_mode;
extern volatile float eye_grab_extend_mm;
extern volatile uint8_t eye_home_done;
extern volatile uint32_t eye_qr_count, eye_qr_bad;
extern volatile uint8_t eye_qr_result;
extern volatile float eye_open_deg, eye_close_deg, eye_release_deg, eye_tray_open_deg;
extern volatile float eye_claw_close_ms, eye_claw_open_ms, eye_tray_ms;
extern volatile float eye_tray_pick1_deg, eye_tray_pick2_deg;
extern volatile float eye_timeout_ms, eye_lost_ms, eye_frame_ms;
extern volatile float eye_grab_lateral_max, eye_grab_back_max, eye_grab_forward_max;
extern volatile float eye_grab_still_mm, eye_grab_still_frames;
extern volatile float eye_front_x, eye_front_y, eye_front_yaw;
extern volatile uint8_t eye_front_valid;
extern volatile float eye_ext_min, eye_ext_max, eye_ext_margin, eye_base_feed_speed;
extern volatile float eye_lift_min, eye_lift_max;
extern volatile float eye_circle_stop_v, eye_circle_stop_u, eye_circle_dead, eye_circle_gain;
extern volatile float eye_circle_mm_px, eye_circle_margin;
extern volatile float eye_base_hold_speed, eye_base_dead, eye_teach_drift;
extern volatile uint32_t eye_state_ms, eye_complete_count;
extern volatile float eye_du, eye_dv;
extern volatile float eye_align_x, eye_align_y, eye_align_x_dir, eye_align_y_dir,
    eye_align_dead, eye_align_yaw_dead, eye_align_gain, eye_align_yaw_gain;
uint8_t EyeStation_CanCoarse(void);
void EyeStation_CoarseParkStart(void);
uint8_t EyeStation_CoarseParkUpdate(void);
void EyeStation_CoarseDone(void);
uint8_t EyeStation_VisionJob(void);
uint8_t EyeStation_Owns(void);
void EyeStation_Update(void);
void EyeStation_Stop(void);
void EyeStation_OnQr(const char *text, uint8_t length);
uint8_t EyeStation_ResolveObservation(uint8_t type, uint8_t label, volatile uint8_t *color, volatile uint8_t *slot, volatile uint8_t *ring);
#endif
