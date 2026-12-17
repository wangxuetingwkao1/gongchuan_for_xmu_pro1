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
extern volatile ArmPose eye_tray_pose, eye_tray_pick_pose, eye_taught[3];
extern volatile uint8_t eye_cmd, eye_station, eye_active, eye_step, eye_substep;
extern volatile uint8_t eye_paused;
extern volatile uint8_t eye_hold_case;
extern volatile uint8_t eye_block; /* 只读：抓取实际卡点，见面板grab_diagnostics.py。 */
extern volatile float eye_block_actual, eye_block_limit;
extern volatile uint8_t eye_batch, eye_item, eye_done, eye_missing, eye_error, eye_wait;
extern volatile uint8_t eye_setup_ready, eye_auto_back, eye_teach_mask, eye_job;
extern volatile uint8_t eye_colors[2][3], eye_rings[2][3];
extern volatile uint8_t eye_task_valid, eye_slot, eye_label, eye_ring, eye_stable;
/* 自动采集的相机XY参考，不是机构示教；mask位0/1/2为环1/2/3。 */
extern volatile uint8_t eye_place_ref_mask, eye_place_align_ring;
extern volatile float eye_place_ref_x[3], eye_place_ref_y[3];
extern volatile float eye_place_align_x, eye_place_align_y;
extern volatile uint8_t eye_min_frames, eye_second_align;
extern volatile uint8_t eye_grab_fixed_mode;
extern volatile float eye_grab_extend_mm;
extern volatile uint8_t eye_home_done;
extern volatile uint32_t eye_qr_count, eye_qr_bad;
extern volatile uint8_t eye_qr_result;
extern volatile float eye_open_deg, eye_close_deg, eye_release_deg, eye_tray_open_deg;
extern volatile float eye_tray_pick_open_deg, eye_tray_pick_close_deg;
extern volatile float eye_claw_close_ms, eye_claw_open_ms, eye_tray_ms;
extern volatile float eye_tray_pick1_deg, eye_tray_pick2_deg;
extern volatile float eye_timeout_ms, eye_lost_ms, eye_frame_ms;
extern volatile float eye_grab_lateral_max, eye_grab_back_max, eye_grab_forward_max;
extern volatile float eye_grab_still_mm, eye_grab_still_frames;
extern volatile uint8_t eye_grab_far_enable;
extern volatile uint8_t eye_grab_feed_enable;
extern volatile float eye_grab_feed_dir;
extern volatile float eye_grab_ext_share, eye_grab_rel_speed, eye_grab_drop_window;
extern volatile float eye_grab_far_x, eye_grab_far_y, eye_grab_ext_ratio;
uint8_t EyeStation_GrabBaseAllowed(float x, float y);
float EyeStation_GrabClampX(float requested);
extern volatile float eye_grab_goal_x;
extern volatile float eye_front_x, eye_front_y, eye_front_yaw;
extern volatile uint8_t eye_front_valid;
extern volatile float eye_ext_min, eye_ext_max, eye_ext_margin, eye_base_feed_speed;
extern volatile float eye_lift_min, eye_lift_max;
extern volatile float eye_circle_stop_v, eye_circle_stop_u, eye_circle_dead, eye_circle_gain;
extern volatile float eye_circle_mm_px, eye_circle_margin;
extern volatile float eye_base_hold_speed, eye_base_dead, eye_teach_drift;
extern volatile uint32_t eye_state_ms, eye_complete_count;
extern volatile float eye_du, eye_dv;
/* 抓回B1平滑逼近：只约束视觉微调，不限制回车盘等动作。 */
extern volatile float eye_back_yaw_speed, eye_back_ext_speed, eye_back_smooth_ms;
extern volatile float eye_stack_yaw_speed, eye_stack_ext_speed, eye_stack_smooth_ms;
extern volatile float eye_grab_pair_mm, eye_grab_min_ext;
extern volatile float eye_grab_open_deg, eye_grab_side_boost;
extern volatile float eye_grab_last_clear_deg, eye_grab_last_clear_ms;
extern volatile float eye_grab_kp_u, eye_grab_kp_v, eye_grab_kd_u, eye_grab_kd_v, eye_grab_speed_u, eye_grab_speed_v;
extern volatile float eye_grab_accel_u, eye_grab_accel_v;
extern volatile float eye_back_kp_u, eye_back_kp_v, eye_back_kd_u, eye_back_kd_v;
extern volatile float eye_back_accel_yaw, eye_back_accel_ext;
extern volatile float eye_align_kp, eye_align_kd, eye_align_accel;
extern volatile float eye_align_speed, eye_align_yaw_max, eye_align_d_filter_ms;
extern volatile float eye_align_min_speed, eye_align_yaw_kd;
extern volatile float eye_place_yaw_share, eye_place_lat_min, eye_place_yaw_min;
extern volatile float eye_place_turn_first;
extern volatile float eye_stack_align_kp, eye_stack_align_kd, eye_stack_align_accel;
extern volatile float eye_stack_goal_yaw, eye_stack_goal_ext, eye_stack_cmd_yaw, eye_stack_cmd_ext;
extern volatile float eye_stack_teach_drift;
extern volatile float eye_back_goal_yaw, eye_back_goal_ext;
extern volatile float eye_back_cmd_yaw, eye_back_cmd_ext;
extern volatile float eye_align_x, eye_align_y, eye_align_x_dir, eye_align_y_dir,
    eye_stack_align_x, eye_stack_align_y, eye_stack_align_x_dir, eye_stack_align_y_dir, eye_stack_align_dead,
    eye_align_dead, eye_align_yaw_dead, eye_align_gain, eye_align_yaw_gain;
extern volatile float eye_stack_base_gain, eye_stack_base_speed;

/* 反夹带料视觉逼近，粗加工和暂存共用放置PD。 */
extern volatile uint8_t eye_place_calibrated;
extern volatile float eye_place_view_ext;
extern volatile float eye_place_extra_mm;
extern volatile float eye_place_kp_u;
extern volatile float eye_place_kd_u;
extern volatile float eye_place_kp_v;
extern volatile float eye_place_kd_v;
extern volatile float eye_place_accel_yaw;
extern volatile float eye_place_accel_ext;
extern volatile float eye_place_yaw_speed;
extern volatile float eye_place_ext_speed;
extern volatile float eye_place_smooth_ms;
extern volatile uint8_t eye_temp_calibrated;
extern volatile float eye_temp_view_ext;
extern volatile float eye_temp_extra_mm;
extern volatile uint8_t eye_stack_calibrated;
extern volatile float eye_stack_view_ext;
extern volatile float eye_stack_extra_mm;
extern volatile float eye_stack_kp_u;
extern volatile float eye_stack_kd_u;
extern volatile float eye_stack_kp_v;
extern volatile float eye_stack_kd_v;
extern volatile float eye_stack_accel_yaw;
extern volatile float eye_stack_accel_ext;
extern volatile float eye_place_goal_yaw, eye_place_goal_ext, eye_place_cmd_yaw, eye_place_cmd_ext;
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

extern volatile float eye_grab_low_x, eye_grab_low_y, eye_grab_drop_speed, eye_grab_lift_dead;
extern volatile float eye_grab_drop_p, eye_grab_drop_i, eye_grab_drop_d;
extern volatile float eye_grab_yaw_p, eye_grab_yaw_d, eye_grab_yaw_share, eye_grab_yaw_ff;
extern volatile float eye_grab_yaw_p_high, eye_grab_yaw_d_high, eye_grab_slew_mix;
extern volatile float eye_grab_wheel_kv[4];
extern volatile float eye_grab_wheel_ka[4];
float EyeStation_GrabWheelKa(uint8_t index);
float EyeStation_GrabWheelKv(uint8_t index);
float EyeStation_GrabSlewMix(void);

extern volatile float eye_grab_close_x, eye_grab_close_y;

extern volatile float eye_grab_ext_ang_p, eye_grab_lift_ang_p;

extern volatile float eye_place_ring_lift[3];

extern volatile ArmPose eye_verify_pose;

extern volatile float eye_place_pose_mm, eye_place_pose_deg;

uint8_t EyeStation_GrabDriveActive(void);
extern volatile float eye_grab_lift_rpm;

extern volatile float eye_pick_tray_deg[3], eye_tray_after_deg[3];
extern volatile float eye_place_prepare_first, eye_place_prepare_next, eye_pick_prepare_ms;
extern volatile float eye_stack_prepare_deg, eye_back_open_deg, eye_back_open_ms;
extern volatile ArmPose eye_place_pick_pose;
extern volatile float eye_place_pick_open_deg, eye_place_pick_close_deg, eye_place_release_deg;
extern volatile float eye_place_pick_tray_deg[3];
extern volatile float eye_place_ext_share;
extern volatile float eye_place_fixed_ext, eye_place_min_ext, eye_place_retract_ext, eye_place_pick_hold_ms;

extern volatile uint8_t eye_grab_yaw_enable;
extern volatile float eye_grab_yaw_max;

/* 码垛独立XY确认和固定0度航向，不与放置/抓回共用门槛。 */
extern volatile uint8_t eye_stack_min_frames;
extern volatile float eye_stack_align_min_speed, eye_stack_align_filter_ms, eye_stack_yaw_p, eye_stack_yaw_d, eye_stack_yaw_max, eye_stack_yaw_dead;

extern volatile float eye_grab_yaw_floor; /* 抓取前后移动的附加纠航上限，码垛仍按原有逻辑使用。 */

/* 码垛S0独立横移纠航/前馈，其他Case不启用。 */
extern volatile float eye_stack_move_yaw_p, eye_stack_move_yaw_d, eye_stack_yaw_share, eye_stack_move_yaw_max, eye_stack_slew_mix, eye_stack_yaw_cap;
extern volatile float eye_stack_wheel_kv[4], eye_stack_wheel_ka[4];
uint8_t EyeStation_PlaceDriveActive(void);
uint8_t EyeStation_BackDriveActive(void);
uint8_t EyeStation_StackDriveActive(void);
float EyeStation_StackWheelKv(uint8_t index);
float EyeStation_StackWheelKa(uint8_t index);
float EyeStation_StackSlewMix(void);

extern volatile float eye_grab_confirm_ms; /* 高位一次漏检只保留确认，不延长控制帧龄。 */

extern volatile float eye_place_lost_back_mm, eye_place_lost_back_speed;

extern volatile float eye_place_release_ms;

extern volatile float eye_back_assist_step_mm, eye_back_assist_limit_mm;
extern volatile float eye_back_center_limit_mm, eye_back_close_ms;
extern volatile uint8_t eye_back_min_frames;
extern volatile float eye_back_side_deg, eye_back_min_ext_mm;
extern volatile float eye_back_center_min_ext_mm, eye_back_turn_min_ext_mm;
uint8_t EyeBack_DescentCheck(uint8_t ring, float yaw, float ext);
uint8_t EyeBack_LowerReady(uint8_t ring, ArmPose target);
uint8_t EyeBack_WideTurn(float yaw);
uint8_t EyeBack_TurnReady(void);

extern volatile float eye_work_yaw;
void EyeStation_SetRouteYaw(uint8_t station, uint8_t batch, float yaw);

extern volatile uint8_t eye_place_yaw_mode;
extern volatile float eye_place_yaw_error;
