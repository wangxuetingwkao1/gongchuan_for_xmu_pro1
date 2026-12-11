#ifndef AGV_ACTIONS_H
#define AGV_ACTIONS_H
#include <stdint.h>

typedef enum
{
    AGV_ACT_NONE = 0,
    AGV_ACT_GRAB = 1,
    AGV_ACT_PLACE = 2,
    AGV_ACT_STACK = 3,
    AGV_ACT_BACK = 4
} AgvAction;

/* 四个非阻塞状态机。参数定义和逐步说明位于agv_actions.c各函数正上方。
 * 常规调用：AgvAction_Start选择动作/槽位，循环调用AgvAction_Update。 */
void AgvAction_Grab(void);
void AgvAction_Place(void);
void AgvAction_Stack(void);
void AgvAction_Back(void);
uint8_t AgvAction_Start(uint8_t kind, uint8_t slot);
void AgvAction_Update(void);
uint32_t AgvAction_DelayLeftMs(void);
void AgvAction_Cancel(void);
uint8_t AgvAction_Settled(void);
uint8_t AgvAction_TailPending(void); /* 本件已发43且仅剩机构收尾 */
extern volatile uint8_t act_kind;
extern volatile uint8_t act_slot;
extern volatile uint8_t act_step;
extern volatile uint8_t act_wait;
extern volatile uint8_t act_tray_next; /* 下一件预转，不阻塞当前收尾 */
extern volatile uint32_t act_done_count;
extern volatile uint32_t act_tx43_count;
extern volatile uint8_t grab_test;
extern volatile float grab_ext_mm;
extern volatile float grab_down_mm;
extern volatile float grab_place_gim;
extern volatile float gimbal_soft_wait_ms; /* 四动作共用，云台软件角到位后软等待，ms */
extern volatile float grab_retract_mm;
extern volatile float grab_place_down_mm;
extern volatile float grab_home_gim;
extern volatile float grab_pick_gim;
extern volatile float grab_ext_pos_mm;
extern volatile float grab_lift_top;
extern volatile float grab_lift_pos_mm;
extern volatile float grab_ext_origin;
extern volatile float grab_lift_origin;
extern volatile uint8_t auto_grab;
extern volatile uint8_t grab3_test;
extern volatile float grab_align_mm;
extern volatile uint8_t g3_resp_repeat;
extern volatile uint8_t g3_st;
extern volatile uint8_t g3_gate;
extern volatile uint8_t g3_micro_ret;
extern volatile uint8_t dbg_hold_case;
extern volatile uint8_t dbg_skip_align;
extern volatile uint32_t cmd42_seen;
extern volatile uint32_t cmd42_trig;
extern volatile uint8_t cmd42_mid;
extern volatile uint8_t cmd42_target;
extern volatile uint8_t micro_armed;
extern volatile uint32_t micro_age_ms;
extern volatile uint32_t post_hold_ms;
extern volatile uint32_t ring_age_ms;
extern volatile uint32_t ring_skip_cnt;
extern volatile float claw_open_delay_ms;
extern volatile float tray_id1_deg;
extern volatile float tray_id2_deg;
extern volatile float tray_id3_deg;
extern volatile uint32_t tray_cmd_cnt;
extern volatile uint8_t tray_wait_grab;
extern volatile uint8_t st_st;
extern volatile uint8_t st_slot;
extern volatile uint8_t stack_test;
extern volatile uint8_t stack_slot_sel;
extern volatile uint8_t stack_auto;
extern volatile uint8_t back_st;
extern volatile uint8_t back_test;
extern volatile uint8_t back_loop;
extern volatile float back_tx;
extern volatile float back_ty;
extern volatile float back_ext_mm;
extern volatile float back_down_mm;
extern volatile float back_dead;
extern volatile float back_yaw_dead;
extern volatile uint8_t back_en;
extern volatile uint8_t st_prealign;
extern volatile uint8_t stack_layer;
extern volatile float stack_dz_mm;
extern volatile float stack_tx;
extern volatile float stack_ty;
extern volatile float stack_dead;
extern volatile float stk_err;
extern volatile float stack_open_delay_ms;
extern volatile uint8_t rot_busy;
extern volatile float rot_target;
extern volatile float rot_speed;
extern volatile float rot_kp;
extern volatile float rot_dir;
extern volatile float rot_dead;
extern volatile float rot_timeout_ms;
extern volatile float rot_err;
extern volatile uint32_t rot_n;
extern volatile float rot_start_yaw;
extern volatile float tray_err_now;
extern volatile uint8_t place_test;
extern volatile uint8_t place_loop_test;
extern volatile float place_lift_top;
extern volatile float place_pick_ext_mm;
extern volatile float place_pick_down_mm;
extern volatile float place_ext_mm; /* 仅放置Case8，默认95mm */
extern volatile float stack_ext_mm; /* 仅码垛Case8，默认100mm */
extern volatile float place_down_mm;
extern volatile float place_pick_gim;
extern volatile float place_place_gim;
extern volatile uint8_t p_tray_homed;
extern volatile uint8_t p_st;
extern volatile uint8_t p_loop;
extern volatile uint8_t p_cnt;
extern volatile float stack_sp_P;
extern volatile float stack_sp_I;
extern volatile float stack_sp_D;
extern volatile float grab_sp_P;
extern volatile float grab_sp_I;
extern volatile float grab_sp_D;
extern volatile float place_sp_P, place_sp_I, place_sp_D;
extern volatile float back_sp_P, back_sp_I, back_sp_D;
extern volatile float grab_yaw_P;
extern volatile float grab_yaw_I;
extern volatile float grab_yaw_D;
extern volatile float grab_yaw_dead;
extern volatile float grab_yaw_max;
extern volatile float grab_claw_open, grab_claw_close, grab_claw_release;
extern volatile float place_claw_open, place_claw_close, place_claw_release;
extern volatile float stack_claw_open, stack_claw_close, stack_claw_release;
extern volatile float back_claw_open, back_claw_close, back_claw_release;
extern volatile float stack_pick_gim, stack_place_gim;
extern volatile float back_place_gim, back_home_gim;
extern volatile float grab_servo_scale;
extern volatile uint32_t act_elapsed_ms;
void AgvAction_GrabHeading(float vx, float vy);
void AgvAction_ApplyBasePid(void);
uint8_t AgvAction_GrabYawReady(void);
#endif
