/* ===========澶存枃浠?=============================================*/
#include "UpctrlTask.h"
#include "mech_calibration.h"
#include "route_exec.h"
#include "eye_station.h"
#include "eye_case_test.h"
#include "eye_link.h"
#include "loc_source.h"
#include "rcs.h"
#include "action_localization.h"
#include "mechanism_control.h"
#include "vision_comm.h"
#include "vision_cmd.h"
#include "agv_actions.h"
#include "agv_observe.h"
#include "agv_mission.h"
#include "dbg_link.h"
#include "mcu_heartbeat.h"
#include "screen_hmi.h"
#include "agv_route_profiles.h"

/* ============鍏叡鎺у埗鍙傛暟========================================*/
extern volatile float servo_step_scale;
/* 鍘嗗彶鍙橀噺鍚嶄繚鐣欙紝褰撳墠浣滀负闈炴姄鍙栧姩浣滅殑鏂欑洏鍊嶇巼锛屾姄鍙栨枡鐩樹娇鐢╣rab_servo_scale銆?*/
volatile float servo_scale_stack = 1.5f; /* 闈炴姄鍙栨枡鐩樺€嶇巼锛涘す鐖?浜戝彴鍚勭敤鐙珛鍊嶇巼 */

/* ============绉佹湁鍙橀噺============================================*/
OS_STK upctrl_task_stk[NORMAL_TASK_STK_SIZE];
/* 鎵嬪姩鍗曟瑙﹀彂锛?鍙?9锛?鍙?3锛?鍙?5锛?鍙戠湡瀹?5锛?閲嶅彂褰撳墠24锛涗笉鏀逛换鍔¤繘搴︺€?*/
volatile uint8_t test_send_resp;
volatile uint32_t manual_tx39_count;
volatile uint32_t manual_tx43_count;
volatile uint32_t manual_tx45_count;
volatile uint8_t manual_send_state; /* 0鏃?宸插叆闃?鏃犵矖绉昏褰?鏃犳晥鍛戒护4鏃犲惎鍔ㄧ紪鍙?闃熷垪蹇?鍚姩琚崰鐢?鍋滄鎷︽埅 */
static void Manual_Response_Update(void)
{
    uint8_t cmd = test_send_resp;
    uint32_t drops = vision_tx_queue_drops;
    test_send_resp = 0;
    if (cmd) manual_send_state = 1U;
    if (cmd == 1U)
    {
        Vision_Comm_Send_Response(VISION_COMM_RESPONSE_MOVE_DONE);
        manual_tx39_count++;
    }
    else if (cmd == 3U)
    {
        Vision_Comm_Send_Response(VISION_COMM_RESPONSE_CRANE_DONE);
        manual_tx43_count++;
    }
    else if (cmd == 4U)
    {
        if (!AgvMission_StartVisionFlow()) manual_send_state = 6U;
        else
        {
            Vision_Comm_Send_Response(VISION_COMM_RESPONSE_SCREEN_START);
            manual_tx45_count++;
        }
    }
    else if (cmd == 5U)
    {
        if (!mcu_boot_id) manual_send_state = 4U;
        else manual_send_state = 4U;
    }
    else if (cmd == 6U)
    {
        uint8_t result = AgvMission_ResendShiftStatus();
        manual_send_state = result == 0U ? 2U : result == 2U ? 5U : 1U;
    }
    else if (cmd) manual_send_state = 3U;
    if (cmd && drops != vision_tx_queue_drops) manual_send_state = 5U;
}

/* 涓插彛灞忔寜閽細鍚姩閿厛寮€鏀惧畬鏁磋瑙夋祦绋嬶紝鍐嶅彂0x45锛涗笌闈㈡澘鎸夐挳浣跨敤鍚屼竴鍚姩鍒ゅ畾銆?*/
static void Screen_HandleButtons(void)
{
    Screen_Event evt;

    while (Screen_PopEvent(&evt))
    {
        if ((evt.type == SCREEN_EVENT_BUTTON) && (evt.id == SCREEN_BTN_START))
        {
            if (AgvMission_StartVisionFlow())
            {
                uint32_t drops = vision_tx_queue_drops;
                Vision_Comm_Send_Response(VISION_COMM_RESPONSE_SCREEN_START);
                Screen_Trace_Handled(evt.id, drops == vision_tx_queue_drops ? 1U : 3U);
            }
            else Screen_Trace_Handled(evt.id, 2U);
        }
        else Screen_Trace_Handled(evt.id, 4U);
    }
}

//@name  upctrl_task
//@brief 5ms涓诲惊鐜細鎺ユ敹瀹氫綅/瑙嗚锛屾洿鏂版満鏋勪笌闈㈡澘锛屾墽琛屾湰绔欒窇鐐规垨鍔ㄤ綔銆?

void upctrl_task(void *p_arg)
{
    (void)p_arg;
    while (1)
    {
        /* 1. 搴旂敤鏈懆鏈熸帶鍒跺弬鏁帮紝璇诲彇鏈€鏂板畾浣嶅拰瑙嗚鍛戒护銆?*/
        BaseMove_BeginCycle();
        AgvAction_ApplyBasePid();
        servo_step_scale = act_kind == AGV_ACT_GRAB ? grab_servo_scale : servo_scale_stack;
        uint8_t previous_area = nav_start_area;
        AgvRouteProfiles_Update(); /* 鍋滆溅鏃跺垏鍚仠鍖猴紝瀹氫綅鍘熺偣鐢辩幇鍦哄缓绔嬨€?*/
        if (previous_area != nav_start_area || (action_recovery_clear && mis_stop))
        {
            Action_Localization_ClearAlignment();
        }
        action_recovery_clear = 0U;
        Action_Localization_Update(mis_phase == 1U && mis_nav_running && !mis_stop && !mis_reset);
        VisCmd_Update();
        Screen_HandleButtons();

        /* 2. 鏇存柊鏈烘瀯闂幆銆佽瘖鏂拰鏈湴璋冭瘯闈㈡澘銆?*/
        Action_Stack_ErrorTick();
        tray_err_now = fabsf(tray_servo.Servo_angle - tray_tar);
        /* 45 uses the existing wire response and the new execution owner. */
        Manual_Response_Update();
        Mech_Update();
        DbgLink_Update();
        if (AgvNav_CheckAxes())
        {
            AgvMission_Stop();
        }

        /* 3. 浠诲姟璋冨害鎵ц璺戠偣鎴栨満姊板姩浣滐紝搴曠洏涓庢満鏋勫垎鍒彂閫佺數娴併€?*/
        if (EyeCaseTest_Update()) { /* 单Case仅拥有机构，底盘保持零速。 */ }
        else if (!AgvMission_RelativeUpdate())
        {
            if (mech_cal_enabled) MechCal_Update();
            else if (MECH_COLLECTION_ONLY) { /* 采集/调试版：不自动跑路线与站内状态机；上电保持和 J/A 点动由 Mech_Update 负责。 */ }
            else
            {
                /* 停止、复位优先。新路线先处理粗移，未占用底盘时才执行站内动作。
                 * 新版也会写mis_phase、act_kind，不能单靠这两个量分配旧任务。 */
                if (mis_reset || (mis_stop && mis_phase != 4U))
                    AgvMission_Update();
                else if (EyeStation_Owns() || RouteExec_HasWork())
                {
                    if (!RouteExec_Update()) EyeStation_Update();
                }
                else
                {
                    AgvMission_Update(); /* 保留面板逐点试跑及旧任务入口。 */
                    if (mis_phase == 0U && act_kind == AGV_ACT_NONE)
                        if (!RouteExec_Update()) EyeStation_Update();
                }
            }
        }
        if (!mech_cal_enabled) BaseMove_KeepIdle(); /* Keep zero-speed feedback active without overwriting owner/calibration commands. */
        DbgLink_SampleWheels(); /* sample after current base target is applied; avoid one-cycle stale CSV. */
        EyeLink_Status();
        AgvObserve_Update(); /* 鍙璁板綍褰撳墠姝ラ銆佺瓑寰呭師鍥犲拰鏈鑰楁椂銆?*/
        /* heartbeat removed: state changes are sent via 0x29 */

        delay_ms(UPCTRL_TASK_CYCLE_MS);
    }
}

//@name  UpCtrlTask_Init
//@brief 鍒濆鍖栧簳鐩樸€佹満鏋勩€佸畾浣嶃€佽皟璇曞彛銆佽瑙夊彛涓庨檧铻轰华锛屽苟鍒涘缓涓讳换鍔°€?

void UpCtrlTask_Init(void)
{
    PID_Struct speed_pid;
    extern PID_Struct base_speed_pid[4];
    McuHeartbeat_Init(); /* Flash鍚姩鏃ュ織鍦ㄦ満鏋勬帶鍒跺惎鍔ㄥ墠鍐欏叆銆?*/
    M_BaseMove_Init();

    /* 涓庡疄缂栫増鏈竴鑷达細鐮佸灈鍒濆閫熷害鐜部鐢ㄩ粯璁M2006閫熷害鐜弬鏁般€?*/
    speed_pid = PID_Get_RM2006_Speed_Pid();
    stack_sp_P = base_speed_pid[0].P; /* 新码垛S0独立入口，默认沿用已初始化四轮6/.15/.20。 */
    stack_sp_I = base_speed_pid[0].I;
    stack_sp_D = base_speed_pid[0].D;
    grab_sp_P = speed_pid.P;
    grab_sp_I = speed_pid.I;
    grab_sp_D = speed_pid.D;
    place_sp_P = speed_pid.P;
    place_sp_I = speed_pid.I;
    place_sp_D = speed_pid.D;
    back_sp_P = speed_pid.P;
    back_sp_I = speed_pid.I;
    back_sp_D = speed_pid.D;

    Mech_Init();
    Action_Localization_Init(); /* 鍏ㄥ満瀹氫綅锛歎SART2锛孭D5/PD6 */
    DbgLink_Init(USART1_MAP); /* 鏈湴璋冭瘯闈㈡澘锛歎SART1锛?60800娉㈢壒鐜?*/
    Vision_Comm_Init(USART3_MAP); /* 瑙嗚锛歎SART3锛孭D8鍙戦€併€丳D9鎺ユ敹銆?*/
    Screen_Init(USART4_MAP); /* 涓插彛灞忥細UART4锛孭C10鍙戦€併€丳C11鎺ユ敹锛?15200銆?*/
    /* USART3鏀规帴瑙嗚锛屽閮ㄩ檧铻轰华鍋滅敤銆?*/
    /* heartbeat removed: no 0x25 on boot */ /* 涓插彛鍙敤鍚庡厛鍙戦€佸垵濮嬪寲鐘舵€併€?*/

    OSTaskCreate(upctrl_task, (void *)0, &upctrl_task_stk[NORMAL_TASK_STK_SIZE - 1], upctrl_task_PRIO);
}
