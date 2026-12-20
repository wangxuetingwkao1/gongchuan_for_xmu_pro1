/* ===========头文件=============================================*/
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

/* ============公共控制参数========================================*/
extern volatile float servo_step_scale;
/* 保留原面板变量名。抓取使用 grab_servo_scale，其他动作使用下方的料盘倍率。 */
volatile float servo_scale_stack = 1.5f; /* 只影响料盘，不改变夹爪和云台。 */

/* ============任务栈和手动发帧状态================================*/
OS_STK upctrl_task_stk[NORMAL_TASK_STK_SIZE];
/* test_send_resp 写一次后自动清零。1 发 0x39，3 发 0x43，4 启动全流程并发 0x45，5 已停用，6 重发 0x24。 */
volatile uint8_t test_send_resp;
volatile uint32_t manual_tx39_count;
volatile uint32_t manual_tx43_count;
volatile uint32_t manual_tx45_count;
volatile uint8_t manual_send_state; /* 0 未操作，1 已受理，2 无粗移记录，3 命令无效，4 心跳停用，5 队列忙，6 启动被拦截。 */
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

/* UART4 仅在屏幕模式下接收屏幕按钮。 */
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
//@brief 每轮更新定位、视觉、机构和面板，再调度跑点或站内动作，末尾延时 5 ms。

void upctrl_task(void *p_arg)
{
    (void)p_arg;
    while (1)
    {
        /* 1. 应用本轮控制参数，先更新定位，再处理视觉命令。 */
        BaseMove_BeginCycle();
        AgvAction_ApplyBasePid();
        servo_step_scale = act_kind == AGV_ACT_GRAB ? grab_servo_scale : servo_scale_stack;
        uint8_t previous_area = nav_start_area;
        AgvRouteProfiles_Update(); /* 停车时切换启停区，定位起点另行建立。 */
        if (previous_area != nav_start_area || (action_recovery_clear && mis_stop))
        {
            Action_Localization_ClearAlignment();
        }
        action_recovery_clear = 0U;
        Action_Localization_Update(mis_phase == 1U && mis_nav_running && !mis_stop && !mis_reset);
        VisCmd_Update();
        Screen_HandleButtons();

        /* 2. 更新机构闭环、调试数据和面板命令。 */
        Action_Stack_ErrorTick();
        tray_err_now = fabsf(tray_servo.Servo_angle - tray_tar);
        /* 手动启动时先让板端接管全流程，成功后才发 0x45。 */
        Manual_Response_Update();
        Mech_Update();
        DbgLink_Update();
        if (AgvNav_CheckAxes())
        {
            AgvMission_Stop();
        }

        /* 3. 依次检查单步测试、相对移动、机构采集和正式任务，避免同时控制底盘。 */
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
        if (!mech_cal_enabled) BaseMove_KeepIdle(); /* 本轮无人给底盘发指令时补零速，采集模式自行控制。 */
        DbgLink_SampleWheels(); /* 本轮轮速目标确定后再采样，避免 CSV 中的目标慢一轮。 */
        EyeLink_Status();
        AgvObserve_Update(); /* 记录当前步骤、等待原因和本步耗时。 */
        /* 任务状态变化由 0x29 上报。 */

        delay_ms(UPCTRL_TASK_CYCLE_MS);
    }
}

//@name  UpCtrlTask_Init
//@brief 初始化底盘、机构、定位和串口，然后创建主控任务。

void UpCtrlTask_Init(void)
{
    PID_Struct speed_pid;
    extern PID_Struct base_speed_pid[4];
    McuHeartbeat_Init(); /* 在机构开始控制前，将本次上电编号写入 Flash。 */
    M_BaseMove_Init();

    /* 码垛读取已初始化的底盘轮速 PID，其余三种动作使用 RM2006 默认速度环参数。 */
    speed_pid = PID_Get_RM2006_Speed_Pid();
    stack_sp_P = base_speed_pid[0].P; /* 取第一只轮的初始参数作为码垛默认值。 */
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
    Action_Localization_Init(); /* 全场定位使用 USART2，PD5 发、PD6 收。 */
    DbgLink_Init(USART1_MAP); /* U1 默认接 CH343，PA9 发、PA10 收，460800 波特。 */
    Vision_Comm_Init(USART3_MAP); /* 视觉使用 USART3，PD8 发、PD9 收。 */
    Screen_Init(USART4_MAP); /* 仅旧屏幕模式使用 UART4。 */
    /* USART3 已分配给视觉，不在此处初始化外接陀螺仪。 */
    /* 上电不发送 0x25 心跳。 */

    OSTaskCreate(upctrl_task, (void *)0, &upctrl_task_stk[NORMAL_TASK_STK_SIZE - 1], upctrl_task_PRIO);
}
