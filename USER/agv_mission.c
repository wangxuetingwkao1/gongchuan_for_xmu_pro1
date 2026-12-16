#include "agv_mission.h"
extern volatile float arm_yaw_now;
#include "route_exec.h"
#include "mech_calibration.h"
#include "eye_station.h"
#include "agv_actions.h"
#include "rcs.h"
#include "arm_motor.h"
#include "vision_cmd.h"
#include "action_localization.h"
#include "mechanism_control.h"
#include "GPS_Action.h"
#include "mcu_heartbeat.h"

/* 全流程分工：视觉21请求区域；STM32按本站点位导航，到站回39。
 * 到站才开放31/33逼近及四动作；单件回43，本站完整收尾后才接纳下一站。
 * mis_wait=11站序不符、12定位过期、16导航配置/路线拒绝；不是收到坐标就任意跑。
 * 实际顺序使用点1～11。原料过渡和返程过渡都在主表，本站终点才回39。 */
static const uint8_t station_zone[9] = {0, 1, 2, 3, 4, 2, 3, 4, 0};
static const uint8_t station_point[9] = {0, 1, 2, 4, 5, 6, 8, 9, 11};
static const uint8_t station_first_point[9] =
{
    0, 1, 2, AGV_NAV_RAW_TRANSITION_1, 5, 6, AGV_NAV_RAW_TRANSITION_2, 9, AGV_NAV_RETURN_TRANSITION
};
volatile uint8_t mis_station; /* 当前站号1~8，区分同一区域的第几次到访 */
volatile uint8_t mis_batch; /* 当前批次1或2 */
volatile uint8_t mis_phase; /* 阶段：0等指令，1跑点，2视觉，3结束，4停止 */
volatile uint8_t mis_zone; /* 当前视觉区域号 */
volatile uint8_t mis_allowed; /* 本站当前允许动作：0无，1抓取，2放置，3码垛，4抓回 */
volatile uint8_t mis_count; /* 本站已完整完成的单件动作数 */
volatile uint8_t mis_wait; /* 等待原因，见下方对照注释 */
volatile uint8_t mis_pending_station; /* 已接收但尚未执行的下一站请求 */
volatile uint8_t mis_reset; /* 置1复位到开赛前，自动清0 */
volatile uint8_t mis_stop; /* 置1停车并停止动作；复位后清0 */
volatile uint8_t mis_next; /* 置1执行下一跑点，自动清0 */
volatile uint8_t mis_skip_vision = 1U; /* 默认跳过站点视觉/机械作业，仅手动调跑点；0恢复全流程 */
volatile uint8_t mis_auto_nav; /* 0=每点手动放行，1=本站各点连续执行 */
volatile uint8_t mis_debug_station = 1U; /* 调试站号1~8 */
volatile uint8_t mis_debug_grabback;
volatile uint32_t agv_stop_cnt; /* AgvMission_Stop????(??) */ /* 1=调试进入粗加工站时直接从抓回阶段开始 */
volatile uint8_t mis_debug_enter; /* 1=进入本站从跑点开始；2=跳过跑点进视觉 */
volatile uint8_t mis_rx_code; /* 最近收到的命令码 */
volatile uint8_t mis_rx_zone; /* 最近0x21请求的区域号 */
volatile uint8_t mis_rx_slot; /* 最近视觉帧内的车载料盘槽号 */
volatile uint8_t mis_nav_point; /* 当前跑点号1~11 */
volatile uint8_t mis_nav_running; /* 1=本点导航已放行且未完成 */
volatile uint8_t mis_debug_start; /* 旧入口兼容：置1启动所选动作三件，槽号取视觉ID */
volatile uint8_t mis_debug_action = 1U; /* 三件调试：1抓取，2放置，3码垛，4抓回 */
volatile uint8_t mis_debug_slot = 1U; /* 旧符号保留，调试选槽统一使用视觉ID */
volatile uint32_t mis_rx_count; /* 累计收到的任务/视觉帧数 */
volatile uint32_t mis_nav_rx_count; /* 累计0x21请求数 */
volatile uint32_t mis_nav_accept_count; /* 按站序接纳的导航请求数 */
volatile uint32_t mis_duplicate_count; /* 重复导航请求数 */
volatile uint32_t mis_reject_count; /* 被拒绝的请求数 */
volatile uint32_t mis_tx39_count; /* 累计到位0x39发送次数 */
volatile uint32_t mis_vision_age_ms; /* 当前动作对应视觉数据的帧龄，单位：ms */
volatile uint32_t mis_loc_age_ms; /* 全场定位帧龄，单位：ms */
volatile float mis_rx_x; /* 最近视觉X，单位：mm */
volatile float mis_rx_y; /* 最近视觉Y，单位：mm */
volatile float mis_rx_yaw; /* 最近视觉航向，单位：度 */
volatile float mis_target_x; /* 当前跑点目标X，单位：mm */
volatile float mis_target_y; /* 当前跑点目标Y，单位：mm */
volatile float mis_target_yaw; /* 当前运动实际使用的航向，单位：度 */
volatile float mis_nav_speed = 500.0f; /* 跑点平移速度上限，mm/s */
volatile float mis_nav_turn_speed = 2.0f; /* 跑点转速上限，rad/s（约115度/秒）；0使用航向P输出 */
static uint8_t next_station = 1U; /* 下一个可接纳的站号 */
static uint8_t used_slots; /* 本站本阶段已完成槽位的位掩码；放置切换抓回时清零 */
static uint8_t debug_batch; /* 1=独立三件调试；0=正常站点流程 */
volatile uint8_t mis_debug_visual_start; /* 置1启动所选动作三件，每件等待视觉新帧及ID */
static uint8_t action_is_mission; /* 1=当前动作完成后计件 */
static uint8_t rel_active; /* 1=正在执行扫码区域相对搜索 */
static uint8_t qr_colors[2][3]; /* 任务码两批颜色，仅保存供查看 */
static uint8_t qr_positions[2][3]; /* 任务码两批槽位，仅保存供查看 */
volatile uint8_t mis_qr_valid; /* 1=已收到格式正确的完整任务码 */
volatile uint32_t mis_qr_rx_count; /* 有效任务码接收次数 */
char mis_qr_text[16];
static float rel_x;
static float rel_y;
static float rel_yaw;
static float rel_speed;
static uint8_t rel_raw_search; /* 1原料区搜索；0扫码区搜索 */
static uint32_t rel_start_us;
static uint32_t rel_timeout_us;
volatile uint8_t mis_search_state; /* 原料搜索：0空闲1移动2到位3超时4拒绝5定位过期 */
/* 原料区0x22只作小步找料；默认视觉每次50mm、3秒，固件单步最多100mm。 */
#define RAW_SEARCH_MAX_STEP_MM 100.0f
static uint32_t seen_action_done; /* 已处理的动作完成计数 */
static uint32_t seen_obj; /* 当前允许后续新0x33帧的计数基准 */
static uint32_t seen_ring; /* 当前允许后续新0x31帧的计数基准 */

/* ==================== 底盘相对移动单测参数 ==================== */
/* 场地坐标：零航向时+X向车后、+Y向车右；转角沿定位yaw正方向。每次启动锁定目标。
 * 不改变站序、不发0x39/0x43。正在跑点/作业时拒绝单测，H随时停止。
 * 默认仍检查完整地图；空地模式仅在地图未完成时允许小步测试。 */
volatile float base_rel_dx; /* 本次场地X位移，mm */
volatile float base_rel_dy; /* 本次场地Y位移，mm */
volatile float base_rel_dyaw; /* 本次相对转角，度；范围-180~180 */
volatile float base_rel_speed = 50.0f; /* 平移限速，mm/s */
volatile float base_rel_turn_speed = 0.4f; /* 转向限速，rad/s */
volatile float base_rel_timeout_s = 20.0f; /* 整次单测超时，秒 */
volatile uint8_t base_rel_unmapped; /* 1允许未完成地图的空地小步单测 */
volatile uint8_t base_rel_cmd; /* 1启动，2只停本单测；自动清0 */
volatile uint8_t base_rel_state; /* 0待命1运行2完成3取消4任务占用5定位过期6地图7参数8超时9停止 */
const uint8_t base_rel_axes_version = 6U; /* 6=保留v5场地换算，按实车修正横向轮速投影；前后/转向/轮号1234不变。 */
volatile uint8_t base_rel_block; /* 启动拒绝快照：1采集2路线4眼手8旧动作16旧跑点32旧搜索64停止128路线急停。 */
volatile uint8_t base_rel_active; /* 只读：当前底盘单测占用 */
volatile float base_rel_target_x, base_rel_target_y, base_rel_target_yaw;
static float base_rel_run_speed, base_rel_run_turn;
static uint32_t base_rel_start_us;
static float base_rel_limit_s;
static uint8_t base_rel_saved_local;
#ifdef AGV_LAT_V1
/* 只供专项测试使用；一趟内配置锁定，1去程，2返程。 */
volatile LatProfile lat_cfg = {
    .distance = 200, .speed = 100, .yaw_p = 6, .ratio = .65f, .low = 50,
    .fp = 6, .fi = .15f, .fd = .2f, .rp = 6, .ri = .15f, .rd = .2f,
    .mode = 0,
    .wheel_kv = {0, 0, 0, 0},
    .wheel_ka = {4, 4, 0, 0}, /* 左前起步试值，仅模式2、3 */
    .yaw_share = .8f,        /* 纯横移时，纠航最多抵消80%的横移轮速 */
    .sway_p = 3.5f,
    .sway_d = .18f,
    .slew_mix = .75f,        /* 模式3高速纠航优先权重，0沿用原四轮独立限幅 */
    .low_p = 4.0f,           /* 100 mm/s及以下参考P，未实车验证 */
    .low_d = .25f            /* 低速参考D，抑制回正后的反摆 */
};
LatProfile lat_run;
volatile float lat_turn_cap;
volatile uint8_t lat_cmd, lat_phase, lat_version = 5;
volatile float lat_rate, lat_request, lat_raw[4], lat_pid[4];
static Action_Pose lat_home;
static uint8_t lat_return;
#endif

//@name  Base_Rel_Finish
//@brief 结束底盘单测并停车；恢复原地图模式，不触碰机构目标。
static void Base_Rel_Finish(uint8_t state)
{
#ifdef AGV_LAT_V1
    lat_phase = 0;
#endif
    if (base_rel_active)
    {
        field_local_debug = base_rel_saved_local;
    }
    base_rel_active = 0U;
    base_rel_state = state;
    Action_Localization_ResetArrival();
    BaseMove_P2P(0, 0, 0);
}

//@name  Base_Rel_Update
//@brief 锁定当前位置加相对增量，复用定位位置环/航向环；返回1表示本周期占用底盘。
static uint8_t Base_Rel_Update(uint32_t now)
{
    uint8_t cmd = base_rel_cmd;
    base_rel_cmd = 0U;
#ifdef AGV_LAT_V1
    uint8_t test = lat_cmd;
    lat_cmd = 0;
    if (test == 4 || cmd == 2)
    {
        cmd = 2;
        test = 0;
    }
    else if (test && !base_rel_active && !cmd)
    {
        lat_run = lat_cfg;
        LatProfile *c = &lat_run;
        /* 只校验本模式实际使用的参数，两套专项互不叠加。 */
        uint8_t invalid = 0;
        if (c->mode == 3 && !(c->yaw_share >= .01f && c->yaw_share <= 1.0f &&
            c->sway_p > 0 && c->sway_p <= 30 && c->sway_d >= 0 && c->sway_d <= 3 &&
            c->slew_mix >= 0 && c->slew_mix <= 1 &&
            c->low_p > 0 && c->low_p <= 30 && c->low_d >= 0 && c->low_d <= 3))
            invalid = 1;
        if (c->mode == 2 || c->mode == 3)
        {
            for (int i = 0; i < 4; i++)
                if (!(c->wheel_kv[i] >= 0 && c->wheel_kv[i] <= 10 &&
                      c->wheel_ka[i] >= 0 && c->wheel_ka[i] <= 100))
                    invalid = 1;
        }
        if (test > 3 || c->mode > 3 || invalid || !(c->distance > 0 && c->distance <= 5000 &&
            isfinite(c->speed) && c->speed > 0) || (c->mode == 1 && !(c->ratio > 0 && c->ratio <= 1 &&
            c->low >= 0 && c->low <= 500 && c->yaw_p > 0 && c->yaw_p <= 30 &&
            fabsf(c->yaw_d) <= 3 && c->kv >= 0 && c->kv <= 10 && c->ka >= 0 && c->ka <= 100 &&
            c->fp > 0 && c->fp <= 100 && c->rp > 0 && c->rp <= 100 &&
            c->fi >= 0 && c->fi <= 10 && c->ri >= 0 && c->ri <= 10 &&
            c->fd >= 0 && c->fd <= 20 && c->rd >= 0 && c->rd <= 20)))
        {
            base_rel_state = 7;
            return 0;
        }
        cmd = 1;
    }
    else test = 0;
#endif
    if (cmd == 2U && base_rel_active)
    {
        Base_Rel_Finish(3U);
        return 1U;
    }
    if (cmd == 1U && !base_rel_active)
    {
        /* 记录本次启动被谁挡住，不让面板只显示笼统的“占用”。 */
        base_rel_block = 0U;
        if (MechCal_Owns()) base_rel_block |= 1U;
        if (RouteExec_Owns()) base_rel_block |= 2U;
        if (EyeStation_Owns()) base_rel_block |= 4U;
        if (act_kind != AGV_ACT_NONE) base_rel_block |= 8U;
        if (mis_nav_running) base_rel_block |= 16U;
        if (rel_active) base_rel_block |= 32U;
        if (mis_stop) base_rel_block |= 64U;
        if (route_estop) base_rel_block |= 128U;
        if (base_rel_block)
        {
            base_rel_state = 4U;
            return 0U;
        }
        if (!Action_Localization_Ready())
        {
            base_rel_state = 5U;
            return 0U;
        }
        if (!isfinite(base_rel_dx) || !isfinite(base_rel_dy) || !isfinite(base_rel_dyaw) ||
            !isfinite(base_rel_speed) || !isfinite(base_rel_turn_speed) || !isfinite(base_rel_timeout_s) ||
            !isfinite(action_localization_pose.x) || !isfinite(action_localization_pose.y) ||
            !isfinite(action_localization_pose.yaw) || base_rel_speed <= 0.0f ||
            base_rel_turn_speed <= 0.0f || base_rel_timeout_s <= 0.0f || base_rel_unmapped > 1U)
        {
            base_rel_state = 7U;
            return 0U;
        }
        base_rel_saved_local = field_local_debug;
        if (field_guard_enabled && !field_warn_only && !AgvField_Ready())
        {
            if (!base_rel_unmapped)
            {
                base_rel_state = 6U;
                return 0U;
            }
            field_local_debug = 1U;
        }
        else
        {
            field_local_debug = 0U;
        }
        base_rel_target_x = action_localization_pose.x + base_rel_dx;
        base_rel_target_y = action_localization_pose.y + base_rel_dy;
        base_rel_target_yaw = remainderf(action_localization_pose.yaw + base_rel_dyaw, 360.0f);
#ifdef AGV_LAT_V1
        if (test)
        {
            lat_home = action_localization_pose;
            float a = lat_home.yaw * 0.01745329252f;
            float d = test == 1 ? -lat_run.distance : lat_run.distance;
            base_rel_target_x = lat_home.x - sinf(a) * d;
            base_rel_target_y = lat_home.y + cosf(a) * d;
            base_rel_target_yaw = lat_home.yaw;
        }
#endif
        if (base_rel_target_yaw <= -180.0f) base_rel_target_yaw += 360.0f;
        if (field_guard_enabled &&
            (AgvField_Ready() && !AgvField_PathSafe(action_localization_pose.x,
                action_localization_pose.y, base_rel_target_x, base_rel_target_y,
                action_localization_pose.yaw, base_rel_target_yaw)))
        {
            field_local_debug = base_rel_saved_local;
            base_rel_state = 6U;
            return 0U;
        }
        base_rel_run_speed = base_rel_speed;
#ifdef AGV_LAT_V1
        if (test)
        {
            lat_phase = 1;
            lat_turn_cap = base_rel_turn_speed;
            lat_return = test == 3;
            base_rel_run_speed = lat_run.speed;
        }
#endif
        base_rel_run_turn = base_rel_turn_speed;
        base_rel_start_us = now;
        base_rel_limit_s = base_rel_timeout_s;
        base_rel_active = 1U;
        base_rel_state = 1U;
        Action_Localization_ResetArrival();
    }
    if (!base_rel_active) return 0U;
    /* 单测中不排队启动任务，避免单测完成后突然接着跑。 */
    mis_next = mis_auto_nav = mis_debug_enter = 0U;
    mis_debug_start = mis_debug_visual_start = 0U;
    grab3_test = place_test = stack_test = back_test = 0U;
    if (eye_cmd == 1U) eye_cmd = 0U; /* 运行期间不排队启动另一个状态机。 */
    if (route_cmd == 1U) route_cmd = 0U;
    if (mis_stop || route_estop)
    {
        Base_Rel_Finish(9U);
    }
    else if (!Action_Localization_Ready())
    {
        Base_Rel_Finish(5U);
    }
    else if ((uint32_t)(now - base_rel_start_us) * 1e-6f >= base_rel_limit_s)
    {
        Base_Rel_Finish(8U);
    }
    else if (Action_Localization_RelativeMoveTo(base_rel_target_x, base_rel_target_y,
                 base_rel_target_yaw, base_rel_run_speed, base_rel_run_turn))
    {
#ifdef AGV_LAT_V1
        if (lat_phase == 1 && lat_return)
        {
            if (field_guard_enabled && AgvField_Ready() &&
                !AgvField_PathSafe(action_localization_pose.x, action_localization_pose.y,
                    lat_home.x, lat_home.y, action_localization_pose.yaw, lat_home.yaw))
            {
                Base_Rel_Finish(6U);
                return 1;
            }
            BaseMove_P2P(0, 0, 0);
            lat_phase = 2;
            base_rel_target_x = lat_home.x;
            base_rel_target_y = lat_home.y;
            base_rel_start_us = now;
            Action_Localization_ResetArrival();
            return 1;
        }
#endif
        Base_Rel_Finish(2U);
    }
    return 1U;
}

/* 新主循环独立调度本单测，不重新启用旧版整套任务调度。 */
uint8_t AgvMission_RelativeUpdate(void)
{
    return Base_Rel_Update(RTOS_Get_RealTime_Us());
}

/* mis_wait等待原因，供Watch/面板定位卡在哪：
 * 0运行，1等区域指令，2等手动下一点，3跑点中，4等视觉新帧，5视觉帧过期，
 * 6动作/收尾中，7本站结束，8槽号无效，9槽号已使用，10停止，11区域号不符，
 * 12定位断流，13停在指定机械步，14保留，15跑点参数编辑被拒绝，16跑点/地图未就绪；17粗移等收尾、18粗移运行、19粗移失败。 */
//@name  Clear_Vision_Gate
//@brief 记录启动时的视觉计数；下一件必须使用此后收到的新帧。
static void Clear_Vision_Gate(void)
{
    seen_obj = obj_cnt;
    seen_ring = ring_cnt;
}

//@name  Set_Allowed
//@brief 按站号与已完成件数选择动作；粗加工先放3个，再抓回3个。
static void Set_Allowed(void)
{
    if (debug_batch != 0U)
    {
        return; /* 独立三件始终执行启动时选定的动作，不切到其他状态机。 */
    }
    if ((mis_station == 2U) || (mis_station == 5U))
    {
        mis_allowed = AGV_ACT_GRAB;
    }
    else if ((mis_station == 3U) || (mis_station == 6U))
    {
        mis_allowed = (mis_count < 3U) ? AGV_ACT_PLACE : AGV_ACT_BACK;
    }
    else if (mis_station == 4U)
    {
        mis_allowed = AGV_ACT_PLACE;
    }
    else if (mis_station == 7U)
    {
        mis_allowed = AGV_ACT_STACK;
    }
    else
    {
        mis_allowed = AGV_ACT_NONE;
    }
}

//@name  Station_Done
//@brief 扫码/返程不计物块；粗加工6件动作，其他作业站3件。
static uint8_t Station_Done(void)
{
    if (debug_batch != 0U)
    {
        return mis_count >= 3U;
    }
    if ((mis_station == 1U) || (mis_station == 8U))
    {
        return 1U;
    }
    return mis_count >= (((mis_station == 3U) || (mis_station == 6U)) ? 6U : 3U);
}


/* ==================== 0x23环间粗移参数 ==================== */
volatile float ring_shift_max_mm = 600.0f; /* 单次位移上限，mm */
volatile float ring_shift_speed = 80.0f; /* time_ds=0时速度，mm/s */
volatile float ring_shift_vmax = 100.0f; /* 有时长请求也受此限速，mm/s */
volatile float ring_shift_dead_mm = 10.0f; /* 粗移到位误差，mm；不是视觉逼近死区 */
volatile uint32_t ring_shift_queue_ms = 5000U; /* 旧参数兼容；忙时排队不再超时失败 */
volatile uint8_t ring_shift_state, ring_shift_reason, ring_shift_id, ring_shift_zone;
volatile uint8_t ring_shift_wait_cause; /* 0准备启动，2机构忙/未收回，4等新定位 */
volatile uint32_t ring_shift_wait_ms; /* 当前/最近一次排队耗时，不是超时限额 */
volatile uint8_t ring_shift_reject_id, ring_shift_reject_reason;
volatile float ring_shift_target_x, ring_shift_target_y, ring_shift_target_yaw;
volatile uint32_t ring_shift_tx_count;
/* 面板0x23测试：先写四个字段，最后test_cmd置1；只注入同一业务入口，不绕过状态检查。 */
volatile float ring_shift_test_dx, ring_shift_test_dy;
volatile uint8_t ring_shift_test_time = 30U;
volatile uint8_t ring_shift_test_id = 1U;
volatile uint8_t ring_shift_test_cmd;
/* 状态与reason编码见VISION_RING_SHIFT_PROTOCOL.md；仅保存一条当前请求。 */
static uint8_t shift_payload[6], shift_have, shift_feedback_pending;
static uint8_t shift_last_payload[6], shift_last_state, shift_last_reason, shift_last_zone, shift_last_have;
static uint8_t shift_failed, shift_in_dead;
static uint32_t shift_start_us, shift_limit_us, shift_stable_us, shift_last_gps, shift_gps_samples;
static float shift_run_speed;

static uint8_t Ring_Shift_Active(void)
{
    return shift_have && (ring_shift_state == 1U || ring_shift_state == 2U);
}

static uint8_t Ring_Shift_Reply(uint8_t id, uint8_t state, uint8_t reason, uint8_t zone)
{
    if (state == 4U) { ring_shift_reject_id = id; ring_shift_reject_reason = reason; }
    uint8_t payload[6] = {id, state, reason, zone, 0U, 0U};
    uint8_t sent = Vision_Comm_Send_Command(0x24U, payload);
    if (sent) ring_shift_tx_count++;
    return sent;
}

uint8_t AgvMission_ResendShiftStatus(void)
{
    if (RouteExec_ShiftResend()) return 1U;
    if (!shift_have) return 0U;
    shift_feedback_pending = !Ring_Shift_Reply(ring_shift_id, ring_shift_state, ring_shift_reason, ring_shift_zone);
    return shift_feedback_pending ? 2U : 1U;
}

static void Ring_Shift_State(uint8_t state, uint8_t reason)
{
    ring_shift_state = state;
    ring_shift_reason = reason;
    if (state != 1U) ring_shift_wait_cause = 0U;
    shift_feedback_pending = !Ring_Shift_Reply(ring_shift_id, state, reason, ring_shift_zone);
}

static uint8_t Ring_Shift_Same(const uint8_t *a, const uint8_t *b)
{
    for (uint8_t i = 0U; i < 6U; i++) if (a[i] != b[i]) return 0U;
    return 1U;
}

//@brief 底盘停车，保留机构原闭环目标；失败后锁住后续视觉动作，复位才解除。
static void Ring_Shift_Finish(uint8_t state, uint8_t reason)
{
    BaseMove_P2P(0, 0, 0);
    Action_Localization_ResetArrival();
    Clear_Vision_Gate();
    if (state == 5U) shift_failed = 1U;
    Ring_Shift_State(state, reason);
}

//@brief 接收一次有符号场地位移；重复请求只重发状态，不累计目标。
static void Ring_Shift_Command(const uint8_t *data)
{
    uint8_t id = data[5], reason = 0U;
    int16_t dx = (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
    int16_t dy = (int16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8));
    float distance = hypotf((float)dx, (float)dy);
    /* 拒绝帧也按请求轴标明区域；否则启停区zone=0会被视觉丢弃，误报无ACK。 */
    uint8_t request_zone = (dx == 0 && dy != 0) ? 3U :
                           (dy == 0 && dx != 0) ? 4U : (mis_zone == 4U ? 4U : 3U);
    /* 当前及上一条终态都防重复；请求号冲突不会覆盖正在执行的请求。 */
    if (shift_have && id == ring_shift_id)
    {
        if (!Ring_Shift_Same(data, shift_payload)) (void)Ring_Shift_Reply(id, 4U, 7U, request_zone);
        else shift_feedback_pending = !Ring_Shift_Reply(id, ring_shift_state, ring_shift_reason, ring_shift_zone);
        return;
    }
    if (shift_last_have && id == shift_last_payload[5])
    {
        (void)Ring_Shift_Reply(id, Ring_Shift_Same(data, shift_last_payload) ? shift_last_state : 4U,
                             Ring_Shift_Same(data, shift_last_payload) ? shift_last_reason : 7U,
                             Ring_Shift_Same(data, shift_last_payload) ? shift_last_zone : request_zone);
        return;
    }
    if (Ring_Shift_Active()) reason = 2U;
    else if (mis_stop || shift_failed || mis_reset || mis_debug_enter || mis_debug_visual_start ||
             mis_debug_start || grab3_test || place_test || stack_test || back_test) reason = 10U;
    else if (mis_skip_vision || debug_batch || mis_phase != 2U ||
             !(mis_station == 3U || mis_station == 4U || mis_station == 6U || mis_station == 7U) ||
             Station_Done()) reason = 1U;
    else if (rel_active || base_rel_active || base_rel_cmd || mis_nav_running || mis_pending_station) reason = 2U; /* 机构主体/收尾忙均允许在下方登记，保持原动作执行。 */
    else if (!id || !isfinite(ring_shift_max_mm) || ring_shift_max_mm <= 0 ||
             ring_shift_max_mm > 2000 ||
             distance <= 0 || distance > ring_shift_max_mm ||
             (mis_zone == 3U ? (dx != 0 || dy == 0) : (dy != 0 || dx == 0))) reason = 3U;
    if (reason)
    {
        mis_reject_count++;
        (void)Ring_Shift_Reply(id, 4U, reason, request_zone);
        return;
    }
    if (shift_have)
    {
        for (uint8_t i = 0U; i < 6U; i++) shift_last_payload[i] = shift_payload[i];
        shift_last_state = ring_shift_state; shift_last_reason = ring_shift_reason;
        shift_last_zone = ring_shift_zone; shift_last_have = 1U;
    }
    for (uint8_t i = 0U; i < 6U; i++) shift_payload[i] = data[i];
    shift_have = 1U;
    ring_shift_id = id;
    ring_shift_zone = mis_zone;
    ring_shift_wait_ms = 0U;
    ring_shift_wait_cause = act_kind != AGV_ACT_NONE ? 2U : 0U;
    shift_start_us = RTOS_Get_RealTime_Us();
    shift_in_dead = 0U;
    Clear_Vision_Gate();
    Ring_Shift_State(1U, 0U); /* 无机构尾段时也在下一次任务调度中统一启动。 */
}

//@brief 返回1表示本周期由粗移占用底盘；等待收尾时仍允许原动作继续收回。
static uint8_t Ring_Shift_Update(uint32_t now)
{
    if (shift_feedback_pending)
        shift_feedback_pending = !Ring_Shift_Reply(ring_shift_id, ring_shift_state, ring_shift_reason, ring_shift_zone);
    if (!Ring_Shift_Active())
    {
        if (shift_failed)
        {
            BaseMove_P2P(0, 0, 0); mis_wait = 19U;
            return act_kind == AGV_ACT_NONE; /* 已发43的尾段仍要完成，不中断机构收回。 */
        }
        return 0U;
    }
    if (ring_shift_state == 1U)
    {
        mis_wait = 17U;
        ring_shift_wait_ms = (uint32_t)(now - shift_start_us) / 1000U;
        ring_shift_wait_cause = 2U;
        if (act_kind != AGV_ACT_NONE) return 0U; /* 当前动作继续执行，既不抢底盘也不切机构保持。 */
        if (!AgvAction_Settled()) { BaseMove_P2P(0, 0, 0); return 1U; }
        ring_shift_wait_cause = 0U;
        if (!isfinite(ring_shift_speed) || ring_shift_speed < 1 || !isfinite(ring_shift_vmax) ||
            ring_shift_vmax < 1 || ring_shift_vmax > 200 || !isfinite(ring_shift_dead_mm) ||
            ring_shift_dead_mm <= 0 || ring_shift_dead_mm > 50 ||
            !isfinite(action_localization_pose.x) || !isfinite(action_localization_pose.y) ||
            !isfinite(action_localization_pose.yaw))
        { Ring_Shift_Finish(5U, 3U); return 1U; }
        if (!Action_Localization_Ready())
        { ring_shift_wait_cause = 4U; BaseMove_P2P(0, 0, 0); return 1U; }
        int16_t dx = (int16_t)((uint16_t)shift_payload[0] | ((uint16_t)shift_payload[1] << 8));
        int16_t dy = (int16_t)((uint16_t)shift_payload[2] | ((uint16_t)shift_payload[3] << 8));
        ring_shift_target_x = action_localization_pose.x + dx;
        ring_shift_target_y = action_localization_pose.y + dy;
        ring_shift_target_yaw = action_localization_pose.yaw;
        /* 与跑点共用地图策略：关闭/只提示模式不额外拦截；强制模式按整段路径检查。 */
        uint8_t path_safe = AgvField_PathSafe(action_localization_pose.x, action_localization_pose.y,
                ring_shift_target_x, ring_shift_target_y, ring_shift_target_yaw, ring_shift_target_yaw);
        if (field_guard_enabled && !field_warn_only && !path_safe)
        { Ring_Shift_Finish(5U, 5U); return 1U; }
        float distance = hypotf((float)dx, (float)dy);
        shift_run_speed = shift_payload[4] ? distance * 10.0f / shift_payload[4] : ring_shift_speed;
        if (shift_run_speed > ring_shift_vmax) shift_run_speed = ring_shift_vmax;
        shift_limit_us = (uint32_t)(fmaxf(3.0f, distance / shift_run_speed + 2.0f) * 1000000.0f);
        shift_start_us = now;
        shift_last_gps = gps_action_rx_count;
        shift_gps_samples = 0U;
        Action_Localization_ResetArrival();
        Ring_Shift_State(2U, 0U);
    }
    mis_wait = 18U;
    if (!Action_Localization_Ready())
    { Ring_Shift_Finish(5U, 4U); return 1U; }
    if ((uint32_t)(now - shift_start_us) >= shift_limit_us)
    { Ring_Shift_Finish(5U, 6U); return 1U; }
    uint8_t path_safe = AgvField_PathSafe(action_localization_pose.x, action_localization_pose.y,
            ring_shift_target_x, ring_shift_target_y, action_localization_pose.yaw, ring_shift_target_yaw);
    if (field_guard_enabled && !field_warn_only && !path_safe)
    { Ring_Shift_Finish(5U, 5U); return 1U; }
    float yaw_error = remainderf(ring_shift_target_yaw - action_localization_pose.yaw, 360.0f);
    if (hypotf(ring_shift_target_x - action_localization_pose.x,
               ring_shift_target_y - action_localization_pose.y) <= ring_shift_dead_mm && fabsf(yaw_error) <= 1.0f)
    {
        BaseMove_P2P(0, 0, 0);
        if (!shift_in_dead) { shift_in_dead = 1U; shift_stable_us = now; shift_gps_samples = 0U; }
        if (shift_last_gps != gps_action_rx_count)
        { shift_last_gps = gps_action_rx_count; shift_gps_samples++; }
        if (shift_gps_samples >= 3U && (uint32_t)(now - shift_stable_us) >= 100000U)
            Ring_Shift_Finish(3U, 0U);
    }
    else
    {
        shift_in_dead = 0U;
        (void)Action_Localization_MoveTo(ring_shift_target_x, ring_shift_target_y,
            ring_shift_target_yaw, shift_run_speed, ACTION_ROTATE_SPEED_DEFAULT);
    }
    return 1U;
}

/* 心跳只报告真实任务状态，不修改启动模式；手动调试期间不向NX宣告READY。 */
uint8_t AgvMission_HeartbeatState(void)
{
    if (mis_stop || route_estop || route_state==5 || (eye_active && eye_step>=250)) return MCU_FAULT;
    if (route_busy || EyeStation_Owns() || ring_shift_state==1 || ring_shift_state==2) return MCU_BUSY;
    if (route_owner==1 && Action_Localization_Ready()) return MCU_READY;
    return MCU_INIT;
}

//@name  Begin_Station
//@brief 进入一次独立到访，清件数和已用槽位；可调试跳过导航。
static void Begin_Station(uint8_t station, uint8_t skip_navigation)
{
    mis_search_state = 0U;
    rel_raw_search = 0U;
    debug_batch = 0U;
    field_local_debug = skip_navigation;
    mis_debug_start = 0U;
    mis_debug_visual_start = 0U;
    grab3_test = 0U;
    place_test = 0U;
    stack_test = 0U;
    back_test = 0U;
    dbg_skip_align = 0; /* 赛事站点和三件调试始终使用视觉 */
    mis_station = station;
    mis_zone = station_zone[station];
    /* 接纳扫码站后立即转170度，可与去扫码区的跑点同时进行。 */
    if (station == 1U && !skip_navigation && !mis_skip_vision)
    {
        Gimbal_Move_Abs(170.0f);
    }
    mis_count = 0U;
    used_slots = 0U;
    mis_batch = (station >= 5U && station <= 7U) ? 2U : 1U;
    mis_pending_station = 0U;
    mis_next = 0U;
    rel_active = 0U;
    AgvNav_Reset();
    mis_nav_point = skip_navigation ? station_point[station] : station_first_point[station];
    mis_nav_running = 0U;
    Set_Allowed();
    Clear_Vision_Gate();
    mis_phase = skip_navigation ? 2U : 1U;
    mis_wait = skip_navigation ? 4U : 2U;
}

//@name  Skip_Visual_Station
//@brief 调点时视为本站作业已跳过，直接准备下一站；不发39/43，不启动机械动作。
static void Skip_Visual_Station(void)
{
    mis_auto_nav = 0U; /* 手动逐点，每到一点仍等待下一次放行。 */
    if (mis_station >= 1U && mis_station < 8U)
    {
        Begin_Station(mis_station + 1U, 0U);
        next_station = mis_station + 1U;
    }
    else
    {
        mis_phase = 3U;
        mis_wait = 7U;
        mis_allowed = 0U;
        mis_next = 0U;
        BaseMove_P2P(0, 0, 0);
    }
}

//@name  Begin_Debug_Batch
//@brief 原地调试所选动作三件；每件按视觉ID选槽，三槽完成后停车等待。
static void Begin_Debug_Batch(uint8_t kind)
{
    mis_search_state = 0U;
    rel_raw_search = 0U;
    debug_batch = 1U;
    field_local_debug = 1U;
    dbg_skip_align = 0U;
    mis_station = 0U;
    mis_zone = 0U;
    mis_batch = 0U;
    mis_phase = 2U;
    mis_allowed = kind;
    mis_count = 0U;
    used_slots = 0U;
    action_is_mission = 0U;
    mis_pending_station = 0U;
    next_station = 1U;
    mis_next = 0U;
    mis_nav_running = 0U;
    rel_active = 0U;
    AgvNav_Reset();
    Clear_Vision_Gate();
    mis_wait = 4U;
    BaseMove_P2P(0, 0, 0);
}

//@name  AgvMission_Stop
//@brief 停止任务、导航与动作；机构目标锁在当前值，等待人工复位。
void AgvMission_Stop(void)
{
    MechCal_Stop();
    RouteExec_Stop();
    EyeStation_Stop();
    if (Ring_Shift_Active()) Ring_Shift_Finish(6U, 9U);
    if (base_rel_active) Base_Rel_Finish(9U);
    base_rel_cmd = 0U;
    lat_cmd = 0;
    debug_batch = 0U;
    field_local_debug = 0U;
    mis_debug_start = 0;
    mis_debug_visual_start = 0;
    mis_debug_enter = 0;
    mis_stop = 1U;
    mis_phase = 4U;
    mis_wait = 10U;
    mis_next = 0U;
    mis_nav_running = 0U;
    rel_active = 0U;
    rel_raw_search = 0U;
    mis_search_state = 0U;
    AgvNav_Reset();
    AgvAction_Cancel();
    agv_stop_cnt++;
    /* ??: ?????/????????? ?? ??=?????????=0,
     * ?????=0, ????=0, ??????????. ?????(?????). */
    gimbal_tar = arm_yaw_now; /* RM2006?????????????PWM??? */
    claw_tar = claw_servo.Servo_angle;
    tray_tar = tray_servo.Servo_angle;
}

//@name  Reset_Mission
//@brief 清任务进度并保留现场采点/PID；由人工复位和0x45启动共用。
static void Reset_Mission(void)
{
    AgvMission_Stop();
    mis_stop = 0U;
    mis_reset = 0U;
    shift_failed = 0U;
    ring_shift_wait_cause = 0U;
    ring_shift_wait_ms = 0U;
    mis_phase = 0U;
    mis_station = 0U;
    mis_pending_station = 0U;
    next_station = 1U;
    mis_count = 0U;
    used_slots = 0U;
    mis_allowed = 0U;
    action_is_mission = 0U;
    seen_action_done = act_done_count;
    Clear_Vision_Gate();
    mis_qr_valid = 0U;
    mis_qr_text[0] = 0;
}

/* 面板手动接管：只解除本次正常取消产生的锁，不复位已有急停。 */
uint8_t AgvMission_ManualTakeover(void)
{
    if (mis_stop || route_estop || mis_reset)
        return 0;
    if (AgvMission_OwnsActuators() || RouteExec_HasWork() || eye_test_active ||
        eye_test_cmd || mis_nav_running || mis_pending_station || base_rel_cmd || lat_cmd)
    {
        Reset_Mission();
        MechCal_Enable(0);
        mech_cal_stream = 0;
        eye_test_cmd = 0;
        if (eye_test_active)
        {
            eye_test_active = 0;
            eye_test_state = 3;
        }
        eye_active = eye_cmd = eye_step = eye_error = 0;
        route_station_owned = 0;
        route_estop = 0;
        route_error = route_state = route_phase = 0;
        route_owner = route_owner_request = 2;
        route_owner_cmd = 0;
        ArmMotor_Hold();
    }
    mis_auto_nav = mis_next = 0;
    return !AgvMission_OwnsActuators();
}

//@name  AgvMission_StartVisionFlow
//@brief 发0x45前切到全流程待命；运行中重复启动不重置进度，停止后先人工复位。
uint8_t AgvMission_StartVisionFlow(void)
{ return RouteExec_StartVisionFlow(); }

//@name  AgvMission_OwnsActuators
//@brief 导航、视觉作业、动作收尾或停止状态期间禁止其他入口占用机构。
uint8_t AgvMission_OwnsActuators(void)
{
    return MechCal_Owns() || RouteExec_Owns() || EyeStation_Owns() || base_rel_active || Ring_Shift_Active() || shift_failed || (act_kind != AGV_ACT_NONE) || (mis_phase == 1U) || (mis_phase == 2U) ||
           (mis_phase == 4U);
}

//@name  AgvMission_OnCommand
//@brief 接收0x21区域、0x22扫码/原料搜索及0x23环间粗移；位移均为场地坐标。
void AgvMission_OnCommand(uint8_t code, const uint8_t *data)
{
    mis_rx_code = code;
    mis_rx_count++;
    if (mis_skip_vision && (code == 0x21U || (code == 0x22U && !debug_batch)))
    {
        mis_reject_count++;
        return; /* 手动调点期间，视觉不能推进站点或发起扫码搜索。 */
    }
    if (code == 0x23U)
    {
        Ring_Shift_Command(data);
        return;
    }
    if (Ring_Shift_Active() || shift_failed)
    {
        mis_reject_count++;
        return;
    }
    if (code == 0x21U)
    {
        uint8_t zone = data[0];
        mis_rx_zone = zone;
        mis_nav_rx_count++;
        if ((mis_stop != 0U) || (debug_batch != 0U) || base_rel_active)
        {
            mis_reject_count++;
            return;
        }
        if ((mis_station != 0U) && (zone == station_zone[mis_station]))
        {
            mis_duplicate_count++;
            return;
        }
        /* 缓存的下一站请求必须等本站作业全部完成才能执行。 */
        if (mis_pending_station != 0U)
        {
            mis_duplicate_count++;
            return;
        }
        if ((next_station > 8U) || (zone != station_zone[next_station]))
        {
            mis_reject_count++;
            mis_wait = 11U;
            return;
        }
        mis_pending_station = next_station;
        next_station++;
        mis_nav_accept_count++;
    }
    else if (code == 0x22U)
    {
        int16_t dx = (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
        int16_t dy = (int16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8));
        uint8_t raw = (mis_allowed == AGV_ACT_GRAB) &&
                      (mis_station == 2U || mis_station == 5U || debug_batch);
        float distance = sqrtf((float)dx * dx + (float)dy * dy);
        if ((!raw && mis_station != 1U) || mis_stop || mis_phase != 2U ||
            rel_active || base_rel_active || act_kind != AGV_ACT_NONE || (raw && Station_Done()))
        {
            mis_reject_count++;
            return;
        }
        if (raw && (!isfinite(distance) || distance <= 0 || distance > RAW_SEARCH_MAX_STEP_MM))
        {
            mis_search_state = 4U;
            mis_reject_count++;
            return;
        }
        if (raw && !Action_Localization_Ready())
        {
            mis_search_state = 5U;
            mis_reject_count++;
            return;
        }
        rel_x = action_localization_pose.x + (float)dx;
        rel_y = action_localization_pose.y + (float)dy;
        rel_yaw = action_localization_pose.yaw;
        /* 最后一个字节是运动时长，单位0.1s；按位移/时长换算速度并限幅。 */
        rel_speed = (data[4] != 0U) ? distance * 10.0f / (float)data[4] : 30.0f;
        if (rel_speed <= 0.0f)
        {
            rel_speed = 30.0f;
        }
        if (rel_speed > ACTION_MOVE_SPEED_DEFAULT)
        {
            rel_speed = ACTION_MOVE_SPEED_DEFAULT;
        }
        rel_active = 1U;
        rel_raw_search = raw;
        if (raw)
        {
            mis_search_state = 1U;
            rel_start_us = RTOS_Get_RealTime_Us();
            rel_timeout_us = ((uint32_t)(data[4] ? data[4] : 30U) + 10U) * 100000U;
            Clear_Vision_Gate(); /* 搜索前缓存坐标不能用于搜索后直接抓取。 */
        }
    }
    else
    {
        /* 0x42/0x44不触发动作，只计入拒绝/接收诊断。 */
        mis_reject_count++;
    }
}

//@name  AgvMission_OnVision
//@brief 只记录最新视觉数据供调试；实际启动还需检查本站、槽号和帧龄。
void AgvMission_OnVision(uint8_t code)
{
    mis_rx_code = code;
    mis_rx_count++;
    if (code == 0x31U)
    {
        mis_rx_slot = (uint8_t)ring_id;
        mis_rx_x = ring_off.x;
        mis_rx_y = ring_off.y;
        mis_rx_yaw = ring_yaw;
    }
    else
    {
        mis_rx_slot = (uint8_t)obj_target_index;
        mis_rx_x = obj_cam.x;
        mis_rx_y = obj_cam.y;
        mis_rx_yaw = obj_yaw;
    }
}

//@name  AgvMission_OnQr
//@brief 校验并保存任务码供查看；本函数不据此选择抓回目标或料盘槽号。
void AgvMission_OnQr(const char *text, uint8_t len)
{
    uint8_t i;
    uint8_t j;
    uint8_t seen1 = 0U;
    uint8_t seen2 = 0U;
    mis_rx_code = 0x81U;
    mis_rx_count++;
    if ((len != 15U) || (text[3] != '+') || (text[7] != '+') || (text[11] != '+'))
    {
        return;
    }
    for (i = 0U; i < 15U; i++)
    {
        if ((i == 3U) || (i == 7U) || (i == 11U))
        {
            continue;
        }
        if ((text[i] < '1') || (text[i] > '6'))
        {
            return;
        }
    }
    for (i = 0U; i < 2U; i++)
    {
        uint8_t color_mask = 0U;
        uint8_t pos_mask = 0U;
        if ((text[i * 8U] == text[i * 8U + 1U]) || (text[i * 8U] == text[i * 8U + 2U]) ||
            (text[i * 8U + 1U] == text[i * 8U + 2U]))
        {
            return;
        }
        for (j = 0U; j < 3U; j++)
        {
            uint8_t col = (uint8_t)(text[i * 8U + j] - '0');
            uint8_t pos = (uint8_t)(text[i * 8U + 4U + j] - '0');
            if (pos > 3U)
            {
                return;
            }
            color_mask |= (uint8_t)(1U << col);
            pos_mask |= (uint8_t)(1U << pos);
        }
        if (pos_mask != 14U)
        {
            return;
        }
        if (i == 0U)
        {
            seen1 = color_mask;
        }
        else
        {
            seen2 = color_mask;
        }
    }
    if (seen1 != seen2)
    {
        return;
    }
    for (i = 0U; i < 15U; i++)
    {
        mis_qr_text[i] = text[i];
    }
    mis_qr_text[15] = 0;
    for (i = 0U; i < 2U; i++)
    {
        for (j = 0U; j < 3U; j++)
        {
            qr_colors[i][j] = (uint8_t)(text[i * 8U + j] - '0');
            qr_positions[i][j] = (uint8_t)(text[i * 8U + 4U + j] - '0');
        }
    }
    mis_qr_valid = 1U;
    mis_qr_rx_count++;
}

//@name Run_Navigation
//@brief 每次放行主表的一个点；进站前有过渡时，到过渡只准备本站终点。
static void Run_Navigation(void)
{
    Action_Pose target = AgvNav_Get_Target(mis_nav_point);
    mis_target_x = target.x;
    mis_target_y = target.y;
    mis_target_yaw = target.yaw;
    if (mis_next || mis_auto_nav)
    {
        mis_next = 0;
        if (!mis_nav_running)
        {
            AgvNav_Reset();
        }
        mis_nav_running = 1;
    }
    if (!mis_nav_running)
    {
        mis_wait = nav_fault ? 16U : 2U;
        BaseMove_P2P(0, 0, 0);
        return;
    }
    if (!Action_Localization_Ready())
    {
        if (action_recovery.state != ACTION_LOC_NORMAL && !action_recovery.point)
        {
            action_recovery.point = mis_nav_point;
            action_recovery.nav_phase = nav_phase;
            action_recovery.nav_axis = nav_axis;
            action_recovery.nav_stage = nav_stage;
        }
        mis_wait = 12U;
        Action_Localization_ResetArrival();
        BaseMove_P2P(0, 0, 0);
        return;
    }
    mis_wait = 3;
    if (AgvNav_Run(mis_nav_point, mis_nav_speed, mis_nav_turn_speed))
    {
        mis_nav_running = 0;
        AgvNav_Reset();
        if (mis_skip_vision) mis_auto_nav = 0U;
        if (mis_nav_point != station_point[mis_station])
        {
            /* 过渡点只切到本站终点，真正到站才开放视觉并回0x39。 */
            mis_nav_point = station_point[mis_station];
            mis_wait = 2U;
        }
        else if (mis_skip_vision)
        {
            Skip_Visual_Station();
        }
        else
        {
            mis_phase = mis_station == 8U ? 3U : 2U;
            mis_wait = 4;
            Clear_Vision_Gate();
            Vision_Comm_Send_Response(VISION_COMM_RESPONSE_MOVE_DONE);
            mis_tx39_count++;
        }
    }
    else if (nav_fault)
    {
        /* 明确停住并取消本点放行；修正实测参数、清故障后再手动推进。 */
        mis_nav_running = 0;
        mis_auto_nav = 0;
        mis_wait = 16;
        BaseMove_P2P(0, 0, 0);
    }
}

/* 有效ID直接对应车载槽1~3；仅抓回兼容ID=0，按空槽顺序存料。 */
//@name  Place_Slot
//@brief 直接校验视觉填写的车载取料槽号；有效返回1~3，否则返回0。
static uint8_t Place_Slot(uint16_t id)
{
    return ((id >= 1U) && (id <= 3U)) ? (uint8_t)id : 0U;
}

//@name  Back_Slot
//@brief 抓回按视觉ID选槽；ID为0时依次使用本轮空槽1、2、3。
static uint8_t Back_Slot(uint16_t id)
{
    uint8_t slot;
    if (id != 0U)
    {
        return Place_Slot(id);
    }
    for (slot = 1U; slot <= 3U; slot++)
    {
        if ((used_slots & (1U << slot)) == 0U)
        {
            return slot;
        }
    }
    return 0U;
}

//@name  AgvMission_Update
//@brief 每周期调度：停止/复位、动作收尾、导航、视觉新帧与单次动作调试。
void AgvMission_Update(void)
{
    uint8_t slot = 0U;
    uint8_t new_frame = 0U;
    uint32_t loc_rx_us = gps_action_rx_us;
    uint32_t now = RTOS_Get_RealTime_Us();
    if (shift_feedback_pending)
        shift_feedback_pending = !Ring_Shift_Reply(ring_shift_id, ring_shift_state, ring_shift_reason, ring_shift_zone);
    mis_loc_age_ms = (gps_action_rx_count == 0U) ? 0xffffffffU : (uint32_t)(now - loc_rx_us) / 1000U;
    /* 导航/收尾期间也更新缓存帧龄，不能把上次逼近时的10ms一直显示成新鲜。
     * 进入视觉动作判定后，下方仍按本站需要的31/33分别计算帧龄。 */
    uint32_t obj_age = obj_cnt ? (uint32_t)(now-obj_us)/1000U : 0xffffffffU;
    uint32_t ring_age = ring_cnt ? (uint32_t)(now-ring_us)/1000U : 0xffffffffU;
    mis_vision_age_ms = obj_age < ring_age ? obj_age : ring_age;
    AgvNav_Edit(base_rel_active || Ring_Shift_Active() || (mis_nav_running != 0U) || (act_kind != AGV_ACT_NONE));
    if (ring_shift_test_cmd)
    {
        ring_shift_test_cmd = 0U;
        if (!isfinite(ring_shift_test_dx) || !isfinite(ring_shift_test_dy) ||
            fabsf(ring_shift_test_dx) > 32767.0f || fabsf(ring_shift_test_dy) > 32767.0f)
        {
            (void)Ring_Shift_Reply(ring_shift_test_id, 4U, 3U, mis_zone);
        }
        else
        {
            int16_t dx = (int16_t)roundf(ring_shift_test_dx), dy = (int16_t)roundf(ring_shift_test_dy);
            uint8_t payload[6] = {(uint8_t)dx, (uint8_t)((uint16_t)dx >> 8),
                (uint8_t)dy, (uint8_t)((uint16_t)dy >> 8), ring_shift_test_time, ring_shift_test_id};
            AgvMission_OnCommand(0x23U, payload);
        }
    }
    /* 人工复位：清任务进度，下一次从扫码站开始。 */
    if (mis_reset != 0U)
    {
        Reset_Mission();
    }
    if (mis_stop != 0U)
    {
        if (mis_phase != 4U)
        {
            AgvMission_Stop();
        }
        BaseMove_P2P(0, 0, 0);
        mis_wait = 10U;
        return;
    }
    if (!Ring_Shift_Active() && Base_Rel_Update(now))
    {
        return; /* 相对单测与任务导航、视觉动作互斥。 */
    }
    /* 只在全机构收尾到位后计件；放置切换抓回时重新允许槽位1~3。 */
    if (seen_action_done != act_done_count)
    {
        seen_action_done = act_done_count;
        if (action_is_mission != 0U)
        {
            uint8_t old_allowed = mis_allowed;
            mis_count++;
            used_slots |= (uint8_t)(1U << act_slot);
            Set_Allowed();
            /* ID=0无法区分目标；丢弃收尾期间缓存坐标，等下一帧再抓下一件。 */
            if ((old_allowed == AGV_ACT_BACK) && (obj_target_index == 0U))
            {
                Clear_Vision_Gate();
            }
            if (old_allowed != mis_allowed)
            {
                used_slots = 0U;
            }
        }
        if (!action_is_mission)
        {
            dbg_skip_align = 0;
            Clear_Vision_Gate();
        }
        action_is_mission = 0U;
        /* 不吞掉收尾期间收到的下一目标；同槽重复帧由used_slots拦截。 */
    }
    /* 缓存的下一站请求必须等本站作业全部完成才能执行。 */
    if (Ring_Shift_Update(now)) return;
    if (mis_pending_station != 0U && act_kind == AGV_ACT_NONE &&
        ((mis_station == 0U) || ((mis_phase == 2U) && Station_Done())))
    {
        Begin_Station(mis_pending_station, 0U);
    }
    /* 当前单件动作优先运行，防止导航与机械动作争用底盘。
     * EyeStation 自己拥有 act_kind 时，旧 AgvAction 状态机不得接管。 */
    if (act_kind != AGV_ACT_NONE)
    {
        if (!EyeStation_Owns())
            AgvAction_Update();
        mis_wait = Ring_Shift_Active() ? 17U :
                   (((dbg_hold_case != 0U) && (act_step == dbg_hold_case)) ? 13U : 6U);
        return;
    }
    /* 站点调试入口：选择从跑点开始，或直接在本站等视觉。 */
    if (mis_debug_enter != 0U)
    {
        uint8_t cmd = mis_debug_enter;
        mis_debug_enter = 0U;
        if ((act_kind == AGV_ACT_NONE) && (mis_debug_station >= 1U) && (mis_debug_station <= 8U))
        {
            Begin_Station(mis_debug_station, cmd == 2U);
            next_station = mis_debug_station + 1U;
            if (mis_debug_grabback && (mis_station == 3U || mis_station == 6U))
            {
                mis_count = 3U;
                Set_Allowed();
            }
        }
    }
    /* 所有调试入口均由任务层启动三件；旧测试按钮也只转换成该入口。 */
    if (grab3_test != 0U)
    {
        mis_debug_action = AGV_ACT_GRAB;
        mis_debug_visual_start = 1U;
    }
    else if (place_test != 0U)
    {
        mis_debug_action = AGV_ACT_PLACE;
        mis_debug_visual_start = 1U;
    }
    else if (stack_test != 0U)
    {
        mis_debug_action = AGV_ACT_STACK;
        mis_debug_visual_start = 1U;
    }
    else if (back_test != 0U)
    {
        mis_debug_action = AGV_ACT_BACK;
        mis_debug_visual_start = 1U;
    }
    grab3_test = 0U;
    place_test = 0U;
    stack_test = 0U;
    back_test = 0U;
    if ((mis_debug_visual_start != 0U) || (mis_debug_start != 0U))
    {
        mis_debug_visual_start = 0U;
        mis_debug_start = 0U;
        if ((mis_debug_action >= AGV_ACT_GRAB) && (mis_debug_action <= AGV_ACT_BACK))
        {
            Begin_Debug_Batch(mis_debug_action);
        }
    }
    if (mis_skip_vision && mis_phase == 2U && !debug_batch && !rel_active)
    {
        uint8_t requested_next = mis_next;
        Skip_Visual_Station(); /* 也允许从已经停住的“等视觉”阶段直接跳过。 */
        mis_next = requested_next;
    }
    if (mis_phase == 1U)
    {
        Run_Navigation();
        return;
    }
    if (mis_phase == 3U)
    {
        mis_wait = 7U;
        BaseMove_P2P(0, 0, 0);
        return;
    }
    if (rel_active != 0U)
    {
        if (rel_raw_search && (uint32_t)(now - rel_start_us) >= rel_timeout_us)
        {
            rel_active = 0U;
            mis_search_state = 3U;
            mis_wait = 15U;
            Clear_Vision_Gate();
            BaseMove_P2P(0, 0, 0);
            return; /* 未到位不发送0x39，避免视觉把超时当成功。 */
        }
        if (!Action_Localization_Ready())
        {
            if (rel_raw_search)
            {
                rel_active = 0U;
                mis_search_state = 5U;
                Clear_Vision_Gate();
            }
            BaseMove_P2P(0, 0, 0);
            mis_wait = 12U;
            return;
        }
        mis_wait = rel_raw_search ? 14U : 3U;
        if (rel_raw_search ? Action_Localization_MoveTo(rel_x, rel_y, rel_yaw, rel_speed,
                            mis_nav_turn_speed > 0.0f ? mis_nav_turn_speed : ACTION_ROTATE_SPEED_DEFAULT) :
                            Action_Localization_Move(rel_x, rel_y, rel_speed, rel_yaw))
        {
            rel_active = 0U;
            if (rel_raw_search)
            {
                mis_search_state = 2U;
                Clear_Vision_Gate(); /* 只接纳搜索完成后收到的新目标。 */
            }
            Vision_Comm_Send_Response(VISION_COMM_RESPONSE_MOVE_DONE);
            mis_tx39_count++;
        }
        return;
    }
    if ((mis_phase != 2U) || (mis_allowed == AGV_ACT_NONE))
    {
        mis_wait = 1U;
        BaseMove_P2P(0, 0, 0);
        return;
    }
    if (Station_Done())
    {
        mis_wait = 7U;
        BaseMove_P2P(0, 0, 0);
        return;
    }
    /* 放置用0x31，其余用0x33；抓回ID=0时按本轮空槽顺序存料。 */
    if (mis_allowed == AGV_ACT_PLACE)
    {
        mis_vision_age_ms = (uint32_t)(now - ring_us) / 1000U;
        new_frame = (ring_cnt != seen_ring);
        slot = Place_Slot(ring_id);
    }
    else
    {
        mis_vision_age_ms = (uint32_t)(now - obj_us) / 1000U;
        new_frame = (obj_cnt != seen_obj);
        slot = (mis_allowed == AGV_ACT_BACK) ? Back_Slot(obj_target_index) : Place_Slot(obj_target_index);
    }
    /* 依次检查新帧、帧龄、槽号范围和重复槽位，全部有效才启动一次动作。 */
    if (new_frame == 0U)
    {
        mis_wait = 4U;
        BaseMove_P2P(0, 0, 0);
        return;
    }
    if (mis_vision_age_ms > 500U)
    {
        mis_wait = 5U;
        BaseMove_P2P(0, 0, 0);
        return;
    }
    if ((slot < 1U) || (slot > 3U))
    {
        mis_wait = 8U;
        BaseMove_P2P(0, 0, 0);
        return;
    }
    if ((used_slots & (1U << slot)) != 0U)
    {
        mis_wait = 9U;
        BaseMove_P2P(0, 0, 0);
        return;
    }
    if (AgvAction_Start(mis_allowed, slot))
    {
        action_is_mission = 1U;
        Clear_Vision_Gate();
        mis_wait = 6U;
    }
    else
    {
        mis_wait = 16U;
        BaseMove_P2P(0, 0, 0);
    }
}
