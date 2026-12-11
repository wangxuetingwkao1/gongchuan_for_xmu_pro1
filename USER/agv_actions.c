#include "agv_actions.h"
#include "agv_observe.h"
#include "rcs.h"
#include "mechanism_control.h"
#include "action_localization.h"
#include "vision_cmd.h"
#include "agv_navigation.h"
#include "screen_hmi.h"

/* 四个状态机均为非阻塞函数，每5ms调用一次；act_kind保证同一时刻只运行一个。
 * 步号保留实车版本。0表示该状态机空闲；整套动作还需等公共尾段确认所有机构到位。
 * 伸缩/升降到位误差：mechanism_control.c中的dbg_err，单位为电机转子度数。
 * 舵机到位误差：目标与软件当前角度相差不超过0.15度，不是舵机硬件反馈。
 */
static void Action_Done_Notify(void);

/* ==================== 公共状态与调试参数 ==================== */
volatile uint8_t act_kind; /* 当前动作：0空闲，1抓取，2放置，3码垛，4抓回 */
volatile uint8_t act_slot; /* 本轮锁定的车载料盘槽号：1~3，后续视觉帧不能改本轮槽号 */
volatile uint8_t act_step; /* 当前状态机步号，供Watch/面板查看 */
volatile uint8_t act_wait; /* 1=逼近后取料/回盘前等槽位；不再阻止启动逼近 */
volatile uint8_t act_tray_next; /* 1=放置后为下一件预转，不占本件收尾 */
volatile uint32_t act_done_count; /* 完整动作完成次数，所有机构收尾到位后才增加 */
/* 卡步时不要反复重启：act_kind/act_step定位到下面对应case；
 * agv_observe.c只读实际等待误差，面板“核查说明”和blockers.csv解释原因。
 * 舵机Servo_angle是软件命令角，不能作为已夹住/实际到位的物理证明。 */
volatile uint32_t act_tx43_count; /* 累计发送0x43次数；发送时刻与完整动作结束时刻可能不同 */
static uint8_t s_announced; /* 本轮是否已发送0x43，防止重复发送 */
volatile uint8_t dbg_hold_case = 0U; /* 0=正常；非0=暂停在指定步号，底盘停车 */
volatile uint8_t dbg_skip_align = 0U; /* 0=正常视觉逼近；1=调机构时跳过视觉逼近 */
volatile float tray_id1_deg = 30.0f; /* 车载料盘1号槽绝对角度，单位：度 */
volatile float tray_id2_deg = 147.0f; /* 车载料盘2号槽绝对角度，单位：度 */
volatile float tray_id3_deg = 268.0f; /* 车载料盘3号槽绝对角度，单位：度 */
volatile uint32_t tray_cmd_cnt = 0U; /* 料盘目标下发次数 */
volatile float tray_err_now = 0.0f; /* 料盘目标与软件当前角度的绝对差，单位：度 */

/* 云台软件角进入目标范围后开始计时。四动作共用，单位ms。 */
volatile float gimbal_soft_wait_ms = 650.0f;
static uint8_t gimbal_wait_step; /* 0表示尚未到位；每个等待Case单独计时。 */
static uint32_t gimbal_wait_t0;
static float gimbal_wait_target;

static uint32_t Action_Gimbal_Wait_Us(void)
{
    float wait_ms = gimbal_soft_wait_ms;
    if (!isfinite(wait_ms) || wait_ms < 0.0f || wait_ms > 2000.0f) wait_ms = 650.0f;
    return (uint32_t)(wait_ms * 1000.0f);
}

//@brief 软件角连续到位后才放行。偏离或换目标时重新计时。
static uint8_t Action_Gimbal_Ready(uint8_t step)
{
    float target = gimbal_tar;
    uint32_t now = RTOS_Get_RealTime_Us();
    if (!(fabsf(gimbal_servo.Servo_angle - target) <= 0.15f))
    {
        gimbal_wait_step = 0U;
        return 0U;
    }
    if (gimbal_wait_step != step || gimbal_wait_target != target)
    {
        gimbal_wait_step = step;
        gimbal_wait_target = target;
        gimbal_wait_t0 = now;
    }
    return (uint32_t)(now - gimbal_wait_t0) >= Action_Gimbal_Wait_Us();
}

static uint8_t Action_Axes_Settled(void)
{
    return (fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) &&
           (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err);
}

/* ==================== 抓取状态机参数 ==================== */
volatile float grab_claw_open = 30.0f; /* Case1：准备角，度 */
volatile float grab_claw_close = 5.0f; /* Case5：闭合角，度 */
volatile float grab_claw_release = 80.0f; /* Case11：放料张开角，度 */
volatile uint8_t grab_test; /* 抓取步号：0空闲，1~15执行，放料11直接跳13 */
volatile uint8_t grab3_test; /* 空闲时置1，等待视觉ID连续抓取三件 */
volatile float grab_ext_mm = 100.0f; /* Case3：相对伸出100mm，正值向外 */
volatile float grab_down_mm = 60.0f; /* 步骤3：相对下降60mm，代码取负号 */
volatile float grab_ext_pos_mm = 17.0f; /* 步骤7：伸缩收至绝对17mm；抓回步骤7也使用 */
volatile float grab_lift_top = 0.0f; /* 步骤7：升降升至绝对0mm；抓回步骤7也使用 */
volatile float grab_place_gim = 24.0f; /* Case8：对车载料盘放料，度 */
volatile float grab_lift_pos_mm = -10.0f; /* 步骤9：回盘时升降降至绝对-10mm；抓回步骤9也使用 */
volatile float grab_home_gim = 170.0f; /* Case14：云台正对角，度 */
volatile float claw_open_delay_ms = 50.0f; /* 步骤7/13及抓回步骤7/13共用延时，单位：ms；默认50 */
volatile float grab_ext_origin; /* 步骤1记录的伸缩原位，步骤13回到此处，单位：转子度数 */
volatile float grab_lift_origin; /* 步骤1记录的升降原位，步骤13回到此处，单位：转子度数 */
static uint32_t g_claw_t0 = 0; /* 抓取/抓回共用的夹爪延时起点，单位：us */
volatile uint8_t g3_resp_repeat = 1U; /* 抓取完成0x43发送次数，默认1；其余三种动作固定1次 */

/* 抓取底盘四轮速度环：仅步骤2逼近期间生效，退出后恢复原配置。 */
volatile float grab_sp_P = 8.3f;
volatile float grab_sp_I = 0.25f;
volatile float grab_sp_D = 0.38f;
/* 抓取独立陀螺航向环：固定目标0度，不读取0x33视觉yaw。 */
volatile float grab_yaw_P = 6.0f;
volatile float grab_yaw_I = 0.0f;
volatile float grab_yaw_D = 0.0f;
volatile float grab_yaw_dead = 0.1f; /* 度 */
volatile float grab_yaw_max = 2.0f; /* rad/s */
volatile float grab_servo_scale = 1.5f; /* 抓取料盘倍率；云台和夹爪各用独立倍率 */
volatile uint32_t act_elapsed_ms; /* 当前动作耗时，结束后保留，方便加速前后对照 */
static uint32_t act_start_us;
static float grab_yaw_sum;
static float grab_yaw_last;

/* 视觉逼近参数在action_localization.c：servo_target_x/y(12,-50mm)、
 * servo_dead(5mm)、servo_stable(连续5个新的有效视觉帧)，
 * 以及servo_mode/kp/ki/kd/k_sqrt/vmax/isum、servo_dir_x/y。抓取航向由下方grab_yaw_*固定锁0度。
 * 夹爪准备30度，闭合5度，放料张开80度。 */
//@name  AgvAction_Grab
//@brief 抓取状态机；每周期执行当前一步，未到位时保持等待。
void AgvAction_Grab(void)
{
    if (act_kind != AGV_ACT_GRAB)
    {
        return;
    }
    switch (grab_test)
    {
        case 1: /* 伸缩和升降到位后，记录原位并张准备角，进入2。 */
            if (!Action_Axes_Settled()) break;
            grab_ext_origin = MotorNode_Get_Angle(&ext_motor);
            grab_lift_origin = MotorNode_Get_Angle(&lift_motor);
            Claw_Move_Abs(grab_claw_open);
            grab_test = 2;
            break;
        case 2: /* 用0x33做底盘逼近；到位进3，无新鲜帧时由公共入口停车等待。 */
            if ((dbg_skip_align != 0U) || Action_Vision_Servo())
            {
                grab_test = 3;
            }
            break;
        case 3: /* 伸缩相对伸出、升降相对下降，同时执行；进入4等待。 */
            Ext_Move_Dist(grab_ext_mm);
            Lift_Move_Dist(-grab_down_mm);
            grab_test = 4;
            break;
        case 4: /* 等待伸缩与升降均到位，进入5。 */
            if (Action_Axes_Settled())
            {
                grab_test = 5;
            }
            break;
        case 5: /* 伸缩和升降到位后闭爪抓取，进入6。 */
            if (!Action_Axes_Settled()) break;
            Claw_Move_Abs(grab_claw_close);
            grab_test = 6;
            break;
        case 6: /* 等待夹爪闭合到位，再开始50ms计时，进入7。 */
            if (fabsf(claw_servo.Servo_angle - claw_tar) <= 0.15f)
            {
                g_claw_t0 = RTOS_Get_RealTime_Us();
                grab_test = 7;
            }
            break;
        case 7: /* 闭爪延时到后，收至绝对17mm、升至绝对0mm，进入8。 */
            if ((uint32_t)(RTOS_Get_RealTime_Us() - g_claw_t0) >= (uint32_t)(claw_open_delay_ms * 1000.0f))
            {
                ext_motor.Out_Angle = grab_ext_pos_mm / ext_k * ext_dir;
                lift_motor.Out_Angle = grab_lift_top / lift_k * lift_dir;
                grab_test = 8;
            }
            break;
        case 8: /* 等待伸缩/升降均到位，云台转到车载料盘，进入9。 */
            if ((fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) &&
                (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err))
            {
                Gimbal_Move_Abs(grab_place_gim);
                grab_test = 9;
            }
            break;
        case 9: /* 云台回盘到位并软等待后，下降放料，进入10。 */
            if (Action_Gimbal_Ready(grab_test))
            {
                lift_motor.Out_Angle = grab_lift_pos_mm / lift_k * lift_dir;
                grab_test = 10;
            }
            break;
        case 10: /* 等待升降到位，进入11。 */
            if (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err)
            {
                grab_test = 11;
            }
            break;
        case 11: /* 放料直接张爪80度并开始计时，跳过旧步骤12，进入13。 */
            Claw_Move_Abs(grab_claw_release);
            g_claw_t0 = RTOS_Get_RealTime_Us();
            grab_test = 13;
            break;
        case 13: /* 爪到80度且从张爪命令起已过50ms，伸缩/升降回本轮原位，进入14。 */

            if ((fabsf(claw_servo.Servo_angle - claw_tar) <= 0.15f) &&
                ((uint32_t)(RTOS_Get_RealTime_Us() - g_claw_t0) >= (uint32_t)(claw_open_delay_ms * 1000.0f)))
            {
                ext_motor.Out_Angle = grab_ext_origin;
                lift_motor.Out_Angle = grab_lift_origin;
                grab_test = 14;
            }
            break;
        case 14: /* 等待伸缩/升降回原位，下发云台回正，进入15。 */
            if (Action_Axes_Settled())
            {
                Gimbal_Move_Abs(grab_home_gim);
                grab_test = 15;
            }
            break;
        case 15: /* 云台继续回正，伸缩、升降和夹爪等收尾交由公共入口。 */
            grab_test = 0U;
            break;
        default:
            break;
    }
}

/* ==================== 放置状态机参数 ==================== */
volatile float place_claw_open = 80.0f; /* Case3：转向料盘前下发的空爪准备角，度 */
volatile float place_claw_close = 5.0f; /* Case5：闭合角，度 */
volatile float place_claw_release = 80.0f; /* Case9：放料张开角，度 */
/* 步骤1：放置逼近专用四轮速度环；默认沿用原RM2006配置。 */
volatile float place_sp_P = 8.3f;
volatile float place_sp_I = 0.25f;
volatile float place_sp_D = 0.38f;
volatile uint8_t p_st = 0; /* 放置步号：0空闲，1~11执行 */
volatile uint8_t place_test; /* 空闲时置1，等待视觉ID连续放置三件 */
volatile float place_lift_top = 0.0f; /* 步骤3/6/10：升降最高绝对位置0mm；码垛也使用 */
volatile float place_pick_ext_mm = 10.0f; /* 步骤3和4各相对伸出10mm，合计两次；码垛也使用 */
volatile float place_pick_down_mm = 10.0f; /* 步骤4：车载料盘取料相对下降10mm；码垛也使用 */
volatile float place_pick_gim = 24.0f; /* Case3：对车载料盘取料，度 */
volatile float place_place_gim = 170.0f; /* Case7：转正对放置方向，度 */
volatile float place_ext_mm = 95.0f; /* 放置Case8：伸缩绝对位置95mm，仅放置使用 */
volatile float place_down_mm = 140.0f; /* 步骤8：地面放置相对下降140mm；码垛以此减去层高 */
volatile float stack_open_delay_ms = 50.0f; /* 放置/码垛步骤9共用：机构连续到位后再等50ms张爪 */
volatile uint8_t p_tray_homed = 0U; /* 本轮料盘已由公共入口选槽置1；步骤2只保留旧归位兜底 */
volatile uint8_t p_cnt = 0; /* 本轮取料槽的零起始索引0~2，步骤10切到下一槽 */
volatile uint8_t p_loop = 0; /* 旧符号保留，不参与循环；三件由任务层逐件启动 */
static uint32_t p_ring_t0 = 0U; /* 步骤9连续到位延时起点，单位：us；机构离开目标即清0 */
volatile uint32_t ring_age_ms = 0U; /* 步骤1诊断：最近0x31帧龄，单位：ms */

#define RING_FRESH_MS 500U /* 步骤1允许的0x31最大帧龄，单位：ms */

/* 视觉逼近参数在action_localization.c：place_xy_P/I/D、place_vmax、
 * ring_sv_dead(3mm)、ring_dir_x/y，以及place_yaw_P/I/D/dead/max/limit/dir。
 * 连续ring_sv_stable个不同新0x31帧到位才放行；Case3下发机构目标前再复核。
 * 空爪准备80度，与云台转向料盘并行。取料闭合5度，地面放料张开80度。 */
//@name  AgvAction_Place
//@brief 放置状态机；每周期执行当前一步，未到位时保持等待。
void AgvAction_Place(void)
{
    if (act_kind != AGV_ACT_PLACE)
    {
        return;
    }
    switch (p_st)
    {
        case 1: /* 用0x31逼近地面环；帧龄超过500ms时停车等待；逼近到位进2。 */
            ring_age_ms = (uint32_t)((RTOS_Get_RealTime_Us() - ring_us) / 1000U);
            if ((dbg_skip_align == 0U) && ((ring_cnt == 0U) || (ring_age_ms > RING_FRESH_MS)))
            {
                Action_PlaceAlign_Reset();
                BaseMove_P2P(0.0f, 0.0f, 0.0f);
                break;
            }
            if ((dbg_skip_align != 0U) || Vision_Ring_Align())
            {
                p_st = 2;
            }
            break;
        case 2: /* 料盘通常已在公共入口按ID选好；只保留未归位时回1号槽的兜底，进入3。 */
            if (p_tray_homed == 0U)
            {
                Tray_Move_Abs(tray_id1_deg);
                tray_cmd_cnt++;
                p_tray_homed = 1U;
            }
            p_st = 3;
            break;
        case 3: /* 复核逼近到位，先下发空爪张开，与转云台、升降和伸缩并行。 */
            if (!Action_PlaceAlign_Confirm(dbg_skip_align))
            {
                Action_PlaceAlign_Reset();
                p_st = 1U;
                BaseMove_P2P(0, 0, 0);
                break;
            }
            Claw_Move_Abs(place_claw_open);
            Gimbal_Move_Abs(place_pick_gim);
            lift_motor.Out_Angle = place_lift_top / lift_k * lift_dir;
            Ext_Move_Dist(place_pick_ext_mm);
            p_st = 4;
            break;
        case 4: /* 等云台到位及软等待，同时确认伸缩、升降、夹爪到位，再伸出并下降。 */
            if (Action_Gimbal_Ready(p_st) &&
                (fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) &&
                (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err) &&
                (fabsf(claw_servo.Servo_angle - claw_tar) <= 0.15f))
            {
                Ext_Move_Dist(place_pick_ext_mm);
                Lift_Move_Dist(-place_pick_down_mm);
                p_st = 5;
            }
            break;
        case 5: /* 等待伸缩/升降到位，闭爪5度取料，进入6。 */
            if ((fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) &&
                (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err))
            {
                Claw_Move_Abs(place_claw_close);
                p_st = 6;
            }
            break;
        case 6: /* 等待夹爪闭合，升降升至最高；此处没有额外50ms延时，进入7。 */
            if (fabsf(claw_servo.Servo_angle - claw_tar) <= 0.15f)
            {
                lift_motor.Out_Angle = place_lift_top / lift_k * lift_dir;
                p_st = 7;
            }
            break;
        case 7: /* 等待伸缩/升降到位，云台转地面放置方向，进入8。 */
            if ((fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) &&
                (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err))
            {
                Gimbal_Move_Abs(place_place_gim);
                p_st = 8;
            }
            break;
        case 8: /* 云台到位并软等待后，伸缩到放置位置，升降相对下降，进入9。 */
            if (Action_Gimbal_Ready(p_st))
            {
                ext_motor.Out_Angle = place_ext_mm / ext_k * ext_dir;
                Lift_Move_Dist(-place_down_mm);
                p_st = 9;
            }
            break;
        case 9: /* 伸缩/升降连续到位50ms后张爪80度，进入10；离开目标则重新计时。 */
            if ((fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) &&
                (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err))
            {
                if (p_ring_t0 == 0U)
                {
                    p_ring_t0 = RTOS_Get_RealTime_Us();
                }
                else if ((uint32_t)((RTOS_Get_RealTime_Us() - p_ring_t0) / 1000U) >=
                         (uint32_t)stack_open_delay_ms)
                {
                    p_ring_t0 = 0U;
                    Claw_Move_Abs(place_claw_release);
                    p_st = 10;
                }
            }
            else
            {
                p_ring_t0 = 0U;
            }
            break;
        case 10: /* 等待张爪到位，发送0x43，料盘切到下一槽，伸缩回0、升降回最高，进入11。 */
            if (fabsf(claw_servo.Servo_angle - claw_tar) <= 0.15f)
            {
                Action_Done_Notify();
                if (p_cnt < 2U)
                {
                    p_cnt++;
                }
                else
                {
                    p_cnt = 0U;
                }
                if (p_cnt == 0U)
                {
                    Tray_Move_Abs(tray_id1_deg);
                }
                else if (p_cnt == 1U)
                {
                    Tray_Move_Abs(tray_id2_deg);
                }
                else
                {
                    Tray_Move_Abs(tray_id3_deg);
                }
                tray_cmd_cnt++;
                act_tray_next = 1U; /* 本件已释放，下一槽预转与收尾/下一件逼近并行。 */
                ext_motor.Out_Angle = 0.0f;
                lift_motor.Out_Angle = place_lift_top / lift_k * lift_dir;
                p_st = 11;
            }
            break;
        case 11: /* 等待伸缩回0后置0；公共入口继续等升降等本件机构到位；下一槽预转不阻塞收尾。 */
            if (fabsf(MotorNode_Get_Angle(&ext_motor) - 0.0f) < dbg_err)
            {
                p_st = 0;
            }
            break;
        default:
            p_st = 0;
            break;
    }
}

/* ==================== 码垛状态机参数 ==================== */
volatile float stack_claw_open = 80.0f; /* Case3：转向料盘前下发的空爪准备角，度 */
volatile float stack_claw_close = 5.0f; /* Case5：闭合角，度 */
volatile float stack_claw_release = 80.0f; /* Case9：放料张开角，度 */
volatile float stack_pick_gim = 24.0f; /* Case3：对料盘取料，度 */
volatile float stack_place_gim = 170.0f; /* Case7：转正对码垛方向，度 */
volatile float stack_ext_mm = 100.0f; /* 码垛步骤8：伸缩绝对位置95mm，与放置独立 */
volatile uint8_t st_st = 0U; /* 码垛步号：0空闲，1~11执行 */
volatile uint8_t st_slot = 0U; /* 本轮已锁定车载料盘槽号1~3 */
volatile uint8_t stack_test = 0U; /* 空闲时置1，等待视觉ID连续码垛三件 */
volatile uint8_t stack_slot_sel = 0U; /* 旧符号保留，选槽统一使用视觉ID */
volatile uint8_t stack_layer = 1U; /* 步骤8：0=地面第一层，1=第二层，默认1 */
volatile float stack_dz_mm = 66.0f; /* 每层高度66mm；下降量=max(0,place_down_mm-stack_dz_mm*stack_layer) */
volatile float stack_tx = 0.0f; /* 步骤1：0x33相机坐标目标X，单位：mm */
volatile float stack_ty = -45.0f; /* 步骤1：0x33相机坐标目标Y，单位：mm */
volatile float stack_dead = 2.0f; /* 步骤1：逼近平面死区，单位：mm */
volatile float stk_err = 0.0f; /* 逼近残差诊断，单位：mm，Action_Stack_ErrorTick更新 */
static uint32_t st_t_rel_us = 0U; /* 步骤9连续到位延时起点，单位：us */

/* 码垛时四轮速度环参数。初始化沿用PID_Get_RM2006_Speed_Pid()的值，
 * 运行时可在Watch/面板修改；UpctrlTask.c负责进入时保存、退出时恢复。 */
volatile float stack_sp_P = 8.3f;
volatile float stack_sp_I = 0.25f;
volatile float stack_sp_D = 0.38f;

/* 与上方“放置状态机参数”共用：
 * 步骤3/4：place_lift_top、place_pick_ext_mm、place_pick_down_mm；取盘角使用stack_pick_gim。
 * 步骤7/8：stack_place_gim、place_down_mm；伸出独立用stack_ext_mm。
 * 步骤9：stack_open_delay_ms(50ms)，修改它会同时影响放置；
 * 步骤10：place_lift_top。夹爪角独立设置，默认30/5/80度。
 * 逼近增益/限速在action_localization.c：stack_gain、stack_vmax；
 * 方向与无视觉yaw时的锁航向：servo_dir_x/y、servo_hold_yaw；
 * 视觉yaw共用yaw_kp/dead/max/limit/dir，进入死区后立即放行。 */
//@name  AgvAction_Stack
//@brief 码垛状态机；每周期执行当前一步，未到位时保持等待。
void AgvAction_Stack(void)
{
    if (act_kind != AGV_ACT_STACK)
    {
        return;
    }
    switch (st_st)
    {
        case 1: /* 用0x33逼近码垛目标；无新鲜帧停车等，不用超时强行放行；到位进2。 */
            if ((dbg_skip_align == 0U) &&
                ((obj_cnt == 0U) || ((uint32_t)((RTOS_Get_RealTime_Us() - obj_us) / 1000U) > 500U)))
            {
                BaseMove_P2P(0.0f, 0.0f, 0.0f);
                break;
            }

            if ((dbg_skip_align != 0U) || Action_Stack_Align())
            {
                st_st = 2U;
            }
            break;
        case 2: /* 选槽命令已发，进入3前由公共入口确认料盘到位。 */
            st_st = 3U;
            break;
        case 3: /* 先下发空爪张开，与转云台、升降和伸缩并行，进入4。 */
            Claw_Move_Abs(stack_claw_open);
            Gimbal_Move_Abs(stack_pick_gim);
            lift_motor.Out_Angle = place_lift_top / lift_k * lift_dir;
            Ext_Move_Dist(place_pick_ext_mm);
            st_st = 4U;
            break;
        case 4: /* 等云台到位及软等待，同时确认伸缩、升降、夹爪到位，再伸出并下降。 */
            if (Action_Gimbal_Ready(st_st) &&
                (fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) &&
                (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err) &&
                (fabsf(claw_servo.Servo_angle - claw_tar) <= 0.15f))
            {
                Ext_Move_Dist(place_pick_ext_mm);
                Lift_Move_Dist(-place_pick_down_mm);
                st_st = 5U;
            }
            break;
        case 5: /* 等待伸缩/升降到位，闭爪5度取料，进入6。 */
            if ((fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) &&
                (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err))
            {
                Claw_Move_Abs(stack_claw_close);
                st_st = 6U;
            }
            break;
        case 6: /* 等待夹爪闭合，升降升到最高；伸缩保持，进入7。 */
            if (fabsf(claw_servo.Servo_angle - claw_tar) <= 0.15f)
            {
                lift_motor.Out_Angle = place_lift_top / lift_k * lift_dir;
                st_st = 7U;
            }
            break;
        case 7: /* 等待伸缩/升降到位，云台转码垛方向，进入8。 */
            if ((fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) &&
                (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err))
            {
                Gimbal_Move_Abs(stack_place_gim);
                st_st = 8U;
            }
            break;
        case 8: /* 云台到位并软等待后，伸缩到码垛位置，按层高下降，进入9。 */
            if (Action_Gimbal_Ready(st_st))
            {
                float down = place_down_mm - stack_dz_mm * (float)stack_layer;
                if (down < 0.0f)
                {
                    down = 0.0f;
                }
                ext_motor.Out_Angle = stack_ext_mm / ext_k * ext_dir;
                Lift_Move_Dist(-down);
                st_st = 9U;
            }
            break;
        case 9: /* 伸缩/升降连续到位50ms后张爪80度，进入10；离开目标则重新计时。 */
            if ((fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) &&
                (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err))
            {
                if (st_t_rel_us == 0U)
                {
                    st_t_rel_us = RTOS_Get_RealTime_Us();
                }
                else if ((uint32_t)((RTOS_Get_RealTime_Us() - st_t_rel_us) / 1000U) >=
                         (uint32_t)stack_open_delay_ms)
                {
                    st_t_rel_us = 0U;
                    Claw_Move_Abs(stack_claw_release);
                    st_st = 10U;
                }
            }
            else
            {
                st_t_rel_us = 0U;
            }
            break;
        case 10: /* 等待张爪到位，发送0x43，伸缩回0、升降回最高，进入11。 */
            if (fabsf(claw_servo.Servo_angle - claw_tar) <= 0.15f)
            {
                Action_Done_Notify();
                ext_motor.Out_Angle = 0.0f;
                lift_motor.Out_Angle = place_lift_top / lift_k * lift_dir;
                st_st = 11U;
            }
            break;
        case 11: /* 等待伸缩回0后置0；公共入口继续等其余机构到位才释放本轮。 */
            if (fabsf(MotorNode_Get_Angle(&ext_motor) - 0.0f) < dbg_err)
            {
                st_st = 0U;
            }
            break;
        default:
            st_st = 0U;
            break;
    }
}

/* ==================== 抓回状态机参数 ==================== */
volatile float back_claw_open = 30.0f; /* Case1：准备角，度 */
volatile float back_claw_close = 5.0f; /* Case5：闭合角，度 */
volatile float back_claw_release = 80.0f; /* Case12：放料张开角，度 */
volatile float back_place_gim = 24.0f; /* Case8：对料盘放料，度 */
volatile float back_home_gim = 170.0f; /* Case14：云台正对角，度 */
/* 步骤2：抓回逼近专用四轮速度环；默认沿用原RM2006配置。 */
volatile float back_sp_P = 8.3f;
volatile float back_sp_I = 0.25f;
volatile float back_sp_D = 0.38f;
volatile uint8_t back_st = 0U; /* 抓回步号：0空闲；保留实车步号，10直接跳到12，没有步骤11 */
volatile uint8_t back_test = 0U; /* 空闲时置1，收到0x33抓回三件；ID=0按空槽1、2、3存料 */
volatile float back_tx = 12.0f; /* 步骤2：0x33相机坐标目标X，单位：mm */
volatile float back_ty = -50.0f; /* 步骤2：0x33相机坐标目标Y，单位：mm */
volatile float back_dead = 2.0f; /* 步骤2：逼近平面死区，单位：mm */
volatile float back_yaw_dead = 0.3f; /* 步骤2：逼近航向死区，单位：度 */
volatile float back_ext_mm = 97.0f; /* 步骤3：相对伸出97mm，正值向外 */
volatile float back_down_mm = 140.0f; /* 步骤3：相对下降140mm，代码取负号 */
volatile uint8_t back_loop = 0U; /* 旧符号保留，不参与循环；三件由任务层逐件启动 */

/* 与上方“抓取状态机参数”共用，修改时会同时影响抓取：
 * 步骤7：grab_ext_pos_mm(17mm)、grab_lift_top(0mm)、claw_open_delay_ms(50ms)；
 * 步骤8：back_place_gim(24度)；步骤9：grab_lift_pos_mm(-10mm)；
 * 步骤13：claw_open_delay_ms(50ms)；步骤14：back_home_gim(170度)。
 * 抓回步骤13固定回绝对0，不回抓取记录的grab_*_origin。
 * 夹爪准备30度，闭合5度，回盘放料张开80度。
 * 逼近XY参数独立使用action_localization.c中的back_xy_P/I/D、back_vmax；
 * 方向与无视觉yaw时的锁航向：servo_dir_x/y、servo_hold_yaw；
 * 视觉yaw独立使用back_yaw_P/I/D/max/limit/dir，死区为上方back_yaw_dead。 */
//@name  AgvAction_Back
//@brief 抓回状态机；每周期执行当前一步，未到位时保持等待。
void AgvAction_Back(void)
{
    if (act_kind != AGV_ACT_BACK)
    {
        return;
    }
    switch (back_st)
    {
        case 1: /* 张爪30度，进入2。 */
            Claw_Move_Abs(back_claw_open);
            back_st = 2;
            break;
        case 2: /* 用0x33逼近待抓回物块；到位进3，无新鲜帧停车等待。 */
            if ((dbg_skip_align != 0U) || Action_Back_Align())
            {
                back_st = 3;
            }
            break;
        case 3: /* 伸缩相对伸出97mm、升降相对下降140mm，同时执行，进入4。 */
            Ext_Move_Dist(back_ext_mm);
            Lift_Move_Dist(-back_down_mm);
            back_st = 4;
            break;
        case 4: /* 等待伸缩/升降均到位，进入5。 */
            if ((fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) &&
                (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err))
            {
                back_st = 5;
            }
            break;
        case 5: /* 闭爪5度抓回物块，进入6。 */
            Claw_Move_Abs(back_claw_close);
            back_st = 6;
            break;
        case 6: /* 等待夹爪闭合到位，再开始50ms计时，进入7。 */
            if (fabsf(claw_servo.Servo_angle - claw_tar) <= 0.15f)
            {
                g_claw_t0 = RTOS_Get_RealTime_Us();
                back_st = 7;
            }
            break;
        case 7: /* 闭爪延时到，收至绝对17mm、升至绝对0mm，进入8。 */
            if ((uint32_t)(RTOS_Get_RealTime_Us() - g_claw_t0) >= (uint32_t)(claw_open_delay_ms * 1000.0f))
            {
                ext_motor.Out_Angle = grab_ext_pos_mm / ext_k * ext_dir;
                lift_motor.Out_Angle = grab_lift_top / lift_k * lift_dir;
                back_st = 8;
            }
            break;
        case 8: /* 等待伸缩/升降到位，云台转车载料盘24度，进入9。 */
            if ((fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) &&
                (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err))
            {
                Gimbal_Move_Abs(back_place_gim);
                back_st = 9;
            }
            break;
        case 9: /* 云台回盘到位并软等待后，升降下到回盘高度，进入10。 */
            if (Action_Gimbal_Ready(back_st))
            {
                lift_motor.Out_Angle = grab_lift_pos_mm / lift_k * lift_dir;
                back_st = 10;
            }
            break;
        case 10: /* 等待升降到位，直接进入12；保留实车步号，没有步骤11。 */
            if (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err)
            {
                back_st = 12;
            }
            break;
        case 12: /* 确认原闭爪动作到位，直接张爪80度并开始计时，进入13。 */
            if (fabsf(claw_servo.Servo_angle - claw_tar) <= 0.15f)
            {
                Claw_Move_Abs(back_claw_release);
                g_claw_t0 = RTOS_Get_RealTime_Us();
                back_st = 13;
            }
            break;
        case 13: /* 爪到80度且从张爪命令起已过50ms，伸缩/升降回绝对0，进入14。 */
            if ((fabsf(claw_servo.Servo_angle - claw_tar) <= 0.15f) &&
                ((uint32_t)(RTOS_Get_RealTime_Us() - g_claw_t0) >= (uint32_t)(claw_open_delay_ms * 1000.0f)))
            {
                ext_motor.Out_Angle = 0.0f;
                lift_motor.Out_Angle = 0.0f;
                back_st = 14;
            }
            break;
        case 14: /* 立即下发云台回170度，与伸缩/升降回位重叠执行，进入15。 */
            Gimbal_Move_Abs(back_home_gim);
            back_st = 15;
            break;
        case 15: /* 云台回正到位并软等待后发0x43，公共入口继续确认机构回位。 */
            if (Action_Gimbal_Ready(back_st))
            {
                Action_Done_Notify();
                back_st = 0U;
            }
            break;
        default:
            break;
    }
}

/* ==================== 旧调试项兼容 ==================== */
/* 保留旧面板符号；0x42/0x44不再触发动作。下列项不控制当前四套流程。
 * 当前三件调试使用mis_debug_action和mis_debug_visual_start，槽号取视觉ID。 */
volatile float grab_retract_mm = 10.0f;
volatile float grab_place_down_mm = 10.0f;
volatile float grab_pick_gim = 29.0f;
volatile uint8_t auto_grab;
volatile float grab_align_mm = 10.0f;
volatile uint8_t g3_st = 0;
volatile uint8_t g3_gate = 9U;
volatile uint8_t g3_micro_ret = 0U;
volatile uint32_t cmd42_seen = 0U;
volatile uint32_t cmd42_trig = 0U;
volatile uint8_t cmd42_mid = 0U;
volatile uint8_t cmd42_target = 0U;
volatile uint8_t micro_armed = 0U;
volatile uint32_t micro_age_ms = 0U;
volatile uint32_t post_hold_ms = 0U;
volatile uint32_t ring_skip_cnt = 0U;
volatile uint8_t tray_wait_grab = 0U;
volatile uint8_t stack_auto = 0U;
volatile uint8_t back_en = 1U;
volatile uint8_t st_prealign = 0U;
volatile uint8_t rot_busy = 0U;
volatile float rot_target = 0.0f;
volatile float rot_speed = 30.0f;
volatile float rot_kp = 3.0f;
volatile float rot_dir = -1.0f;
volatile float rot_dead = 0.5f;
volatile float rot_timeout_ms = 5000.0f;
volatile float rot_err = 0.0f;
volatile uint32_t rot_n = 0U;
volatile float rot_start_yaw = 0.0f;
volatile uint8_t place_loop_test;

/* ==================== 四套状态机公共入口 ==================== */
//@name  Action_Done_Notify
//@brief 保持原反馈时刻；本轮只通知一次，抓取可按g3_resp_repeat重复发送。
static void Action_Done_Notify(void)
{
    if (s_announced == 0U)
    {
        uint8_t i;
        s_announced = 1U;
        uint8_t repeats = (act_kind == AGV_ACT_GRAB) ? g3_resp_repeat : 1U;
        if (repeats == 0U)
        {
            repeats = 1U;
        }
        for (i = 0U; i < repeats; ++i)
        {
            Vision_Comm_Send_Response(VISION_COMM_RESPONSE_CRANE_DONE);
            act_tx43_count++;
        }

        /* 0x43反馈之后同步屏幕计数：抓取计抓取，放置/码垛计放置；抓回不计入。 */
        if (act_kind == AGV_ACT_GRAB)
        {
            Screen_ReportGrabSuccess();
        }
        else if ((act_kind == AGV_ACT_PLACE) || (act_kind == AGV_ACT_STACK))
        {
            Screen_ReportPlaceSuccess();
        }
    }
}

uint8_t AgvAction_TailPending(void)
{
    return act_kind != AGV_ACT_NONE && s_announced != 0U;
}

/* 当前动作真正需要的机构收尾；下一件的预转不阻塞本件完成。 */
static uint8_t Action_Mechanism_Settled(uint8_t wait_tray, uint8_t wait_gimbal)
{
    return Action_Axes_Settled() &&
           (!wait_gimbal || fabsf(gimbal_servo.Servo_angle - gimbal_tar) <= 0.15f) &&
           (!wait_tray || fabsf(tray_servo.Servo_angle - tray_tar) <= 0.15f) &&
           (fabsf(claw_servo.Servo_angle - claw_tar) <= 0.15f);
}

//@brief 对外仍严格检查全部机构，包括料盘。
uint8_t AgvAction_Settled(void)
{
    return Action_Mechanism_Settled(1U, 1U);
}

//@name  AgvAction_Cancel
//@brief 取消当前动作和旧测试触发，停车；机构保持由任务停止入口处理。
void AgvAction_Cancel(void)
{
    gimbal_wait_step = 0U;
    act_kind = AGV_ACT_NONE;
    act_step = 0U;
    act_wait = 0U;
    act_tray_next = 0U;
    back_st = 0U;
    st_st = 0U;
    p_st = 0U;
    g3_st = 0U;
    grab_test = 0U;
    back_loop = 0U;
    back_test = 0U;
    stack_test = 0U;
    stack_auto = 0U;
    place_loop_test = 0U;
    place_test = 0U;
    grab3_test = 0U;
    auto_grab = 0U;
    p_loop = 0U;
    tray_wait_grab = 0U;
    micro_armed = 0U;
    AgvAction_ApplyBasePid(); /* 停止/取消立即恢复原底盘轮速参数。 */
    BaseMove_P2P(0.0f, 0.0f, 0.0f);
}

//@name  AgvAction_Start
//@brief 锁定动作和槽号，转料盘与视觉逼近并行；成功返回1，忙或参数错误返回0。
uint8_t AgvAction_Start(uint8_t kind, uint8_t slot)
{
    if ((act_kind != AGV_ACT_NONE) || (kind < AGV_ACT_GRAB) || (kind > AGV_ACT_BACK) || (slot < 1U) ||
        (slot > 3U))
    {
        return 0U;
    }
    if (!dbg_skip_align && field_guard_enabled && !field_warn_only &&
        ((!field_local_debug && !AgvField_Ready()) || field_guard_enabled != 1U))
    {
        return 0;
    }
    back_st = 0U;
    st_st = 0U;
    p_st = 0U;
    g3_st = 0U;
    grab_test = 0U;
    gimbal_wait_step = 0U;
    act_start_us = RTOS_Get_RealTime_Us();
    act_elapsed_ms = 0;
    act_kind = kind;
    act_slot = slot;
    act_step = 1U;
    act_wait = 0U;
    act_tray_next = 0U;
    s_announced = 0U;
    p_loop = 0U;
    back_loop = 0U;
    p_ring_t0 = 0U;
    st_t_rel_us = 0U;
    g_claw_t0 = 0U;
    Action_Approach_Reset(); /* 每件重新清视觉外环历史，避免上一槽积分/微分带入下一槽。 */
    if (kind != AGV_ACT_GRAB)
    {
        servo_hold_yaw = Action_Localization_GetYaw(); /* 视觉yaw失效时保持本件启动航向。 */
    }
    if (slot == 1U)
    {
        Tray_Move_Abs(tray_id1_deg);
    }
    else if (slot == 2U)
    {
        Tray_Move_Abs(tray_id2_deg);
    }
    else
    {
        Tray_Move_Abs(tray_id3_deg);
    }
    tray_cmd_cnt++;
    p_cnt = slot - 1U;
    p_tray_homed = 1U;
    st_slot = slot;
    if (kind == AGV_ACT_GRAB) grab_test = 1U;
    else if (kind == AGV_ACT_PLACE) p_st = 1U;
    else if (kind == AGV_ACT_STACK) st_st = 1U;
    else back_st = 1U;
    return 1U;
}

//@name  AgvAction_Update
//@brief 先直接逼近，料盘同时选槽；实际取/回盘前才确认槽位。
void AgvAction_Update(void)
{
    uint8_t done = 0U;
    if (act_kind != AGV_ACT_NONE)
    {
        act_elapsed_ms = (RTOS_Get_RealTime_Us() - act_start_us) / 1000U;
    }
    if (act_kind == AGV_ACT_NONE)
    {
        return;
    }
    AgvAction_ApplyBasePid(); /* 进入逼近的当周期即使用对应内环，先于底盘速度下发。 */
    if (act_kind == AGV_ACT_GRAB)
    {
        act_step = grab_test;
    }
    else if (act_kind == AGV_ACT_PLACE)
    {
        act_step = p_st;
    }
    else if (act_kind == AGV_ACT_STACK)
    {
        act_step = st_st;
    }
    else
    {
        act_step = back_st;
    }
    /* 放置/码垛：逼近后，进步骤3取盘前等料盘。
     * 抓取/抓回：先完成地面抓取和抬升，进步骤8转云台回盘前才等料盘。
     * 等待时保持原机构目标，不重抄位置、不下发机构零电流。 */
    act_wait = (((act_kind == AGV_ACT_PLACE || act_kind == AGV_ACT_STACK) && act_step == 3U) ||
                ((act_kind == AGV_ACT_GRAB || act_kind == AGV_ACT_BACK) && act_step == 8U)) &&
               !(fabsf(tray_servo.Servo_angle-tray_tar) <= 0.15f);
    AgvObserve_Update(); /* 记录本次真正执行的步，避免瞬时步骤在面板采样间漏掉。 */
    if (act_wait)
    {
        BaseMove_P2P(0,0,0);
        return;
    }
    if ((dbg_hold_case != 0U) && (act_step == dbg_hold_case))
    {
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
        return;
    }

    /* 本件抓取只接受已锁定槽号的坐标；其他槽/ID0不能带着本件继续走。 */
    if (!dbg_skip_align && act_kind == AGV_ACT_GRAB && grab_test == 2U && obj_target_index != act_slot)
    {
        Action_GrabServo_Reset();
        servo_dbg_state = 4U;
        BaseMove_P2P(0, 0, 0);
        return;
    }
    /* 视觉断流或超过500ms，底盘停车，状态机留在逼近步骤。 */
    if ((dbg_skip_align == 0U) &&
        (((act_kind == AGV_ACT_GRAB) && (grab_test == 2U)) ||
         ((act_kind == AGV_ACT_STACK) && (st_st == 1U)) || ((act_kind == AGV_ACT_BACK) && (back_st == 2U))) &&
        ((obj_cnt == 0U) || ((uint32_t)(RTOS_Get_RealTime_Us() - obj_us) > 500000U)))
    {
        if (act_kind == AGV_ACT_GRAB)
        {
            Action_GrabServo_Reset();
            servo_dbg_state = obj_cnt ? 5U : 1U;
        }
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
        return;
    }
    switch (act_kind)
    {
        case AGV_ACT_GRAB:
            AgvAction_Grab();
            done = (grab_test == 0U);
            break;
        case AGV_ACT_PLACE:
            AgvAction_Place();
            done = (p_st == 0U);
            break;
        case AGV_ACT_STACK:
            AgvAction_Stack();
            done = (st_st == 0U);
            break;
        case AGV_ACT_BACK:
            AgvAction_Back();
            done = (back_st == 0U);
            break;
        default:
            break;
    }

    /* 只在逼近步骤保留底盘速度，其余机械步骤停车。 */
    if (!(((act_kind == AGV_ACT_GRAB) && (grab_test == 2U)) ||
          ((act_kind == AGV_ACT_PLACE) && (p_st == 1U)) || ((act_kind == AGV_ACT_STACK) && (st_st == 1U)) ||
          ((act_kind == AGV_ACT_BACK) && (back_st == 2U))))
    {
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
    }

    /* 抓取回正已下发，可与下一件视觉逼近并行；其余收尾到位后释放本件。 */
    if (done && Action_Mechanism_Settled(!act_tray_next, act_kind != AGV_ACT_GRAB))
    {
        if (act_kind == AGV_ACT_GRAB)
        {
            Action_Done_Notify();
        }
        act_kind = AGV_ACT_NONE;
        act_step = 0U;
        act_wait = act_tray_next = 0U;
        act_done_count++;
    }
}

/* 全场定位逆时针为正，误差与跑点一致，固定目标0度。 */
static float Grab_Heading_Error(void)
{
    float yaw = Action_Localization_GetYaw();
    return isfinite(yaw) ? remainderf(-yaw, 360.0f) : NAN;
}

//@brief 抓取使用全场定位锁0度，沿用原独立PID及限速。
void AgvAction_GrabHeading(float vx, float vy)
{
    float e = Grab_Heading_Error();
    float r;
    if (!isfinite(e))
    {
        grab_yaw_sum = grab_yaw_last = 0.0f;
        BaseMove_P2P(0, 0, 0);
        return;
    }
    if (fabsf(e) < grab_yaw_dead)
    {
        grab_yaw_sum = 0;
        grab_yaw_last = e;
        BaseMove_P2P(vx, vy, 0);
        return;
    }
    grab_yaw_sum += e * 0.005f;
    if (grab_yaw_sum > 30)
    {
        grab_yaw_sum = 30;
    }
    if (grab_yaw_sum < -30)
    {
        grab_yaw_sum = -30;
    }
    r = (grab_yaw_P * e + grab_yaw_I * grab_yaw_sum + grab_yaw_D * (e - grab_yaw_last) / 0.005f) *
        0.01745329252f;
    grab_yaw_last = e;
    if (r > grab_yaw_max)
    {
        r = grab_yaw_max;
    }
    if (r < -grab_yaw_max)
    {
        r = -grab_yaw_max;
    }
    BaseMove_P2P(vx, vy, r);
}

//@brief 抓取/放置/抓回在逼近时使用各自轮速PID；码垛保留整轮配置，退出恢复原值。
void AgvAction_ApplyBasePid(void)
{
    extern PID_Struct base_speed_pid[4];
    static PID_Struct saved[4];
    static uint8_t active;
    uint8_t mode = 0U; /* 0原参数，1抓取，2码垛，3放置，4抓回 */
    float p, integral, d;
    uint8_t i;
    if (act_kind == AGV_ACT_GRAB && grab_test == 2U) mode = 1U;
    else if (act_kind == AGV_ACT_STACK && st_st != 0U) mode = 2U;
    else if (act_kind == AGV_ACT_PLACE && p_st == 1U) mode = 3U;
    else if (act_kind == AGV_ACT_BACK && back_st == 2U) mode = 4U;
    if (mode != active)
    {
        if (active == 0U && mode != 0U)
        {
            for (i = 0; i < 4; i++)
            {
                saved[i] = base_speed_pid[i];
            }
        }
        if (mode == 0U)
        {
            for (i = 0; i < 4; i++)
            {
                base_speed_pid[i] = saved[i];
            }
        }
        for (i = 0; i < 4; i++)
        {
            base_speed_pid[i].Integral = 0;
            base_speed_pid[i].Last_Error = 0;
            base_speed_pid[i].Last_Diff = 0;
        }
        grab_yaw_sum = 0;
        grab_yaw_last = 0;
        active = mode;
    }
    if (mode)
    {
        switch (mode)
        {
            case 1: p = grab_sp_P; integral = grab_sp_I; d = grab_sp_D; break;
            case 2: p = stack_sp_P; integral = stack_sp_I; d = stack_sp_D; break;
            case 3: p = place_sp_P; integral = place_sp_I; d = place_sp_D; break;
            default: p = back_sp_P; integral = back_sp_I; d = back_sp_D; break;
        }
        for (i = 0; i < 4; i++)
        {
            base_speed_pid[i].P = p;
            base_speed_pid[i].I = integral;
            base_speed_pid[i].D = d;
        }
    }
}

uint8_t AgvAction_GrabYawReady(void)
{
    float e = Grab_Heading_Error();
    return isfinite(e) && fabsf(e) <= grab_yaw_dead;
}

//@brief 只读当前步骤剩余延时，供面板诊断；不重置或延长原计时器。
uint32_t AgvAction_DelayLeftMs(void)
{
    uint32_t start = 0, duration = 0, elapsed;
    if (gimbal_wait_step && act_step == gimbal_wait_step &&
        gimbal_tar == gimbal_wait_target && fabsf(gimbal_servo.Servo_angle - gimbal_tar) <= 0.15f)
    {
        duration = Action_Gimbal_Wait_Us();
        elapsed = (uint32_t)(RTOS_Get_RealTime_Us() - gimbal_wait_t0);
        return elapsed >= duration ? 0U : (duration - elapsed + 999U) / 1000U;
    }
    if ((act_kind == AGV_ACT_GRAB && (grab_test == 7 || grab_test == 13)) ||
        (act_kind == AGV_ACT_BACK && (back_st == 7 || back_st == 13)))
    {
        start = g_claw_t0; duration = (uint32_t)(claw_open_delay_ms * 1000.0f);
    }
    else if ((act_kind == AGV_ACT_PLACE && p_st == 9) || (act_kind == AGV_ACT_STACK && st_st == 9))
    {
        start = act_kind == AGV_ACT_PLACE ? p_ring_t0 : st_t_rel_us;
        duration = (uint32_t)(stack_open_delay_ms * 1000.0f);
    }
    if (!duration) return 0;
    elapsed = start ? (uint32_t)(RTOS_Get_RealTime_Us() - start) : 0;
    return elapsed >= duration ? 0 : (duration - elapsed + 999U) / 1000U;
}
