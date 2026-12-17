/* ============================================================================
 * dbg_link.c  —  通用调试链路 (实现)
 * 详见 dbg_link.h。表是 const, 值通过 ptr 写到可变的全局变量 -> 运行期可改。
 * ========================================================================== */
#include "dbg_link.h"
#include "mech_calibration.h"
#include "route_exec.h"
#include "eye_station.h"
#include "eye_case_test.h"
#include "eye_link.h"
#include "arm_motor.h"
#include "loc_source.h"
#include "G431_GPS.h"
#include "GPS_Action.h"
#include "agv_mission.h"
#include "agv_actions.h"
#include "agv_observe.h"
#include "agv_navigation.h"
#include "agv_route_profiles.h"
extern volatile uint8_t test_send_resp, manual_send_state;
extern volatile uint32_t manual_tx45_count;
extern volatile uint32_t manual_tx39_count,manual_tx43_count;
extern volatile uint32_t dbg_rx_bytes,dbg_rx_lines,dbg_rx_drops,dbg_rx_errors,dbg_loop_count;
extern volatile uint32_t dbg_ping_count;
#include <string.h>

#include "rcs.h"
#include "RCS_Motor_Upctrl.h"
#include "RCS_Debug.h"
#include "RCS_Usart.h"
#include "RCS_RTOS.h"
#include "Gyro.h"
#include "mechanism_control.h"
#include "action_localization.h"
#include "vision_comm.h"
#include "mcu_heartbeat.h"
#include "vision_cmd.h"
#include "dbg_tx.h"
#include "screen_hmi.h"

/* ---- 这些全局在 UpctrlTask.c 里定义(抓取/放置参数与状态) ---- */
extern volatile float    grab_ext_mm, grab_down_mm;
extern volatile float    grab_place_gim, grab_home_gim, grab_pick_gim;
extern volatile float    grab_ext_pos_mm, grab_lift_top, grab_lift_pos_mm, grab_align_mm;
extern volatile uint8_t  g3_resp_repeat;
extern volatile float    claw_open_delay_ms, tray_id1_deg, tray_id2_deg, tray_id3_deg;
extern volatile uint8_t  cmd42_target, auto_grab, grab3_test, place_test, place_loop_test;
extern volatile float    place_lift_top, place_pick_ext_mm, place_pick_down_mm;
extern volatile float    place_ext_mm, place_down_mm, place_pick_gim, place_place_gim;
extern volatile uint8_t  grab_test, g3_st, p_st, p_cnt, p_tray_homed;
extern volatile uint8_t  g3_gate, g3_micro_ret, micro_armed, cmd42_mid, tray_wait_grab;
extern volatile uint8_t  dbg_hold_case;
/* 码垛独立状态机 + 0x61 旋转(都在 UpctrlTask.c 定义) */
extern volatile uint8_t  st_st, st_slot, stack_layer;
extern volatile uint8_t  stack_test, stack_slot_sel, stack_auto;
extern volatile uint8_t  back_st, back_test, back_loop;
extern volatile float    back_tx, back_ty, back_ext_mm, back_down_mm, back_dead, back_yaw_dead;
extern volatile uint8_t  back_en;
extern volatile uint8_t  st_prealign;
extern volatile uint8_t  vis_bad_code, vis_bad_len, vis_bad_why;
extern volatile float    stack_dz_mm, stack_dead, stk_err, stack_tx, stack_ty, stack_open_delay_ms;
extern volatile float    servo_scale_stack;
extern volatile float    stack_gain, stack_vmax;
extern volatile float    stack_sp_P, stack_sp_I, stack_sp_D;
extern volatile uint8_t  rot_busy;
extern volatile float    rot_target, rot_speed, rot_kp, rot_dir, rot_dead, rot_err, rot_timeout_ms;
extern volatile uint32_t rot_n;
/* 全场定位: Get_GPS_* 是函数返回, 没法取地址 -> 存快照全局(每周期刷) */
extern float Get_GPS_X(void);
extern float Get_GPS_Y(void);
extern float Get_GPS_Z(void);
static float s_gps_x = 0.0f, s_gps_y = 0.0f, s_gps_z = 0.0f;
volatile float dbg_ramp_ms = 0.0f;   /* U/T ????(ms); 0=??? */
volatile float dbg_ff_gain  = 0.0f;              /* ????: 0=?, 1=??? */
volatile float dbg_ff_vel[2] = {0.0f, 0.0f};     /* ?????(rpm): ??????? */
/* 底盘轮速环 + 轮速遥测 */
extern PID_Struct      base_speed_pid[4];
extern PID_Struct base_speed_pid[4];
extern Motor_Ctrl_Node base_move_node[4];   /* RCS_BaseMove.c: USER 实际调用的 BaseMove_P2P 用的就是它 */
extern volatile uint32_t micro_age_ms, post_hold_ms, ring_age_ms, ring_skip_cnt;
extern volatile uint32_t tray_cmd_cnt, cmd42_seen, cmd42_trig;
extern volatile float    tray_err_now;
/* mechanism_control.c 里的机构标定/PID(非 static) */
extern PID_Struct ext_spd_pid, ext_ang_pid, lift_spd_pid, lift_ang_pid;
extern volatile uint32_t agv_stop_cnt;
extern float ext_k, lift_k, ext_dir, lift_dir, gim_zero, gim_backlash, gim_dir;

/* 阶跃测试 */
volatile uint8_t  dbg_step_on        = 0U;
volatile float    dbg_step_amp       = 0.0f;
volatile uint16_t dbg_step_period_ms = 2000U;
volatile uint8_t  dbg_step_phase     = 0U;
volatile uint32_t dbg_step_cnt       = 0U;
static float      s_step_base_x = 0.0f, s_step_base_y = 0.0f;
static uint8_t    s_step_prev = 0U;

/* ============================ 参数/遥测表 ============================ */
/* 系统量 holder(表项要变量地址; 值在 DbgLink_Update 里刷新) */
static float    s_sys_yaw    = 0.0f;
static float    s_sys_yawspd = 0.0f;
static uint32_t s_sys_tick   = 0U;
/* 电机 int16 字段的 float 镜像: 直接把 2 字节字段当 float 读会非对齐访问 -> HardFault */
static float    s_ext_spd = 0.0f, s_lift_spd = 0.0f;
static float    s_ext_cur = 0.0f, s_lift_cur = 0.0f;
/* CAN指令值用于核对PID输出；不是电调测得的实际电流。 */
extern int16_t RMESC_Current[CTRL_LIST_GROUP_COUNT][9];
static float s_ext_can_cur = 0.0f, s_lift_can_cur = 0.0f;
/* 底盘4轮: Out_Spd/Now_Speed 也是 int16, 同样必须镜像后再读(直读=垃圾≈0, 就是"轮速曲线全0/紫线"的原因) */
static float    s_wh_t[4] = {0.0f,0.0f,0.0f,0.0f}, s_wh_a[4] = {0.0f,0.0f,0.0f,0.0f};
static float lat_out[4], lat_can[4], lat_age;
static uint8_t manual_takeover;
static uint32_t lat_ms;
extern float Get_Gyro_Z_AngleSpeed(void);

/* 列: id, name, type, ptr, min, max, unit, rw, scope, desc */
#define F32RW(i,n,v,lo,hi,u,sc,d) { (i),(n),DBG_T_F32,(void*)&(v),(lo),(hi),(u),1U,(sc),(d) }
#define F32RO(i,n,v,u,sc,d)       { (i),(n),DBG_T_F32,(void*)&(v),0.0f,0.0f,(u),0U,(sc),(d) }
#define U8RW(i,n,v,lo,hi,u,sc,d)  { (i),(n),DBG_T_U8 ,(void*)&(v),(lo),(hi),(u),1U,(sc),(d) }
#define U8RO(i,n,v,u,sc,d)        { (i),(n),DBG_T_U8 ,(void*)&(v),0.0f,0.0f,(u),0U,(sc),(d) }
#define U32RO(i,n,v,u,sc,d)       { (i),(n),DBG_T_U32,(void*)&(v),0.0f,0.0f,(u),0U,(sc),(d) }

static uint8_t route_snapshot_version;
static uint8_t route_config_estimated;
const DbgItem g_dbg_tab[] =
{
#include "eye_debug_table.inc"
#include "mech_cal_debug_table.inc"
#include "route_debug_table.inc"
 F32RW(2500,"ring_shift_test_dx",ring_shift_test_dx,-2000,2000,"mm",'S',"面板23测试：场地DeltaX，上负下正"),
 F32RW(2501,"ring_shift_test_dy",ring_shift_test_dy,-2000,2000,"mm",'S',"面板23测试：场地DeltaY，左负右正"),
 U8RW(2502,"ring_shift_test_time",ring_shift_test_time,0,255,"0.1s",'S',"面板23测试：30为3秒，0使用默认速度"),
 U8RW(2503,"ring_shift_test_id",ring_shift_test_id,1,255,"",'S',"面板23请求号，同号同参数重发不重复移动"),
 U8RW(2504,"ring_shift_test_cmd",ring_shift_test_cmd,0,1,"",'S',"写1注入一次23业务请求，自动清0；仍受站点和定位校验"),
 U8RO(2505,"manual_send_state",manual_send_state,"",'S',"0无1入队2无粗移记录3无效命令4无启动编号5队列忙6启动被占用/停止拦截"),
 U32RO(2506,"manual_tx45_count",manual_tx45_count,"",'S',"面板手动45通知发送次数，不含屏幕按键"),
 U32RO(2507,"ring_shift_tx_count",ring_shift_tx_count,"",'S',"24粗移状态成功入发送队列次数"),
 /* 新视觉接口：2480～2497；串口帧中的boot_id/sequence仍为uint16。 */
 U8RO(2480,"mcu_heartbeat_state",mcu_heartbeat_state,"",'S',"0初始化1就绪2任务中3故障；不改变启动模式"),
 U32RO(2481,"mcu_boot_id",mcu_boot_id,"",'S',"本次启动编号，断电保存；任务复位不改变"),
 U32RO(2482,"mcu_heartbeat_sequence",mcu_heartbeat_sequence,"",'S',"下一帧心跳序号，65535后回0"),
 U8RO(2483,"mcu_boot_error",mcu_boot_error,"",'S',"1启动编号Flash登记失败，不发送无效心跳"),
 U32RO(2484,"mcu_heartbeat_tx_count",mcu_heartbeat_tx_count,"",'S',"本次上电心跳成功入发送队列次数"),
 U32RO(2485,"vision_tx_queue_drops",vision_tx_queue_drops,"",'S',"视觉完整帧发送队满次数"),
 U8RO(2486,"ring_shift_id",ring_shift_id,"",'S',"最近粗移请求号1至255，不是料盘槽号"),
 U8RO(2680,"ring_shift_wait_cause",ring_shift_wait_cause,"",'S',"0准备启动2等机构完成/收回4等新定位"),
 U32RO(2681,"ring_shift_wait_ms",ring_shift_wait_ms,"ms",'S',"当前或最近一次粗移排队时长，等待不超时失败"),
 U8RO(2487,"ring_shift_state",ring_shift_state,"",'S',"0无1已暂存等待2移动3完成5执行失败6取消；等待原因见2680"),
 U8RO(2488,"ring_shift_reason",ring_shift_reason,"",'S',"粗移原因码，见VISION_RING_SHIFT_PROTOCOL.md"),
 U8RO(2489,"ring_shift_zone",ring_shift_zone,"",'S',"3粗加工4暂存；地面环号不在此字段"),
 F32RO(2490,"ring_shift_target_x",ring_shift_target_x,"mm",'S',"接令后锁定的场地目标X，重复请求不累计"),
 F32RO(2491,"ring_shift_target_y",ring_shift_target_y,"mm",'S',"接令后锁定的场地目标Y，重复请求不累计"),
 F32RO(2492,"ring_shift_target_yaw",ring_shift_target_yaw,"deg",'S',"粗移开始时锁定的定位航向"),
 F32RW(2493,"ring_shift_speed",ring_shift_speed,1,100,"mm/s",'S',"time_ds为0时的粗移速度，默认80"),
 F32RW(2494,"ring_shift_vmax",ring_shift_vmax,1,200,"mm/s",'S',"粗移速度上限，默认100"),
 F32RW(2495,"ring_shift_max_mm",ring_shift_max_mm,1,2000,"mm",'S',"单次粗移距离上限，默认600"),
 F32RW(2496,"ring_shift_dead_mm",ring_shift_dead_mm,1,50,"mm",'S',"粗移到位误差，默认10；不改变视觉PID"),
 U32RO(2497,"ring_shift_queue_ms",ring_shift_queue_ms,"ms",'S',"旧参数兼容；忙时排队不再因等待超时失败"),
 U8RO(2498,"ring_shift_reject_id",ring_shift_reject_id,"",'S',"最近被拒绝的粗移请求号，不覆盖正在执行请求"),
 U8RO(2499,"ring_shift_reject_reason",ring_shift_reject_reason,"",'S',"最近拒绝原因；1区域2忙3参数7请求号冲突10未准备"),
 F32RW(2401,"nav_yaw_P",nav_yaw_P,0.1,30,"",'S',"跑点纠航向P，默认2；输出转为rad/s后限幅"),
 U8RO(2640,"nav_start_area",nav_start_area,"",'S',"当前启停区1或2，切换不清定位、不启动"),
 U8RW(2641,"nav_area_request",nav_area_request,1,2,"",'S',"选择待切换启停区，再写nav_area_cmd=1"),
 U8RW(2642,"nav_area_cmd",nav_area_cmd,0,1,"",'S',"写1申请停车切换，处理后自动清0"),
 U8RO(2643,"nav_area_result",nav_area_result,"",'S',"切换结果1成功2任务占用3区域号错误"),
 U32RO(2644,"nav_area_seq",nav_area_seq,"",'S',"启停区切换处理序号"),
 U8RO(2645,"nav_start_area_boot",nav_start_area_boot,"",'S',"上电默认启停区，写回源码后重烧生效"),
 U8RW(2632,"nav_turn_first",nav_turn_first,0,1,"",'S',"跑点1先转后走（默认），0边走边转；停车后切换"),
 U8RO(2633,"nav_turning",nav_turning,"",'S',"1正在起步前原地转向，0平移或空闲"),
 F32RW(2410,"nav_turn_dead",nav_turn_dead,0.2,5,"deg",'S',"主表起步和到站允许角差，默认1度"),
 F32RW(2411,"nav_turn_ff",nav_turn_ff,0,0.30,"rad/s",'S',"原地转向剩4度内且低于8度每秒的角速度下限，默认0.10，0关闭"),
 F32RW(2412,"nav_drive_mix",nav_drive_mix,0,1,"",'S',"主表直行加减速时纠航优先比例，默认0.50，0用原分配"),
 F32RO(2402,"nav_yaw_error",nav_yaw_error,"deg",'S',"跑点目标减定位yaw，归一到正负180度"),
 U8RW(2403,"field_warn_only",field_warn_only,0,1,"",'S',"旧字段，地图不参与控制"),
 U8RO(2404,"nav_stage",nav_stage,"",'S',"1正在走原料过渡点3/7，其余0"),
 U8RO(2405,"nav_conflict",nav_conflict,"",'S',"兼容旧版，固定0"),
 U8RO(2406,"nav_conflict_hit",nav_conflict_hit,"",'S',"兼容旧版，固定0"),
 F32RO(2407,"nav_command_x",nav_command_x,"",'S',"当前实际执行的小段目标x"),
 F32RO(2408,"nav_command_y",nav_command_y,"",'S',"当前实际执行的小段目标y"),
 F32RO(2409,"nav_command_yaw",nav_command_yaw,"",'S',"当前实际执行的小段目标yaw"),
 U8RO(2421,"dbg_transport_bt04",dbg_transport_bt04,"",'S',"1蓝牙115200，0USB460800；编译配置"),
 U32RO(2422,"dbg_tx_bytes",dbg_tx_bytes,"B",'S',"调试口实际发送字节数"),
 U32RO(2423,"dbg_tx_skipped",dbg_tx_skipped,"",'S',"调试发送队满或记录过大跳过次数"),
 U32RO(2424,"dbg_state_skipped",dbg_state_skipped,"",'S',"无线状态抽样合并条数"),
 U32RO(2425,"dbg_event_skipped",dbg_event_skipped,"",'S',"无线视觉记录抽样合并条数，原视觉接收不受影响"),
 U32RO(2426,"dbg_update_us",dbg_update_us,"us",'S',"本次调试任务CPU耗时，不等待UART"),
 U32RO(2427,"dbg_update_max_us",dbg_update_max_us,"us",'S',"调试任务最大CPU耗时"),
 U32RO(2428,"dbg_loop_gap_us",dbg_loop_gap_us,"us",'S',"主任务两次进入调试入口的间隔"),
 U32RO(2429,"dbg_loop_gap_max_us",dbg_loop_gap_max_us,"us",'S',"主任务入口最大间隔，含其它控制及调度时间"),
 U8RO(2420,"act_tray_next",act_tray_next,"",'S',"1料盘正在为下一件预转，不阻塞本件收尾"),
 U8RO(2398,"field_limit",field_limit,"",'S',"0正常2速度数值无效"),
 U8RO(2399,"nav_simple_version",nav_simple_version,"",'S',"2按实际顺序统一11个跑点"),
 U8RO(2400,"field_center_mode",field_center_mode,"",'S',"旧地图存档格式"),
 U8RO(2397,"mis_search_state",mis_search_state,"",'S',"原料搜索0空闲1移动2到位3超时4拒绝5定位过期"),
 U8RW(2396,"mis_skip_vision",mis_skip_vision,0,1,"",'S',"1跳过站点视觉/机械作业，手动逐点；0恢复视觉流程"),
 U8RO(2393,"route_snapshot_version",route_snapshot_version,"",'S',"整套路线快照N协议版本"),
 F32RW(2394,"field_edge_tolerance_mm",field_edge_tolerance_mm,0,10,"mm",'S',"旧地图存档值，不参与控制"),
 U8RO(2395,"route_config_estimated",route_config_estimated,"",'S',"1默认路线含估算值，仍需现场核对"),
 F32RW(2380,"base_rel_dx",base_rel_dx,-5000,5000,"mm",'S',"底盘单测：场地X相对位移；零航向向车后正"),
 F32RW(2381,"base_rel_dy",base_rel_dy,-5000,5000,"mm",'S',"底盘单测：场地Y相对位移；零航向向车右正"),
 F32RW(2382,"base_rel_dyaw",base_rel_dyaw,-180,180,"deg",'S',"底盘单测：相对转角，沿定位yaw正方向"),
 F32RW(2383,"base_rel_speed",base_rel_speed,0.1f,3.402823466e38f,"mm/s",'S',"底盘单测平移限速，默认50"),
 F32RW(2384,"base_rel_turn_speed",base_rel_turn_speed,0.01f,1.5f,"rad/s",'S',"底盘单测转向限速，默认0.4"),
 F32RW(2385,"base_rel_timeout_s",base_rel_timeout_s,1,120,"s",'S',"底盘单测超时自动停车，默认20秒"),
 U8RW(2386,"base_rel_unmapped",base_rel_unmapped,0,1,"",'S',"旧字段，相对移动无需地图"),
 U8RW(2387,"base_rel_cmd",base_rel_cmd,0,2,"",'S',"1锁定当前位姿加增量启动，2取消本单测；自动清0"),
 U8RO(2388,"base_rel_state",base_rel_state,"",'S',"0待命1运行2完成3取消4任务占用5定位过期6目标无效7参数8超时9停止"),
 U8RO(2389,"base_rel_active",base_rel_active,"",'S',"相对移动单测正在占用底盘"),
 F32RO(2390,"base_rel_target_x",base_rel_target_x,"mm",'S',"本次锁定的场地目标X"),
 F32RO(2391,"base_rel_target_y",base_rel_target_y,"mm",'S',"本次锁定的场地目标Y"),
 F32RO(2392,"base_rel_target_yaw",base_rel_target_yaw,"deg",'S',"本次锁定的目标航向"),

 U32RO(2350,"dbg_rx_bytes",dbg_rx_bytes,"",'S',"调试口实际收到的字节数，发送P时应增加"),
 U32RO(2351,"dbg_rx_lines",dbg_rx_lines,"",'S',"调试口收到的完整命令行数"),
 U32RO(2352,"dbg_rx_drops",dbg_rx_drops,"",'S',"接收队列满或命令行超长丢弃数"),
 U32RO(2353,"dbg_rx_errors",dbg_rx_errors,"",'S',"调试口溢出/帧/噪声错误次数"),
 U32RO(2354,"dbg_loop_count",dbg_loop_count,"",'S',"主循环累计次数，未握手也在DL诊断行回传"),
 U32RO(2355,"dbg_ping_count",dbg_ping_count,"",'S',"主循环已处理的P次数，每次均发送ACK"),
 F32RO(2370,"ext.can_current",s_ext_can_cur,"指令值",'M',"伸缩CAN组帧电流指令，非电调实测"),
 F32RO(2371,"lift.can_current",s_lift_can_cur,"指令值",'M',"升降CAN组帧电流指令，非电调实测"),
 U8RW(2250,"field_reverse_x",field_reverse_x,0,1,"",'S',"反转X显示与运动；改后旧采点全部失效"),
 U8RW(2251,"field_reverse_y",field_reverse_y,0,1,"",'S',"反转Y显示与运动；改后旧采点全部失效"),
 U8RW(2200,"test_send_resp",test_send_resp,0,6,"",'S',"1发39，3发43，4启动全流程并发45，5已停用25，6重发24；自动清0"),
 U32RO(2201,"manual_tx39_count",manual_tx39_count,"",'S',"手动39次数"),
 U32RO(2202,"manual_tx43_count",manual_tx43_count,"",'S',"手动43次数"),
 U8RW(2203,"nav_edit_kind",nav_edit_kind,0,0,"",'S',"仅0目标，旧转向点已取消"),
 U8RW(2204,"nav_edit_order",nav_edit_order,0,1,"",'S',"0先X后Y，1先Y后X"),
 U8RW(2205,"nav_edit_ready",nav_edit_ready,0,1,"",'S',"0目标停用，1目标启用"),
 U8RO(2206,"nav_edit_result",nav_edit_result,"",'S',"1成功2忙3参数错误4定位过期"),
 U32RO(2207,"nav_edit_seq",nav_edit_seq,"",'S',"跑点编辑命令完成序号"),
 U8RW(2208,"field_edit_index",field_edit_index,1,5,"",'S',"1外边界2左上3右上4左下5右下"),
 U8RW(2209,"field_edit_cmd",field_edit_cmd,0,3,"",'S',"1读取2应用实测边界"),
 U8RW(2210,"field_edit_ready",field_edit_ready,0,1,"",'S',"1中心安全线启用；默认是规则估算"),
 F32RW(2211,"field_edit_x_min",field_edit_x_min,-50000,50000,"",'S',"实测边界X最小mm"),
 F32RW(2212,"field_edit_x_max",field_edit_x_max,-50000,50000,"",'S',"实测边界X最大mm"),
 F32RW(2213,"field_edit_y_min",field_edit_y_min,-50000,50000,"",'S',"实测边界Y最小mm"),
 F32RW(2214,"field_edit_y_max",field_edit_y_max,-50000,50000,"",'S',"实测边界Y最大mm"),
 U8RO(2215,"field_edit_result",field_edit_result,"",'S',"地图编辑1成功2忙3参数错误"),
 U32RO(2216,"field_edit_seq",field_edit_seq,"",'S',"地图编辑命令完成序号"),
 F32RW(2217,"field_body_length_mm",field_body_length_mm,1,1000,"",'S',"旧文件兼容，中心线算法不读取车长"),
 F32RW(2218,"field_body_width_mm",field_body_width_mm,1,1000,"",'S',"旧文件兼容，中心线算法不读取车宽"),
 F32RW(2219,"field_margin_mm",field_margin_mm,0,200,"",'S',"旧文件兼容，中心线算法不再次扩禁区"),
 F32RW(2220,"field_edge_margin_mm",field_edge_margin_mm,0,200,"",'S',"旧文件兼容，中心线算法不再扣外框"),
 F32RW(2221,"field_lookahead_s",field_lookahead_s,0.05,2,"",'S',"运动前瞻秒，包含控制与停车余量"),
 U8RW(2222,"field_axes_confirmed",field_axes_confirmed,0,1,"",'S',"实测向上X减、向右Y增后确认"),
 U8RW(2223,"field_guard_enabled",field_guard_enabled,0,1,"",'S',"旧字段，地图拦截已停用"),
 U8RO(2224,"field_fault",field_fault,"",'S',"2参数无效6轴改变重采"),
 U8RO(2225,"field_hit",field_hit,"",'S',"6数值无效"),
 U8RW(2226,"field_clear_fault",field_clear_fault,0,1,"",'S',"清场地故障，不会自动启动运动"),
 U8RO(2227,"nav_phase",nav_phase,"",'S',"1第一轴2第二轴3复核XY和航向4到位"),
 U8RO(2228,"nav_axis",nav_axis,"",'S',"0第一轴1第二轴"),
 U8RO(2229,"nav_fault",nav_fault,"",'S',"1点未启用4参数错误"),
 F32RW(2230,"grab_sp_P",grab_sp_P,0,2000,"",'G',"抓取逼近四轮速度环P"),
 F32RW(2231,"grab_sp_I",grab_sp_I,0,200,"",'G',"抓取逼近四轮速度环I"),
 F32RW(2232,"grab_sp_D",grab_sp_D,0,500,"",'G',"抓取逼近四轮速度环D"),
 F32RW(2233,"grab_yaw_P",grab_yaw_P,0,100,"",'G',"抓取全场定位锁0度航向P"),
 F32RW(2234,"grab_yaw_I",grab_yaw_I,0,100,"",'G',"抓取全场定位锁0度航向I"),
 F32RW(2235,"grab_yaw_D",grab_yaw_D,0,100,"",'G',"抓取全场定位锁0度航向D"),
 F32RW(2236,"grab_yaw_dead",grab_yaw_dead,0,10,"",'G',"抓取航向死区度"),
 F32RW(2237,"grab_yaw_max",grab_yaw_max,0.01,3,"",'G',"抓取转速上限rad每秒"),
 F32RW(2650,"grab_claw_open",grab_claw_open,0,180,"deg",'G',"抓取Case1准备张爪，默认30度"),
 F32RW(2651,"grab_claw_close",grab_claw_close,0,180,"deg",'G',"抓取：夹紧5度，独立参数"),
 F32RW(2652,"grab_claw_release",grab_claw_release,0,180,"deg",'G',"抓取：放料张爪80度，独立参数"),
 F32RW(2653,"place_claw_open",place_claw_open,0,180,"deg",'P',"放置Case3：空爪默认张80度，与云台转向料盘并行"),
 F32RW(2654,"place_claw_close",place_claw_close,0,180,"deg",'P',"放置：夹紧5度，独立参数"),
 F32RW(2655,"place_claw_release",place_claw_release,0,180,"deg",'P',"放置：放料张爪80度，独立参数"),
 F32RW(2656,"stack_claw_open",stack_claw_open,0,180,"deg",'P',"码垛Case3：空爪默认张80度，与云台转向料盘并行"),
 F32RW(2657,"stack_claw_close",stack_claw_close,0,180,"deg",'P',"码垛：夹紧5度，独立参数"),
 F32RW(2658,"stack_claw_release",stack_claw_release,0,180,"deg",'P',"码垛：放料张爪80度，独立参数"),
 F32RW(2659,"back_claw_open",back_claw_open,0,180,"deg",'B',"抓回：取物前张爪30度，独立参数"),
 F32RW(2660,"back_claw_close",back_claw_close,0,180,"deg",'B',"抓回：夹紧5度，独立参数"),
 F32RW(2661,"back_claw_release",back_claw_release,0,180,"deg",'B',"抓回：放料张爪80度，独立参数"),
 F32RW(2664,"stack_pick_gim",stack_pick_gim,0,270,"deg",'P',"码垛Case3独立云台取料角"),
 F32RW(2665,"stack_place_gim",stack_place_gim,0,270,"deg",'P',"码垛Case7独立云台放料角"),
 F32RW(2666,"back_place_gim",back_place_gim,0,270,"deg",'B',"抓回Case8独立云台回盘角"),
 F32RW(2667,"back_home_gim",back_home_gim,0,270,"deg",'B',"抓回Case14独立云台返回角"),
 F32RW(2684,"claw_servo_scale",claw_servo_scale,0.1,5,"x",'M',"旧夹爪倍率；当前直接下发角度不使用"),
 F32RW(2662,"gimbal_servo_scale",gimbal_servo_scale,0.1,3.402823466e38f,"x",'M',"旧PWM云台倍率；当前RM2006不使用"),
 F32RW(2682,"gimbal_soft_wait_ms",gimbal_soft_wait_ms,0,2000,"ms",'M',"四动作共用，云台软件角到位后补等，默认650ms"),
 F32RO(2630,"grab_gimbal_wait_ms",gimbal_soft_wait_ms,"ms",'G',"旧参数名，统一修改gimbal_soft_wait_ms"),
 F32RW(2238,"grab_servo_scale",grab_servo_scale,0.1,5,"",'G',"抓取料盘倍率，默认1.5"),
 U32RO(2239,"act_elapsed_ms",act_elapsed_ms,"",'S',"当前或最近单件动作耗时ms"),
 U8RW(2240,"mis_debug_grabback",mis_debug_grabback,0,1,"",'S',"粗加工调试直接从抓回阶段开始"),
 U8RW(2241,"mis_debug_visual_start",mis_debug_visual_start,0,1,"",'S',"写1启动所选动作三件，每件等视觉ID，完成三槽后停止"),
 U8RO(2242,"field_local_debug",field_local_debug,"",'S',"旧字段，地图不参与控制"),

 U8RW(2102,"dbg_skip_align",dbg_skip_align,0,1,"",'S',"仅台架:1跳过视觉逼近,0正常视觉"),
 U8RO(2100,"mis_qr_valid",mis_qr_valid,"",'S',"任务码已解析且有效"),
 U32RO(2101,"mis_qr_rx_count",mis_qr_rx_count,"",'S',"有效任务码接收次数"),
 U8RW(2000,"mis_next",mis_next,0,1,"",'S',"下一跑点:写1执行,到点停下"),
 U8RW(2001,"mis_reset",mis_reset,0,1,"",'S',"从头重置流程,不清物理定位"),
 U8RW(2002,"mis_stop",mis_stop,0,1,"",'S',"停止流程:解除请用重置或重新选择站"),
 U8RW(2003,"mis_auto_nav",mis_auto_nav,0,1,"",'S',"0手动逐点,1自动串点"),
 U8RW(2004,"mis_debug_station",mis_debug_station,0,8,"",'S',"调试站:1扫码2原料1 3粗1 4暂1 5原料2 6粗2 7码垛 8起点"),
 U8RW(2005,"mis_debug_enter",mis_debug_enter,0,2,"",'S',"1按路线进入所选站,2原地开放该站视觉"),
 U8RW(2006,"mis_debug_action",mis_debug_action,0,4,"",'S',"三件调试:1抓取2放置3码垛4抓回"),
 U8RO(2007,"mis_debug_slot",mis_debug_slot,"",'S',"旧选槽项已停用，统一使用视觉ID"),
 U8RW(2008,"mis_debug_start",mis_debug_start,0,1,"",'S',"旧启动入口:写1同样启动视觉三件调试"),
 U8RW(2009,"nav_edit_point",nav_edit_point,1,11,"",'S',"1～11按行驶顺序；点3和7为原料过渡"),
 U8RW(2010,"nav_edit_cmd",nav_edit_cmd,0,5,"",'S',"1读2应用3采当前定位4取消实测确认"),
 F32RW(2011,"nav_edit_x",nav_edit_x,-50000,50000,"",'S',"编辑跑点X"),
 F32RW(2012,"nav_edit_y",nav_edit_y,-50000,50000,"",'S',"编辑跑点Y"),
 F32RW(2013,"nav_edit_yaw",nav_edit_yaw,-50000,50000,"",'S',"编辑跑点航向"),
 F32RW(2014,"mis_nav_speed",mis_nav_speed,0.1f,3.402823466e38f,"mm/s",'S',"跑点平移限速，默认200"),
 F32RW(2015,"mis_nav_turn_speed",mis_nav_turn_speed,0,3.402823466e38f,"rad/s",'S',"跑点转向限速，默认2.0（约115度/秒），0使用航向P输出"),
 U8RO(2016,"mis_station",mis_station,"",'S',"本站1..8"),
 U8RO(2017,"mis_batch",mis_batch,"",'S',"批次1/2"),
 U8RO(2018,"mis_phase",mis_phase,"",'S',"0等导航1跑点2视觉3结束4停止"),
 U8RO(2019,"mis_zone",mis_zone,"",'S',"本站区域号0..4"),
 U8RO(2020,"mis_allowed",mis_allowed,"",'S',"本站动作1抓2放3码4回"),
 U8RO(2021,"mis_count",mis_count,"",'S',"本站已完成单件数"),
 U8RO(2022,"mis_wait",mis_wait,"",'S',"等待原因:见调试说明"),
 U8RO(2023,"mis_pending_station",mis_pending_station,"",'S',"收到但待收尾的下一站"),
 U8RO(2024,"mis_rx_code",mis_rx_code,"",'S',"最近收到的功能码(十进制)"),
 U8RO(2025,"mis_rx_zone",mis_rx_zone,"",'S',"最近收到的区域号"),
 U8RO(2026,"mis_rx_slot",mis_rx_slot,"",'S',"最近视觉帧ID"),
 U8RO(2027,"mis_nav_point",mis_nav_point,"",'S',"正在或等待的跑点1～11"),
 U8RO(2028,"mis_nav_running",mis_nav_running,"",'S',"当前点执行中"),
 U8RO(2029,"act_kind",act_kind,"",'S',"当前动作1抓2放3码4回"),
 U8RO(2030,"act_slot",act_slot,"",'S',"本轮锁定车上槽位"),
 U8RO(2031,"act_step",act_step,"",'S',"本轮步骤"),
 U8RO(2032,"act_wait",act_wait,"",'S',"逼近后取料/回盘前等待料盘，不阻止初始逼近"),
 U32RO(2033,"mis_rx_count",mis_rx_count,"",'S',"已处理视觉/命令帧数"),
 U32RO(2034,"mis_nav_rx_count",mis_nav_rx_count,"",'S',"收到导航帧数"),
 U32RO(2035,"mis_nav_accept_count",mis_nav_accept_count,"",'S',"接受不同站导航数"),
 U32RO(2036,"mis_duplicate_count",mis_duplicate_count,"",'S',"忽略重复导航数"),
 U32RO(2037,"mis_reject_count",mis_reject_count,"",'S',"忽略或拒绝请求数"),
 U32RO(2038,"mis_tx39_count",mis_tx39_count,"",'S',"已发送导航到位次数"),
 U32RO(2039,"mis_vision_age_ms",mis_vision_age_ms,"",'S',"视觉帧龄ms"),
 U32RO(2040,"mis_loc_age_ms",mis_loc_age_ms,"",'S',"全场定位帧龄ms"),
 /* 最近一次跑点定位断流，记录保存在RAM。 */
 U8RO(2700,"loc_recovery_state",action_recovery.state,"",'S',"0正常1等新定位2校验恢复帧3停车待核查"),
 U8RO(2701,"loc_recovery_result",action_recovery.result,"",'S',"0等待1沿用原坐标2按归零对齐3位姿异常"),
 U32RO(2702,"loc_recovery_count",action_recovery.count,"",'S',"普通跑点定位断流次数"),
 U8RO(2703,"loc_lost_point",action_recovery.point,"",'S',"断流时跑点号"),
 U8RO(2704,"loc_lost_phase",action_recovery.nav_phase,"",'S',"断流时导航阶段，5先转向，3到位复核"),
 U8RO(2705,"loc_lost_axis",action_recovery.nav_axis,"",'S',"断流时路段：0第一轴1第二轴"),
 U8RO(2706,"loc_lost_stage",action_recovery.nav_stage,"",'S',"断流时是否正在原料出发过渡点"),
 U32RO(2707,"loc_gap_ms",action_recovery.gap_ms,"ms",'S',"最后有效帧至恢复确认序列第一帧的间隔"),
 F32RO(2708,"loc_lost_x",action_recovery.lost.x,"mm",'S',"断流前的车体中心场地X"),
 F32RO(2709,"loc_lost_y",action_recovery.lost.y,"mm",'S',"断流前的车体中心场地Y"),
 F32RO(2710,"loc_lost_yaw",action_recovery.lost.yaw,"deg",'S',"断流前的场地航向"),
 F32RO(2711,"loc_received_x",action_recovery.received.x,"mm",'S',"恢复帧车体中心X，续接前"),
 F32RO(2712,"loc_received_y",action_recovery.received.y,"mm",'S',"恢复帧车体中心Y，续接前"),
 F32RO(2713,"loc_received_yaw",action_recovery.received.yaw,"deg",'S',"恢复帧航向，续接前"),
 F32RO(2714,"loc_resumed_x",action_recovery.resumed.x,"mm",'S',"放行续跑的车体中心场地X"),
 F32RO(2715,"loc_resumed_y",action_recovery.resumed.y,"mm",'S',"放行续跑的车体中心场地Y"),
 F32RO(2716,"loc_resumed_yaw",action_recovery.resumed.yaw,"deg",'S',"放行续跑的场地航向"),
 U8RW(2717,"loc_recovery_clear",action_recovery_clear,0,1,"",'S',"H停住后重建Action原点，写1清续接变换和停车待核查状态"),
 U32RO(2041,"act_done_count",act_done_count,"",'S',"机构收尾完成次数"),
 U32RO(2042,"act_tx43_count",act_tx43_count,"",'S',"实际发送43次数"),
 U32RO(2043,"vision_rx_queue_drops",vision_rx_queue_drops,"",'S',"视觉接收队列满丢帧数"),
 F32RO(2044,"mis_rx_x",mis_rx_x,"",'S',"最近视觉X"),
 F32RO(2045,"mis_rx_y",mis_rx_y,"",'S',"最近视觉Y"),
 F32RO(2046,"mis_rx_yaw",mis_rx_yaw,"",'S',"最近视觉偏航"),
 F32RO(2047,"mis_target_x",mis_target_x,"",'S',"当前跑点目标X"),
 F32RO(2048,"mis_target_y",mis_target_y,"",'S',"当前跑点目标Y"),
 F32RO(2049,"mis_target_yaw",mis_target_yaw,"",'S',"当前跑点目标航向"),
 /* 放置/抓回独立逼近参数；初值保持原速度环和P逼近控制。 */
 F32RW(2430,"place_tx",place_tx,-300,300,"mm",'P',"放置0x31目标X，相机系毫米；默认0保持原行为"),
 F32RW(2431,"place_ty",place_ty,-300,300,"mm",'P',"放置0x31目标Y，相机系毫米；默认0保持原行为"),
 F32RW(2300,"place_sp_P",place_sp_P,0,2000,"",'P',"放置逼近专用四轮速度环P"),
 F32RW(2301,"place_sp_I",place_sp_I,0,200,"",'P',"放置逼近专用四轮速度环I"),
 F32RW(2302,"place_sp_D",place_sp_D,0,500,"",'P',"放置逼近专用四轮速度环D"),
 F32RW(2303,"place_xy_I",place_xy_I,0,100,"",'P',"放置XY外环I，默认0"),
 F32RW(2304,"place_xy_D",place_xy_D,0,100,"",'P',"放置XY外环D，默认0"),
 F32RW(2305,"place_yaw_P",place_yaw_P,0,100,"",'P',"放置视觉相对yaw外环P"),
 F32RW(2306,"place_yaw_I",place_yaw_I,0,100,"",'P',"放置视觉相对yaw外环I"),
 F32RW(2307,"place_yaw_D",place_yaw_D,0,100,"",'P',"放置视觉相对yaw外环D"),
 F32RW(2308,"place_yaw_dead",place_yaw_dead,0,10,"deg",'P',"放置视觉相对yaw到位死区"),
 F32RW(2309,"place_yaw_max",place_yaw_max,0.01,3,"rad/s",'P',"放置视觉yaw转速上限"),
 F32RW(2310,"place_yaw_limit",place_yaw_limit,0,180,"deg",'P',"放置视觉yaw有效范围，超出用全场定位锁航向"),
 F32RW(2311,"place_yaw_dir",place_yaw_dir,-1,1,"",'P',"放置视觉yaw方向，反向改符号"),
 F32RW(2312,"back_sp_P",back_sp_P,0,2000,"",'G',"抓回逼近专用四轮速度环P"),
 F32RW(2313,"back_sp_I",back_sp_I,0,200,"",'G',"抓回逼近专用四轮速度环I"),
 F32RW(2314,"back_sp_D",back_sp_D,0,500,"",'G',"抓回逼近专用四轮速度环D"),
 F32RW(2315,"back_xy_P",back_xy_P,0,100,"1/s",'G',"抓回XY外环P：毫米误差转速度"),
 F32RW(2316,"back_xy_I",back_xy_I,0,100,"",'G',"抓回XY外环I，默认0"),
 F32RW(2317,"back_xy_D",back_xy_D,0,100,"",'G',"抓回XY外环D，默认0"),
 F32RW(2318,"back_vmax",back_vmax,0,300,"mm/s",'G',"抓回XY每轴速度上限"),
 F32RW(2319,"back_yaw_P",back_yaw_P,0,100,"",'G',"抓回视觉相对yaw外环P"),
 F32RW(2320,"back_yaw_I",back_yaw_I,0,100,"",'G',"抓回视觉相对yaw外环I"),
 F32RW(2321,"back_yaw_D",back_yaw_D,0,100,"",'G',"抓回视觉相对yaw外环D"),
 F32RW(2322,"back_yaw_max",back_yaw_max,0.01,3,"rad/s",'G',"抓回视觉yaw转速上限"),
 F32RW(2323,"back_yaw_limit",back_yaw_limit,0,180,"deg",'G',"抓回视觉yaw有效范围，超出用全场定位锁航向"),
 F32RW(2324,"back_yaw_dir",back_yaw_dir,-1,1,"",'G',"抓回视觉yaw方向，反向改符号"),
 /* A 底盘视觉伺服 */
 F32RW(DBG_SERVO_KP,   "servo_kp",   servo_kp,    0,100, "",   'B',"底盘伺服P增益(mm->mm/s)"),
 F32RW(DBG_SERVO_KSQRT,"servo_ksqrt",servo_k_sqrt,0,100, "",   'B',"开方模式系数(servo_mode=1)"),
 F32RW(DBG_SERVO_KI,   "servo_ki",   servo_ki,    0,10,  "",   'B',"底盘伺服I(消稳态,要很小)"),
 F32RW(DBG_SERVO_KD,   "servo_kd",   servo_kd,    0,10,  "",   'B',"底盘伺服D(抑超调)"),
 F32RW(DBG_SERVO_ISUM, "servo_isum", servo_isum,  0,100, "mm", 'B',"积分分离阈值(mm)"),
 F32RW(DBG_SERVO_VMAX, "servo_vmax", servo_vmax,  0,300, "mm/s",'B',"最高速度"),
 F32RW(DBG_SERVO_DEAD, "servo_dead", servo_dead,  0,50,  "mm", 'B',"到位死区(抓取逼近)"),
 F32RW(DBG_SERVO_TX,   "servo_target_x", servo_target_x, -300,300,"mm",'B',"伺服目标X(相机系)"),
 F32RW(DBG_SERVO_TY,   "servo_target_y", servo_target_y, -300,300,"mm",'B',"伺服目标Y(相机系)"),
 F32RW(DBG_SERVO_DIRX, "servo_dir_x", servo_dir_x, -1,1, "",   'B',"X方向符号(反了改-1)"),
 F32RW(DBG_SERVO_DIRY, "servo_dir_y", servo_dir_y, -1,1, "",   'B',"Y方向符号(反了改-1)"),
 F32RW(DBG_SERVO_HOLDYAW,"servo_hold_yaw", servo_hold_yaw, -180,180,"deg",'B',"视觉yaw无效时保持的全场定位航向(度)"),
 U8RW(DBG_SERVO_MODE,  "servo_mode", servo_mode,  0,2, "",     'B',"0=纯P 1=开方 2=位置式PID"),
 U8RW(DBG_SERVO_STABLE,"servo_stable", servo_stable,1,50,"帧", 'B',"连续稳定帧数才判到位"),
 F32RW(DBG_RING_GAIN,  "place_xy_P", place_xy_P, 0,20,"",  'P',"圆环逼近增益"),
 F32RW(DBG_RING_VMAX,  "place_vmax", place_vmax, 0,100,"mm/s",'P',"圆环逼近限速"),
 F32RW(DBG_RING_DEAD,  "ring_sv_dead", ring_sv_dead, 0,50,"mm",'P',"圆环逼近死区(放置case1)"),
 U8RW(DBG_RING_STABLE, "ring_sv_stable", ring_sv_stable,1,50,"帧",'P',"放置连续到位的新0x31帧数，同一帧重复读取不累计"),
 F32RW(DBG_RING_DIRX,  "ring_dir_x", ring_dir_x, -1,1,"",     'P',"圆环X符号"),
 F32RW(DBG_RING_DIRY,  "ring_dir_y", ring_dir_y, -1,1,"",     'P',"圆环Y符号"),
 /* B 底盘伺服观测 */
 F32RO(DBG_SDBG_DIST,  "servo_dbg_dist", servo_dbg_dist,"mm",'B',"最近误差(mm)"),
 F32RO(DBG_SDBG_VX,    "servo_dbg_vx",   servo_dbg_vx,  "mm/s",'B',"最近下发vx"),
 F32RO(DBG_SDBG_VY,    "servo_dbg_vy",   servo_dbg_vy,  "mm/s",'B',"最近下发vy"),
 U8RO (DBG_SDBG_STATE, "servo_dbg_state",servo_dbg_state,"", 'B',"0驱动1无帧2等航向3对准等稳定4槽号不符5过期"),
 U32RO(DBG_SDBG_CALLS, "servo_dbg_calls",servo_dbg_calls,"", 'B',"伺服被调用次数"),
 /* C 机构PID */
 F32RW(DBG_EASP,"ext_spd_P", ext_spd_pid.P, -2000,2000,"",'M',"伸缩速度环P"),
 F32RW(DBG_EASI,"ext_spd_I", ext_spd_pid.I, -200,200,  "",'M',"伸缩速度环I"),
 F32RW(DBG_EASD,"ext_spd_D", ext_spd_pid.D, -500,500,  "",'M',"伸缩速度环D"),
 F32RW(DBG_EAAP,"ext_ang_P", ext_ang_pid.P, -2000,2000,"",'M',"伸缩角度环P"),
 F32RW(DBG_EAAI,"ext_ang_I", ext_ang_pid.I, -200,200,  "",'M',"伸缩角度环I"),
 F32RW(DBG_EAAD,"ext_ang_D", ext_ang_pid.D, -500,500,  "",'M',"伸缩角度环D"),
 F32RW(DBG_ELSP,"lift_spd_P",lift_spd_pid.P,-2000,2000,"",'M',"升降速度环P"),
 F32RW(DBG_ELSI,"lift_spd_I",lift_spd_pid.I,-200,200,  "",'M',"升降速度环I"),
 F32RW(DBG_ELSD,"lift_spd_D",lift_spd_pid.D,-500,500,  "",'M',"升降速度环D"),
 F32RW(DBG_ELAP,"lift_ang_P",lift_ang_pid.P,-2000,2000,"",'M',"升降角度环P"),
 F32RW(DBG_ELAI,"lift_ang_I",lift_ang_pid.I,-200,200,  "",'M',"升降角度环I"),
 F32RW(DBG_ELAD,"lift_ang_D",lift_ang_pid.D,-500,500,  "",'M',"升降角度环D"),
 F32RW(DBG_EASO,"ext_spd_LimitOut",  ext_spd_pid.Limit_Output,  0,20000,"",'M',"伸缩速度环电流上限"),
 F32RW(DBG_EAAO,"ext_ang_LimitOut",  ext_ang_pid.Limit_Output,  0,20000,"rpm",'M',"伸缩角度环速度上限"),
 F32RW(DBG_ELSO,"lift_spd_LimitOut", lift_spd_pid.Limit_Output, 0,20000,"",'M',"升降速度环电流上限"),
 F32RW(DBG_ELAO,"lift_ang_LimitOut", lift_ang_pid.Limit_Output, 0,20000,"rpm",'M',"升降角度环速度上限"),
 /* D 机构标定/阈值 */
 F32RW(DBG_EXT_K,"ext_k",ext_k,-100,100,"mm/deg",'M',"伸缩 mm/转子度"),
 F32RW(DBG_LIFT_K,"lift_k",lift_k,-100,100,"mm/deg",'M',"升降 mm/转子度"),
 F32RW(DBG_EXT_DIR,"ext_dir",ext_dir,-1,1,"",'M',"伸缩方向"),
 F32RW(DBG_LIFT_DIR,"lift_dir",lift_dir,-1,1,"",'M',"升降方向"),
 F32RW(DBG_GIM_ZERO,"gim_zero",gim_zero,-180,180,"deg",'M',"云台零点补偿"),
 F32RW(DBG_GIM_BACK,"gim_backlash",gim_backlash,0,20,"deg",'M',"云台回差补偿"),
 F32RW(DBG_GIM_DIR,"gim_dir",gim_dir,-1,1,"",'M',"云台方向"),
 F32RW(DBG_DBG_ERR,"dbg_err",dbg_err,0,200,"转子度",'B',"机构到位允许误差"),
 F32RW(DBG_OPEN,"dbg_open",dbg_open,0,180,"deg",'G',"夹爪张开角"),
 F32RW(DBG_CLOSE,"dbg_close",dbg_close,0,180,"deg",'G',"夹爪闭合角"),
 /* E 抓取参数 */
 F32RW(DBG_G_EXT,"grab_ext_mm",grab_ext_mm,0,300,"mm",'G',"抓取:伸缩伸出"),
 F32RW(DBG_G_DOWN,"grab_down_mm",grab_down_mm,0,300,"mm",'G',"抓取:升降下降"),
 F32RW(DBG_G_PLACE_GIM,"grab_place_gim",grab_place_gim,0,270,"deg",'G',"抓取:放置时云台角(对料盘)"),
 F32RW(DBG_G_HOME_GIM,"grab_home_gim",grab_home_gim,0,270,"deg",'G',"抓取:正对原料及回位云台角"),
 F32RW(DBG_G_PICK_GIM,"grab_pick_gim",grab_pick_gim,0,270,"deg",'G',"旧调试兼容，四状态机不读取；请调grab_place_gim"),
 F32RW(DBG_G_EXTPOS,"grab_ext_pos_mm",grab_ext_pos_mm,0,300,"mm",'G',"抓取:伸缩收回绝对位"),
 F32RW(DBG_G_LIFTTOP,"grab_lift_top",grab_lift_top,-300,0,"mm",'G',"抓取:升降最高绝对位"),
 F32RW(DBG_G_LIFTPOS,"grab_lift_pos_mm",grab_lift_pos_mm,-300,0,"mm",'G',"抓取:升降降到绝对位"),
 F32RW(DBG_CLAW_DLY,"claw_open_delay_ms",claw_open_delay_ms,0,2000,"ms",'B',"夹爪张开软延时"),
 F32RW(DBG_TRAY1,"tray_id1_deg",tray_id1_deg,0,270,"deg",'B',"料盘1号位"),
 F32RW(DBG_TRAY2,"tray_id2_deg",tray_id2_deg,0,270,"deg",'B',"料盘2号位"),
 F32RW(DBG_TRAY3,"tray_id3_deg",tray_id3_deg,0,270,"deg",'B',"料盘3号位"),
 U8RW (DBG_G3_REP,"g3_resp_repeat",g3_resp_repeat,1,50,"",'G',"抓完0x43连发帧数"),
 F32RW(DBG_ALIGN,"grab_align_mm",grab_align_mm,0,100,"mm",'G',"0x42抓前对齐门(当前未用)"),
 U8RO(DBG_C42TGT,"cmd42_target",cmd42_target,"",'E',"旧0x42去向已停用，0x42不启动动作"),
 U8RO(DBG_AUTO,"auto_grab",auto_grab,"",'E',"旧自动开关已停用，使用三件调试入口"),
 /* F 放置参数 */
 F32RW(DBG_P_LIFTTOP,"place_lift_top",place_lift_top,-300,300,"mm",'P',"放置:升降最高位"),
 F32RW(DBG_P_PICKEXT,"place_pick_ext_mm",place_pick_ext_mm,0,300,"mm",'P',"放置:取料伸出"),
 F32RW(DBG_P_PICKDOWN,"place_pick_down_mm",place_pick_down_mm,0,300,"mm",'P',"放置:取料下降"),
 F32RW(2631,"stack_ext_mm",stack_ext_mm,0,450,"mm",'P',"码垛Case8独立绝对伸出位置，按现场参数填写"),
 F32RW(DBG_P_EXT,"place_ext_mm",place_ext_mm,0,450,"mm",'P',"放置:放到环的绝对伸出(从零位算)"),
 F32RW(DBG_P_DOWN,"place_down_mm",place_down_mm,0,300,"mm",'P',"放置:放到环的下降"),
 F32RW(DBG_P_PICKGIM,"place_pick_gim",place_pick_gim,0,270,"deg",'P',"放置:取料云台角"),
 F32RW(DBG_P_PLACEGIM,"place_place_gim",place_place_gim,0,270,"deg",'P',"放置:放置云台角"),
 /* G 状态机/诊断 */
 U8RO(DBG_S_GRAB,"grab_test",grab_test,"",'E',"抓取当前步号，只读；启动用grab3_test或三件调试入口"),
 U8RO(DBG_S_G3,"g3_st",g3_st,"",'E',"旧轮次项已停用，完成件数查看mis_count"),
 U8RO(DBG_S_P,"p_st",p_st,"",'E',"放置当前步号，只读；启动用place_test或三件调试入口"),
 U8RO (DBG_S_PCNT,"p_cnt",p_cnt,"",'P',"下一轮取的物料索引"),
 U8RO (DBG_S_PTH,"p_tray_homed",p_tray_homed,"",'P',"料盘是否已归1号位"),
 U8RO (DBG_S_GATE,"g3_gate",g3_gate,"",'E',"微调门诊断: 0在微调 1auto关 2轮次 3抓取 4放置 5手动视觉 6无0x33 7未武装 8帧过期保持"),
 U8RO (DBG_S_MRET,"g3_micro_ret",g3_micro_ret,"",'E',"空闲微调最近返回值(1=自判到位并直接触发抓取)"),
 U8RO(DBG_S_MARM,"micro_armed",micro_armed,"",'E',"旧微调武装已停用，新帧由任务层检查"),
 U32RO(DBG_S_MAGE,"micro_age_ms",micro_age_ms,"ms",'B',"最近0x33帧龄"),
 U32RO(DBG_S_PHOLD,"post_hold_ms",post_hold_ms,"ms",'B',"一轮后强制停车剩余"),
 U8RO (DBG_S_TWAIT,"tray_wait_grab",tray_wait_grab,"",'G',"等料盘到位再抓"),
 F32RO(DBG_S_TERR,"tray_err_now",tray_err_now,"deg",'B',"料盘误差"),
 U32RO(DBG_S_C42S,"cmd42_seen",cmd42_seen,"",'B',"收到0x42次数"),
 U32RO(DBG_S_C42T,"cmd42_trig",cmd42_trig,"",'B',"0x42触发次数"),
 U8RO (DBG_S_C42M,"cmd42_mid",cmd42_mid,"",'B',"最近0x42环位"),
 U32RO(DBG_S_RAGE,"ring_age_ms",ring_age_ms,"ms",'P',"最近0x31帧龄"),
 U32RO(DBG_S_RSKIP,"ring_skip_cnt",ring_skip_cnt,"",'P',"跳过case1次数"),
 U8RW (DBG_S_G3T,"grab3_test",grab3_test,0,1,"",'E',"写1启动抓取三件，按0x33视觉ID选槽"),
 U8RW (DBG_S_PT,"place_test",place_test,0,1,"",'E',"写1启动放置三件，按0x31视觉ID选槽"),
 U8RO(DBG_S_PLT,"place_loop_test",place_loop_test,"",'E',"旧循环开关已停用，使用place_test启动三件"),
 F32RO (DBG_GPS_X,"loc_x",  action_localization_pose.x,   "mm", 'B', "定位X: action_localization_pose.x (需USART2定位口活着)"),
 F32RO (DBG_GPS_Y,"loc_y",  action_localization_pose.y,   "mm", 'B', "定位Y: action_localization_pose.y"),
 F32RO (DBG_GPS_Z,"loc_yaw",action_localization_pose.yaw, "度", 'B', "定位航向: action_localization_pose.yaw"),
 F32RW (DBG_AGVSP0_P,"agv_sp0_P", base_speed_pid[0].P, 0, 1000, "", 'B', "底盘轮1速度环P"),
 F32RW (DBG_AGVSP0_I,"agv_sp0_I", base_speed_pid[0].I, 0, 100,  "", 'B', "底盘轮1速度环I"),
 F32RW (DBG_AGVSP0_D,"agv_sp0_D", base_speed_pid[0].D, 0, 100,  "", 'B', "底盘轮1速度环D"),
 F32RW (DBG_AGVSP1_P,"agv_sp1_P", base_speed_pid[1].P, 0, 1000, "", 'B', "底盘轮2速度环P"),
 F32RW (DBG_AGVSP1_I,"agv_sp1_I", base_speed_pid[1].I, 0, 100,  "", 'B', "底盘轮2速度环I"),
 F32RW (DBG_AGVSP1_D,"agv_sp1_D", base_speed_pid[1].D, 0, 100,  "", 'B', "底盘轮2速度环D"),
 F32RW (DBG_AGVSP2_P,"agv_sp2_P", base_speed_pid[2].P, 0, 1000, "", 'B', "底盘轮3速度环P"),
 F32RW (DBG_AGVSP2_I,"agv_sp2_I", base_speed_pid[2].I, 0, 100,  "", 'B', "底盘轮3速度环I"),
 F32RW (DBG_AGVSP2_D,"agv_sp2_D", base_speed_pid[2].D, 0, 100,  "", 'B', "底盘轮3速度环D"),
 F32RW (DBG_AGVSP3_P,"agv_sp3_P", base_speed_pid[3].P, 0, 1000, "", 'B', "底盘轮4速度环P"),
 F32RW (DBG_AGVSP3_I,"agv_sp3_I", base_speed_pid[3].I, 0, 100,  "", 'B', "底盘轮4速度环I"),
 F32RW (DBG_AGVSP3_D,"agv_sp3_D", base_speed_pid[3].D, 0, 100,  "", 'B', "底盘轮4速度环D"),
 F32RO (DBG_AGVW0_T,"agv_w0_t", s_wh_t[0],  "", 'B', "轮1目标转速"),
 F32RO (DBG_AGVW0_A,"agv_w0_a", s_wh_a[0],"", 'B', "轮1实际转速"),
 F32RO (DBG_AGVW1_T,"agv_w1_t", s_wh_t[1],  "", 'B', "轮2目标转速"),
 F32RO (DBG_AGVW1_A,"agv_w1_a", s_wh_a[1],"", 'B', "轮2实际转速"),
 F32RO (DBG_AGVW2_T,"agv_w2_t", s_wh_t[2],  "", 'B', "轮3目标转速"),
 F32RO (DBG_AGVW2_A,"agv_w2_a", s_wh_a[2],"", 'B', "轮3实际转速"),
 F32RO (DBG_AGVW3_T,"agv_w3_t", s_wh_t[3],  "", 'B', "轮4目标转速"),
 F32RO (DBG_AGVW3_A,"agv_w3_a", s_wh_a[3],"", 'B', "轮4实际转速"),
 F32RW (DBG_RAMPMS,"ramp_ms", dbg_ramp_ms, 0, 1000, "ms", 'M', "U/T????(ms): 0=???; ??????"),
 F32RW (DBG_FFGAIN,"ff_gain", dbg_ff_gain, 0, 5, "", 'M', "????: 0=?; 1=???"),
 U8RW (DBG_HOLDCASE,"hold_case", dbg_hold_case, 0, 255, "", 'M', "冻结当前动作第N步(四动作均有效),0不冻结"),
 U32RO(2362,"agv_stop_cnt",agv_stop_cnt,"",'S',"AgvMission_Stop????(??:???????+1)"),
 /* 码垛参数；由当前站点或三件调试入口启动，使用0x33视觉数据 */
 U8RW (DBG_STK_LAYER,"stack_layer", stack_layer, 0,1,"",'P',"码垛当前层: 0=第1层 1=第2层(每遍手设)"),
 F32RW(DBG_STK_DZ,  "stack_dz_mm", stack_dz_mm, 0,200,"mm",'P',"码垛层高(第2层少降这么多)"),
 F32RW(DBG_STK_TX,  "stack_tx",    stack_tx, -300,300,"mm",'P',"??????X(mm???)"),
 F32RW(DBG_STK_ODLY,"stack_open_delay_ms", stack_open_delay_ms, 0,3000,"ms",'P',"???????????"),
 F32RW(DBG_STK_TY,  "stack_ty",    stack_ty, -300,300,"mm",'P',"??????Y(mm???)"),
 F32RW(DBG_STK_DEAD,"stack_dead", stack_dead, 0,50,"mm",'P',"码垛前0x33逼近死区"),
 U8RO (DBG_ST,      "st_st", st_st,"",'P',"码垛状态机当前步"),
 F32RO(DBG_STK_ERR, "stk_err", stk_err,"mm",'P',"码垛逼近残差"),
 U8RO (DBG_STK_SLOT,"st_slot", st_slot,"",'P',"最近0x44的slot"),
 /* 0x61 整车旋转(陀螺闭环, 顺时针为正) — 归到「视觉」页(V组): 这是视觉下发的命令 */
 F32RW(DBG_ROT_DIR, "rot_dir", rot_dir, -1,1,"",'V',"0x61旋转方向(转反了就改+1)"),
 F32RW(DBG_ROT_DEAD,"rot_dead", rot_dead, 0,10,"deg",'V',"0x61角度死区"),
 F32RW(DBG_ROT_KP,  "rot_kp", rot_kp, 0,50,"",'V',"0x61角度P"),
 F32RW(DBG_ROT_TO,  "rot_timeout_ms", rot_timeout_ms, 100,20000,"ms",'V',"0x61超时(超时也回0x40)"),
 U8RO (DBG_ROT_BUSY,"rot_busy", rot_busy,"",'V',"0x61正在转"),
 F32RO(DBG_ROT_ERR, "rot_err", rot_err,"deg",'V',"0x61剩余角"),
 U32RO(DBG_ROT_N,   "rot_n", rot_n,"",'V',"0x61超时次数"),
 F32RO(DBG_ROT_TGT, "rot_target", rot_target,"deg",'V',"0x61收到的目标角(正=顺时针)"),
 F32RO(DBG_ROT_SPD, "rot_speed", rot_speed,"",'V',"0x61收到的速度字节"),
 /* 0x31(14字节帧) 视觉yaw 纠航向 */
 F32RW(DBG_YAW_KP,   "yaw_kp",    yaw_kp,   0,50,"",'V',"0x31视觉yaw纠航向P(度->rad/s)"),
 F32RW(DBG_YAW_DEAD, "yaw_dead",  yaw_dead, 0,10,"deg",'V',"yaw死区(度)"),
 F32RW(DBG_YAW_MAX,  "yaw_max",   yaw_max,  0,3,"rad/s",'V',"yaw旋转限幅"),
 F32RW(DBG_YAW_LIMIT,"yaw_limit", yaw_limit,0,180,"deg",'V',"|yaw|超过此值视为无效"),
 F32RW(DBG_YAW_DIR,  "yaw_dir",   yaw_dir, -1,1,"",'V',"yaw方向(转反了改-1)"),
 F32RO(DBG_YAW_NOW,  "yaw_now",   yaw_now,"deg",'V',"最近视觉yaw"),
 U8RO (DBG_YAW_OK,   "yaw_ok",    yaw_ok_dbg,"",'V',"本周期是否采用yaw"),
 F32RO(DBG_V_RYAW,   "ring_yaw",  ring_yaw,"deg",'V',"0x31收到的偏航角(14字节帧)"),
 /* 码垛面板入口(「入口」页, E组: 一键触发) */
 U8RW (DBG_STK_TEST,  "stack_test",     stack_test, 0,1,"",'E',"写1启动码垛三件，按0x33视觉ID选槽"),
 F32RW(DBG_BACK_DEAD, "back_dead",     back_dead, 0,50,"mm",'G',"抓回XY逼近死区(mm)"),
 F32RW(DBG_BACK_YDEAD,"back_yaw_dead", back_yaw_dead, 0,10,"deg",'G',"抓回相对yaw死区(度)"),
 U8RO(DBG_BACK_EN,"back_en",back_en,"",'E',"旧使能已停用，使用抓回三件入口"),
 U8RO (DBG_BACK_ST,  "back_st",  back_st, "",'G',"抓回状态机当前步"),
 F32RW(DBG_BACK_TX,  "back_tx",  back_tx, -300,300,"mm",'G',"抓回逼近目标X(mm相机系)"),
 F32RW(DBG_BACK_TY,  "back_ty",  back_ty, -300,300,"mm",'G',"抓回逼近目标Y(mm相机系)"),
 F32RW(DBG_BACK_EXT, "back_ext_mm",  back_ext_mm, 0,300,"mm",'G',"抓回:伸出"),
 F32RW(DBG_BACK_DOWN,"back_down_mm", back_down_mm,0,300,"mm",'G',"抓回:下降"),
 U8RW (DBG_BACK_TEST,"back_test", back_test, 0,1,"",'E',"写1启动抓回三件，按0x33视觉ID选槽"),
 U8RO(DBG_BACK_LOOP,"back_loop",back_loop,"",'E',"旧内循环已停用，任务层逐件启动三件"),
 F32RW(DBG_SRV_SCALE_S,"servo_scale_stack", servo_scale_stack, 0,5,"x",'M',"非抓取料盘倍率，默认1.5"),
 F32RW(DBG_STACK_GAIN,"stack_gain", stack_gain, 0,50,"",'P',"码垛逼近P(专用)"),
 F32RW(DBG_STACK_VMAX,"stack_vmax", stack_vmax, 0,300,"mm/s",'P',"码垛逼近限速(专用)"),
 F32RW(DBG_STKSP_P,"stack_sp_P", stack_sp_P, 0,2000,"",'P',"码垛四轮速度环P(四轮共用)"),
 F32RW(DBG_STKSP_I,"stack_sp_I", stack_sp_I, 0,200,"",'P',"码垛四轮速度环I"),
 F32RW(DBG_STKSP_D,"stack_sp_D", stack_sp_D, 0,500,"",'P',"码垛四轮速度环D"),
 U8RO (DBG_STK_PREALIGN,"st_prealign", st_prealign,"",'P',"1=idle pre-align running"),
 U8RO(DBG_STK_AUTO,"stack_auto",stack_auto,"",'E',"旧自动开关已停用，使用stack_test启动三件"),
 U8RO(DBG_STK_SLOT_SEL,"stack_slot",stack_slot_sel,"",'E',"旧手选槽已停用，统一使用视觉ID"),
 /* H 视觉 */
 U32RO(DBG_V_OBJCNT,"obj_cnt",obj_cnt,"",'V',"0x33帧计数(物块坐标)"),
 F32RO(DBG_V_OBJX,"obj_cam.x",obj_cam.x,"mm",'V',"物块相机X"),
 F32RO(DBG_V_OBJY,"obj_cam.y",obj_cam.y,"mm",'V',"物块相机Y"),
 F32RO(DBG_V_OBJZ,"obj_cam.z",obj_cam.z,"mm",'V',"物块相机Z"),
 U32RO(DBG_V_OBJUS,"obj_us",obj_us,"us",'V',"最近0x33时间戳"),
 U32RO(DBG_V_RINGCNT,"ring_cnt",ring_cnt,"",'V',"0x31帧计数(圆环)"),
 F32RO(DBG_V_RINGX,"ring_off.x",ring_off.x,"mm",'V',"圆环偏移X"),
 F32RO(DBG_V_RINGY,"ring_off.y",ring_off.y,"mm",'V',"圆环偏移Y"),
 U8RO (DBG_V_RID,"ring_id",ring_id,"",'V',"0x31车载槽号1~3"),
 U8RO (DBG_V_RSTB,"ring_stable",ring_stable,"",'V',"三环稳定标志"),
 U32RO(DBG_V_RUS,"ring_us",ring_us,"us",'V',"最近0x31时间戳"),
 U8RO (DBG_V_RSEL,"ring_select",ring_select,"",'V',"0x42选中的环"),
 U32RO(DBG_V_VFC,"vision_comm_rx.valid_frame_count",vision_comm_rx.valid_frame_count,"",'V',"有效帧计数"),
 U32RO(DBG_V_FERR,"vision_comm_rx.format_error_count",vision_comm_rx.format_error_count,"",'V',"帧格式错误数"),
 U32RO(DBG_V_XERR,"vision_comm_rx.xor_error_count",vision_comm_rx.xor_error_count,"",'V',"XOR错误数"),
 U8RO (DBG_V_FUNC,"vision_comm_rx.function_code",vision_comm_rx.function_code,"",'V',"最近功能码"),
 U8RO (DBG_V_LFT,"vision_comm_rx.last_frame_type",vision_comm_rx.last_frame_type,"",'V',"最近帧类型"),
 /* I 机构实时 */
 F32RO(DBG_M_ENOWA,"ext.Now_Angle",ext_motor.Now_Angle,"转子度",'M',"伸缩实际角"),
 F32RO(DBG_M_LNOWA,"lift.Now_Angle",lift_motor.Now_Angle,"转子度",'M',"升降实际角"),
 F32RO(DBG_M_ENOWS,"ext.Now_Speed",s_ext_spd,"rpm",'M',"伸缩实际转速"),
 F32RO(DBG_M_LNOWS,"lift.Now_Speed",s_lift_spd,"rpm",'M',"升降实际转速"),
 F32RO(DBG_M_ENOWC,"ext.Out_Current",s_ext_cur,"",'M',"伸缩电流"),
 F32RO(DBG_M_LNOWC,"lift.Out_Current",s_lift_cur,"",'M',"升降电流"),
 F32RO(DBG_M_EOUT,"ext.Out_Angle",ext_motor.Out_Angle,"转子度",'M',"伸缩目标角"),
 F32RO(DBG_M_LOUT,"lift.Out_Angle",lift_motor.Out_Angle,"转子度",'M',"升降目标角"),
 F32RO(DBG_M_EDIST,"dbg_ext_dist_now",dbg_ext_dist_now,"mm",'M',"伸缩当前距离"),
 F32RO(DBG_M_LDIST,"dbg_lift_dist_now",dbg_lift_dist_now,"mm",'M',"升降当前距离"),
 F32RO(DBG_M_GA,"gimbal_servo.Servo_angle",gimbal_servo.Servo_angle,"deg",'M',"RM2006云台实际输出轴角"),
 F32RO(DBG_M_GT,"gimbal_tar",gimbal_tar,"deg",'M',"云台目标角"),
 F32RO(DBG_M_TA,"tray_servo.Servo_angle",tray_servo.Servo_angle,"deg",'M',"料盘软件角，无真实反馈"),
 F32RO(DBG_M_TT,"tray_tar",tray_tar,"deg",'M',"料盘目标角"),
 F32RO(DBG_M_CA,"claw_servo.Servo_angle",claw_servo.Servo_angle,"deg",'M',"夹爪软件角，无真实反馈"),
 F32RO(DBG_M_CT,"claw_tar",claw_tar,"deg",'M',"夹爪目标角"),
 /* J 系统 */
 F32RO(DBG_SYS_YAW,"gyro_yaw",s_sys_yaw,"deg",'S',"陀螺仪航向"),
 F32RO(DBG_SYS_YAWSPD,"gyro_yawspd",s_sys_yawspd,"deg/s",'S',"陀螺仪角速度"),
 U32RO(DBG_SYS_TICK,"rtos_us",s_sys_tick,"us",'S',"RTOS时间戳"),
 /* 阶跃测试 */
 U8RW (DBG_ST_ON,"dbg_step_on",dbg_step_on,0,1,"",'B',"底盘阶跃:1=开"),
 F32RW(DBG_ST_AMP,"dbg_step_amp",dbg_step_amp,-300,300,"mm",'B',"阶跃幅度"),
 U8RO (DBG_ST_PHASE,"dbg_step_phase",dbg_step_phase,"",'B',"当前相位"),
 U32RO(DBG_ST_CNT,"dbg_step_cnt",dbg_step_cnt,"",'B',"阶跃次数"),
};
#define DBG_TAB_LEN (sizeof(g_dbg_tab)/sizeof(g_dbg_tab[0]))

/* ============================ 串口/命令 ============================ */
static RCS_PIN_USART    s_usart;
static volatile uint8_t s_rx[DBG_RX_BUF];
static volatile uint8_t s_rx_idx;
#define DBG_RX_LINES 8U
static volatile char s_rx_lines[DBG_RX_LINES][DBG_RX_BUF];
static volatile uint8_t s_rx_head, s_rx_tail, s_rx_discard, s_rx_stop;
volatile uint32_t dbg_rx_bytes, dbg_rx_lines, dbg_rx_drops, dbg_rx_errors;
volatile uint32_t dbg_loop_count;
volatile uint32_t dbg_ping_count;
static uint32_t s_link_last_us;
static uint8_t s_rx_last;
static uint16_t s_table_row;
static uint8_t s_table_active;
static uint32_t s_wave_us, s_state_us, s_event_us, s_slow_us, s_loop_us;
static uint16_t s_slow_sel[DBG_TX_MAX], s_slow_n, s_slow_index;
static AgvObserve_State s_observe_latest;
static VisionTrace_Frame s_event_latest;
static uint8_t s_observe_dirty, s_event_dirty;
static uint8_t s_record_kind, s_record_overflow;
static uint16_t s_record_size;
static uint8_t s_record[DBG_TX_PACKET_MAX];
static void Tx_Begin(uint8_t kind) { s_record_kind=kind; s_record_size=0U; s_record_overflow=0U; }
static uint8_t Tx_End(void)
{
    if (s_record_overflow) { dbg_tx_skipped++; return 0U; }
    return DbgTx_Push(s_record_kind,s_record,s_record_size);
}
static uint8_t          s_armed;
static uint16_t         s_idle;
static uint16_t         s_sel[DBG_TX_MAX];   /* 上行通道 */
static uint16_t         s_sel_n;
static float            s_tx[DBG_TX_MAX];
static uint32_t         s_tx_cnt, s_cmd_ok, s_cmd_err;

/* 默认上行组: 抓取/放置关键量 */
static const uint16_t s_def[] = {
    DBG_V_OBJCNT, DBG_S_GATE, DBG_S_GRAB, DBG_S_G3, DBG_S_P, DBG_S_MARM,
    DBG_S_C42S, DBG_S_C42M, DBG_S_TERR, DBG_SDBG_DIST, DBG_SDBG_VX, DBG_SDBG_VY,
};

/* ---- 浮点转字符串(不依赖 printf, 3位小数) ---- */
static char* FmtF(char* o, float v)
{
    int32_t i; uint32_t f; char t[12]; int n = 0, k;
    if (!isfinite(v)) { strcpy(o,"nan"); return o; }
    if (fabsf(v) >= 1000000000.0f)
    {
        uint8_t exp=0U; char *start=o;
        if (v<0) { *o++='-'; v=-v; }
        while (v>=10.0f && exp<38U) { v/=10.0f; exp++; }
        o=FmtF(o,v); o+=strlen(o); *o++='e';
        if (exp>=10U) *o++=(char)('0'+exp/10U);
        *o++=(char)('0'+exp%10U); *o=0; return start;
    }
    if (v < 0) { *o++ = '-'; v = -v; }
    i = (int32_t)v;
    f = (uint32_t)((v - (float)i) * 1000.0f + 0.5f);
    if (f >= 1000U) { f -= 1000U; i += 1; }
    if (i == 0) t[n++] = '0';
    while (i > 0) { t[n++] = (char)('0' + (i % 10)); i /= 10; }
    for (k = n - 1; k >= 0; k--) { *o++ = t[k]; }
    *o++ = '.'; *o++ = (char)('0' + (f / 100)); *o++ = (char)('0' + ((f / 10) % 10));
    *o++ = (char)('0' + (f % 10)); *o = 0; return o;
}
static void FmtCoefficient(char *text,float value)
{
    uint32_t v=(uint32_t)(value*1e9f+0.5f);
    *text++=(char)('0'+v/1000000000U);*text++='.';
    for(uint32_t d=100000000U;d;d/=10U)*text++=(char)('0'+v/d%10U);
    *text=0;
}
/* 仅复制本条记录，不碰UART、不等待发送。整条构建完才发布到中断队列。 */
static void Send(const char* s)
{
    size_t n=strlen(s);
    if (n > DBG_TX_PACKET_MAX-s_record_size) { s_record_overflow=1U; return; }
    memcpy(s_record+s_record_size,s,n); s_record_size+=(uint16_t)n;
}
static void SendLine(const char* a, const char* b) { Send(a); Send(b); Send("\n"); }
static void Send_Uint(uint32_t value)
{
    char text[11]; uint8_t n = 0U;
    do { text[n++] = (char)('0' + value % 10U); value /= 10U; } while (value);
    while (n) Send((char[]){text[--n], 0});
}

static const DbgItem* Find_Id(uint16_t id)
{
    uint16_t i;
    for (i = 0U; i < DBG_TAB_LEN; i++) { if (g_dbg_tab[i].id == id) { return &g_dbg_tab[i]; } }
    return 0;
}
static float Get_Val(const DbgItem* it)
{
    if (it->type == DBG_T_F32) { return *(volatile float*)it->ptr; }
    if (it->type == DBG_T_U8)  { return (float)(*(volatile uint8_t*)it->ptr); }
    return (float)(*(volatile uint32_t*)it->ptr);
}
static uint8_t Put_Val(const DbgItem* it, float v)
{
    if (it->rw == 0U || !isfinite(v)) { return 0U; }
    if((it->ptr==(void*)&ext_dir || it->ptr==(void*)&lift_dir || it->ptr==(void*)&arm_yaw_dir) && v!=1 && v!=-1)return 0;
    if((it->ptr==(void*)&ext_k || it->ptr==(void*)&lift_k) && (v<=0))return 0;
    /* 调试写入不再按参数表限制数值上下限。 */
    if (it->type == DBG_T_F32) { *(volatile float*)it->ptr = v; }
    else if (it->type == DBG_T_U8) { *(volatile uint8_t*)it->ptr = (uint8_t)v; }
    else { *(volatile uint32_t*)it->ptr = (uint32_t)v; }
    return 1U;
}

/* ---- 简易浮点解析(可带符号/小数) ---- */
static uint8_t ParseF(const char** pp, float* out)
{
    const char* p = *pp; int s = 1; float v = 0.0f, fr = 0.1f; uint8_t any = 0U;
    while ((*p == ' ') || (*p == ',') || (*p == '\t')) { p++; }
    if ((*p == '+') || (*p == '-')) { if (*p == '-') { s = -1; } p++; }
    while ((*p >= '0') && (*p <= '9')) { v = v * 10.0f + (float)(*p - '0'); p++; any = 1U; }
    if (*p == '.') { p++; while ((*p >= '0') && (*p <= '9')) { v += (float)(*p - '0') * fr; fr *= 0.1f; p++; any = 1U; } }
    if ((any == 0U) ||
        ((*p != '\0') && (*p != ' ') && (*p != '\t') &&
         (*p != '\r') && (*p != '\n') && (*p != ','))) { return 0U; }
    *out = (s < 0) ? -v : v; *pp = p; return 1U;
}

/* ---- 全部执行器保持(看门狗/急停) ---- */
static void Hold_All(void)
{
    AgvMission_Stop();
    Mech_Dbg_Cancel();
    dbg_step_on=0U;
    vis_manual_en=0U;
    BaseMove_P2P(0.0f, 0.0f, 0.0f);                 /* 底盘停 */
    gimbal_tar = gimbal_servo.Servo_angle;
    tray_tar   = tray_servo.Servo_angle;
    claw_tar   = claw_servo.Servo_angle;
    ext_motor.Out_Angle  = MotorNode_Get_Angle(&ext_motor);
    lift_motor.Out_Angle = MotorNode_Get_Angle(&lift_motor);
    ext_ang_pid.Integral = 0.0f; ext_ang_pid.Last_Error = 0.0f; ext_ang_pid.Last_Diff = 0.0f;
    lift_ang_pid.Integral = 0.0f; lift_ang_pid.Last_Error = 0.0f; lift_ang_pid.Last_Diff = 0.0f;
}

/* ---- jog: 相对(复用 Mech_Dbg 的钩子) ---- */

/* ---- U/T ????(????=1x) + ????(???) ---- */
static float   s_tr_start[2], s_tr_tgt[2], s_tr_cur[2], s_tr_v[2], s_tr_t[2];
static uint8_t s_tr_on[2] = {0U, 0U};

static void Dbg_Start_Ramp(uint8_t i, float cur, float tgt)
{
    s_tr_start[i] = cur; s_tr_tgt[i] = tgt; s_tr_cur[i] = cur;
    s_tr_t[i] = 0.0f;    s_tr_v[i]   = 0.0f;  dbg_ff_vel[i] = 0.0f;
    if (dbg_ramp_ms <= 0.0f)                     /* 0 = ??? */
    {
        s_tr_on[i] = 0U;
        if (i == 0U) { ext_motor.Out_Angle  = tgt; }
        else         { lift_motor.Out_Angle = tgt; }
    }
    else { s_tr_on[i] = 1U; }
}
static void Dbg_Ramp_Tick(void)
{
    uint8_t i;
    for (i = 0U; i < 2U; i++)
    {
        float T, span, ta, vmax, a;
        if (s_tr_on[i] == 0U) { dbg_ff_vel[i] = 0.0f; continue; }
        T = dbg_ramp_ms;
        if (T < 20.0f) { T = 20.0f; }
        span = s_tr_tgt[i] - s_tr_start[i];
        ta   = T * 0.25f;                                    /* ???? 25% */
        vmax = span / (T - ta);                              /* ???/ms, ????=span */
        a    = vmax / ta;                                    /* ???/ms^2 */
        s_tr_t[i] += 5.0f;
        if (s_tr_t[i] >= T)      { s_tr_cur[i] = s_tr_tgt[i]; s_tr_v[i] = 0.0f; s_tr_on[i] = 0U; }
        else if (s_tr_t[i] < ta) { s_tr_v[i] = a * s_tr_t[i]; }
        else if (s_tr_t[i] < (T - ta)) { s_tr_v[i] = vmax; }
        else                     { s_tr_v[i] = a * (T - s_tr_t[i]); }
        s_tr_cur[i] += s_tr_v[i] * 5.0f;
        if ((span >= 0.0f && s_tr_cur[i] >= s_tr_tgt[i]) ||
            (span <  0.0f && s_tr_cur[i] <= s_tr_tgt[i]))
        { s_tr_cur[i] = s_tr_tgt[i]; s_tr_v[i] = 0.0f; s_tr_on[i] = 0U; }
        if (i == 0U) { ext_motor.Out_Angle  = s_tr_cur[i]; }
        else         { lift_motor.Out_Angle = s_tr_cur[i]; }
        dbg_ff_vel[i] = s_tr_v[i] * (1000.0f / 6.0f);        /* ???/ms -> rpm */
    }
}

static void Jog_Rel(char c, float v)
{
    switch (c)
    {
    case 'E': dbg_ext_deg = v;  dbg_ext_cmd = 1U;  break;
    case 'L': dbg_lift_deg = v; dbg_lift_cmd = 1U; break;
    case 'G': dbg_gim_deg = v;  dbg_gim_cmd = 1U;  break;
    case 'T': dbg_tray_deg = v; dbg_tray_cmd = 1U; break;
    case 'C': dbg_claw_deg = v; dbg_claw_cmd = 1U; break;
    case 'D': dbg_ext_dist = -v; dbg_ext_dist_cmd = 1U;  break;
    case 'K': dbg_lift_dist = -v;dbg_lift_dist_cmd = 1U; break;
    default: break;
    }
}
static void Jog_Abs(char c, float v)
{
    switch (c)
    {
    case 'E': ext_motor.Out_Angle = v; break;                        /* 伸缩 绝对转子度 */
    case 'L': lift_motor.Out_Angle = v; break;                       /* 升降 绝对转子度 */
    case 'G': Gimbal_Move_Abs(v); break;
    case 'T': Tray_Move_Rel(v - tray_servo.Servo_angle); break;
    case 'C': Claw_Move_Abs(v); break;
    default: break;
    }
}

//@brief 每次输出一行参数表，允许控制循环和心跳在行间执行。
static void Table_Send_Row(void)
{
    if (!s_table_active) return;
    const DbgItem* it = &g_dbg_tab[s_table_row]; char buf[16];
    Send("#");
    { char nb[12]; int n = 0, t; uint16_t x = it->id;
      if (x == 0) nb[n++] = '0'; while (x) { nb[n++] = (char)('0'+x%10); x/=10; }
      for (t = n-1; t >= 0; t--) Send((char[]){nb[t],0}); }
    Send(","); Send(it->name);
    Send(","); Send(it->type==DBG_T_F32?"f32":(it->type==DBG_T_U8?"u8":"u32"));
    Send(","); Send(it->unit);
    Send(","); FmtF(buf, it->min); Send(buf);
    Send(","); FmtF(buf, it->max); Send(buf);
    Send(","); Send(it->rw?"1":"0");
    Send(","); Send((char[]){it->scope,0});
    Send(","); Send(it->desc);
    Send("\n");
    s_table_row++;
    if (s_table_row >= DBG_TAB_LEN)
    {
        s_table_active = 0U;
        Send("OK Q\n");
    }
}

//@brief 每周期只发一行，避免拉表连续占用20ms、拖慢机构闭环。
static void Table_Send_Tick(void)
{
    if (!s_table_active || !DbgTx_CanPush(DBG_TX_BULK)) return;
    Tx_Begin(DBG_TX_BULK); Table_Send_Row(); Tx_End();
}

/* ==================== 导航整套快照：只读，不修改编辑窗口 ==================== */
static uint8_t route_snapshot_version = 5U;
static uint8_t route_config_estimated = 1U; /* 默认路线含估算点，面板明确提示。 */
static struct
{
    Action_Pose target;
    AgvNav_Setting route;
} route_snapshot_points[AGV_NAV_POINT_COUNT];
static AgvField_Rect route_snapshot_rects[5];
static float route_snapshot_settings[8];
static uint8_t route_snapshot_flags[7];
static uint8_t route_snapshot_row, route_snapshot_active;
static uint32_t route_snapshot_seq;
static uint8_t route_snapshot_area;

static void Route_Send_Float(float v)
{
    char text[24];
    Send(" ");
    if (!isfinite(v) || fabsf(v) >= 1000000.0f) Send("nan");
    else { FmtF(text, v); Send(text); }
}
static void Route_Send_Int(uint32_t v) { Send(" "); Send_Uint(v); }

//@brief 在主循环内一次复制整套；随后分行发出，读取期间不改任何机构/导航目标。
static void Route_Snapshot_Start(void)
{
    uint8_t i;
    for (i=0; i<AGV_NAV_POINT_COUNT; i++)
    {
        route_snapshot_points[i].target = AgvNav_Get_Target(i + 1U);
        route_snapshot_points[i].route = *nav_points[i].setting;
    }
    route_snapshot_rects[0] = field_outer;
    for (i=0; i<4; i++) route_snapshot_rects[i+1] = field_blocks[i];
    route_snapshot_settings[0]=field_body_length_mm;
    route_snapshot_settings[1]=field_body_width_mm;
    route_snapshot_settings[2]=field_margin_mm;
    route_snapshot_settings[3]=field_edge_margin_mm;
    route_snapshot_settings[4]=field_lookahead_s;
    route_snapshot_settings[5]=field_reverse_x;
    route_snapshot_settings[6]=field_reverse_y;
    route_snapshot_settings[7]=field_edge_tolerance_mm;
    route_snapshot_flags[0]=field_axes_confirmed;
    route_snapshot_flags[1]=field_guard_enabled;
    route_snapshot_flags[2]=field_fault;
    route_snapshot_flags[3]=field_hit;
    route_snapshot_flags[4]=nav_fault;
    route_snapshot_flags[5]=route_config_estimated;
    route_snapshot_flags[6]=field_warn_only;
    route_snapshot_area=nav_start_area;
    if (route_snapshot_area==2U) route_snapshot_flags[5]=0U;
    route_snapshot_seq++;
    route_snapshot_row=0U;
    route_snapshot_active=1U;
    Send("BEGIN N"); Route_Send_Int(route_snapshot_version); Route_Send_Int(route_snapshot_seq);
    Route_Send_Int(AGV_NAV_POINT_COUNT); Send(" 5");
    Route_Send_Int(route_snapshot_area); Send("\n");
}

//@brief 每周期一行，快照包含11个主表点和五组边界。
static void Route_Snapshot_Tick(void)
{
    uint8_t i=route_snapshot_row;
    if (!route_snapshot_active || !DbgTx_CanPush(DBG_TX_BULK)) return;
    Tx_Begin(DBG_TX_BULK);
    if (i < AGV_NAV_POINT_COUNT)
    {
        const Action_Pose *p=&route_snapshot_points[i].target;
        const AgvNav_Setting *r=&route_snapshot_points[i].route;
        Send("NP"); Route_Send_Int(i+1U);
        Route_Send_Float(p->x); Route_Send_Float(p->y); Route_Send_Float(p->yaw);
        Route_Send_Float(0); Route_Send_Float(0); /* 旧帧占位，不再使用转向锚点 */
        Route_Send_Float(0); Route_Send_Float(0);
        Route_Send_Int(r->order); Route_Send_Int(r->ready); Send("\n");
    }
    else if (i < AGV_NAV_POINT_COUNT + 5U)
    {
        const AgvField_Rect *b=&route_snapshot_rects[i - AGV_NAV_POINT_COUNT];
        Send("NF"); Route_Send_Int(i - AGV_NAV_POINT_COUNT + 1U);
        Route_Send_Float(b->x_min); Route_Send_Float(b->x_max);
        Route_Send_Float(b->y_min); Route_Send_Float(b->y_max);
        Route_Send_Int(b->ready); Send("\n");
    }
    else
    {
        Send("NS");
        for (i=0; i<8; i++) Route_Send_Float(route_snapshot_settings[i]);
        for (i=0; i<7; i++) Route_Send_Int(route_snapshot_flags[i]);
        Send("\nOK N"); Route_Send_Int(route_snapshot_seq); Send("\n");
        route_snapshot_active=0U;
    }
    route_snapshot_row++;
    Tx_End();
}

/* ---- 处理一行命令 ---- */
static void Apply(char* ln)
{
    char c = ln[0];
    const char* p;
    float v;

    if ((c >= 'a') && (c <= 'z')) { c = (char)(c - 'a' + 'A'); }

    if (!strncmp(ln,"CE ",3) || !strncmp(ln,"CT ",3) || !strncmp(ln,"CZ ",3)) {
        uint8_t result=3;p=ln+3;
        if(ParseF(&p,&v) && v>=0 && v<=9 && v==(uint8_t)v) {
            if(ln[1]=='E' && v<=1)result=MechCal_Enable((uint8_t)v);
            if(ln[1]=='Z')result=MechCal_Zero((uint8_t)v);
            if(ln[1]=='T' && v>=1 && (mech_cal_state!=1 || mech_cal_axis==(uint8_t)v)) {
                if(mech_cal_axis!=(uint8_t)v && mech_cal_state<4){mech_cal_state=0;mech_cal_settle_ms=0;}
                mech_cal_stream=1;mech_cal_axis=(uint8_t)v;result=0;
            }
        }
        Send(result?"ERR CAL ":"OK CAL ");Send_Uint(result);Send("\n");return;
    }
    if(!strcmp(ln,"CW")) {
        if(!MechCal_RecordWork()){Send("OK WORK\n");}
        else Send("ERR WORK\n");return;
    }
    if(!strncmp(ln,"MS ",3)) {
        float axis,rpm,duration;uint8_t result=3;p=ln+3;
        if(ParseF(&p,&axis)&&ParseF(&p,&rpm)&&ParseF(&p,&duration) &&
           axis>=1&&axis<=9&&axis!=4&&axis!=5&&axis==(uint8_t)axis && duration>=20&&duration<=2000&&duration==(uint32_t)duration)
            result=MechCal_RequestSpeed((uint8_t)axis,rpm,(uint32_t)duration);
        Send(result?"ERR MS ":"OK MS ");Send_Uint(result?result:mech_cal_trial);Send("\n");return;
    }
    if(!strncmp(ln,"MW ",3)) {
        float mask,rpm,duration;uint8_t result=3;p=ln+3;
        if(ParseF(&p,&mask)&&ParseF(&p,&rpm)&&ParseF(&p,&duration) &&
           mask>=1&&mask<=15&&mask==(uint8_t)mask &&
           duration>=20&&duration<=2000&&duration==(uint32_t)duration)
            result=MechCal_RequestSpeedMask((uint8_t)mask,rpm,(uint32_t)duration);
        Send(result?"ERR MW ":"OK MW ");Send_Uint(result?result:mech_cal_trial);Send("\n");return;
    }
    if(!strncmp(ln,"MC ",3)) {
        float axis,relative;uint8_t result=3;p=ln+3;
        if(ParseF(&p,&axis)&&ParseF(&p,&relative)&&ParseF(&p,&v) &&
            axis>=1&&axis<=5&&axis==(uint8_t)axis && relative>=0&&relative<=1&&relative==(uint8_t)relative)
            result=MechCal_Request((uint8_t)axis,(uint8_t)relative,v);
        Send(result?"ERR MC ":"OK MC ");Send_Uint(result?result:mech_cal_trial);Send("\n");return;
    }

    /* 无参数命令(必须真的没参数, 否则 "Q 5" 会被当成 dump 表) */
    if (ln[1] == 0)
    {
        switch (c)
        {
        case 'P': dbg_ping_count++; Send("ACK\n"); return;
        case 'K': return;                                   /* 静默心跳 */
        case 'H': Hold_All(); s_cmd_ok++; Send("OK H\n"); return;
        case 'Z':
            ext_ang_pid.Integral = 0.0f;  ext_spd_pid.Integral = 0.0f;
            lift_ang_pid.Integral = 0.0f; lift_spd_pid.Integral = 0.0f;
            s_cmd_ok++; Send("OK Z\n"); return;
        case 'N': DbgTx_CancelLive(); DbgTx_CancelBulk(); s_table_active=0U; Route_Snapshot_Start(); s_cmd_ok++; return;
        case 'Q':   /* 新请求从首行开始；表头和总项数供面板校验完整性。 */
            DbgTx_CancelLive(); DbgTx_CancelBulk(); route_snapshot_active=0U;
            s_table_row = 0U; s_table_active = 1U;
            Send("BEGIN Q "); Send_Uint((uint32_t)DBG_TAB_LEN); Send("\n");
            s_cmd_ok++; return;
        default: break;
        }
    }

    p = ln + 1;
    /* 任务/软停止占用机构时，只允许读值、调参及停止，不接受手动运动。 */
    if ((c == 'A' || c == 'J' || c == 'T' || c == 'U' || c == 'S') &&
        AgvMission_OwnsActuators())
    {
        s_cmd_err++; Send("ERR BUSY\n"); return;
    }
    switch (c)
    {
    case 'B':
        {
            uint16_t n=0U;
            while (n<DBG_TX_MAX && ParseF(&p,&v))
            {
                if (v<0 || v>65535 || !Find_Id((uint16_t)v)) { Send("ERR B\n"); return; }
                s_slow_sel[n++]=(uint16_t)v;
            }
            s_slow_n=n; s_slow_index=0U; Send("OK B\n"); return;
        }
    case 'D':   /* D 0/1：带参数命令，必须在p初始化后解析。 */
        if (ParseF(&p, &v) != 0U)
        {
            while (*p == ' ' || *p == '\t') p++;
            if (*p == 0 && (v == 0.0f || v == 1.0f))
            {
                AgvObserve_Enable((uint8_t)v); VisionTrace_Enable((uint8_t)v);
                s_cmd_ok++; Send("OK D\n"); return;
            }
        }
        s_cmd_err++; Send("ERR D\n"); return;
    case 'X':   /* X <code> : ?????????(0x43=????, 0x41?) */
        if (ParseF(&p, &v) != 0U)
        { Vision_Comm_Send_Response((Vision_Comm_Response)((uint8_t)v)); s_cmd_ok++; Send("OK X\n"); return; }
        s_cmd_err++; Send("ERR X\n"); return;
    case 'W':   /* W id value */
        {
            float idf;
            if ((ParseF(&p, &idf) != 0U) && (ParseF(&p, &v) != 0U))
            {
                const DbgItem* it = Find_Id((uint16_t)idf);
                if (it && it->id == 8520 && v == 1)
                {
                    if (!AgvMission_ManualTakeover())
                    {
                        s_cmd_err++;
                        Send("ERR STOP\n");
                        return;
                    }
                    s_tr_on[0] = s_tr_on[1] = dbg_step_on = 0;
                    Mech_Dbg_Cancel();
                    s_cmd_ok++;
                    Send("OK W\n");
                    return;
                }
                if (it && it->id == 8481 && v != 4 && (eye_test_active || eye_test_cmd || base_rel_active))
                {
                    s_cmd_err++;
                    Send("ERR W\n");
                    return;
                }
                if ((it != 0) && (Put_Val(it, v) != 0U))
                { s_cmd_ok++; Send("OK W\n"); return; }
            }
            s_cmd_err++; Send("ERR W\n"); return;
        }
    case 'Q':   /* Q id -> V id value */
        {
            if (ParseF(&p, &v) != 0U)
            {
                const DbgItem* it = Find_Id((uint16_t)v);
                if (it != 0)
                {
                    char b[16], nb[8]; int n = 0, t; uint16_t x = it->id;
                    Send("V "); if (x==0) nb[n++]='0'; while (x) { nb[n++]=(char)('0'+x%10); x/=10; }
                    for (t=n-1;t>=0;t--) Send((char[]){nb[t],0});
                    Send(" "); if(it->id==11017 || it->id==11018)FmtCoefficient(b,Get_Val(it));else FmtF(b, Get_Val(it)); SendLine(b, "");
                    s_cmd_ok++; return;
                }
            }
            s_cmd_err++; Send("ERR Q\n"); return;
        }
    case 'T': if ((ParseF(&p, &v) != 0U) && (v >= DBG_TARGET_MIN) && (v <= DBG_TARGET_MAX))
              { Dbg_Start_Ramp(0U, MotorNode_Get_Angle(&ext_motor), v);  ext_ang_pid.Integral = 0.0f; s_cmd_ok++; Send("OK T\n"); return; }
              s_cmd_err++; Send("ERR T\n"); return;
    case 'U': if ((ParseF(&p, &v) != 0U) && (v >= DBG_TARGET_MIN) && (v <= DBG_TARGET_MAX))
              { Dbg_Start_Ramp(1U, MotorNode_Get_Angle(&lift_motor), v); lift_ang_pid.Integral = 0.0f; s_cmd_ok++; Send("OK U\n"); return; }
              s_cmd_err++; Send("ERR U\n"); return;
    case 'R':
        DbgTx_CancelLive();   /* R id,id,...  空=默认组 */
        if (ParseF(&p, &v) == 0U) { memcpy(s_sel, s_def, sizeof(s_def)); s_sel_n = (uint16_t)(sizeof(s_def)/sizeof(s_def[0])); Send("OK R def\n"); s_cmd_ok++; return; }
        {
            uint16_t n = 0U, selected[DBG_TX_MAX]; const char* q = ln + 1; float idf;
            while (ParseF(&q, &idf) != 0U)
            {
                if (n>=DBG_FAST_MAX || !isfinite(idf) || idf<0 || idf>65535 ||
                    idf!=(float)(uint16_t)idf || !Find_Id((uint16_t)idf))
                { Send("ERR R\n"); s_cmd_err++; return; }
                selected[n++]=(uint16_t)idf;
            }
            if (n > 0U) { memcpy(s_sel,selected,n*sizeof(selected[0])); s_sel_n = n; s_cmd_ok++; Send("OK R\n"); return; }
        }
        s_cmd_err++; Send("ERR R\n"); return;
    case 'S':   /* S on amp period_ms */
        {
            float on, amp, per;
            if ((ParseF(&p,&on)!=0U) && (ParseF(&p,&amp)!=0U) && (ParseF(&p,&per)!=0U))
            {
                dbg_step_on = (on != 0.0f) ? 1U : 0U;
                dbg_step_amp = amp;
                if (per >= 100.0f) { dbg_step_period_ms = (uint16_t)per; }
                s_cmd_ok++; Send("OK S\n"); return;
            }
            s_cmd_err++; Send("ERR S\n"); return;
        }
    case 'J':   /* J<E/L/G/T/C/D/K> <rel> */
    case 'A':   /* A<E/L/G/T/C> <abs> */
        {
            char sub = ln[1];
            p = ln + 2;   /* 跳过子命令字符, 从数字开始解析(原来 ln+1 会从 'D'/'E' 开始 -> 永远 ERR) */
            if ((sub >= 'a') && (sub <= 'z')) { sub = (char)(sub - 'a' + 'A'); }
            if (ParseF(&p, &v) != 0U) { if (c=='J') { Jog_Rel(sub, v); } else { Jog_Abs(sub, v); } s_cmd_ok++; Send("OK \n"); return; }
            s_cmd_err++; Send("ERR J/A\n"); return;
        }
    default: break;
    }
    s_cmd_err++; Send("ERR\n");
}

/* ---- RX：中断收字节，完整命令入队；主循环每周期处理一条。 ---- */
static void Rx_Byte(uint8_t d)
{
    uint8_t next, i;
    dbg_rx_bytes++;
    s_rx_last = d;
    if (d == '\n' || d == '\r')
    {
        if (!s_rx_discard && s_rx_idx)
        {
            /* H使用独立标志，队列满也不能丢停车；由主任务执行。 */
            next = (uint8_t)((s_rx_head + 1U) % DBG_RX_LINES);
            if (s_rx_idx == 1U && (s_rx[0] == 'H' || s_rx[0] == 'h'))
            {
                s_rx_stop = 1U;
                dbg_rx_lines++;
            }
            else if (next == s_rx_tail) dbg_rx_drops++;
            else
            {
                for (i = 0U; i < s_rx_idx; i++) s_rx_lines[s_rx_head][i] = (char)s_rx[i];
                s_rx_lines[s_rx_head][s_rx_idx] = 0;
                s_rx_head = next;
                dbg_rx_lines++;
            }
        }
        s_rx_idx = 0U;
        s_rx_discard = 0U;
    }
    else if (!s_rx_discard)
    {
        if (s_rx_idx < DBG_RX_BUF - 1U) s_rx[s_rx_idx++] = d;
        else { s_rx_idx = 0U; s_rx_discard = 1U; dbg_rx_drops++; }
    }
}

static uint8_t Rx_Pop(char *line)
{
    uint16_t i = 0U;
    if (s_rx_stop)
    {
        s_rx_stop = 0U;
        s_rx_tail = s_rx_head; /* 停车取消未执行的旧命令，避免随后又移动。 */
        line[0] = 'H'; line[1] = 0;
        return 1U;
    }
    if (s_rx_tail == s_rx_head) return 0U;
    do { line[i] = s_rx_lines[s_rx_tail][i]; } while (line[i++] && i < DBG_RX_BUF);
    s_rx_tail = (uint8_t)((s_rx_tail + 1U) % DBG_RX_LINES);
    return 1U;
}

static void Irq(void)
{
    USART_TypeDef *u = s_usart.USARTx;
    DbgTx_Irq(); /* TXE每次只发1字节；随后继续处理接收。 */
    uint32_t status = u->SR;
    uint8_t d;
    if (!(status & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))) return;
    d = (uint8_t)u->DR; /* 先读SR再读DR，清接收/溢出错误；禁止读后再次清RXNE，避免吞掉新字节。 */
    if (status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))
    {
        dbg_rx_errors++;
        s_rx_idx = 0U;
        s_rx_discard = (d != '\n' && d != '\r');
        return;
    }
    Rx_Byte(d);
}

/* UART4记录等待上传时保留，不挤占控制任务；两次记录间隔至少50ms。 */
static PlaceArrival_Record s_place_pending;
static uint8_t s_place_dirty;
static Screen_Trace_Record s_screen_pending;
static uint8_t s_screen_dirty;
static uint32_t s_screen_us, s_screen_stats_us;

void DbgLink_Init(RCS_PIN_USART usart_map)
{
    s_place_dirty = 0U;
    s_screen_dirty = 0U; s_screen_us = s_screen_stats_us = 0U;
    s_usart = usart_map; s_rx_idx = 0U; s_rx_head = s_rx_tail = s_rx_discard = s_rx_stop = 0U;
    dbg_rx_bytes = dbg_rx_lines = dbg_rx_drops = dbg_rx_errors = 0U;
    dbg_loop_count = dbg_ping_count = 0U; s_link_last_us = 0U; s_rx_last = 0U;
    s_table_active = 0U; s_table_row = 0U;
    s_wave_us=s_state_us=s_event_us=s_slow_us=s_loop_us=0U;
    s_slow_n=s_slow_index=0U; s_observe_dirty=s_event_dirty=0U;
    s_armed = 0U; s_idle = 0U; s_tx_cnt = 0U; s_cmd_ok = 0U; s_cmd_err = 0U;
    memcpy(s_sel, s_def, sizeof(s_def));
    s_sel_n = (uint16_t)(sizeof(s_def)/sizeof(s_def[0]));
    RCS_USART_Config(usart_map.USARTx, usart_map.GPIOx, usart_map.GPIO_Pin_Tx, usart_map.GPIO_Pin_Rx,
                     Irq, DBG_BAUD, DBG_PRI);
    DbgTx_Init(s_usart.USARTx,RTOS_Get_RealTime_Us());
    Tx_Begin(DBG_TX_REPLY); Send("DBGLINK INIT v5\n"); Tx_End(); /* 初始化串口不等于主循环已运行。 */
}

/* 诊断文字行与JustFloat帧在同一任务内顺序发送，面板按完整记录解析。 */
static void Observe_U32(uint32_t value)
{
    char text[11]; uint8_t n = 0;
    do {text[n++] = (char)('0' + value % 10U); value /= 10U;} while (value);
    while (n) Send((char[]){text[--n], 0});
    Send(" ");
}
/* US4：序号 时间us 类型 按钮 结果 长度 HEX RX字节 事件丢弃 日志丢弃。
 * US4S：版本 时间us RX字节 有效帧 错误帧尾 事件丢弃 日志丢弃 最近按钮 最近处理结果。
 * 不依赖面板握手；中断里不打印，队列满时下一周期再试。 */
static void ScreenTrace_Send(uint32_t now)
{
    Screen_Trace_Stats stats;
    uint8_t i;
    static const char hex[] = "0123456789ABCDEF";
    Screen_Trace_Service(now);
    if (s_table_active || route_snapshot_active) return;
    if (!s_screen_dirty && Screen_Trace_Pop(&s_screen_pending)) s_screen_dirty = 1U;
    Screen_Trace_GetStats(&stats);
    if (s_screen_dirty && (uint32_t)(now - s_screen_us) >= 50000U && DbgTx_CanPush(DBG_TX_LIVE))
    {
        Tx_Begin(DBG_TX_LIVE); Send("US4 ");
        Observe_U32(s_screen_pending.seq); Observe_U32(s_screen_pending.time_us);
        Observe_U32(s_screen_pending.kind); Observe_U32(s_screen_pending.id);
        Observe_U32(s_screen_pending.result); Observe_U32(s_screen_pending.length);
        if (!s_screen_pending.length) Send("-");
        for (i = 0U; i < s_screen_pending.length; i++)
            Send((char[]){hex[s_screen_pending.data[i] >> 4], hex[s_screen_pending.data[i] & 15U], 0});
        Send(" "); Observe_U32(stats.rx_bytes); Observe_U32(stats.event_drops); Observe_U32(stats.trace_drops);
        Send("\n");
        if (Tx_End()) {s_screen_dirty = 0U; s_screen_us = now;}
    }
    if ((uint32_t)(now - s_screen_stats_us) >= 500000U && DbgTx_CanPush(DBG_TX_LIVE))
    {
        Tx_Begin(DBG_TX_LIVE); Send("US4S "); Observe_U32(1U); Observe_U32(now);
        Observe_U32(stats.rx_bytes); Observe_U32(stats.frames); Observe_U32(stats.bad_tail);
        Observe_U32(stats.event_drops); Observe_U32(stats.trace_drops);
        Observe_U32(stats.last_id); Observe_U32(stats.last_result); Send("\n");
        if (Tx_End()) s_screen_stats_us = now;
    }
}

static void Observe_Float(float value)
{
    char text[16];
    if (isfinite(value) && fabsf(value) < 1000000.0f) {FmtF(text, value); Send(text);}
    else Send("nan");
    Send(" ");
}
/* Case3放行事件不走DS/EV抽样，串口忙就保留到下周期再发。 */
static void PlaceArrival_Send(void)
{
    if (s_table_active || route_snapshot_active) return;
    if (!s_place_dirty && PlaceArrival_Pop(&s_place_pending)) s_place_dirty = 1U;
    if (!s_place_dirty || !DbgTx_CanPush(DBG_TX_LIVE)) return;
    Tx_Begin(DBG_TX_LIVE); Send("PA ");
    Observe_U32(s_place_pending.seq); Observe_U32(s_place_pending.time_us);
    Observe_U32(s_place_pending.frame_seq); Observe_U32(s_place_pending.frame_us);
    Observe_U32(s_place_pending.slot); Observe_U32(s_place_pending.stable);
    Observe_U32(s_place_pending.required); Observe_U32(s_place_pending.skipped);
    Observe_U32(s_place_pending.use_yaw);
    Observe_Float(s_place_pending.raw_x); Observe_Float(s_place_pending.raw_y);
    Observe_Float(s_place_pending.target_x); Observe_Float(s_place_pending.target_y);
    Observe_Float(s_place_pending.distance); Observe_Float(s_place_pending.yaw);
    Observe_Float(s_place_pending.xy_limit); Observe_Float(s_place_pending.yaw_limit);
    Observe_U32(place_arrival_drops); Send("\n");
    if (Tx_End()) s_place_dirty = 0U;
}

static void Observe_Send(uint32_t now)
{
    AgvObserve_State s;
    VisionTrace_Frame f;
    static const char hex[] = "0123456789ABCDEF";
    uint8_t i;
    if (DBG_LINK_BT04)
    {
        for (i=0U; i<32U && AgvObserve_Pop(&s); i++)
        { if (s_observe_dirty) dbg_state_skipped++; s_observe_latest=s; s_observe_dirty=1U; }
        for (i=0U; i<64U && VisionTrace_Pop(&f); i++)
        { if (s_event_dirty) dbg_event_skipped++; s_event_latest=f; s_event_dirty=1U; }
    }
    else
    {
        if (!s_observe_dirty && AgvObserve_Pop(&s_observe_latest)) s_observe_dirty=1U;
        if (!s_event_dirty && VisionTrace_Pop(&s_event_latest)) s_event_dirty=1U;
    }
    if (s_table_active || route_snapshot_active) return; /* 拉表期间让出无线带宽，控制照常。 */
    if (s_observe_dirty && (uint32_t)(now-s_state_us)>=DBG_STATE_PERIOD_US && DbgTx_CanPush(DBG_TX_LIVE))
    {
        s=s_observe_latest; s_observe_dirty=0U; s_state_us=now; Tx_Begin(DBG_TX_LIVE);
        Send("DS ");
        Observe_U32(s.seq); Observe_U32(s.time_us); Observe_U32(s.kind); Observe_U32(s.stage);
        Observe_U32(s.step); Observe_U32(s.reason); Observe_U32(s.step_ms); Observe_U32(s.wait_ms);
        Observe_U32(s.delay_left_ms);
        Observe_Float(s.xy_mm); Observe_Float(s.xy_limit); Observe_Float(s.yaw_deg); Observe_Float(s.yaw_limit);
        Observe_U32(s.yaw_mode); Observe_U32(s.vision_code); Observe_U32(s.vision_slot); Observe_U32(s.vision_age_ms);
        Observe_Float(s.ext_err); Observe_Float(s.lift_err); Observe_Float(s.gimbal_err);
        Observe_Float(s.tray_err); Observe_Float(s.claw_err);
        Observe_U32(observe_queue_drops); Observe_U32(vision_trace_drops); Observe_U32(vision_rx_queue_drops);
        Send("\n"); Tx_End();
    }
    if (s_event_dirty && (uint32_t)(now-s_event_us)>=DBG_EVENT_PERIOD_US && DbgTx_CanPush(DBG_TX_LIVE))
    {
        f=s_event_latest; s_event_dirty=0U; s_event_us=now; Tx_Begin(DBG_TX_LIVE);
        Send("EV "); Observe_U32(f.seq); Observe_U32(f.time_us); Observe_U32(f.code); Observe_U32(f.length);
        for (i = 0; i < f.length; i++) Send((char[]){hex[f.payload[i] >> 4], hex[f.payload[i] & 15U], 0});
        Send(" "); Observe_U32(f.business_queue_dropped); Observe_U32(vision_trace_drops); Send("\n"); Tx_End();
    }
}

/* 低频值每次最多16项；保持快速定位/曲线通道，同时及时更新其余状态。 */
static void Slow_Send(uint32_t now)
{
    uint16_t i;
    if (!s_slow_n || s_table_active || route_snapshot_active ||
        (uint32_t)(now-s_slow_us)<250000U || !DbgTx_CanPush(DBG_TX_LIVE)) return;
    s_slow_us=now; Tx_Begin(DBG_TX_LIVE); Send("VF ");
    for (i=0U; i<16U && s_slow_index<s_slow_n; i++,s_slow_index++)
    {
        const DbgItem *it=Find_Id(s_slow_sel[s_slow_index]);
        if (it) { Send_Uint(it->id); Send(" "); Observe_Float(Get_Val(it)); }
    }
    if (s_slow_index>=s_slow_n) s_slow_index=0U;
    Send("\n"); Tx_End();
}

static void MechCal_Send(uint32_t now)
{
    static uint32_t previous;
    if(!mech_cal_stream || (uint32_t)(now-previous)<(DBG_LINK_BT04?100000U:20000U) || !DbgTx_CanPush(DBG_TX_LIVE))return;
    float values[MECH_CAL_FIELDS];char text[24];MechCal_Snapshot(values);
    Tx_Begin(DBG_TX_LIVE);Send("MCMODE,");Send_Uint(mech_cal_trial);Send(",");Send_Uint(mech_cal_mode);Send("\n");Send("MCAL");
    for(uint8_t i=0;i<MECH_CAL_FIELDS;i++){Send(",");FmtF(text,values[i]);Send(text);}
    Send("\n");Tx_End();previous=now;
}

void DbgLink_SampleWheels(void)
{
    uint8_t wi;
    uint32_t stamp = RTOS_Get_RealTime_Us();
    lat_ms = stamp / 1000U;
    lat_rate = Get_Gyro_Z_AngleSpeed();
    lat_age = lat_gyro_stamp ? (uint32_t)(stamp - lat_gyro_stamp) * .001f : -1;
    for (wi = 0U; wi < 4U; wi++)
    {
        lat_out[wi] = base_move_node[wi].Out_Current;
        lat_can[wi] = RMESC_Current[MOTOR_BUS_GROUP][wi+1];
        s_wh_t[wi] = (float)base_move_node[wi].Out_Spd;
        s_wh_a[wi] = (float)base_move_node[wi].Now_Speed;
    }
}
void DbgLink_Update(void)
{
    uint16_t i;
    uint32_t now = RTOS_Get_RealTime_Us();
    DbgTx_Service(now);
    if (s_loop_us) { dbg_loop_gap_us=(uint32_t)(now-s_loop_us); if (dbg_loop_gap_us>dbg_loop_gap_max_us) dbg_loop_gap_max_us=dbg_loop_gap_us; }
    s_loop_us=now;
    if (dbg_loop_count == 0U) { Tx_Begin(DBG_TX_REPLY); Send("DBGLINK READY CAL16 v1.2\n"); Tx_End(); }
    dbg_loop_count++;

    /* 1) 处理一条完整命令，收到的新行由中断队列保留。 */
    {
        char line[DBG_RX_BUF];
        if ((s_rx_stop || DbgTx_CanPush(DBG_TX_REPLY)) && Rx_Pop(line))
        {
            if (s_armed == 0U) { s_armed = 1U; } /* 握手和读值不改动作航向。 */
            s_idle = 0U;
            MechCal_Keepalive();
            Tx_Begin(DBG_TX_REPLY); Apply(line); Tx_End();
        }
    }
    Table_Send_Tick();
    Route_Snapshot_Tick();

    PlaceArrival_Send();
    ScreenTrace_Send(now);
    Observe_Send(now);
    Slow_Send(now);
    /* 被动诊断，不依赖P/Q；RX不增加表示板端未收到字节，错误增加则查串口接收。 */
    if ((uint32_t)(now - s_link_last_us) >= 1000000U)
    {
        s_link_last_us = now;
        Tx_Begin(DBG_TX_LIVE); Send("DL ");
        Observe_U32(dbg_loop_count); Observe_U32(dbg_rx_bytes); Observe_U32(dbg_rx_lines);
        Observe_U32(dbg_rx_errors); Observe_U32(dbg_rx_drops);
        Observe_U32(s_cmd_ok); Observe_U32(s_cmd_err); Observe_U32(dbg_ping_count); Observe_U32(s_rx_last);
        Send("\n"); Tx_End();
        Tx_Begin(DBG_TX_LIVE); Send("DT "); Observe_U32(DBG_LINK_BT04); Observe_U32(DBG_BAUD);
        Observe_U32(dbg_tx_bytes); Observe_U32(DbgTx_Depth()); Observe_U32(dbg_tx_skipped);
        Observe_U32(dbg_state_skipped); Observe_U32(dbg_event_skipped);
        Observe_U32(dbg_update_us); Observe_U32(dbg_update_max_us);
        Observe_U32(dbg_loop_gap_us); Observe_U32(dbg_loop_gap_max_us); Send("\n"); Tx_End();
    }

    /* 2) 看门狗 */
#if (DBG_TIMEOUT_CYCLES > 0U)
    if (s_armed != 0U)
    {
        if (s_idle < 60000U) { s_idle++; }
        if (s_idle > DBG_TIMEOUT_CYCLES) { Hold_All(); s_armed = 0U; s_idle = 0U; }
    }
#endif

    if(AgvMission_OwnsActuators()!=0U) {
        dbg_step_on=0U;vis_manual_en=0U;
        s_tr_on[0]=s_tr_on[1]=0U;dbg_ff_vel[0]=dbg_ff_vel[1]=0.0f;
    }
    /* 3) 底盘阶跃测试(合成目标, 不依赖视觉/定位) */
    if ((dbg_step_on != 0U)&&(AgvMission_OwnsActuators()==0U))
    {
        uint32_t t;
        if (s_step_prev == 0U) { s_step_base_x = servo_target_x; s_step_base_y = servo_target_y; }
        t = (uint32_t)(RTOS_Get_RealTime_Us() / 1000U) % dbg_step_period_ms;
        {
            uint8_t ph = (t < (dbg_step_period_ms / 2U)) ? 1U : 0U;
            if (ph != dbg_step_phase) { dbg_step_phase = ph; dbg_step_cnt++; }
        }
        vis_manual_en = 1U;
        vis_manual_x = s_step_base_x + (dbg_step_phase ? dbg_step_amp : 0.0f);
        vis_manual_y = s_step_base_y;
        vis_manual_z = 0.0f;
        Action_Vision_Servo();
    }
    else if (s_step_prev != 0U)
    {
        vis_manual_en = 0U; BaseMove_P2P(0.0f, 0.0f, 0.0f);
    }
    s_step_prev = dbg_step_on;

    /* 4) 刷新系统量 + 组帧发出(JustFloat) */
    s_sys_yaw    = Get_Gyro_Z();
    s_sys_yawspd = Get_Gyro_Z_AngleSpeed();
    s_sys_tick   = RTOS_Get_RealTime_Us();
    /* int16 电机字段 -> float 镜像(int16 转 float, 不取地址, 避免非对齐 float 读) */
    s_ext_spd  = (float)ext_motor.Now_Speed;
    s_lift_spd = (float)lift_motor.Now_Speed;
    s_ext_cur  = (float)ext_motor.Out_Current;
    s_lift_cur = (float)lift_motor.Out_Current;
    s_ext_can_cur = (float)RMESC_Current[MOTOR_BUS_GROUP][6];
    s_lift_can_cur = (float)RMESC_Current[MOTOR_BUS_GROUP][5];
    {   uint8_t wi; for (wi = 0U; wi < 4U; wi++) {
            s_wh_t[wi] = (float)base_move_node[wi].Out_Spd;
            s_wh_a[wi] = (float)base_move_node[wi].Now_Speed;
        } }
    for (i = 0U; i < s_sel_n; i++)
    {
        const DbgItem* it = Find_Id(s_sel[i]);
        s_tx[i] = (it != 0) ? Get_Val(it) : 0.0f;
    }
    if(mis_stop!=0U) {s_tr_on[0]=s_tr_on[1]=0U;dbg_ff_vel[0]=dbg_ff_vel[1]=0.0f;}
    MechCal_Send(now);
    Dbg_Ramp_Tick(); /* 机构调试斜坡按控制周期更新，与曲线上报分频分开。 */
    if (!mech_cal_stream && (uint32_t)(now-s_wave_us)>=DBG_WAVE_PERIOD_US && !s_table_active && !route_snapshot_active)
    {
        static const uint8_t tail[4]={0,0,0x80,0x7f};
        uint8_t frame[DBG_TX_MAX*4U+4U];
        s_wave_us=now;
        s_gps_x=(float)Get_GPS_X(); s_gps_y=(float)Get_GPS_Y(); s_gps_z=(float)Get_GPS_Z();
        if (s_sel_n)
        {
            memcpy(frame,s_tx,s_sel_n*4U); memcpy(frame+s_sel_n*4U,tail,4U);
            if (DbgTx_Push(DBG_TX_LIVE,frame,s_sel_n*4U+4U)) s_tx_cnt++;
        }
    }
    DbgTx_Service(RTOS_Get_RealTime_Us());
    dbg_update_us=(uint32_t)(RTOS_Get_RealTime_Us()-now);
    if (dbg_update_us>dbg_update_max_us) dbg_update_max_us=dbg_update_us;
}
