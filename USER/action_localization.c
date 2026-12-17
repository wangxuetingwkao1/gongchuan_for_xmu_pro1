#include "action_localization.h"
#include "loc_source.h"
#include "rcs.h"
#include "vision_cmd.h"
#include "agv_actions.h"
#include "agv_navigation.h"

volatile Action_Pose action_localization_pose;
volatile Action_Recovery_Record action_recovery;
volatile uint8_t action_recovery_clear;

/* 11月27日实车复位后回到原点附近。先判断原坐标是否连续，再判断是否归零。 */
#define ACTION_RECOVERY_NEAR_MM       50.0f
#define ACTION_RECOVERY_NEAR_DEG       5.0f
#define ACTION_RECOVERY_ORIGIN_MM     25.0f
#define ACTION_RECOVERY_ORIGIN_DEG    10.0f
#define ACTION_RECOVERY_STABLE_MM     10.0f
#define ACTION_RECOVERY_STABLE_DEG     2.0f
#define ACTION_RECOVERY_FRAMES          3U

/* 在场地轴反向之前保存坐标变换，适用于后续每一帧。 */
static Action_Pose action_origin_offset;
static float action_origin_cos = 1.0f;
static float action_origin_sin;
static uint32_t action_seen_frame, action_seen_rx_us;
static Action_Pose recovery_first_pose;
static uint32_t recovery_first_rx_us;
static uint8_t recovery_kind, recovery_frames;

/* 主表转向和行驶都用P=2。只有原地慢转末段补静摩擦，走直线时不补。 */
volatile float nav_yaw_P = 2.0f;
volatile float nav_turn_ff = 0.10f; /* rad/s，下限方式，不叠加；0关闭 */
volatile float nav_yaw_error;

/* ===== 底盘视觉精定位参数(Keil Watch可调) ===== */
volatile uint8_t servo_mode = 2; /* 0=纯P, 1=开方, 2=位置式PID */
volatile float servo_kp = 4.0f; /* P增益：误差mm→速度mm/s */
volatile float servo_k_sqrt = 12.0f; /* 开方系数(mm/s per sqrt(mm)) */
volatile float servo_ki = 0.001f; /* I增益：消稳态误差(要很小) */
volatile float servo_kd = 0.4f; /* D增益：抑制超调 */
volatile float servo_isum = 8.0f; /* 积分分离阈值(mm)：误差大于此清积分 */
volatile float servo_vmax = 100.0f; /* 最高速度(mm/s) */
volatile float servo_dead = 5.0f; /* 死区(mm): 实测最小误差~4mm, 设3会永远判不到位 */
/* 微调调试量: 看为什么不动 */
volatile float servo_dbg_dist = 0.0f; /* 最近一次误差(mm) */
volatile float servo_dbg_vx = 0.0f; /* 最近一次下发vx(mm/s) */
volatile float servo_dbg_vy = 0.0f; /* 最近一次下发vy(mm/s) */
volatile uint8_t servo_dbg_state = 0U; /* 0驱动1无帧2等航向3对准4槽号变化5过期 */
volatile uint32_t servo_dbg_calls = 0U; /* 被调用次数(看主循环有没有在调) */
volatile uint8_t servo_stable = 5; /* 连续稳定帧数 */
volatile float servo_dir_x = 1.0f; /* 方向符号，反了改-1 */
volatile float servo_dir_y = 1.0f; /* 方向符号，反了改-1 */
volatile float servo_hold_yaw = 0.0f; /* 伺服时锁航向(度) */
volatile float servo_target_x = 12.0f; /* 伺服目标偏差(相机系mm) */
volatile float servo_target_y = -50.0f; /* 伺服目标偏差(相机系mm) */

/* 手动视觉坐标(相机系mm)：vis_manual_en=1时Action_Vision_Servo用它代替obj_cam */
volatile float vis_manual_x = 0.0f;
volatile float vis_manual_y = 0.0f;
volatile float vis_manual_z = 0.0f;
volatile uint8_t vis_manual_en = 0;

static float Action_Localization_Limit_Angle(float angle);
static uint8_t move_to_arrive_count;

/* 用定位帧的时间算转速，重复读同一帧不能提前放行。 */
typedef struct
{
    uint32_t sample_us, stable_us;
    float error;
    uint8_t active, slow, settling;
} NavTurn;
static NavTurn nav_spin;

void Action_Localization_ResetArrival(void)
{
    nav_spin = (NavTurn){0};
    move_to_arrive_count = 0;
}

//@name: Action_Localization_ClearAlignment
//@brief: 换启停区或停车后重设原点，清接续变换，最近断流记录留给调试。
void Action_Localization_ClearAlignment(void)
{
    action_origin_offset = (Action_Pose){0};
    action_origin_cos = 1.0f;
    action_origin_sin = 0.0f;
    action_seen_frame = 0U;
    action_seen_rx_us = 0U;
    recovery_frames = 0U;
    action_recovery.state = ACTION_LOC_NORMAL;
}

void Action_Localization_Init(void)
{
    Loc_Init();
    action_localization_pose = (Action_Pose){0};
    action_recovery = (Action_Recovery_Record){0};
    Action_Localization_ClearAlignment();
}

/* 已做安装偏心补偿的坐标，先接回场地基准，再应用现场X/Y方向。 */
static Action_Pose Action_Field_Pose(Action_Pose measured)
{
    Action_Pose field;
    field.x = action_origin_cos * measured.x - action_origin_sin * measured.y + action_origin_offset.x;
    field.y = action_origin_sin * measured.x + action_origin_cos * measured.y + action_origin_offset.y;
    field.x *= field_reverse_x ? -1.0f : 1.0f;
    field.y *= field_reverse_y ? -1.0f : 1.0f;
    field.yaw = action_origin_offset.yaw == 0.0f ? measured.yaw :
        Action_Localization_Limit_Angle(measured.yaw + action_origin_offset.yaw);
    return field;
}

static uint8_t Action_Pose_Near(Action_Pose a, Action_Pose b, float distance, float angle)
{
    float dx = a.x - b.x, dy = a.y - b.y;
    return dx * dx + dy * dy <= distance * distance &&
        fabsf(Action_Localization_Limit_Angle(a.yaw - b.yaw)) <= angle;
}

static void Action_Recovery_Rebase(Action_Pose origin)
{
    const Action_Pose lost = action_recovery.lost;
    action_origin_offset.yaw = Action_Localization_Limit_Angle(lost.yaw - origin.yaw);
    /* 模块上电重新建立坐标轴。航向差要同时用于旋转后续XY位移。 */
    float rad = action_origin_offset.yaw * DEG2RAD * ACTION_COORD_ROT_DIR;
    action_origin_cos = cosf(rad);
    action_origin_sin = sinf(rad);
    float x = lost.x * (field_reverse_x ? -1.0f : 1.0f);
    float y = lost.y * (field_reverse_y ? -1.0f : 1.0f);
    action_origin_offset.x = x - (action_origin_cos * origin.x - action_origin_sin * origin.y);
    action_origin_offset.y = y - (action_origin_sin * origin.x + action_origin_cos * origin.y);
}

/* 每个新帧只参与一次判定。连续三帧属于同一情况且附近稳定才放行。 */
static void Action_Recovery_Check(Action_Pose measured, uint32_t rx_us)
{
    const Action_Pose zero = {0.0f, 0.0f, ACTION_YAW_COMP_OFFSET};
    uint8_t kind = ACTION_LOC_RESUME_UNKNOWN;
    if (Action_Pose_Near(Action_Field_Pose(measured), action_recovery.lost,
                        ACTION_RECOVERY_NEAR_MM, ACTION_RECOVERY_NEAR_DEG))
    {
        kind = ACTION_LOC_RESUME_CONTINUOUS;
    }
    else if (Action_Pose_Near(measured, zero, ACTION_RECOVERY_ORIGIN_MM, ACTION_RECOVERY_ORIGIN_DEG))
    {
        kind = ACTION_LOC_RESUME_REBASED;
    }
    if (!recovery_frames || kind != recovery_kind ||
        !Action_Pose_Near(measured, recovery_first_pose, ACTION_RECOVERY_STABLE_MM, ACTION_RECOVERY_STABLE_DEG))
    {
        recovery_first_pose = measured;
        recovery_first_rx_us = rx_us;
        recovery_kind = kind;
        recovery_frames = 0U;
    }
    action_recovery.state = ACTION_LOC_VERIFY;
    if (++recovery_frames < ACTION_RECOVERY_FRAMES) return;

    /* 记下对齐之前的读数。received和lost均可用面板的场地轴方向比较。 */
    action_recovery.received.x = measured.x * (field_reverse_x ? -1.0f : 1.0f);
    action_recovery.received.y = measured.y * (field_reverse_y ? -1.0f : 1.0f);
    action_recovery.received.yaw = measured.yaw;
    action_recovery.gap_ms = (uint32_t)(recovery_first_rx_us - action_recovery.lost_rx_us) / 1000U;
    action_recovery.result = kind;
    if (kind == ACTION_LOC_RESUME_UNKNOWN)
    {
        action_recovery.state = ACTION_LOC_HOLD;
        return;
    }
    if (kind == ACTION_LOC_RESUME_REBASED)
    {
        Action_Recovery_Rebase(recovery_first_pose);
    }
    action_localization_pose = Action_Field_Pose(measured);
    action_recovery.resumed = action_localization_pose;
    action_recovery.state = ACTION_LOC_NORMAL;
}

//@name: Action_Localization_Update
//@brief: 同时取一帧的位姿和时间。普通跑点断流时保留最后有效位姿，恢复再放行。
void Action_Source_Update(uint8_t running_navigation)
{
    Action_Pose measured;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t frame = gps_action_rx_count;
    uint32_t rx_us = gps_action_rx_us;
    measured.x = Get_GPS_Action_X();
    measured.y = Get_GPS_Action_Y();
    measured.yaw = ACTION_YAW_COMP_SCALE * Get_GPS_Action_Z() + ACTION_YAW_COMP_OFFSET;
    if (mask == 0U)
    {
        __enable_irq();
    }
    if (!frame) return;

    uint8_t new_frame = frame != action_seen_frame;
    uint8_t expired = (uint32_t)(RTOS_Get_RealTime_Us() - rx_us) > ACTION_LOC_TIMEOUT_US;
    uint8_t long_gap = action_seen_frame && new_frame &&
        (uint32_t)(rx_us - action_seen_rx_us) > ACTION_LOC_TIMEOUT_US;
    if (running_navigation && action_seen_frame && action_recovery.state == ACTION_LOC_NORMAL &&
        (expired || long_gap))
    {
        uint32_t count = action_recovery.count + 1U;
        action_recovery = (Action_Recovery_Record){0};
        action_recovery.count = count;
        action_recovery.lost = action_localization_pose;
        action_recovery.lost_frame = action_seen_frame;
        action_recovery.lost_rx_us = action_seen_rx_us;
        action_recovery.state = ACTION_LOC_WAIT_RX;
        recovery_frames = 0U;
    }
    action_seen_frame = frame;
    action_seen_rx_us = rx_us;

    if (action_recovery.state == ACTION_LOC_HOLD) return;
    if (action_recovery.state != ACTION_LOC_NORMAL)
    {
        if (expired || long_gap)
        {
            action_recovery.state = ACTION_LOC_WAIT_RX;
            recovery_frames = 0U;
        }
        if (new_frame && !expired) Action_Recovery_Check(measured, rx_us);
        return;
    }
    action_localization_pose = Action_Field_Pose(measured);
}

/* 跑点、场地检查和视觉锁航向使用同一份有效位姿。 */
uint8_t Action_Source_Ready(void)
{
    return action_recovery.state == ACTION_LOC_NORMAL && action_seen_frame &&
        (uint32_t)(RTOS_Get_RealTime_Us() - action_seen_rx_us) <= ACTION_LOC_TIMEOUT_US;
}

float Action_Localization_GetYaw(void)
{
    return Loc_GetYaw();
}

//@name: Action_Localization_Move
//@brief: 平移闭环，按hold_yaw纠正航向
//@param: hold_yaw  平移过程中要保持的目标偏航角(度)，有偏移会边走边拉回
//@return: 到位返回1，移动中或输入无效返回0
uint8_t Action_Localization_Move(float target_x, float target_y, float move_speed_max, float hold_yaw)
{
    float error_x;
    float error_y;
    float spd_x = 0.0f;
    float spd_y = 0.0f;
    static uint8_t arrive_cnt = 0;

    if ((!isfinite(target_x)) || (!isfinite(target_y)) || (!isfinite(move_speed_max)) ||
        (move_speed_max <= 0.0f) || (!isfinite(hold_yaw)) || (!isfinite(action_localization_pose.x)) ||
        (!isfinite(action_localization_pose.y)))
    {
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
        return 0;
    }

    error_x = target_x - action_localization_pose.x;
    error_y = target_y - action_localization_pose.y;

    /* 未到位：梯形速度驱动，航向保持交给BaseMove_self_adjust */
    if ((fabsf(error_x) > ACTION_POSITION_ERR_MM) || (fabsf(error_y) > ACTION_POSITION_ERR_MM))
    {
        /* 剩余距离减速；最高速度由调用方move_speed_max设置，无额外200限幅 */
        float dist = sqrtf(error_x * error_x + error_y * error_y);
        float v = ACTION_TRAP_CRUISE * sqrtf(ACTION_MOVE_ACCEL * dist);
        if (v > move_speed_max)
        {
            v = move_speed_max;
        }

        /* 场地系方向单位向量 → 车体系 */
        float dir_x = error_x / dist * ACTION_FIELD_XY_DIR * (field_reverse_x ? -1.0f : 1.0f);
        float dir_y = error_y / dist * ACTION_FIELD_XY_DIR * (field_reverse_y ? -1.0f : 1.0f);
        float yaw_rad = action_localization_pose.yaw * DEG2RAD;
        float c = cosf(yaw_rad);
        float s = sinf(yaw_rad) * ACTION_COORD_ROT_DIR;

        spd_x = v * (c * dir_x + s * dir_y);
        spd_y = v * (-s * dir_x + c * dir_y);

        BaseMove_self_adjust(spd_x, spd_y, hold_yaw);
        arrive_cnt = 0;
        return 0;
    }

    /* 到位：连续 ACTION_ARRIVE_CNT 周期确认，防抖 */
    BaseMove_P2P(0.0f, 0.0f, 0.0f);
    if (++arrive_cnt >= ACTION_ARRIVE_CNT)
    {
        arrive_cnt = 0;
        return 1;
    }
    return 0;
}

//@name: Action_Localization_MoveTo
//@brief: 位置+航向同时闭环，边走边转并持续纠偏
//@param: target_x/y    目标位置(场地系, mm)
//@param: target_yaw    目标偏航角(度)
//@param: rotate_speed_max  正值限制转速(rad/s)，0时使用未限幅的航向P输出
//@return: 位置和角度都到位返回1，否则返回0
/* 场地X后/Y右 → 车体X右/Y前，航向逆时针为正。
 * 定位入口已完成安装角/起点转换，这里只撤销当前公开yaw，不能再次撤销安装角或取旧符号。 */
void Action_Localization_FieldVelocityToBody(float vx, float vy, float *body_x, float *body_y)
{
    float angle = action_localization_pose.yaw * DEG2RAD;
    float c = cosf(angle), s = sinf(angle);
    float back = c * vx + s * vy;
    float right = -s * vx + c * vy;
    *body_x = right;
    *body_y = -back;
}
static uint8_t Action_MoveTo(float target_x, float target_y, float target_yaw, float move_speed_max,
                                   float rotate_speed_max, uint8_t back_right_axes,
                                   float position_dead, float yaw_dead, uint8_t confirm_cycles, float turn_floor)
{
    float error_x;
    float error_y;
    float error_yaw;
    float spd_x = 0.0f;
    float spd_y = 0.0f;
    float spd_z = 0.0f;

    if ((!isfinite(target_x)) || (!isfinite(target_y)) || (!isfinite(target_yaw)) ||
        (!isfinite(move_speed_max)) || (move_speed_max <= 0.0f) || (!isfinite(rotate_speed_max)) ||
        (rotate_speed_max < 0.0f) || (!isfinite(action_localization_pose.x)) ||
        (!isfinite(action_localization_pose.y)) || (!isfinite(action_localization_pose.yaw)) ||
        !isfinite(nav_yaw_P) || nav_yaw_P <= 0.0f)
    {
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
        return 0;
    }

    error_x = target_x - action_localization_pose.x;
    error_y = target_y - action_localization_pose.y;
    error_yaw = Action_Localization_Limit_Angle(target_yaw - action_localization_pose.yaw);
    nav_yaw_error = error_yaw;

    /* 未到位：平移梯形速度 + 旋转P控制 */
    uint8_t moving = fabsf(error_x) > position_dead || fabsf(error_y) > position_dead;
    if (moving || fabsf(error_yaw) > yaw_dead)
    {
        /* 平移到位而角度未到时，vx/vy保持0，只继续转向。 */
        if (moving)
        {
            /* 剩余距离减速；最高速度由调用方move_speed_max设置，无额外200限幅 */
            float dist = sqrtf(error_x * error_x + error_y * error_y);
            float v = ACTION_TRAP_CRUISE * sqrtf(ACTION_MOVE_ACCEL * dist);
            if (v > move_speed_max)
            {
                v = move_speed_max;
            }

            float dir_x = error_x / dist, dir_y = error_y / dist;
            if (back_right_axes)
            {
                Action_Localization_FieldVelocityToBody(dir_x, dir_y, &spd_x, &spd_y);
                spd_x = back_right_axes == 2U ? 0.0f : spd_x * v;
                /* 起步转向由导航层完成。行驶中持续修航向，不因小偏差反复刹停。 */
                spd_y *= v;
            }
            else
            {
                /* 旧入口保持原版函数的坐标、符号和航向处理。 */
                dir_x *= ACTION_FIELD_XY_DIR * (field_reverse_x ? -1.0f : 1.0f);
                dir_y *= ACTION_FIELD_XY_DIR * (field_reverse_y ? -1.0f : 1.0f);
                float angle = action_localization_pose.yaw * DEG2RAD;
                float c = cosf(angle), s = sinf(angle) * ACTION_COORD_ROT_DIR;
                spd_x = v * (c * dir_x + s * dir_y);
                spd_y = v * (-s * dir_x + c * dir_y);
            }
        }
        /* 旋转速度(rad/s)，度→弧度 */
        nav_yaw_error = error_yaw;
        spd_z = fabsf(error_yaw) < 0.1f ? 0.0f : nav_yaw_P * error_yaw * DEG2RAD;
        if (!moving && turn_floor > fabsf(spd_z))
            spd_z = copysignf(turn_floor, error_yaw);
        if (rotate_speed_max > 0.0f)
        {
            spd_z = fmaxf(-rotate_speed_max, fminf(spd_z, rotate_speed_max));
        }

        if (back_right_axes)
        {
            /* 新坐标入口：传入后/右速度，统一处理旧场地过滤与实际轮组轴。 */
            BaseMove_BackRight(-spd_y, spd_x, spd_z);
        }
        else
        {
            BaseMove_P2P(spd_x, spd_y, spd_z);
        }
        move_to_arrive_count = 0;
        return 0;
    }

    /* 到位：连续 confirm_cycles 周期确认，防抖 */
    BaseMove_P2P(0.0f, 0.0f, 0.0f);
    if (++move_to_arrive_count >= confirm_cycles)
    {
        move_to_arrive_count = 0;
        return 1;
    }
    return 0;
}

uint8_t Action_Localization_MoveTo(float x, float y, float yaw, float speed, float turn_speed)
{
    return Action_MoveTo(x, y, yaw, speed, turn_speed, 0U,
                         ACTION_POSITION_ERR_MM, ACTION_YAW_ERR_DEG, ACTION_ARRIVE_CNT, 0.0f);
}

/* 相对单测使用新作业轴：零航向时+X向车后、+Y向车右；航向始终单独闭环。 */
uint8_t Action_Localization_RelativeMoveTo(float x, float y, float yaw, float speed, float turn_speed)
{
    return Action_MoveTo(x, y, yaw, speed, turn_speed, 1U,
                         ACTION_POSITION_ERR_MM, ACTION_YAW_ERR_DEG, ACTION_ARRIVE_CNT, 0.0f);
}

/* 至少隔40ms估一次角速度。高速掠过目标时不给前馈，定位间断后重新量。 */
static float Nav_TurnFloor(float error, uint32_t now)
{
    uint32_t dt = now - nav_spin.sample_us;
    if (!nav_spin.active || dt > 150000U)
    {
        nav_spin = (NavTurn){.sample_us = now, .error = error, .active = 1U};
    }
    else if (dt >= 40000U)
    {
        float delta = remainderf(error - nav_spin.error, 360.0f);
        nav_spin.slow = fabsf(delta) * 1000000.0f < 8.0f * dt;
        nav_spin.error = error;
        nav_spin.sample_us = now;
    }
    nav_spin.settling = 0U;
    return nav_spin.slow && fabsf(error) <= 4.0f ? nav_turn_ff : 0.0f;
}

/* 主表原地转完，先停转并用新定位确认80ms，再起步。正常直行不加等待。 */
uint8_t Action_Localization_NavMoveTo(float x, float y, float yaw, float speed, float turn_speed, uint8_t longitudinal)
{
    float error = remainderf(yaw - action_localization_pose.yaw, 360.0f);
    uint32_t now = Loc_Get().t_us;
    float floor_w = 0.0f;
    if (fabsf(x - action_localization_pose.x) > NAV_FINISH_MM ||
        fabsf(y - action_localization_pose.y) > NAV_FINISH_MM)
        nav_spin = (NavTurn){0};
    else if (fabsf(error) > nav_turn_dead)
        floor_w = Nav_TurnFloor(error, now);
    else if (nav_spin.active && !nav_spin.settling)
    {
        nav_spin.stable_us = now;
        nav_spin.settling = 1U;
    }

    BaseMove_NavDriveBegin(yaw, speed, turn_speed);
    uint8_t arrived = Action_MoveTo(x, y, yaw, speed, turn_speed, longitudinal ? 2U : 1U,
                                   NAV_FINISH_MM, nav_turn_dead, 3U, floor_w);
    BaseMove_NavEnd();
    if (!arrived) return 0U;
    if (nav_spin.active && (uint32_t)(now - nav_spin.stable_us) < 80000U) return 0U;
    nav_spin = (NavTurn){0};
    return 1U;
}

uint8_t Action_Localization_LongitudinalMoveTo(float x, float y, float yaw, float speed, float turn_speed)
{
    return Action_MoveTo(x, y, yaw, speed, turn_speed, 2U,
                         ACTION_POSITION_ERR_MM, ACTION_YAW_ERR_DEG, ACTION_ARRIVE_CNT, 0.0f);
}

//@name: Action_Localization_Turn
//@brief: 旋转闭环，只控制航向，不平移
//@return: 到位返回1，移动中或输入无效返回0
uint8_t Action_Localization_Turn(float target_yaw, float rotate_speed_max)
{
    float error_yaw;
    float rotate_speed = 0.0f;
    static uint8_t arrive_cnt = 0;

    if ((!isfinite(target_yaw)) || (!isfinite(rotate_speed_max)) || (rotate_speed_max <= 0.0f) ||
        (!isfinite(action_localization_pose.yaw)))
    {
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
        return 0;
    }

    error_yaw = Action_Localization_Limit_Angle(target_yaw - action_localization_pose.yaw);
    nav_yaw_error = error_yaw;

    /* 未到位：P控制旋转。error_yaw是度，rotate_speed需rad/s，故乘DEG2RAD */
    if (fabsf(error_yaw) > ACTION_YAW_ERR_DEG)
    {
        rotate_speed = ACTION_YAW_KP * error_yaw * DEG2RAD;
        if (rotate_speed > rotate_speed_max)
        {
            rotate_speed = rotate_speed_max;
        }
        else if (rotate_speed < -rotate_speed_max)
        {
            rotate_speed = -rotate_speed_max;
        }
        BaseMove_P2P(0.0f, 0.0f, rotate_speed);
        arrive_cnt = 0;
        return 0;
    }

    /* 到位：连续 ACTION_ARRIVE_CNT 周期确认，防抖 */
    BaseMove_P2P(0.0f, 0.0f, 0.0f);
    if (++arrive_cnt >= ACTION_ARRIVE_CNT)
    {
        arrive_cnt = 0;
        return 1;
    }
    return 0;
}

uint8_t Action_Ring_Align(float error_x, float error_y, float kp, float speed_max, float threshold)
{
    float speed;

    if ((!isfinite(error_x)) || (!isfinite(error_y)) || (!isfinite(kp)) || (!isfinite(speed_max)) ||
        (!isfinite(threshold)) || (kp <= 0.0f) || (speed_max <= 0.0f) || (threshold < 0.0f))
    {
        return 0;
    }

    speed = sqrtf(error_x * error_x + error_y * error_y);
    if (speed <= threshold)
    {
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
        return 1;
    }

    error_x *= kp;
    error_y *= kp;
    speed = sqrtf(error_x * error_x + error_y * error_y);
    if (speed > speed_max)
    {
        error_x = error_x * speed_max / speed;
        error_y = error_y * speed_max / speed;
    }

    BaseMove_P2P(error_x, error_y, 0.0f);
    return 0;
}

static float grab_last_x, grab_last_y;
static float grab_sum_x, grab_sum_y;
static uint8_t grab_stable_count;
static uint32_t grab_seen_frame;

//@brief 清除本件抓取逼近历史；当前缓存帧不重复计为新的稳定帧。
void Action_GrabServo_Reset(void)
{
    grab_last_x = grab_last_y = 0.0f;
    grab_sum_x = grab_sum_y = 0.0f;
    grab_stable_count = 0U;
    grab_seen_frame = obj_cnt;
    servo_dbg_vx = servo_dbg_vy = 0.0f;
}

static Vec3 Grab_Camera_Error(Vec3 cam)
{
    Vec3 target = {servo_target_x, servo_target_y, cam.z};
    float frame_angle = vis_manual_en ? grab_home_gim : obj_gimbal_angle;
    Vec3 error = Cam_Grab_Error_To_Base(cam, target, frame_angle, grab_home_gim);
    error.x *= servo_dir_x;
    error.y *= servo_dir_y;
    return error;
}

uint8_t Action_Vision_Servo(void)
{
    Vec3 cam;
    Vec3 e;
    float ek_x;
    float ek_y;
    float dist;
    float vx = 0.0f;
    float vy = 0.0f;
    uint8_t fresh_frame;

    servo_dbg_calls++;

    if (vis_manual_en)
    {
        /* 手动模式：用Watch填的相机系坐标，不依赖视觉串口数据。 */
        cam.x = vis_manual_x;
        cam.y = vis_manual_y;
        cam.z = vis_manual_z;
    }
    else
    {
        /* 从没收到过0x33视觉坐标时不动作，避免把(0,0,0)误判成已居中。 */
        if (obj_cnt == 0U || (uint32_t)(RTOS_Get_RealTime_Us() - obj_us) > 500000U)
        {
            Action_GrabServo_Reset();
            BaseMove_P2P(0.0f, 0.0f, 0.0f);
            servo_dbg_state = obj_cnt ? 5U : 1U;
            return 0;
        }
        cam = obj_cam;
    }
    fresh_frame = vis_manual_en || obj_cnt != grab_seen_frame;
    grab_seen_frame = obj_cnt;

    /* 以本帧接收时的云台角，计算目标到正对抓取点的车体误差。 */
    e = Grab_Camera_Error(cam);
    ek_x = e.x;
    ek_y = e.y;
    dist = sqrtf(ek_x * ek_x + ek_y * ek_y);

    servo_dbg_dist = dist;

    if (dist < servo_dead)
    {
        /* 平移已对准也要等固定0度航向到位，再允许机械抓取。 */
        if (!AgvAction_GrabYawReady())
        {
            grab_stable_count = 0;
            servo_dbg_state = 2U;
            AgvAction_GrabHeading(0, 0);
            return 0;
        }
        /* 到位：停车并清PID状态，连续稳定帧确认 */
        servo_dbg_state = 3U;
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
        grab_last_x = grab_last_y = 0.0f;
        grab_sum_x = grab_sum_y = 0.0f;
        servo_dbg_vx = servo_dbg_vy = 0.0f;
        if (fresh_frame && ++grab_stable_count >= servo_stable)
        {
            grab_stable_count = 0;
            return 1;
        }
        return 0;
    }
    grab_stable_count = 0;

    /* 积分分离：误差小于阈值才积分，防止启动饱和 */
    if (fabsf(ek_x) < servo_isum)
    {
        grab_sum_x += ek_x;
    }
    else
    {
        grab_sum_x = 0.0f;
    }
    if (fabsf(ek_y) < servo_isum)
    {
        grab_sum_y += ek_y;
    }
    else
    {
        grab_sum_y = 0.0f;
    }

    if (servo_mode == 2)
    {
        /* 位置式PID：OUT = Kp*Ek + Ki*ΣEk + Kd*(Ek-Ek_1)，参考省冠 */
        vx = servo_kp * ek_x + servo_ki * grab_sum_x + servo_kd * (ek_x - grab_last_x);
        vy = servo_kp * ek_y + servo_ki * grab_sum_y + servo_kd * (ek_y - grab_last_y);
    }
    else if (servo_mode == 1)
    {
        /* 开方软饱和 */
        vx = servo_k_sqrt * sqrtf(fabsf(ek_x)) * ((ek_x >= 0.0f) ? 1.0f : -1.0f);
        vy = servo_k_sqrt * sqrtf(fabsf(ek_y)) * ((ek_y >= 0.0f) ? 1.0f : -1.0f);
    }
    else
    {
        /* 纯P */
        vx = servo_kp * ek_x;
        vy = servo_kp * ek_y;
    }

    grab_last_x = ek_x;
    grab_last_y = ek_y;

    /* 输出限幅 */
    if (vx > servo_vmax)
    {
        vx = servo_vmax;
    }
    else if (vx < -servo_vmax)
    {
        vx = -servo_vmax;
    }
    if (vy > servo_vmax)
    {
        vy = servo_vmax;
    }
    else if (vy < -servo_vmax)
    {
        vy = -servo_vmax;
    }

    servo_dbg_state = 0U;
    servo_dbg_vx = vx;
    servo_dbg_vy = vy;
    AgvAction_GrabHeading(vx, vy);
    return 0;
}

static float Action_Localization_Limit_Angle(float angle)
{
    angle = fmodf(angle, 360.0f);
    if (angle > 180.0f)
    {
        angle -= 360.0f;
    }
    else if (angle <= -180.0f)
    {
        angle += 360.0f;
    }
    return angle;
}

/* 视觉角无效时保持本件启动航向，沿用原备用锁航向的P、死区和转速限幅。 */
static void Vision_Hold_Heading(float vx, float vy)
{
    float yaw = Action_Localization_GetYaw();
    float error, rotation;
    if (!isfinite(yaw))
    {
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
        return;
    }
    if (!isfinite(servo_hold_yaw))
    {
        servo_hold_yaw = yaw; /* 启动时定位无效，用恢复后的第一笔有效航向。 */
    }
    error = Action_Localization_Limit_Angle(servo_hold_yaw - yaw);
    rotation = fabsf(error) < 0.1f ? 0.0f : ACTION_YAW_KP * error * DEG2RAD;
    BaseMove_P2P(vx, vy, fmaxf(-2.0f, fminf(rotation, 2.0f)));
}

/* ============ 0x31 圆环偏移逼近执行 ============ */
volatile float stack_gain = 2.0f; /* stacking approach P */
volatile float stack_vmax = 100.0f; /* stacking approach speed limit */
/* 放置XY逼近外环：默认P=2、I=D=0，与原P控制一致；输出单位mm/s。 */
volatile float place_xy_P = 2.0f;
volatile float place_xy_I = 0.0f;
volatile float place_xy_D = 0.0f;
/* 放置0x31目标：视觉已发偏移误差，默认(0,0)保持原逼近行为；单位mm。 */
volatile float place_tx = 12.0f;
volatile float place_ty = -32.0f;
volatile float place_vmax = 100.0f; /* 放置XY每轴限速，mm/s */
volatile float ring_sv_dead = 3.0f; /* 到位判定 */
volatile uint8_t ring_sv_stable = 3; /* 放置到位连续新0x31帧数；同一帧重复检查不累计 */
volatile float ring_dir_x = 1.0f; /* 方向反了改-1 */
volatile float ring_dir_y = 1.0f;

/* ===== 0x31(14字节帧) 视觉yaw 纠航向参数 ===== */
volatile float yaw_kp = 5.0f; /* yaw(度) -> rad/s */
volatile float yaw_dead = 0.3f; /* 角度死区(度) */
volatile float yaw_max = 0.8f; /* 旋转限幅(rad/s) */
volatile float yaw_limit = 45.0f; /* |yaw| 超过视为无效帧 */
volatile float yaw_dir = -1.0f; /* 方向: 转反了改 -1 */
volatile float yaw_now = 0.0f; /* 最近一次视觉yaw(只读) */
volatile uint8_t yaw_ok_dbg = 0U; /* 本周期是否采用了yaw */

/* 放置视觉相对yaw外环；默认沿用原5/.8/45/-1，I/D为0。 */
volatile float place_yaw_P = 5.0f;
volatile float place_yaw_I = 0.0f;
volatile float place_yaw_D = 0.0f;
volatile float place_yaw_dead = 0.3f;
volatile float place_yaw_max = 0.8f;
volatile float place_yaw_limit = 45.0f;
volatile float place_yaw_dir = -1.0f;
/* 抓回XY及视觉相对yaw外环独立，不再与放置共用。 */
volatile float back_xy_P = 2.0f;
volatile float back_xy_I = 0.0f;
volatile float back_xy_D = 0.0f;
volatile float back_vmax = 100.0f;
volatile float back_yaw_P = 5.0f;
volatile float back_yaw_I = 0.0f;
volatile float back_yaw_D = 0.0f;
volatile float back_yaw_max = 0.8f;
volatile float back_yaw_limit = 45.0f;
volatile float back_yaw_dir = -1.0f;

typedef struct
{
    float sum, last;
    uint32_t stamp;
    uint8_t ready;
} Vision_PID_State;
static Vision_PID_State place_x_pid, place_y_pid, place_yaw_pid;
static Vision_PID_State back_x_pid, back_y_pid, back_yaw_pid;

/* 放置确认与每件外环一起清零；历史放行记录跨件保留，便于事后核查。 */
volatile uint8_t place_align_count, place_align_ready;
static uint32_t place_align_frame;
#define PLACE_ARRIVAL_QUEUE_SIZE 8U
static PlaceArrival_Record place_arrival_queue[PLACE_ARRIVAL_QUEUE_SIZE];
static uint8_t place_arrival_read, place_arrival_write;
static uint32_t place_arrival_seq;
volatile uint32_t place_arrival_drops;

typedef struct
{
    Vec3 raw, error;
    uint32_t frame, stamp;
    uint16_t slot;
    float distance, yaw;
    uint8_t valid, use_yaw;
} PlaceAlign_Sample;

//@brief 本件重新逼近或视觉失效时清零，不影响抓取/抓回的PID与机构目标。
void Action_PlaceAlign_Reset(void)
{
    place_align_count = place_align_ready = 0U;
    place_align_frame = 0U;
    place_x_pid = place_y_pid = place_yaw_pid = (Vision_PID_State){0};
}

//@brief 只读最新同槽0x31，控制和Case3复核使用相同误差算法。
static PlaceAlign_Sample PlaceAlign_Read(void)
{
    PlaceAlign_Sample s = {0};
    Vec3 cam;
    uint32_t now = RTOS_Get_RealTime_Us();
    s.raw = ring_off; s.frame = ring_cnt; s.stamp = ring_us; s.slot = ring_id;
    cam = s.raw; cam.x -= place_tx; cam.y -= place_ty;
    s.error = Cam_Vec_To_Base(cam);
    s.error.x *= ring_dir_x; s.error.y *= ring_dir_y;
    s.distance = hypotf(s.error.x, s.error.y);
    s.yaw = ring_yaw;
    s.use_yaw = ring_yaw_ok && (uint32_t)(now-ring_yaw_us) <= 500000U &&
                isfinite(s.yaw) && fabsf(s.yaw) <= place_yaw_limit;
    s.valid = s.frame && (uint32_t)(now-s.stamp) <= 500000U && s.slot == act_slot &&
              isfinite(s.distance) && isfinite(ring_sv_dead) && ring_sv_dead > 0.0f &&
              isfinite(place_yaw_dead) && place_yaw_dead > 0.0f;
    return s;
}

static uint8_t PlaceAlign_InDead(const PlaceAlign_Sample *s)
{
    return s->valid && s->distance < ring_sv_dead &&
           (!s->use_yaw || fabsf(s->yaw) < place_yaw_dead);
}

//@brief 同一主循环中写入和读取，仅记录真正进入Case3的那一次数据。
static void PlaceArrival_Save(const PlaceAlign_Sample *s, uint8_t skipped)
{
    uint8_t next = (uint8_t)((place_arrival_write+1U) % PLACE_ARRIVAL_QUEUE_SIZE);
    PlaceArrival_Record *r;
    place_arrival_seq++;
    if (next == place_arrival_read) {place_arrival_drops++; return;}
    r = &place_arrival_queue[place_arrival_write];
    r->seq = place_arrival_seq; r->time_us = RTOS_Get_RealTime_Us();
    r->frame_seq = s->frame; r->frame_us = s->stamp; r->slot = s->slot;
    r->stable = place_align_count; r->required = ring_sv_stable ? ring_sv_stable : 1U;
    r->skipped = skipped != 0U; r->use_yaw = s->use_yaw;
    r->raw_x = s->raw.x; r->raw_y = s->raw.y;
    r->target_x = place_tx; r->target_y = place_ty;
    r->distance = s->distance; r->yaw = s->yaw;
    r->xy_limit = ring_sv_dead; r->yaw_limit = place_yaw_dead;
    place_arrival_write = next;
}

uint8_t PlaceArrival_Pop(PlaceArrival_Record *record)
{
    if (record == 0 || place_arrival_read == place_arrival_write) return 0U;
    *record = place_arrival_queue[place_arrival_read];
    place_arrival_read = (uint8_t)((place_arrival_read+1U) % PLACE_ARRIVAL_QUEUE_SIZE);
    return 1U;
}

//@brief Case3下发任何机构目标前复核；过期、换槽或离开死区都重新逼近。
uint8_t Action_PlaceAlign_Confirm(uint8_t skipped)
{
    PlaceAlign_Sample s = PlaceAlign_Read();
    uint8_t required = ring_sv_stable ? ring_sv_stable : 1U;
    if (!skipped && (!place_align_ready || place_align_count < required || !PlaceAlign_InDead(&s))) return 0U;
    PlaceArrival_Save(&s, skipped);
    return 1U;
}


//@brief 每件启动清零外环，断流超过100ms后也重新起算，避免历史积分/微分冲击。
void Action_Approach_Reset(void)
{
    Action_GrabServo_Reset();
    Action_PlaceAlign_Reset();
    back_x_pid = back_y_pid = back_yaw_pid = (Vision_PID_State){0};
}

//@brief 视觉外环PID；积分按秒累积并限幅，首次调用不计算微分，I/D=0时等于原P控制。
static float Vision_PID(float error, float p, float i, float d, float sum_limit, Vision_PID_State *state)
{
    uint32_t now = RTOS_Get_RealTime_Us();
    float dt = (uint32_t)(now - state->stamp) * 0.000001f;
    float diff = 0.0f;
    if (!state->ready || dt > 0.1f)
    {
        state->sum = 0.0f;
        dt = 0.005f;
    }
    else if (dt > 0.0f)
    {
        diff = (error - state->last) / dt;
    }
    state->sum += error * dt;
    if (state->sum > sum_limit) state->sum = sum_limit;
    if (state->sum < -sum_limit) state->sum = -sum_limit;
    state->last = error;
    state->stamp = now;
    state->ready = 1U;
    return p * error + i * state->sum + d * diff;
}


/**
 * @brief 同槽、新鲜0x31连续到位才放行；不要求绝对180度。
 * @return 连续ring_sv_stable个不同新帧满足XY及有效视觉yaw条件时返回1。
 */
uint8_t Vision_Ring_Align(void)
{
    PlaceAlign_Sample sample = PlaceAlign_Read();
    Vec3 e = sample.error;
    float vx = 0.0f, vy = 0.0f, yaw = sample.yaw;
    uint8_t use_yaw = sample.use_yaw;
    uint8_t required = ring_sv_stable ? ring_sv_stable : 1U;
    yaw_now = yaw; yaw_ok_dbg = use_yaw;
    if (!sample.valid)
    {
        Action_PlaceAlign_Reset();
        BaseMove_P2P(0, 0, 0);
        return 0U;
    }
    if (PlaceAlign_InDead(&sample))
    {
        /* 停住等新帧；5ms反复读取同一帧不能伪造稳定到位。 */
        if (sample.frame != place_align_frame)
        {
            place_align_frame = sample.frame;
            if (place_align_count < required) place_align_count++;
        }
        place_align_ready = place_align_count >= required;
        BaseMove_P2P(0, 0, 0);
        return place_align_ready;
    }
    place_align_count = place_align_ready = 0U;
    place_align_frame = sample.frame;

    vx = Vision_PID(e.x, place_xy_P, place_xy_I, place_xy_D, 50.0f, &place_x_pid);
    vy = Vision_PID(e.y, place_xy_P, place_xy_I, place_xy_D, 50.0f, &place_y_pid);
    if (vx > place_vmax)
    {
        vx = place_vmax;
    }
    else if (vx < -place_vmax)
    {
        vx = -place_vmax;
    }
    if (vy > place_vmax)
    {
        vy = place_vmax;
    }
    else if (vy < -place_vmax)
    {
        vy = -place_vmax;
    }

    if (use_yaw != 0U)
    {
        /* 有视觉yaw: 旋转直接由yaw闭环决定, 不再锁航向 */
        float r = place_yaw_dir * Vision_PID(yaw, place_yaw_P, place_yaw_I, place_yaw_D, 30.0f, &place_yaw_pid) * 0.017453293f;
        if (r > place_yaw_max)
        {
            r = place_yaw_max;
        }
        else if (r < -place_yaw_max)
        {
            r = -place_yaw_max;
        }
        BaseMove_P2P(vx, vy, r);
    }
    else
    {
        Vision_Hold_Heading(vx, vy);
    }
    return 0U;
}

/**
 * @brief 读取当前视觉目标偏差(与Action_Vision_Servo同一套换算)，不驱动底盘。
 * @return 到伺服目标点的距离(mm)；从未收到0x33且非手动模式时返回-1。
 */
float Action_Vision_Error(void)
{
    Vec3 cam;
    Vec3 e;

    if (vis_manual_en)
    {
        cam.x = vis_manual_x;
        cam.y = vis_manual_y;
        cam.z = vis_manual_z;
    }
    else
    {
        if (obj_cnt == 0U)
        {
            return -1.0f;
        }
        cam = obj_cam;
    }

    e = Grab_Camera_Error(cam);
    return sqrtf(e.x * e.x + e.y * e.y);
}

/* ===== 码垛放置前: 用 0x33(obj_cam) 把底盘逼近目标点(0,0), 锁航向 =====
 * 说明: 码垛脚本(test_stack_place.py)在发 0x44 前, 会把"要去的目标点"通过 0x33 发上来,
 *       所以这里把 obj_cam 直接当误差用(不再减 servo_target_x/y, 那是抓取用的偏置)。
 * 返回: 连续3帧误差 < stack_dead 时返回1 (本周期首次到位) */
extern volatile float stack_dead;
extern volatile float stack_tx, stack_ty;
extern volatile float back_tx, back_ty, back_dead, back_yaw_dead;
extern volatile float stk_err;

uint8_t Action_Stack_Align(void)
{
    Vec3 cam;
    Vec3 e;
    float err;
    float vx;
    float vy;
    float yaw = 0.0f;
    uint8_t use_yaw = 0U;

    if ((obj_cnt == 0U) || ((uint32_t)((RTOS_Get_RealTime_Us() - obj_us) / 1000U) > 500U))
    {
        servo_dbg_state = 1U;
        return 0U;
        return 0U;
    }

    cam = obj_cam;
    cam.x -= stack_tx; /* ????: ?????/??dz_center ?? */
    cam.y -= stack_ty;
    e = Cam_Vec_To_Base(cam);
    e.x *= servo_dir_x;
    e.y *= servo_dir_y;
    err = sqrtf(e.x * e.x + e.y * e.y);
    stk_err = err;

    /* 旋转: 用 0x33 自带的 yaw —— 判据/增益与放置(case1)完全同一套 */
    yaw_now = obj_yaw;
    if ((obj_yaw_ok != 0U) && ((uint32_t)((RTOS_Get_RealTime_Us() - obj_yaw_us) / 1000U) <= 500U) &&
        (fabsf(obj_yaw) <= yaw_limit))
    {
        use_yaw = 1U;
        yaw = obj_yaw;
    }
    yaw_ok_dbg = use_yaw;

    /* 到位: 平移 < stack_dead 且 (没有yaw 或 |yaw| < yaw_dead), 且按新帧计数+驻留时间 */
    /* in position -> go immediately */
    if ((err < stack_dead) && ((use_yaw == 0U) || (fabsf(yaw) < yaw_dead)))
    {
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
        return 1U;
    }

    /* 平移: 与放置共用 stack_gain / stack_vmax */
    vx = stack_gain * e.x;
    vy = stack_gain * e.y;
    if (vx > stack_vmax)
    {
        vx = stack_vmax;
    }
    else if (vx < -stack_vmax)
    {
        vx = -stack_vmax;
    }
    if (vy > stack_vmax)
    {
        vy = stack_vmax;
    }
    else if (vy < -stack_vmax)
    {
        vy = -stack_vmax;
    }

    servo_dbg_state = 0U;
    servo_dbg_vx = vx;
    servo_dbg_vy = vy;

    if (use_yaw != 0U)
    {
        /* 有视觉yaw: 旋转由yaw闭环决定, 不锁航向(与放置case1一致) */
        float r = yaw_dir * yaw_kp * yaw * 0.017453293f;
        if (r > yaw_max)
        {
            r = yaw_max;
        }
        else if (r < -yaw_max)
        {
            r = -yaw_max;
        }
        BaseMove_P2P(vx, vy, r);
    }
    else
    {
        Vision_Hold_Heading(vx, vy);
    }
    return 0U;
}

uint8_t Action_Back_Align(void)
{
    Vec3 cam;
    Vec3 e;
    float err;
    float vx;
    float vy;
    float yaw = 0.0f;
    uint8_t use_yaw = 0U;

    if ((obj_cnt == 0U) || ((uint32_t)((RTOS_Get_RealTime_Us() - obj_us) / 1000U) > 500U))
    {
        BaseMove_P2P(0.0f, 0.0f, 0.0f); /* Missing/stale vision must stop the base. */
        servo_dbg_state = 1U;
        return 0U;
    }

    cam = obj_cam;
    cam.x -= back_tx; /* ????: ?????/??dz_center ?? */
    cam.y -= back_ty;
    e = Cam_Vec_To_Base(cam);
    e.x *= servo_dir_x;
    e.y *= servo_dir_y;
    err = sqrtf(e.x * e.x + e.y * e.y);
    stk_err = err;

    /* 旋转: 用 0x33 自带的 yaw —— 判据/增益与放置(case1)完全同一套 */
    yaw_now = obj_yaw;
    if ((obj_yaw_ok != 0U) && ((uint32_t)((RTOS_Get_RealTime_Us() - obj_yaw_us) / 1000U) <= 500U) &&
        (fabsf(obj_yaw) <= back_yaw_limit))
    {
        use_yaw = 1U;
        yaw = obj_yaw;
    }
    yaw_ok_dbg = use_yaw;

    /* 到位: 平移 < back_dead 且 (没有yaw 或 |yaw| < back_yaw_dead), 且按新帧计数+驻留时间 */
    if ((err < back_dead) && ((use_yaw == 0U) || (fabsf(yaw) < back_yaw_dead)))
    {
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
        return 1U; /* in position -> go immediately */
    }

    /* 平移使用抓回独立XY外环，与放置互不影响。 */
    vx = Vision_PID(e.x, back_xy_P, back_xy_I, back_xy_D, 50.0f, &back_x_pid);
    vy = Vision_PID(e.y, back_xy_P, back_xy_I, back_xy_D, 50.0f, &back_y_pid);
    if (vx > back_vmax)
    {
        vx = back_vmax;
    }
    else if (vx < -back_vmax)
    {
        vx = -back_vmax;
    }
    if (vy > back_vmax)
    {
        vy = back_vmax;
    }
    else if (vy < -back_vmax)
    {
        vy = -back_vmax;
    }

    servo_dbg_state = 0U;
    servo_dbg_vx = vx;
    servo_dbg_vy = vy;

    if (use_yaw != 0U)
    {
        /* 有视觉yaw: 旋转由yaw闭环决定, 不锁航向(与放置case1一致) */
        float r = back_yaw_dir * Vision_PID(yaw, back_yaw_P, back_yaw_I, back_yaw_D, 30.0f, &back_yaw_pid) * 0.017453293f;
        if (r > back_yaw_max)
        {
            r = back_yaw_max;
        }
        else if (r < -back_yaw_max)
        {
            r = -back_yaw_max;
        }
        BaseMove_P2P(vx, vy, r);
    }
    else
    {
        Vision_Hold_Heading(vx, vy);
    }
    return 0U;
}

/* debug only: refresh stk_err / yaw_now every cycle, independent of the state machine */
void Action_Stack_ErrorTick(void)
{
    Vec3 cam;
    Vec3 e;

    if ((obj_cnt == 0U) || ((uint32_t)((RTOS_Get_RealTime_Us() - obj_us) / 1000U) > 500U))
    {
        return;
    }
    cam = obj_cam;
    cam.x -= stack_tx;
    cam.y -= stack_ty;
    e = Cam_Vec_To_Base(cam);
    e.x *= servo_dir_x;
    e.y *= servo_dir_y;
    stk_err = sqrtf(e.x * e.x + e.y * e.y);
    yaw_now = obj_yaw;
    yaw_ok_dbg = ((obj_yaw_ok != 0U) && ((uint32_t)((RTOS_Get_RealTime_Us() - obj_yaw_us) / 1000U) <= 500U) &&
                  (fabsf(obj_yaw) <= yaw_limit))
                     ? 1U
                     : 0U;
}

void Action_Localization_Update(uint8_t running) { (void)running; Loc_Update(); }
uint8_t Action_Localization_Ready(void) { return Loc_Ready(); }
