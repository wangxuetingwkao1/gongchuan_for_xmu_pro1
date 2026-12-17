#ifndef ACTION_LOCALIZATION_H_
#define ACTION_LOCALIZATION_H_

#include <stdint.h>

#define ACTION_POSITION_ERR_MM 0.5f
#define ACTION_YAW_ERR_DEG 0.5f
/* 主表跑点独立门限。相对点动仍用上面的 0.5 mm / 0.5°。 */
#define NAV_CORNER_MM 20.0f
#define NAV_FINISH_MM 5.0f
extern volatile float nav_turn_dead; /* 主表允许角差，度 */
extern volatile float nav_turn_ff;   /* 原地慢转最低角速度，rad/s，0关闭 */
#define NAV_TRIM_SPEED 60.0f  /* 到站转完后，小范围修正上限 mm/s */
#define ACTION_MOVE_KP 10.0f
#define ACTION_YAW_KP 6.0f
#define ACTION_MOVE_SPEED_DEFAULT 200.0f
#define ACTION_ROTATE_SPEED_DEFAULT 1.5f
#define ACTION_MOVE_ACCEL 600.0f /* 梯形加速度(mm/s²)，越大加减速越快 */
#define ACTION_TRAP_CRUISE 0.8f /* 匀速段系数(0~1)，越小匀速段越长 */
/* 实测定位XY与车体平移正向相反；仅用于跑点/场地换算，不改视觉相对逼近。 */
#define ACTION_FIELD_XY_DIR (-1.0f)
#define ACTION_COORD_ROT_DIR 1.0f /* 场地→车体旋转方向，方向反了改-1 */
#define ACTION_ARRIVE_CNT 10 /* 到位去抖：连续达标周期数(5ms/周期) */
#define ACTION_YAW_COMP_SCALE 1.0f /* 航向标定a：真角 = a*原始角 + b */
#define ACTION_YAW_COMP_OFFSET 0.0f /* 航向标定b */

typedef struct
{
    float x;
    float y;
    float yaw;
} Action_Pose;

#define ACTION_LOC_TIMEOUT_US 500000U /* 跑点断流停车门槛，500 ms */

enum
{
    ACTION_LOC_NORMAL,
    ACTION_LOC_WAIT_RX,
    ACTION_LOC_VERIFY,
    ACTION_LOC_HOLD
};

enum
{
    ACTION_LOC_RESUME_NONE,
    ACTION_LOC_RESUME_CONTINUOUS,
    ACTION_LOC_RESUME_REBASED,
    ACTION_LOC_RESUME_UNKNOWN
};

/* 最近一次普通跑点断流记录，供 Keil 和面板读。位姿单位 mm、deg。 */
typedef struct
{
    Action_Pose lost;      /* 断流前最后一帧可用的场地位姿 */
    Action_Pose received;  /* 恢复帧换算到车体中心，尚未接续原坐标 */
    Action_Pose resumed;   /* 实际用于续跑的场地位姿 */
    uint32_t count, lost_frame, lost_rx_us, gap_ms;
    uint8_t point, nav_phase, nav_axis, nav_stage;
    uint8_t state, result;
} Action_Recovery_Record;

void Action_Localization_FieldVelocityToBody(float vx, float vy, float *body_x, float *body_y);
uint8_t Action_Localization_RelativeMoveTo(float x, float y, float yaw, float speed, float turn_speed);
uint8_t Action_Localization_NavMoveTo(float x, float y, float yaw, float speed, float turn_speed, uint8_t longitudinal);
uint8_t Action_Localization_LongitudinalMoveTo(float x, float y, float yaw, float speed, float turn_speed);
extern volatile Action_Pose action_localization_pose;
extern volatile Action_Recovery_Record action_recovery;
extern volatile uint8_t action_recovery_clear; /* 停止任务后写1，从当前Action坐标重新建立基准 */
float Action_Localization_GetYaw(void); /* 标定后的全场定位yaw，过期或无帧返回NaN */
extern volatile float nav_yaw_P; /* 跑点纠航向P，默认2；角度转rad/s后限幅 */
extern volatile float nav_yaw_error; /* 只读：最近跑点航向误差，度 */

void Action_Localization_Init(void);
void Action_Localization_Update(uint8_t running_navigation);
void Action_Localization_ClearAlignment(void);
uint8_t Action_Localization_Ready(void);
uint8_t Action_Localization_Move(float target_x, float target_y, float move_speed_max, float hold_yaw);
uint8_t Action_Localization_Turn(float target_yaw, float rotate_speed_max);
uint8_t Action_Localization_MoveTo(float target_x, float target_y, float target_yaw, float move_speed_max,
                                   float rotate_speed_max);

/**
 * @brief 根据底盘坐标系中的视觉偏差做一次比例精定位。
 * @return 误差进入threshold返回1，否则返回0。
 */
uint8_t Action_Ring_Align(float error_x, float error_y, float kp, float speed_max, float threshold);

/* ===== 底盘视觉精定位参数(Keil Watch可调) ===== */
extern volatile uint8_t servo_mode; /* 0=纯P, 1=开方, 2=位置式PID */
extern volatile float servo_kp; /* P增益：误差mm→速度mm/s */
extern volatile float servo_k_sqrt; /* 开方系数(mm/s per sqrt(mm)) */
extern volatile float servo_ki; /* I增益：消稳态误差(要很小) */
extern volatile float servo_kd; /* D增益：抑制超调 */
extern volatile float servo_isum; /* 积分分离阈值(mm)：误差大于此清积分 */
extern volatile float servo_vmax; /* 最高速度(mm/s) */
extern volatile float servo_dead; /* 死区(mm) */
extern volatile float servo_dbg_dist;
extern volatile float servo_dbg_vx;
extern volatile float servo_dbg_vy;
extern volatile uint8_t servo_dbg_state;
extern volatile uint32_t servo_dbg_calls;
extern volatile uint8_t servo_stable; /* 连续稳定帧数 */
extern volatile float servo_dir_x; /* 方向符号，反了改-1 */
extern volatile float servo_dir_y; /* 方向符号，反了改-1 */
extern volatile float servo_hold_yaw; /* 视觉yaw无效时保持的全场定位航向(度) */
extern volatile float servo_target_x; /* 伺服目标偏差(相机系mm)，让物块逼近此点而非(0,0) */
extern volatile float servo_target_y; /* 伺服目标偏差(相机系mm) */

/* 手动视觉坐标(相机系mm)：vis_manual_en=1时Action_Vision_Servo用它代替obj_cam */
extern volatile float vis_manual_x;
extern volatile float vis_manual_y;
extern volatile float vis_manual_z;
extern volatile uint8_t vis_manual_en;

/**
 * @brief 底盘视觉精定位：读obj_cam，转换成底盘系误差，闭环逼近到居中。
 * @return 连续servo_stable帧误差小于servo_dead返回1，否则返回0。
 * @note 每周期调用一次，内部直接下发底盘速度并锁航向。
 */
uint8_t Action_Vision_Servo(void);
void Action_GrabServo_Reset(void); /* 每件启动、视觉失效时清抓取逼近历史与稳定帧计数 */

/* 读取当前视觉目标偏差(mm)，不驱动底盘；无数据返回-1 */
float Action_Vision_Error(void);

/* 放置：连续ring_sv_stable个不同的新0x31帧到位，Case3前还需复核。 */
void Action_PlaceAlign_Reset(void);
uint8_t Action_PlaceAlign_Confirm(uint8_t skipped);
extern volatile uint8_t place_align_count, place_align_ready;
/* Case3真正放行时保存；不经5Hz抽样，队列满只丢记录、不阻塞控制。 */
typedef struct
{
    uint32_t seq, time_us, frame_seq, frame_us;
    uint16_t slot;
    uint8_t stable, required, skipped, use_yaw;
    float raw_x, raw_y, target_x, target_y, distance, yaw, xy_limit, yaw_limit;
} PlaceArrival_Record;
extern volatile uint32_t place_arrival_drops;
uint8_t PlaceArrival_Pop(PlaceArrival_Record *record);
/* 0x31 ring_off 逼近：返回1表示已完成连续新帧确认。 */
uint8_t Vision_Ring_Align(void);

/* 码垛放置前: 用 0x33(obj_cam) 把底盘逼近目标点(0,0); 返回1=连续3帧到位 */
uint8_t Action_Stack_Align(void);
uint8_t Action_Back_Align(void);

/* debug: refresh stk_err/yaw_now every cycle */
void Action_Stack_ErrorTick(void);
extern volatile float stack_dead;
extern volatile float stk_err;
extern volatile float stack_gain;
extern volatile float stack_vmax;
extern volatile float place_xy_P, place_xy_I, place_xy_D, place_vmax;
extern volatile float place_tx, place_ty; /* 0x31误差的终点，默认0mm；仅放置使用 */
extern volatile float place_yaw_P, place_yaw_I, place_yaw_D;
extern volatile float place_yaw_dead, place_yaw_max, place_yaw_limit, place_yaw_dir;
extern volatile float back_xy_P, back_xy_I, back_xy_D, back_vmax;
extern volatile float back_yaw_P, back_yaw_I, back_yaw_D;
extern volatile float back_yaw_max, back_yaw_limit, back_yaw_dir;
void Action_Approach_Reset(void);
extern volatile float ring_sv_dead;
extern volatile uint8_t ring_sv_stable;
extern volatile float ring_dir_x;
extern volatile float ring_dir_y;

/* 0x31/0x33均为14字节帧；下列原yaw参数供码垛使用。 */
extern volatile float yaw_kp;
extern volatile float yaw_dead;
extern volatile float yaw_max;
extern volatile float yaw_limit;
extern volatile float yaw_dir;
extern volatile float yaw_now;
extern volatile uint8_t yaw_ok_dbg;

void Action_Localization_ResetArrival(void);
extern volatile uint8_t field_reverse_x;
extern volatile uint8_t field_reverse_y;
#endif
