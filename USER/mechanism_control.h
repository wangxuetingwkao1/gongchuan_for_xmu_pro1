#ifndef MECHANISM_CONTROL_H_
#define MECHANISM_CONTROL_H_

#include "rcs.h"
#include "coord_tf.h"

typedef struct
{
    float gim;
    float ext;
    float lift;
} Mech_Pose;

extern volatile float claw_servo_scale; /* 夹爪独立倍率，默认1.5 */
extern volatile float gimbal_servo_scale; /* 云台独立倍率，默认1.5 */
extern PWM_Device_t gimbal_servo;
extern PWM_Device_t tray_servo;
extern Motor_Ctrl_Node ext_motor;
extern Motor_Ctrl_Node lift_motor;
extern PWM_Device_t claw_servo;
extern volatile uint8_t grab_state;
extern volatile uint8_t grab_done;

/* 伸缩/升降的速度环+角度环PID，Keil Watch可直接展开调P/I/D */
extern PID_Struct ext_spd_pid;
extern PID_Struct ext_ang_pid;
extern PID_Struct lift_spd_pid;
extern PID_Struct lift_ang_pid;

/* 机构绝对目标角度(Watch可看/调) */
extern float gimbal_tar;      /* 云台绝对目标角度(度) */
extern float claw_tar;
extern volatile float tray_tar;   /* 料盘舵机绝对目标角度(度) */
extern float dbg_err;         /* RM2006到位允许误差(转子度) */

/* 手动调试输入/输出变量，主循环和Keil Watch可直接使用 */
extern float dbg_ext_deg;
extern uint8_t dbg_ext_cmd;
extern float dbg_lift_deg;
extern uint8_t dbg_lift_cmd;
extern float dbg_ext_dist;
extern uint8_t dbg_ext_dist_cmd;
extern float dbg_lift_dist;
extern uint8_t dbg_lift_dist_cmd;
extern float dbg_gim_deg;
extern uint8_t dbg_gim_cmd;
extern float dbg_tray_deg;
extern uint8_t dbg_tray_cmd;
extern float dbg_claw_deg;
extern uint8_t dbg_claw_cmd;
extern float dbg_calc_x;
extern float dbg_calc_y;
extern float dbg_calc_z;
extern uint8_t dbg_calc_cmd;
extern float dbg_calc_gim;
extern float dbg_calc_ext;
extern float dbg_calc_lift;
extern float dbg_ext_angle_now;
extern float dbg_ext_dist_now;
extern float dbg_lift_angle_now;
extern float dbg_lift_dist_now;

/* 固定角度抓取流程用的目标量(Keil Watch可调) */
extern float dbg_gimbal;      /* 云台相对角度(度) */
extern float dbg_ext;         /* 伸缩电机相对角度(转子度) */
extern float dbg_lift;        /* 升降电机下降相对角度(转子度) */
extern float dbg_tray;        /* 物料盘相对角度(度) */
extern float dbg_store_lift;  /* 放置时下降相对角度(转子度) */
extern float dbg_open;        /* 夹爪张开角度(度) */
extern float dbg_close;       /* 夹爪闭合角度(度) */
extern float claw_dis;        /* 升降固定下降距离(mm) */

/* 标定辅助：物体在【云台系】下的坐标(mm)，夹爪手动开到物体正上方时填 */
extern float calib_obj_x;
extern float calib_obj_y;
extern float calib_obj_z;
extern uint8_t calib_grip_cmd;   /* 置1：反算 grip_org */
extern uint8_t calib_c2g_cmd;    /* 置1：反算 c2g_t（需视觉 obj_cam 有效） */
extern float calib_grip0;        /* 反算出的 grip_org[0] */
extern float calib_grip1;        /* 反算出的 grip_org[1] */
extern float calib_grip2;        /* 反算出的 grip_org[2] */
extern float calib_c2g_x;        /* 反算出的 c2g_t[0] */
extern float calib_c2g_y;        /* 反算出的 c2g_t[1] */
extern float calib_c2g_z;        /* 反算出的 c2g_t[2] */

/* 三个圆环对应的绝对机构目标；Ring_Save_3只保存，不执行运动。 */
extern volatile Mech_Pose ring_tar[3];
extern volatile uint8_t ring_tar_ok;
extern float ring_lift;

/**
 * @brief 初始化三个舵机、两个RM2006角度环和CAN1编码器反馈。
 * @note 本函数不下发机构运动目标。
 */
void Mech_Init(void);
/* 取消尚未执行的手动机构命令，不改变闭环目标和PID。 */
void Mech_Dbg_Cancel(void);

/**
 * @brief 设置云台相对转动角度。
 */
void Gimbal_Move_Rel(float delta_angle);

/**
 * @brief 设置云台绝对转动角度(自动限幅到[0, Servo_Max_Angle])。
 */
void Gimbal_Move_Abs(float angle);

/**
 * @brief 设置夹爪绝对角度(自动限幅到[0, Servo_Max_Angle])。
 */
void Claw_Move_Abs(float angle);
/**
 * @brief 设置料盘绝对角度(自动限幅到[0, Servo_Max_Angle])。
 */
void Tray_Move_Abs(float angle);
void Tray_Move_Rel(float delta_angle);

/**
 * @brief 设置伸缩RM2006相对转动角度，当前单位为电机转子度数。
 */
void Ext_Move_Rel(float delta_angle);

/**
 * @brief 设置升降RM2006相对转动角度，当前单位为电机转子度数。
 */
void Lift_Move_Rel(float delta_angle);

/**
 * @brief 设置伸缩RM2006按距离(毫米)相对移动，内部换算成转子角度。
 * @note 使用前必须填好ext_k(mm/度)，否则不动作。
 */
void Ext_Move_Dist(float dist_mm);

/**
 * @brief 设置升降RM2006按距离(毫米)相对移动，内部换算成转子角度。
 * @note 使用前必须填好lift_k(mm/度)，否则不动作。
 */
void Lift_Move_Dist(float dist_mm);

/**
 * @brief 按给定物块云台坐标计算控制量，并直接下发机构目标。
 * @param obj 物块在云台坐标系下的位置(mm)
 * @return 比例/参数有效且结果在行程内时返回1，并填充dbg_calc_gim/ext/lift。
 * @note 下发的是目标角度，实际运动仍需每周期调用Mech_Update()执行。
 */
uint8_t Mech_Calc_XYZ(Vec3 obj);

/**
 * @brief 手动调试：在Keil Watch填入相对量，把对应cmd置1，执行一次后自动清0。
 * @note 与Mech_Update配套周期调用，勿与Grab_Start/Grab_Update流程同时运行。
 */
void Mech_Dbg(void);

/**
 * @brief 周期更新三个舵机和两个RM2006，并统一发送CAN控制量。
 */
void Mech_Update(void);

void Mech_Dbg_Cancel(void);

/**
 * @brief 标定辅助：打点反算 grip_org 或 c2g_t，结果看 calib_grip/calib_c2g*。
 */
void Calib_Update(void);

/**
 * @brief 从当前机构位置启动一次固定角度抓取放置调试流程。
 */
void Grab_Start(void);

/**
 * @brief 使用上位机0x33相机坐标启动抓取。
 * @return 外参和机构比例有效时返回1，否则返回0且不启动。
 */
uint8_t Grab_Start_Vision(Vec3 cam);

/**
 * @brief 周期执行固定角度抓取放置调试流程。
 */
void Grab_Update(void);

/**
 * @brief 从当前机构位置启动固定值抓取流程(开爪→伸→降→闭→抬→收回)。
 * @note 伸缩用dbg_ext、下降用dbg_lift、夹爪用dbg_open/dbg_close，云台不动。
 */
void Grab_Fixed_Start(void);

/**
 * @brief 周期执行固定值抓取流程，完成后置grab_done=1。
 * @note 内部不下发Mech_Update，由主循环统一调用Mech_Update执行。
 */
void Grab_Fixed_Update(void);

/**
 * @brief 在云台保持当前观察姿态时，保存左、中、右三个圆环目标。
 * @note 输入为三个圆心的相机平面毫米偏差；本函数不移动任何机构。
 * @note 手动调用示例：
 *       Ring_Save_3(ring_scan_cam[0], ring_scan_cam[1], ring_scan_cam[2]);
 */
uint8_t Ring_Save_3(Vec3 left, Vec3 middle, Vec3 right);

#endif
