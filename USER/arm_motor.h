#ifndef ARM_MOTOR_H
#define ARM_MOTOR_H
#include "mechanism_control.h"
#include "motor_bus.h"
#define ARM_GIMBAL_CAN_ID 7U
#define ARM_EXT_MAX_MM 139.98f
#define ARM_LIFT_MAX_MM 168.45f
extern Motor_Ctrl_Node gimbal_motor;
extern PID_Struct gimbal_spd_pid, gimbal_ang_pid;
extern volatile float arm_yaw_ratio, arm_yaw_dir, arm_yaw_min, arm_yaw_max;
extern volatile float arm_yaw_now, arm_ext_now, arm_lift_now;
extern volatile float arm_yaw_error, arm_ext_error, arm_lift_error;
extern volatile uint8_t arm_zeroed, arm_feedback_ok;
extern uint8_t arm_bad_id, arm_bad_reason;
extern float arm_bad_age_ms;
extern volatile uint8_t arm_ext_zeroed, arm_lift_zeroed;

extern volatile float arm_work_yaw, arm_ext_zero, arm_lift_zero;
extern volatile float seg_near, seg_mid, seg_near_scale, seg_mid_scale;
float ArmSegScale(float ae);
float ArmMotor_LimitMm(uint8_t axis, float mm);
float ArmMotor_LimitAngle(float angle, Motor_Ctrl_Node *node);
int16_t ArmMotor_LimitSpeed(int16_t rpm, Motor_Ctrl_Node *node);
void ArmMotor_SetZero(uint8_t axis);
void ArmMotor_Init(void);
void ArmMotor_Update(void);
uint8_t ArmMotor_Ready(void);
uint8_t ArmMotor_Settled(void);
void ArmMotor_Hold(void);
#endif
