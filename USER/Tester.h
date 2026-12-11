#ifndef TESTERRR_H_
#define TESTERRR_H_

#include "Up_Ctrl.h"
#include "Vision.h"
#include "Ch_Ctrl.h"
#include "RCS_Motor_Upctrl.h"
#include "DM_MOTOR.h"

#include "ZDT_X57_V2.h"
#include "42motor.h"

#include "NEC_IR_TX.h"
#include "NEC_IR_RX.h"

void remote_ctrl(void);

void stepper_test();

void NEC_Remote_TX(void);

void JDQ_TEST(void);

void claw_test();

void RMmotor_node_init(Motor_Ctrl_Node* node, uint8_t motor_type, uint8_t CAN_Group, uint8_t ID, PID_Struct* Spd_Pid, PID_Struct* Angle_Pid);
void RMmotor_node_easy_init();
void RMmotor_Test_Spd();
void RMmotor_Test_Angle();

void Servo_Test_Init(void);
void Servo_Test_ctrl(float angle);
#endif