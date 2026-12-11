/*@filename:   Up_Ctrl.h
 *@author:     RCS16-RC
 *@brief:      上层控制
 *@date:       2024
*/

/*---------.h head-----------------------------------------*/
#ifndef _UP_CTRL_H_
#define _UP_CTRL_H_

/*---------包含文件-----------------------------------------*/

//tips:直接包括大头文件rcs.h会导致upctrl.c文件无法识别其他.h中的typedef结构体
#include "RCS_Stastic.h"
#include "RCS_Motor_Upctrl.h"
#include "RCS_PIDctrl.h"
#include "Laser_Ranging.h"
#include "stp23.h"
#include "Vision.h"

/*---------工况配置------------------------------------------*/


/*---------导出结构体----------------------------------------*/


/*---------导出函数----------------------------------------*/
void Upctrl_Init(void);
void myServo_Init(void);
void Servo_position(uint8_t num);

int Upctrl_ServoBasic(float angle_z,float pos_x,float pos_y,float pos_m,float force_claw);
int Upctrl_VisionPick(float target_x,float target_y);
void Eva_Test(float force_claw,float pos_y,float pos_x,float angle_z,float pos_m);
void UpCtrl_Servo_Ctrl(float force_claw);
void UpCtrl_Servo_UpCtrl(float _angleup1,float _angleup2,float _angleup3,float _angleup4,float _angleget,int vision_test);
/*---------.h head-----------------------------------------*/

#endif
