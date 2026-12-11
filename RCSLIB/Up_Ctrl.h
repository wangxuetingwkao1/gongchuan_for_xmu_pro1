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
#include "ax_sbus.h"
#include "RCS_GPIO.h"

/*---------工况配置------------------------------------------*/


/*---------导出结构体----------------------------------------*/


/*---------导出函数----------------------------------------*/

void Servo_Claw_Init();
void Servo_Claw_Ctrl(float angle_l,float angle_r);

void Grip_Pawl_Init();
void Grip_Pawl_Ctrl(float v_spd,float h_spd,float v_spd2,float h_spd2);


void JDQ_IO_Init();
void JDQ_Enable(uint8_t num);
void JDQ_Disable(uint8_t num);

void Suck_Init();
void Suck_enable(uint8_t channel);
void Suck_disable(uint8_t channel);

/*---------.h head-----------------------------------------*/

#endif
