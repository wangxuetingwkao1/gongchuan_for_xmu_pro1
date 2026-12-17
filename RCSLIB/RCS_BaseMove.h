/*@filename: RCS_BaseMove.h
 *@author     ���˹�       
 *@brief:     �����ٶȽ���
 *@date: 2023-7-28
*/
#ifndef _RCS_BASEMOVE_H_
#define _RCS_BASEMOVE_H_

#include "rcs.h"		
/***********���̹��(mm)************/
/* 底盘规格(mm)。轮心距按【全长】口径：
 * BASE_LENGTH=前后轮心距(轴距)，BASE_WIDTH=左右轮心距(轮距)。
 * Wheel_Init 中 wheel_distance=sqrt(L^2+W^2)/2 即轮心到车体中心距离，
 * 因此这里必须填两轮心之间的全长，填半长会让旋转量差一倍。 */
#define BASE_LENGTH    210.0f	//前后轮心距(轴距)，全长
#define BASE_WIDTH     260.0f	//左右轮心距(轮距)，全长
#define RAD_WHEEL       30.0f	//轮子半径
#define SLOWDOWN_RATE	  19.0f	  //3508������ٱ�
#define SLOWDOWN_RATE_2006  36.0f //2006������ٱ�
#define MM_S2R_MIN			60.0f/(2.0f*RAD_WHEEL*3.14159265f*0.70710678f)	// ������ٶ�(mm/s)ת��������ת��(r/min)�����㷽����60/(2*RAD_WHEEL*pi*cos(45��))����RAD_WHEEL�Զ�����
#define MAX_MOTOR_SPEED 9000.0f	//3508������ת��
#define MAX_2006_SPEED  20000.0f	//2006������ת��
#define BASEMOVE_SLEW_RATE  60.0f   //���ٶ��޷���ÿ���ڵ��ת�ٱ仯����(r/min)��������

extern volatile float base_body_vx, base_body_vy, base_body_w; /* right/front mm/s, CCW rad/s */
void BaseMove_BeginCycle(void);
void BaseMove_NavBegin(float target_yaw, float speed, float turn_limit);
void BaseMove_NavDriveBegin(float target_yaw, float speed, float turn_limit);
void BaseMove_NavEnd(void);
void BaseMove_KeepIdle(void);
void M_BaseMove_Init(void);			//���̳�ʼ��
void BaseMove_P2P(float move_speed_x,float move_speed_y,float rotate_speed);	
void BaseMove_BackRight(float back, float right, float omega); /* back/right mm/s; CCW rad/s */
void BaseMove_Polar(float direction_angle,float run_speed,float rotate_speed);
void BaseMove_Helm_Around(float Speed1,float Speed2,float Speed3);
void BaseMove_Vision(float move_speed,float rotate_speed);
void BaseMove_self_adjust(float move_speed_x, float move_speed_y, float Target_angle);																		
void BaseMove_self_adjust_gyro(float move_speed_x, float move_speed_y, float Target_angle);
#endif
