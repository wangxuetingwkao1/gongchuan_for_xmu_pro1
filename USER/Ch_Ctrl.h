#ifndef _ROUTE_H_
#define _ROUTE_H_

#include "rcs.h"
#include "RCS_DT35.h"
#include "RCS_Stastic.h"


#define ZONE_RED  0
#define ZONE_BLUE 1

void RM2006_test_init(void);
void Motor_test_control(float sp1,float sp2,float sp3,float sp4);
void Motor_angle_ctrl(float ag1,float ag2);

void up_motor_ctrl(float sp2,float ag3);

int stp_move(int num);

int Point2Point_Dace(float target_x,float target_y,float target_z,DacePID_Struct* dace_pid_x,DacePID_Struct* dace_pid_y,DacePID_Struct* dace_pid_z);
int point2point_last(float target_y1,float target_x1,float target_z);
int point2point_last2(float target_x1,float target_y1,float target_z);
#endif
